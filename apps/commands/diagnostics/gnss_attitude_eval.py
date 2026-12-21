#!/usr/bin/env python3
"""Score a roll/pitch/heading stream against a reference trajectory.

Reads the attitude CSV written by ``gnss fuse --attitude-csv`` (columns
``gps_week,tow,roll_deg,pitch_deg,yaw_deg`` and, from this release on,
``roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg``), matches each row to the
nearest row of a PPC-format ``reference.csv`` (``Roll (deg)``, ``Pitch (deg)``,
``Heading (deg)``; Applanix POS LV, aerospace 3-2-1, body FRD -> NED) and
reports, per axis:

* the error ``estimate - reference`` (heading and roll wrapped to [-180, 180));
* mean, RMS, standard deviation (the RMS once a constant offset such as the
  IMU-to-reference mounting is removed), P50, P95 and max of the absolute error;
* when the sigma columns are present, how honest they are: the fraction of
  epochs inside 1/2/3 sigma against the Gaussian 68.3/95.4/99.7 %, and the
  P95 of ``|error| / sigma``;
* the heading lock time: the first epoch from which the heading error stays
  below ``--heading-lock-deg`` for good, and the fraction of moving epochs
  below it (the lock time is fragile on long runs: one late excursion
  resets it);
* the median roll/pitch/heading offset, i.e. the IMU-to-reference mounting
  angle, ready for ``gnss fuse --imu-boresight-rpy-deg`` on *another* run of
  the same installation.

Heading is unobservable while the vehicle stands still (no magnetometer), so
``--min-speed`` restricts the heading statistics to moving epochs (reference
speed); roll and pitch always use every matched epoch.

The comparison is in the reference's own frame: no mounting rotation is
removed from the statistics.  A constant offset shows up as ``mean``.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys
from typing import Any, Sequence

AXES = ("roll", "pitch", "heading")
SIGMA_KS = (1.0, 2.0, 3.0)
GAUSS_INSIDE = {1.0: 0.6827, 2.0: 0.9545, 3.0: 0.9973}

REFERENCE_COLUMNS = {
    "tow": ("GPS TOW (s)", "gps_tow_s", "tow"),
    "week": ("GPS Week", "gps_week", "week"),
    "roll": ("Roll (deg)", "roll_deg"),
    "pitch": ("Pitch (deg)", "pitch_deg"),
    "heading": ("Heading (deg)", "heading_deg", "yaw_deg"),
    "ve": ("East Velocity (m/s)",),
    "vn": ("North Velocity (m/s)",),
}


def wrap_deg(value: float) -> float:
    """Wrap an angle difference to [-180, 180)."""
    return (value + 180.0) % 360.0 - 180.0


def _pick(header: Sequence[str], names: Sequence[str]) -> int | None:
    stripped = [h.strip() for h in header]
    for name in names:
        if name in stripped:
            return stripped.index(name)
    return None


def read_reference(path: Path) -> list[dict[str, float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.reader(handle)
        header = next(reader)
        index = {key: _pick(header, names) for key, names in REFERENCE_COLUMNS.items()}
        for key in ("tow", "roll", "pitch", "heading"):
            if index[key] is None:
                raise ValueError(f"{path}: no {REFERENCE_COLUMNS[key][0]!r} column")
        rows = []
        for raw in reader:
            if not raw or not raw[0].strip():
                continue
            row = {key: float(raw[i]) for key, i in index.items() if i is not None}
            if "ve" in row and "vn" in row:
                row["speed"] = math.hypot(row["ve"], row["vn"])
            rows.append(row)
    rows.sort(key=lambda r: (r.get("week", 0.0), r["tow"]))
    return rows


def read_attitude(path: Path) -> tuple[list[dict[str, float]], bool]:
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        fields = set(reader.fieldnames or ())
        need = {"tow", "roll_deg", "pitch_deg", "yaw_deg"}
        if not need <= fields:
            raise ValueError(f"{path}: needs columns {sorted(need)}")
        has_sigma = {"roll_sigma_deg", "pitch_sigma_deg", "yaw_sigma_deg"} <= fields
        rows = []
        for raw in reader:
            row = {
                "tow": float(raw["tow"]),
                "roll": float(raw["roll_deg"]),
                "pitch": float(raw["pitch_deg"]),
                "heading": float(raw["yaw_deg"]),
            }
            if raw.get("gps_week"):
                row["week"] = float(raw["gps_week"])
            if has_sigma:
                row["roll_sigma"] = float(raw["roll_sigma_deg"])
                row["pitch_sigma"] = float(raw["pitch_sigma_deg"])
                row["heading_sigma"] = float(raw["yaw_sigma_deg"])
            rows.append(row)
    return rows, has_sigma


def _seconds(row: dict[str, float]) -> float:
    return row.get("week", 0.0) * 604800.0 + row["tow"]


def match(estimates: list[dict[str, float]], reference: list[dict[str, float]],
          tolerance_s: float) -> list[dict[str, float]]:
    """Pair each estimate with the nearest reference row within tolerance."""
    # Weeks are compared only when both sides carry them.
    use_week = all("week" in r for r in reference) and all("week" in e for e in estimates)
    key = _seconds if use_week else (lambda r: r["tow"])
    ref_times = [key(r) for r in reference]
    matched = []
    for est in estimates:
        t = key(est)
        i = bisect.bisect_left(ref_times, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(ref_times) and abs(ref_times[j] - t) <= tolerance_s:
                if best is None or abs(ref_times[j] - t) < abs(ref_times[best] - t):
                    best = j
        if best is None:
            continue
        ref = reference[best]
        row = {"tow": est["tow"], "speed": ref.get("speed", math.nan)}
        for axis in AXES:
            row[f"{axis}_est"] = est[axis]
            row[f"{axis}_ref"] = ref[axis]
            err = est[axis] - ref[axis]
            row[f"{axis}_err"] = err if axis == "pitch" else wrap_deg(err)
            if f"{axis}_sigma" in est:
                row[f"{axis}_sigma"] = est[f"{axis}_sigma"]
        matched.append(row)
    return matched


def _percentile(sorted_values: list[float], q: float) -> float:
    if not sorted_values:
        return math.nan
    pos = (len(sorted_values) - 1) * q
    lo = math.floor(pos)
    hi = math.ceil(pos)
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (pos - lo)


def axis_stats(rows: list[dict[str, float]], axis: str) -> dict[str, Any]:
    errors = [r[f"{axis}_err"] for r in rows]
    if not errors:
        return {"epochs": 0}
    abs_sorted = sorted(abs(e) for e in errors)
    mean = sum(errors) / len(errors)
    stats: dict[str, Any] = {
        "epochs": len(errors),
        "mean_deg": mean,
        "rms_deg": math.sqrt(sum(e * e for e in errors) / len(errors)),
        # Spread about the mean: what is left once a constant (mounting) offset is removed.
        "std_deg": math.sqrt(sum((e - mean) ** 2 for e in errors) / len(errors)),
        "p50_abs_deg": _percentile(abs_sorted, 0.50),
        "p95_abs_deg": _percentile(abs_sorted, 0.95),
        "max_abs_deg": abs_sorted[-1],
    }
    sigmas = [r.get(f"{axis}_sigma") for r in rows]
    if all(s is not None and math.isfinite(s) and s > 0.0 for s in sigmas):
        ratios = sorted(abs(e) / s for e, s in zip(errors, sigmas))
        stats["sigma"] = {
            "median_sigma_deg": _percentile(sorted(sigmas), 0.5),
            "inside": {
                f"{k:g}sigma": {
                    "observed": sum(1 for x in ratios if x <= k) / len(ratios),
                    "gaussian": GAUSS_INSIDE[k],
                }
                for k in SIGMA_KS
            },
            "p95_normalized_error": _percentile(ratios, 0.95),
        }
    return stats


def heading_lock_time(rows: list[dict[str, float]], threshold_deg: float) -> float | None:
    """First TOW from which |heading error| stays below threshold to the end."""
    lock = None
    for row in rows:
        if abs(row["heading_err"]) <= threshold_deg:
            if lock is None:
                lock = row["tow"]
        else:
            lock = None
    return lock


def evaluate(matched: list[dict[str, float]], min_speed: float,
             heading_lock_deg: float) -> dict[str, Any]:
    moving = [r for r in matched if not (r["speed"] < min_speed)]  # NaN speed counts as moving
    axes = {
        "roll": axis_stats(matched, "roll"),
        "pitch": axis_stats(matched, "pitch"),
        "heading": axis_stats(moving, "heading"),
    }
    lock = heading_lock_time(matched, heading_lock_deg)
    within = None
    if moving:
        within = sum(1 for r in moving if abs(r["heading_err"]) <= heading_lock_deg) / len(moving)
    boresight = None
    if matched and moving:
        # Medians resist the pre-latch heading and transient outliers. Heading
        # uses moving epochs only (it is unobservable at rest).
        boresight = [
            _percentile(sorted(r["roll_err"] for r in matched), 0.5),
            _percentile(sorted(r["pitch_err"] for r in matched), 0.5),
            _percentile(sorted(r["heading_err"] for r in moving), 0.5),
        ]
    floor = None
    if moving and all("heading_sigma" in r for r in matched):
        # 68th percentile of |error - median| after the heading latch (yaw
        # sigma < 10 deg): the 1-sigma a constant-offset-corrected run shows,
        # for `gnss fuse --attitude-sigma-floor-deg` on another drive.
        latched = [r for r in matched if r["heading_sigma"] < 10.0]
        latched_moving = [r for r in latched if not (r["speed"] < min_speed)]
        if latched and latched_moving:
            floor = []
            for axis, rows in (("roll", latched), ("pitch", latched), ("heading", latched_moving)):
                errors = [r[f"{axis}_err"] for r in rows]
                centre = _percentile(sorted(errors), 0.5)
                floor.append(_percentile(sorted(abs(e - centre) for e in errors), 0.683))
    return {
        "epochs_matched": len(matched),
        "epochs_moving": len(moving),
        "min_speed_mps": min_speed,
        "first_tow": matched[0]["tow"] if matched else None,
        "last_tow": matched[-1]["tow"] if matched else None,
        "axes": axes,
        "heading_lock": {
            "threshold_deg": heading_lock_deg,
            "tow": lock,
            "seconds_after_start": (lock - matched[0]["tow"]) if (lock is not None and matched) else None,
            "moving_fraction_within": within,
        },
        # Median roll/pitch/heading error: the constant IMU-to-reference
        # mounting angle, in the form `gnss fuse --imu-boresight-rpy-deg`
        # takes. Calibrate on one run and apply it to other runs of the same
        # installation; applying it to the run it came from is in-sample.
        "suggested_boresight_rpy_deg": boresight,
        # Reported-sigma floor (deg) from this run, see above.
        "suggested_sigma_floor_deg": floor,
    }


def format_text(summary: dict[str, Any]) -> str:
    lines = [
        f"matched epochs: {summary['epochs_matched']}  "
        f"(moving >= {summary['min_speed_mps']:g} m/s: {summary['epochs_moving']})",
        f"{'axis':<8} {'n':>6} {'mean':>8} {'rms':>8} {'std':>8} {'p50':>8} {'p95':>8} {'max':>8}   sigma honesty",
    ]
    for axis in AXES:
        s = summary["axes"][axis]
        if not s.get("epochs"):
            lines.append(f"{axis:<8} {0:>6}")
            continue
        honesty = ""
        if "sigma" in s:
            inside = s["sigma"]["inside"]
            honesty = "  ".join(
                f"{k}: {v['observed'] * 100:5.1f}% ({v['gaussian'] * 100:.1f})" for k, v in inside.items()
            )
        lines.append(
            f"{axis:<8} {s['epochs']:>6} {s['mean_deg']:>8.3f} {s['rms_deg']:>8.3f} {s['std_deg']:>8.3f} "
            f"{s['p50_abs_deg']:>8.3f} {s['p95_abs_deg']:>8.3f} {s['max_abs_deg']:>8.3f}   {honesty}"
        )
    lock = summary["heading_lock"]
    if lock["tow"] is None:
        lines.append(f"heading lock (< {lock['threshold_deg']:g} deg): never")
    else:
        lines.append(
            f"heading lock (< {lock['threshold_deg']:g} deg): TOW {lock['tow']:.2f} "
            f"({lock['seconds_after_start']:.1f} s after the first epoch)"
        )
    if lock.get("moving_fraction_within") is not None:
        lines.append(
            f"heading within {lock['threshold_deg']:g} deg while moving: "
            f"{lock['moving_fraction_within'] * 100:.1f}% of epochs"
        )
    bore = summary.get("suggested_boresight_rpy_deg")
    if bore is not None:
        lines.append("median offset (for --imu-boresight-rpy-deg on another run of this vehicle): "
                     + ",".join(f"{v:.3f}" for v in bore))
    floor = summary.get("suggested_sigma_floor_deg")
    if floor is not None:
        lines.append("1-sigma floor (for --attitude-sigma-floor-deg on another run of this vehicle): "
                     + ",".join(f"{v:.3f}" for v in floor))
    lines.append("degrees; error = estimate - reference, heading/roll wrapped")
    return "\n".join(lines)


def write_csv(path: Path, matched: list[dict[str, float]]) -> None:
    columns = ["tow", "speed"]
    for axis in AXES:
        columns += [f"{axis}_est", f"{axis}_ref", f"{axis}_err"]
        if matched and f"{axis}_sigma" in matched[0]:
            columns.append(f"{axis}_sigma")
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        for row in matched:
            writer.writerow([f"{row[c]:.6f}" if c in row else "" for c in columns])


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="gnss attitude-eval",
        description="Score roll/pitch/heading (gnss fuse --attitude-csv) against a reference.csv.",
    )
    parser.add_argument("--attitude", type=Path, required=True, help="Attitude CSV from gnss fuse --attitude-csv.")
    parser.add_argument("--reference-csv", type=Path, required=True,
                        help="PPC-format reference.csv with Roll/Pitch/Heading (deg).")
    parser.add_argument("--match-tolerance-s", type=float, default=0.02,
                        help="Max |t_est - t_ref| to pair rows (default 0.02 s).")
    parser.add_argument("--min-speed", type=float, default=1.0,
                        help="Heading statistics only at reference speed >= this (m/s, default 1.0).")
    parser.add_argument("--heading-lock-deg", type=float, default=5.0,
                        help="Heading lock: error stays below this from then on (default 5 deg).")
    parser.add_argument("--out-json", type=Path, help="Write the JSON summary here.")
    parser.add_argument("--out-csv", type=Path, help="Write the per-epoch matched table here.")
    parser.add_argument("--json", action="store_true", help="Print the JSON summary instead of text.")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        estimates, has_sigma = read_attitude(args.attitude)
        reference = read_reference(args.reference_csv)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    matched = match(estimates, reference, args.match_tolerance_s)
    if not matched:
        print("error: no attitude rows matched the reference (check the time span / tolerance)",
              file=sys.stderr)
        return 1
    summary = evaluate(matched, args.min_speed, args.heading_lock_deg)
    summary["has_sigma"] = has_sigma
    summary["attitude"] = str(args.attitude)
    summary["reference_csv"] = str(args.reference_csv)
    if args.out_json:
        args.out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if args.out_csv:
        write_csv(args.out_csv, matched)
    print(json.dumps(summary, indent=2) if args.json else format_text(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
