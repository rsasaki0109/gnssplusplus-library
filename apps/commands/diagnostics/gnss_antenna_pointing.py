#!/usr/bin/env python3
"""Steer a vehicle-mounted antenna at a satellite with the estimated attitude.

An application of ``gnss fuse --attitude-csv``: a terminal on a moving vehicle
(satcom on the move, a directional GNSS antenna) knows where the satellite is
in the sky, but has to turn that into a direction in its own body frame, and
that needs roll, pitch and heading.  For every epoch this tool

* turns the satellite's azimuth/elevation into the body-frame steering command
  (azimuth clockwise from the nose, elevation above the vehicle's own deck)
  with the *estimated* attitude;
* re-projects that command through the *reference* attitude, i.e. finds where
  the beam really points, and reports the angle to the satellite;
* does the same for a steering law without an attitude estimate: the deck is
  assumed level and the heading is the course over ground, held while slower
  than ``--min-speed``.  It uses the reference velocity, so it is the best case
  of that law; ``--course-velocity-csv`` takes the receiver's own Doppler
  velocity (``gnss vel-d --out-csv``) instead.  ``--level-mount-rpy-deg`` gives
  it a constant deck tilt and course offset, so it can get the same calibration
  as the estimate (``suggested_level_mount_rpy_deg`` in the summary, to be
  taken from *another* drive of the vehicle);
* converts the pointing error to loss for a Gaussian main lobe,
  ``12 (error / HPBW)^2`` dB.  That only holds inside the main lobe, so it is
  capped at ``--max-loss-db``.

The satellite is either ``--target-azel AZ,EL`` (constant) or ``--satellite``
from ``gnss visibility --csv``; the latter comes from the broadcast ephemeris,
and is interpolated through the epochs at which the receiver lost it.

The antenna is taken as rigidly mounted and aligned with the reference body
frame, and its motor as ideal: latency, slew limits and mounting errors of a
real terminal come on top.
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

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gnss_attitude_eval as ae  # noqa: E402

Vec = tuple[float, float, float]
LATCHED_YAW_SIGMA_DEG = 10.0


def body_to_ned(roll_deg: float, pitch_deg: float, heading_deg: float) -> tuple[Vec, Vec, Vec]:
    """3-2-1 roll/pitch/heading as the rotation matrix FRD body -> NED (rows)."""
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, heading_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def azel_to_vec(az_deg: float, el_deg: float) -> Vec:
    """Azimuth/elevation as a unit vector with z down (NED, or FRD for a body azimuth)."""
    az, el = math.radians(az_deg), math.radians(el_deg)
    return (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el))


def vec_to_azel(v: Vec) -> tuple[float, float]:
    return (math.degrees(math.atan2(v[1], v[0])) % 360.0,
            math.degrees(math.atan2(-v[2], math.hypot(v[0], v[1]))))


def rotate(m: Sequence[Vec], v: Vec) -> Vec:
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]


def rotate_back(m: Sequence[Vec], v: Vec) -> Vec:
    return tuple(sum(m[k][i] * v[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]


def angle_deg(a: Vec, b: Vec) -> float:
    """Angle between unit vectors, accurate at small angles (atan2, not acos)."""
    cross = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    return math.degrees(math.atan2(math.sqrt(sum(c * c for c in cross)), sum(x * y for x, y in zip(a, b))))


def pointing_loss_db(error_deg: float, hpbw_deg: float, max_loss_db: float) -> float:
    return min(12.0 * (error_deg / hpbw_deg) ** 2, max_loss_db)


class Target:
    """Satellite azimuth/elevation against TOW."""

    def __init__(self, tow: list[float], az: list[float], el: list[float], name: str) -> None:
        self.tow, self.name = tow, name
        self.vec = [azel_to_vec(a, e) for a, e in zip(az, el)]

    def at(self, tow: float) -> Vec:
        i = bisect.bisect_left(self.tow, tow)
        if i <= 0:
            return self.vec[0]
        if i >= len(self.tow):
            return self.vec[-1]
        k = (tow - self.tow[i - 1]) / (self.tow[i] - self.tow[i - 1])
        v = [a + k * (b - a) for a, b in zip(self.vec[i - 1], self.vec[i])]
        n = math.sqrt(sum(c * c for c in v))
        return (v[0] / n, v[1] / n, v[2] / n)


def read_visibility(path: Path, satellite: str) -> Target:
    rows: dict[float, tuple[float, float]] = {}
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            if raw["satellite"] == satellite:
                rows[float(raw["tow"])] = (float(raw["azimuth_deg"]), float(raw["elevation_deg"]))
    if not rows:
        raise ValueError(f"{path}: satellite {satellite} not found")
    tow = sorted(rows)
    return Target(tow, [rows[t][0] for t in tow], [rows[t][1] for t in tow], satellite)


def ecef_to_en_velocity(x: float, y: float, z: float, vx: float, vy: float, vz: float) -> tuple[float, float]:
    """East/north velocity at an ECEF position; geodetic latitude to about 1e-9 rad (Bowring)."""
    a, b = 6378137.0, 6356752.314245
    p, lon = math.hypot(x, y), math.atan2(y, x)
    u = math.atan2(z * a, p * b)
    lat = math.atan2(z + (a * a - b * b) / b * math.sin(u) ** 3, p - (a * a - b * b) / a * math.cos(u) ** 3)
    horizontal = vx * math.cos(lon) + vy * math.sin(lon)
    return (-vx * math.sin(lon) + vy * math.cos(lon), -horizontal * math.sin(lat) + vz * math.cos(lat))


def read_velocity(path: Path) -> list[dict[str, float]]:
    """East/north velocity per epoch from the ``gnss vel-d --out-csv`` ECEF columns."""
    rows = []
    with path.open(newline="", encoding="utf-8") as handle:
        for raw in csv.DictReader(handle):
            ve, vn = ecef_to_en_velocity(*(float(raw[k]) for k in (
                "spp_x_m", "spp_y_m", "spp_z_m", "fgo_vx_mps", "fgo_vy_mps", "fgo_vz_mps")))
            if math.isfinite(ve) and math.isfinite(vn):
                rows.append({"tow": float(raw["gps_tow"]), "ve": ve, "vn": vn, "speed": math.hypot(ve, vn)})
    if not rows:
        raise ValueError(f"{path}: no finite velocity")
    return sorted(rows, key=lambda r: r["tow"])


def simulate(estimates: list[dict[str, float]], reference: list[dict[str, float]], target: Target,
             tolerance_s: float, min_speed: float, hpbw_deg: float, max_loss_db: float,
             level_mount: tuple[float, float, float] = (0.0, 0.0, 0.0),
             velocity: list[dict[str, float]] | None = None) -> list[dict[str, float]]:
    """Per-epoch steering commands and true pointing errors for both steering laws."""
    velocity = velocity or reference
    vel_tow = [r["tow"] for r in velocity]
    # Course over ground at every velocity epoch, held below min_speed.
    course: list[float] = []
    held = math.nan
    for r in velocity:
        if r.get("speed", 0.0) >= min_speed:
            held = math.degrees(math.atan2(r["ve"], r["vn"])) % 360.0
        course.append(held)

    out = []
    for m in ae.match(estimates, reference, tolerance_s):
        # Newest velocity at or before this epoch: the law is causal and holds through gaps.
        i = bisect.bisect_right(vel_tow, m["tow"] + tolerance_s) - 1
        heading = course[i] if i >= 0 else math.nan
        sat = target.at(m["tow"])
        true = body_to_ned(m["roll_ref"], m["pitch_ref"], m["heading_ref"])
        row = {"tow": m["tow"], "speed": m["speed"], "yaw_sigma": m.get("heading_sigma", math.nan),
               "course": heading, "roll_ref": m["roll_ref"], "pitch_ref": m["pitch_ref"],
               "course_offset": ae.wrap_deg(m["heading_ref"] - heading)}
        row["sat_az"], row["sat_el"] = vec_to_azel(sat)
        row["true_az"], row["true_el"] = vec_to_azel(rotate_back(true, sat))
        laws = {
            "attitude": (m["roll_est"], m["pitch_est"], m["heading_est"]),
            "course": (level_mount[0], level_mount[1], heading + level_mount[2]),
        }
        for law, rpy in laws.items():
            if not all(math.isfinite(v) for v in rpy):
                for key in ("cmd_az", "cmd_el", "beam_az", "beam_el", "error", "loss"):
                    row[f"{law}_{key}"] = math.nan
                continue
            cmd = rotate_back(body_to_ned(*rpy), sat)
            beam = rotate(true, cmd)
            row[f"{law}_cmd_az"], row[f"{law}_cmd_el"] = vec_to_azel(cmd)
            row[f"{law}_beam_az"], row[f"{law}_beam_el"] = vec_to_azel(beam)
            err = angle_deg(beam, sat)
            row[f"{law}_error"] = err
            row[f"{law}_loss"] = pointing_loss_db(err, hpbw_deg, max_loss_db)
        out.append(row)
    return out


def level_mount(rows: list[dict[str, float]], min_speed: float) -> list[float] | None:
    """Median deck roll/pitch and heading minus course while moving: the constant part."""
    moving = [r for r in rows if r["speed"] >= min_speed and math.isfinite(r["course_offset"])]
    if not moving:
        return None
    return [ae._percentile(sorted(r[k] for r in moving), 0.5) for k in ("roll_ref", "pitch_ref", "course_offset")]


def summarize(rows: list[dict[str, float]], hpbw_deg: float) -> dict[str, Any]:
    """Statistics on the epochs where both laws have a heading (latched, course known)."""
    has_sigma = any(math.isfinite(r["yaw_sigma"]) for r in rows)
    common = [r for r in rows if math.isfinite(r["course_error"])
              and (not has_sigma or r["yaw_sigma"] < LATCHED_YAW_SIGMA_DEG)]
    laws = {}
    for law in ("attitude", "course"):
        errors = sorted(r[f"{law}_error"] for r in common)
        losses = sorted(r[f"{law}_loss"] for r in common)
        if not errors:
            laws[law] = {"epochs": 0}
            continue
        laws[law] = {
            "epochs": len(errors),
            "error_p50_deg": ae._percentile(errors, 0.50),
            "error_p95_deg": ae._percentile(errors, 0.95),
            "error_max_deg": errors[-1],
            "loss_p50_db": ae._percentile(losses, 0.50),
            "loss_p95_db": ae._percentile(losses, 0.95),
            # Half the half-power beamwidth is the 3 dB contour.
            "within_3db": sum(1 for e in errors if e <= hpbw_deg / 2) / len(errors),
        }
    return {"epochs_matched": len(rows), "epochs_scored": len(common), "hpbw_deg": hpbw_deg,
            "first_scored_tow": common[0]["tow"] if common else None, "laws": laws}


def format_text(summary: dict[str, Any]) -> str:
    lines = [
        f"target {summary['target']}, beam {summary['hpbw_deg']:g} deg (half power), "
        f"{summary['epochs_scored']} of {summary['epochs_matched']} epochs scored",
        f"{'steering':<22} {'err p50':>8} {'p95':>8} {'max':>8} {'loss p50':>9} {'p95':>8} {'inside 3 dB':>12}",
    ]
    for law, name in (("attitude", "estimated attitude"), ("course", "level deck + course")):
        s = summary["laws"][law]
        if not s["epochs"]:
            lines.append(f"{name:<22} no epochs")
            continue
        lines.append(f"{name:<22} {s['error_p50_deg']:>8.2f} {s['error_p95_deg']:>8.2f} {s['error_max_deg']:>8.2f} "
                     f"{s['loss_p50_db']:>9.2f} {s['loss_p95_db']:>8.2f} {100 * s['within_3db']:>11.2f}%")
    mount = summary.get("suggested_level_mount_rpy_deg")
    if mount is not None:
        lines.append("median deck tilt and heading - course (for --level-mount-rpy-deg on another run): "
                     + ",".join(f"{v:.3f}" for v in mount))
    lines.append("degrees and dB; true beam direction from the reference attitude")
    return "\n".join(lines)


def write_csv(path: Path, rows: list[dict[str, float]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        columns = list(rows[0])
        writer.writerow(columns)
        for row in rows:
            writer.writerow([f"{row[c]:.6f}" if math.isfinite(row[c]) else "" for c in columns])


def _azel(text: str) -> tuple[float, float]:
    try:
        az, el = (float(v) for v in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected AZ,EL in degrees") from exc
    if not (math.isfinite(az) and -90.0 <= el <= 90.0):
        raise argparse.ArgumentTypeError("azimuth must be finite and elevation in [-90, 90]")
    return az, el


def _rpy(text: str) -> tuple[float, float, float]:
    try:
        r, p, y = (float(v) for v in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected ROLL,PITCH,HEADING in degrees") from exc
    if not all(math.isfinite(v) for v in (r, p, y)):
        raise argparse.ArgumentTypeError("angles must be finite")
    return r, p, y


def _positive(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value > 0.0):
        raise argparse.ArgumentTypeError("must be a positive number")
    return value


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="gnss antenna-pointing",
        description="Steer a vehicle antenna at a satellite with gnss fuse --attitude-csv and score the "
                    "true pointing error against a reference attitude.")
    p.add_argument("--attitude", type=Path, required=True, help="Attitude CSV from gnss fuse --attitude-csv.")
    p.add_argument("--reference-csv", type=Path, required=True,
                   help="PPC-format reference.csv (roll/pitch/heading and east/north velocity).")
    p.add_argument("--target-azel", type=_azel, metavar="AZ,EL", help="Fixed target direction (deg).")
    p.add_argument("--satellite", help="Target satellite, e.g. J07; needs --visibility-csv.")
    p.add_argument("--visibility-csv", type=Path, help="gnss visibility --csv output.")
    p.add_argument("--beamwidth-deg", type=_positive, default=2.5, help="Half-power beamwidth (default 2.5).")
    p.add_argument("--max-loss-db", type=_positive, default=20.0, help="Cap on the main-lobe loss (default 20).")
    p.add_argument("--min-speed", type=_positive, default=1.0,
                   help="Course steering holds its heading below this speed (m/s, default 1).")
    p.add_argument("--level-mount-rpy-deg", type=_rpy, default=(0.0, 0.0, 0.0), metavar="R,P,Y",
                   help="Constant deck tilt and heading-minus-course offset given to the course steering.")
    p.add_argument("--course-velocity-csv", type=Path,
                   help="gnss vel-d --out-csv for the course steering (default: the reference velocity).")
    p.add_argument("--match-tolerance-s", type=float, default=0.02)
    p.add_argument("--out-csv", type=Path, help="Write per-epoch commands, beam directions and errors here.")
    p.add_argument("--out-json", type=Path, help="Write the JSON summary here.")
    p.add_argument("--json", action="store_true", help="Print the JSON summary instead of text.")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if (args.target_azel is None) == (args.satellite is None):
        parser.error("give either --target-azel or --satellite")
    if args.satellite and args.visibility_csv is None:
        parser.error("--satellite needs --visibility-csv")
    try:
        estimates, _ = ae.read_attitude(args.attitude)
        reference = ae.read_reference(args.reference_csv)
        if not reference or "speed" not in reference[0]:
            raise ValueError(f"{args.reference_csv}: needs east/north velocity columns")
        velocity = read_velocity(args.course_velocity_csv) if args.course_velocity_csv else None
        if args.satellite:
            target = read_visibility(args.visibility_csv, args.satellite)
        else:
            target = Target([0.0], [args.target_azel[0]], [args.target_azel[1]],
                            f"az {args.target_azel[0]:g} el {args.target_azel[1]:g}")
    except (OSError, ValueError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    rows = simulate(estimates, reference, target, args.match_tolerance_s, args.min_speed,
                    args.beamwidth_deg, args.max_loss_db, args.level_mount_rpy_deg, velocity)
    if not rows:
        print("error: no attitude rows matched the reference", file=sys.stderr)
        return 1
    summary = summarize(rows, args.beamwidth_deg)
    summary["target"] = target.name
    summary["suggested_level_mount_rpy_deg"] = level_mount(rows, args.min_speed)
    if args.out_csv:
        write_csv(args.out_csv, rows)
    if args.out_json:
        args.out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2) if args.json else format_text(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
