#!/usr/bin/env python3
"""Apply the frozen rules of docs/heading_trust_holdout.md.

``--runs`` names a JSON object {run: {"installation": str, "roles": ["main"|"angle", ...]}}.
Reads ``<run>/reference.csv`` under ``--data-root`` and
``<run>.<control|sigma|mount>.{pos,att.csv,rtk}`` under ``--results``.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys

import score_lateral_constraint_holdout as base

sys.path.insert(0, str(base.ROOT / "apps" / "commands" / "diagnostics"))
import gnss_attitude_eval as attitude_eval  # noqa: E402

ARMS = ("control", "sigma", "mount")
LATCHED_SIGMA_DEG = 10.0
MOVING_MPS = 1.0
COURSE_MPS = 5.0
MAX_SLIP_DEG = 20.0
HEADING_BAND = base.HEADING_BAND    # better / worse: relative and absolute (deg)
POSITION_BAND = base.POSITION_BAND  # worse: relative and absolute (m)
MIN_USABLE = 8
MIN_ANGLE_RUNS = 6
MIN_GROUP = 3


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def reference_mounting_deg(reference: list[dict]) -> float:
    """Heading of the reference axes minus course, median above 5 m/s."""
    slips = [wrap(math.degrees(math.atan2(r["ve"], r["vn"])) - r["heading"])
             for r in reference if math.hypot(r["ve"], r["vn"]) > COURSE_MPS]
    return -median(s for s in slips if abs(s) < MAX_SLIP_DEG)


def read_mounting(path: Path) -> list[tuple[float, float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return [(float(r["tow"]), float(r["mounting_yaw_deg"])) for r in csv.DictReader(handle)]


def heading_errors(reference: list[dict], stem: Path, own_deg: float) -> tuple[list[tuple[float, float]], float | None]:
    """(error, sigma) of the vehicle heading while moving, from the latch on; and the last mounting angle."""
    path = Path(f"{stem}.att.csv")
    estimates, _ = attitude_eval.read_attitude(path)
    rows = attitude_eval.match(estimates, reference, 0.02)
    first = next((i for i, r in enumerate(rows) if r["heading_sigma"] < LATCHED_SIGMA_DEG), len(rows))
    mounting = read_mounting(path) if stem.name.endswith(".mount") else None
    angle = dict(mounting) if mounting else {}
    out = [(wrap(r["heading_err"] + own_deg - angle.get(r["tow"], 0.0)), r["heading_sigma"])
           for r in rows[first:] if r["speed"] >= MOVING_MPS]
    return out, (mounting[-1][1] if mounting else None)


def percentile(values: list[float], q: float) -> float:
    return attitude_eval._percentile(sorted(values), q) if values else 180.0


def within(rows: list[tuple[float, float]], k: float) -> float:
    return sum(abs(e) < k * s for e, s in rows) / len(rows) if rows else 0.0


def columns(path: Path, count: int) -> list[str]:
    return [",".join(line.split(",")[:count]) for line in path.read_text(encoding="utf-8").splitlines()[1:]]


def score_run(job: tuple[str, Path, Path, bool]) -> tuple[str, dict]:
    name, reference_path, results, check_rtk = job
    reference = attitude_eval.read_reference(reference_path)
    own = reference_mounting_deg(reference)
    stems = {arm: results / f"{name}.{arm}" for arm in ARMS}
    out: dict = {"reference_mounting_deg": own}
    for arm, stem in stems.items():
        scores = base.score(reference_path, stem)
        rows, angle = heading_errors(reference, stem, own)
        errors = [abs(e) for e, _ in rows]
        out[arm] = {"p50_m": scores["p50_m"], "p90_m": scores["p90_m"],
                    "heading_within_5deg": scores["heading_within_5deg"],
                    "vehicle_p50_deg": percentile(errors, 0.5), "vehicle_p95_deg": percentile(errors, 0.95),
                    "within_1sigma": within(rows, 1.0), "within_3sigma": within(rows, 3.0), "mounting_deg": angle}
    c, m = out["control"], out["mount"]
    out["usable"] = (c["p50_m"] <= base.USABLE_POSITION_P50_M
                     and c["heading_within_5deg"] >= base.USABLE_HEADING_FRACTION)
    out["heading"] = base.change(c["vehicle_p95_deg"], m["vehicle_p95_deg"], HEADING_BAND)
    out["position"] = "worse" if "worse" in [base.change(c[k], m[k], POSITION_BAND) for k in ("p50_m", "p90_m")] else "ok"
    files = lambda ext: [Path(f"{stems[arm]}{ext}").read_bytes() for arm in ARMS]  # noqa: E731
    out["rtk_identical"] = not check_rtk or len(set(files(".rtk"))) == 1
    out["sigma_only"] = (files(".pos")[0] == files(".pos")[1]
                         and columns(Path(f"{stems['control']}.att.csv"), 7) == columns(Path(f"{stems['sigma']}.att.csv"), 7))
    return name, out


def decide_sigma(runs: list[dict]) -> str:
    """--attitude-yaw-sigma-scaling."""
    usable = [r for r in runs if r["usable"]]
    if not all(r["rtk_identical"] and r["sigma_only"] for r in runs):
        return "fail"
    if len(usable) < MIN_USABLE:
        return "undecided"
    three = [r["sigma"]["within_3sigma"] for r in usable]
    one = [r["sigma"]["within_1sigma"] for r in usable]
    ok = median(three) >= 0.95 and 5 * sum(v >= 0.90 for v in three) >= 4 * len(three) and median(one) <= 0.85
    return "pass" if ok else "fail"


def decide_mount(runs: list[dict], angle_errors: list[float], spreads: list[float]) -> str:
    """--output-mounting-yaw."""
    usable = [r for r in runs if r["usable"]]
    if not all(r["rtk_identical"] for r in runs):
        return "fail"
    if len(usable) < MIN_USABLE or len(angle_errors) < MIN_ANGLE_RUNS:
        return "undecided"
    rms = math.sqrt(sum(e * e for e in angle_errors) / len(angle_errors))
    ratio = math.exp(sum(math.log(r["mount"]["vehicle_p50_deg"] / r["control"]["vehicle_p50_deg"])
                         for r in usable) / len(usable))
    worse = sum("worse" in (r["heading"], r["position"]) for r in usable)
    ok = (rms <= 0.30 and all(abs(e) <= 1.0 for e in angle_errors)
          and 5 * sum(abs(s) <= 0.50 for s in spreads) >= 4 * len(spreads)
          and ratio <= 0.95 and 5 * worse <= len(usable))
    return "pass" if ok else "fail"


def spread(angles: dict[str, list[float]]) -> list[float]:
    """Deviation from the median angle of the installation, for those driven at least three times."""
    return [a - median(group) for group in angles.values() if len(group) >= MIN_GROUP for a in group]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--without-rtk", action="store_true", help="development only: skip the RTK comparison")
    parser.add_argument("--out-json", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    runs = json.loads(args.runs.read_text(encoding="utf-8"))
    jobs = [(name, args.data_root / name / "reference.csv", args.results, not args.without_rtk) for name in sorted(runs)]
    with ProcessPoolExecutor(args.jobs) as pool:
        out = dict(pool.map(score_run, jobs))
    main_runs = [out[n] for n in out if "main" in runs[n]["roles"]]
    angle_runs = [out[n] for n in out if "angle" in runs[n]["roles"] and out[n]["usable"]]
    angle_errors = [r["mount"]["mounting_deg"] - r["reference_mounting_deg"] for r in angle_runs]
    angles: dict[str, list[float]] = {}
    for name in out:
        if "main" in runs[name]["roles"] and out[name]["usable"]:
            angles.setdefault(runs[name]["installation"], []).append(out[name]["mount"]["mounting_deg"])
    spreads = spread(angles)
    for name, r in out.items():
        c, s, m = (r[a] for a in ARMS)
        print(f"{name:32} usable={r['usable']!s:5} 3s {100 * c['within_3sigma']:3.0f}>{100 * s['within_3sigma']:3.0f} "
              f"1s {100 * s['within_1sigma']:3.0f} | angle {m['mounting_deg']:+.2f} ref {r['reference_mounting_deg']:+.2f} | "
              f"heading p50 {c['vehicle_p50_deg']:.2f}>{m['vehicle_p50_deg']:.2f} p95 {c['vehicle_p95_deg']:.2f}>"
              f"{m['vehicle_p95_deg']:.2f} {r['heading']} | pos {c['p50_m']:.2f}>{m['p50_m']:.2f} "
              f"{c['p90_m']:.2f}>{m['p90_m']:.2f} {r['position']} | same {r['rtk_identical']}/{r['sigma_only']}")
    print("angle errors:", " ".join(f"{e:+.2f}" for e in angle_errors))
    print("angle spread:", " ".join(f"{e:+.2f}" for e in spreads))
    decision = {"sigma_scaling": decide_sigma(main_runs), "mounting_yaw": decide_mount(main_runs, angle_errors, spreads)}
    print("decision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "angle_errors_deg": angle_errors,
                                             "angle_spread_deg": spreads, "runs": out}, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
