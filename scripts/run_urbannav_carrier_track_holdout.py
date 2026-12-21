#!/usr/bin/env python3
"""Holdout of gnss solve --max-fixed-carrier-track on UrbanNav Tokyo.

Runs each setup of run_ppc_rtk_integrity_benchmark.py without and with the
carrier-track check, unchanged from PPC, on Odaiba and Shinjuku with the
Trimble (10 Hz) and u-blox (5 Hz) rovers, and scores FIX against reference.csv
(wrong: 3D error > 0.5 m). It also counts the wrong FIX epochs at which the
other receiver's FIX has the same error within 0.1 m: both receivers off the
reference by the same vector points at the reference, not at the integers.

--data-root holds {Odaiba,Shinjuku}/{rover_trimble.obs,rover_ublox.obs,
base_trimble.obs,base.nav,reference.csv} (UrbanNav Tokyo_Data.zip; SHA-256 in
docs/urbannav_hero_clip_fix_evaluation.json). --city-models optionally holds
{Odaiba,Shinjuku}.gml from signal/fetch_plateau_area.py --lod2.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
from pathlib import Path

from run_city_rtk_integrity_benchmark import MAP_GATE, read_reference, run, score
from run_ppc_rtk_integrity_benchmark import CARRIER_TRACK, HOLD_NIS, K5, route_center

REPO = Path(__file__).resolve().parents[1]
RUNS = [(city, rover) for city in ("Odaiba", "Shinjuku") for rover in ("trimble", "ublox")]
BASE = ["--base-ecef", "-3961904.9530", "3348993.7578", "3698211.7553"]  # surveyed
HEIGHTS = {"Odaiba": (36.7, 1.3), "Shinjuku": (37.0, 2.0)}  # as in the PPC benchmark
ODAIBA = ["--preset", "odaiba"]
ARMS = {
    "baseline": ODAIBA,
    "k5": ODAIBA + K5,
    "k5_nis": ODAIBA + K5 + HOLD_NIS,
    "urban": ["--preset", "urban"],
    "lod2_cn0_k5_nis": ODAIBA + K5 + HOLD_NIS,  # + the map's NLOS weights
}
WRONG_FIX_M = 0.5
SAME_ERROR_M = 0.1


def fix_errors(pos: Path, ref: dict) -> dict[float, tuple[float, ...]]:
    """ECEF error of each FIX epoch with a reference."""
    out = {}
    for line in pos.read_text().splitlines():
        if line.startswith("%"):
            continue
        f = line.split()
        t = round(float(f[1]), 1)
        if f[8] == "4" and t in ref:
            out[t] = tuple(float(f[2 + i]) - ref[t][3 + i] for i in range(3))
    return out


def same_error(errors: dict, other: dict) -> int:
    count = 0
    for t, error in errors.items():
        if math.hypot(*error) <= WRONG_FIX_M:
            continue
        near = next((u for u in (t, round(t + 0.1, 1), round(t - 0.1, 1)) if u in other), None)
        count += near is not None and math.dist(error, other[near]) < SAME_ERROR_M
    return count


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-root", type=Path, required=True)
    ap.add_argument("--city-models", type=Path)
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/urbannav_carrier_track")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    refs = {city: read_reference(args.data_root / city / "reference.csv") for city in HEIGHTS}

    def solve(job: tuple[str, str, str, list[str]]) -> None:
        city, rover, name, flags = job
        data, pos = args.data_root / city, args.out_dir / f"{city}_{rover}_{name}.pos"
        if pos.exists():
            return
        partial = pos.with_suffix(".tmp")
        run([str(args.build_dir / "apps/gnss_solve"), "--rover", str(data / f"rover_{rover}.obs"),
             "--base", str(data / "base_trimble.obs"), "--nav", str(data / "base.nav"), *BASE,
             "--out", str(partial), "--no-kml", "--pos-uncertainty", *flags])
        partial.rename(pos)

    def weights(city: str, rover: str) -> Path:
        out = args.out_dir / f"{city}_{rover}_nlos.csv"
        if not out.exists():
            lat, lon = route_center(refs[city])
            data, partial = args.data_root / city, out.with_suffix(".tmp")
            run([str(args.build_dir / "apps/gnss_city_nlos"), "--pos",
                 str(args.out_dir / f"{city}_{rover}_baseline.pos"), "--nav", str(data / "base.nav"),
                 "--city-model", str(args.city_models / f"{city}.gml"), "--lod2",
                 "--center", str(lat), str(lon), "--geoid-height", str(HEIGHTS[city][0]),
                 "--antenna-height", str(HEIGHTS[city][1]),
                 "--cn0-obs", str(data / f"rover_{rover}.obs"), "--out", str(partial), "--quiet"])
            partial.rename(out)
        return out

    arms = [a for a in ARMS if a != "lod2_cn0_k5_nis" or args.city_models]
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(solve, [(c, r, "baseline", ARMS["baseline"]) for c, r in RUNS]))
        nlos = dict(zip(RUNS, pool.map(lambda x: weights(*x), RUNS))) if args.city_models else {}
        list(pool.map(solve, [
            (c, r, arm + suffix,
             ARMS[arm] + (["--nlos-weights", str(nlos[c, r]), *MAP_GATE] if arm.startswith("lod2") else []) + extra)
            for arm in arms for suffix, extra in (("", []), ("_track", CARRIER_TRACK)) for c, r in RUNS]))

    summary: dict[str, dict] = {}
    print(f"{'arm':22s} {'FIX%':>5s} {'wrong%':>6s} {'corr%':>5s} {'mis H/V':>9s} {'same error':>10s} | "
          "correct/wrong % per run: " + ", ".join("/".join(x) for x in RUNS))
    for arm in (a + s for a in arms for s in ("", "_track")):
        rows, same = {}, 0
        for city, rover in RUNS:
            rows[f"{city}/{rover}"] = score(args.out_dir / f"{city}_{rover}_{arm}.pos", refs[city])
        for city in HEIGHTS:
            e = {r: fix_errors(args.out_dir / f"{city}_{r}_{arm}.pos", refs[city]) for r in ("trimble", "ublox")}
            same += same_error(e["trimble"], e["ublox"]) + same_error(e["ublox"], e["trimble"])
        m = list(rows.values())
        epochs = sum(x["epochs"] for x in m)
        fixed = sum(x["fix_rate"] * x["epochs"] / 100.0 for x in m)
        wrong = sum(x["wrong_fix_epochs"] for x in m)
        pooled = {"fix_rate": 100.0 * fixed / epochs, "wrong_fix_rate": 100.0 * wrong / max(fixed, 1.0),
                  "correct_fix_rate": 100.0 * (fixed - wrong) / epochs, "wrong_fix_epochs": wrong,
                  "wrong_fix_same_error_on_both_receivers": same,
                  "fix_misleading_h": sum(x["fix_misleading_h"] for x in m),
                  "fix_misleading_v": sum(x["fix_misleading_v"] for x in m)}
        summary[arm] = {"runs": rows, "pooled": pooled}
        print(f"{arm:22s} {pooled['fix_rate']:5.1f} {pooled['wrong_fix_rate']:6.2f} {pooled['correct_fix_rate']:5.1f} "
              f"{pooled['fix_misleading_h']:4d}/{pooled['fix_misleading_v']:<4d} {same:4d}/{wrong:<5d} | "
              + "  ".join(f"{x['correct_fix_rate']:.1f}/{x['wrong_fix_rate']:.2f}" for x in m))
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
