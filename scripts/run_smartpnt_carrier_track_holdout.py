#!/usr/bin/env python3
"""Frozen holdout of --max-fixed-carrier-track on SmartPNT-POS (docs/smartpnt_carrier_track_holdout.md).

--raw-root holds the raw run folders of the Kaggle dataset fengzhusgg/smartpnt-pos (read here for the
reference and its sigma), --converted-root the output of convert_smartpnt_pos_to_ppc_layout.py.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import subprocess
import sys
from pathlib import Path

from convert_smartpnt_pos_to_ppc_layout import DATE_TOKEN, RUNS, output_name
from run_city_rtk_integrity_benchmark import run, score
from run_ppc_rtk_integrity_benchmark import CARRIER_TRACK, HOLD_NIS, K5

REPO = Path(__file__).resolve().parents[1]
COMPLEX = sorted(r for r, spec in RUNS.items() if spec["folder"].endswith("Complex"))
MAX_REFERENCE_SIGMA_M = 0.10
ARMS = {
    "solve_k5": ("gnss_solve", ["--preset", "odaiba", *K5]),
    "solve_k5_nis": ("gnss_solve", ["--preset", "odaiba", *K5, *HOLD_NIS]),
    "live_low5": ("gnss_live", ["--preset", "low-cost", *K5]),
}


def read_truth(path: Path) -> dict[float, tuple[float, ...]]:
    """tow -> lat, lon, height, ECEF of the rows whose 3D sigma is within the limit."""
    ref = {}
    for line in path.open(encoding="latin-1"):
        f = line.split()
        date = next((i for i, token in enumerate(f) if DATE_TOKEN.match(token)), 0)
        if date < 7:
            continue
        variance = sum(float(v) for v in f[date + 17:date + 20])
        if math.sqrt(variance) <= MAX_REFERENCE_SIGMA_M:
            ref[round(float(f[1]), 1)] = tuple(float(v) for v in f[2:5] + f[date + 2:date + 5])
    return ref


def pool(rows: list[dict]) -> dict:
    epochs = sum(x["epochs"] for x in rows)
    fixed = round(sum(x["fix_rate"] * x["epochs"] / 100.0 for x in rows))
    wrong = sum(x["wrong_fix_epochs"] for x in rows)
    return {"epochs": epochs, "fixed": fixed, "wrong": wrong, "correct": fixed - wrong,
            "wrong_fix_rate": 100.0 * wrong / max(fixed, 1), "correct_fix_rate": 100.0 * (fixed - wrong) / epochs,
            "fix_misleading_h": sum(x["fix_misleading_h"] for x in rows),
            "fix_misleading_v": sum(x["fix_misleading_v"] for x in rows)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw-root", type=Path, required=True)
    ap.add_argument("--converted-root", type=Path, required=True)
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--previous-build-dir", type=Path, help="build of the first version of the rule (b69e823)")
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/smartpnt_carrier_track")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    refs = {r: read_truth(args.raw_root / RUNS[r]["folder"] / RUNS[r]["truth"]) for r in COMPLEX}
    variants = {"": (args.build_dir, []), "_track": (args.build_dir, CARRIER_TRACK)}
    if args.previous_build_dir:
        variants["_track_v1"] = (args.previous_build_dir, CARRIER_TRACK)

    def data(name: str) -> Path:
        return args.converted_root / "smartpnt" / output_name(name)

    def encode(name: str) -> None:
        out = args.out_dir / f"{name}_rtcm"
        if not (out / "base.rtcm").exists():
            subprocess.run([sys.executable, str(REPO / "apps/gnss.py"), "realtime-stress", "prepare", "--run-dir",
                            str(data(name)), "--out-dir", str(out), "--systems", "G,R,E,J,C"],
                           check=True, stdout=subprocess.DEVNULL)

    def solve(job: tuple[str, str, str]) -> dict:
        name, arm, variant = job
        build, extra = variants[variant]
        binary, flags = ARMS[arm]
        pos = args.out_dir / f"{name}_{arm}{variant}.pos"
        if not pos.exists():
            nav, partial = str(data(name) / "base.nav"), pos.with_suffix(".tmp")
            if binary == "gnss_live":
                rtcm = args.out_dir / f"{name}_rtcm"
                inputs = ["--rover-rtcm", str(rtcm / "rover.rtcm"), "--base-rtcm", str(rtcm / "base.rtcm"),
                          "--nav-rinex", nav, "--quiet"]
            else:
                inputs = ["--rover", str(data(name) / "rover.obs"), "--base", str(data(name) / "base.obs"),
                          "--nav", nav, "--no-kml"]
            run([str(build / "apps" / binary), *inputs, "--out", str(partial), "--pos-uncertainty", *flags, *extra])
            partial.rename(pos)
        return score(pos, refs[name])

    jobs = [(name, arm, variant) for arm in ARMS for variant in variants for name in COMPLEX]
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as executor:
        list(executor.map(encode, COMPLEX))
        rows = dict(zip(jobs, executor.map(solve, jobs)))

    summary = {}
    for arm in ARMS:
        for variant in variants:
            per_run = {name: rows[name, arm, variant] for name in COMPLEX}
            p = pool(list(per_run.values()))
            summary[arm + variant] = {"pooled": p, "runs": per_run}
            print(f"{arm + variant:22s} FIX {p['fixed']:6d} wrong {p['wrong']:4d} ({p['wrong_fix_rate']:.2f} %) correct "
                  f"{p['correct']:6d} ({p['correct_fix_rate']:.1f} %) misleading {p['fix_misleading_h']}/"
                  f"{p['fix_misleading_v']}")
        off, on = summary[arm], summary[arm + "_track"]
        a, b = off["pooled"], on["pooled"]
        kept = {n: (on["runs"][n]["correct_fix_rate"] / off["runs"][n]["correct_fix_rate"])
                for n in COMPLEX if off["runs"][n]["correct_fix_rate"] * off["runs"][n]["epochs"] >= 100 * 100}
        gates = {"G0_evidence": a["wrong"] >= 20,
                 "G1_wrong_rate_down_a_third": b["wrong_fix_rate"] <= a["wrong_fix_rate"] * 2.0 / 3.0,
                 "G2_correct_within_3_points": b["correct_fix_rate"] >= a["correct_fix_rate"] - 3.0,
                 "G3_every_run_keeps_90_percent": min(kept.values(), default=1.0) >= 0.90}
        summary[arm + "_gates"] = gates
        print(f"  {gates}  lowest share kept {min(kept.items(), key=lambda x: x[1], default=None)}")
        print("  wrong/correct per run: " + "  ".join(
            f"{n.split('_')[0]} " + ">".join(
                f"{summary[arm + v]['runs'][n]['wrong_fix_epochs']}/{summary[arm + v]['runs'][n]['correct_fix_rate']:.1f}"
                for v in variants) for n in COMPLEX))
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
