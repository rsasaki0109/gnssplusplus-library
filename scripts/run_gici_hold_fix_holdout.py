#!/usr/bin/env python3
"""Frozen holdout of the hold-fix and carrier-track options on GICI (docs/gici_hold_fix_holdout.md).

--converted-root is the output of convert_gici_to_ppc_layout.py. Run 1.1 is the open-sky check of the
conversion and is never scored here unless --runs names it.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import subprocess
import sys
from pathlib import Path

from run_city_rtk_integrity_benchmark import run, score
from run_ppc_rtk_integrity_benchmark import CARRIER_TRACK, HOLD_NIS, K5
from run_smartpnt_carrier_track_holdout import pool

REPO = Path(__file__).resolve().parents[1]
URBAN = ("3.1", "3.2", "3.3", "4.1", "4.2", "4.3", "5.1", "5.2")
NEW_PAIR = ["--hold-fix-new-pair-tolerance", "0.15"]
TOOLS = {"solve": ("gnss_solve", ["--preset", "odaiba", *K5]), "live": ("gnss_live", ["--preset", "low-cost", *K5])}
VARIANTS = {"k5": [], "track": CARRIER_TRACK, "track_nis": [*CARRIER_TRACK, *HOLD_NIS],
            "full": [*CARRIER_TRACK, *HOLD_NIS, *NEW_PAIR]}
# claim -> (without, with, gates)
CLAIMS = {"C1 full setup": ("k5", "full"), "C2 carrier track": ("k5", "track"),
          "C3 new-pair rule": ("track_nis", "full")}


def read_reference(path: Path) -> dict[float, tuple[float, ...]]:
    with path.open() as handle:
        rows = csv.reader(handle)
        next(rows)
        return {round(float(r[0]), 1): tuple(float(v) for v in r[2:8]) for r in rows}


def judge(claim: str, off: dict, on: dict) -> tuple[dict, dict]:
    a, b = off["pooled"], on["pooled"]
    kept = {n: x["correct"] / off["runs"][n]["correct"] if off["runs"][n]["correct"] else 1.0
            for n, x in on["runs"].items() if off["runs"][n]["correct"] >= 100}
    gates = {"G0_evidence": a["wrong"] >= 20}
    if claim.startswith("C3"):
        gates["G1_correct_up_1_percent"] = b["correct"] >= 1.01 * a["correct"]
        gates["G2_wrong_rate_not_higher"] = b["wrong_fix_rate"] <= a["wrong_fix_rate"]
    else:
        gates["G1_wrong_rate_down_a_third"] = b["wrong_fix_rate"] <= a["wrong_fix_rate"] * 2.0 / 3.0
        gates["G2_correct_within_1_percent"] = b["correct"] >= 0.99 * a["correct"]
    gates["G3_every_run_keeps_90_percent"] = min(kept.values(), default=1.0) >= 0.90
    return gates, kept


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--converted-root", type=Path, required=True)
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/gici_hold_fix")
    ap.add_argument("--runs", nargs="+", default=URBAN)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    def data(name: str) -> Path:
        return args.converted_root / "gici" / name

    refs = {name: read_reference(data(name) / "reference.csv") for name in args.runs}

    def encode(name: str) -> None:
        out = args.out_dir / f"{name}_rtcm"
        if not (out / "base.rtcm").exists():
            subprocess.run([sys.executable, str(REPO / "apps/gnss.py"), "realtime-stress", "prepare", "--run-dir",
                            str(data(name)), "--out-dir", str(out), "--systems", "G,R,E,J,C"],
                           check=True, stdout=subprocess.DEVNULL)

    def solve(job: tuple[str, str, str]) -> dict:
        name, tool, variant = job
        binary, flags = TOOLS[tool]
        pos = args.out_dir / f"{name}_{tool}_{variant}.pos"
        if not pos.exists():
            d, partial, rtcm = data(name), pos.with_suffix(".tmp"), args.out_dir / f"{name}_rtcm"
            if tool == "live":
                inputs = ["--rover-rtcm", str(rtcm / "rover.rtcm"), "--base-rtcm", str(rtcm / "base.rtcm"),
                          "--nav-rinex", str(d / "base.nav"), "--quiet"]
            else:
                inputs = ["--rover", str(d / "rover.obs"), "--base", str(d / "base.obs"), "--nav",
                          str(d / "base.nav"), "--no-kml"]
            run([str(args.build_dir / "apps" / binary), *inputs, "--out", str(partial), "--pos-uncertainty", *flags,
                 *VARIANTS[variant]])
            partial.rename(pos)
        row = score(pos, refs[name])
        row["correct"] = round(row["fix_rate"] * row["epochs"] / 100.0) - row["wrong_fix_epochs"]
        return row

    # The long runs first, so that no worker is left alone with one at the end.
    size = {name: len(refs[name]) for name in args.runs}
    jobs = sorted(((n, t, v) for n in args.runs for t in TOOLS for v in VARIANTS), key=lambda j: -size[j[0]])
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as executor:
        list(executor.map(encode, args.runs))
        rows = dict(zip(jobs, executor.map(solve, jobs)))

    summary: dict = {"reference_epochs": size, "arms": {}, "claims": {}}
    for tool in TOOLS:
        for variant in VARIANTS:
            per_run = {name: rows[name, tool, variant] for name in args.runs}
            p = pool(list(per_run.values()))
            summary["arms"][f"{tool}_{variant}"] = {"pooled": p, "runs": per_run}
            print(f"{tool}_{variant:10s} epochs {p['epochs']} wrong {p['wrong']:5d} ({p['wrong_fix_rate']:.2f} %) "
                  f"correct {p['correct']:6d} ({p['correct_fix_rate']:.1f} %) misleading {p['fix_misleading_h']}/"
                  f"{p['fix_misleading_v']} | " + " ".join(f"{n}:{x['wrong_fix_epochs']}/{x['correct']}"
                                                           for n, x in per_run.items()))
        for claim, (off, on) in CLAIMS.items():
            gates, kept = judge(claim, summary["arms"][f"{tool}_{off}"], summary["arms"][f"{tool}_{on}"])
            summary["claims"][f"{claim}, {tool}"] = {"pass": all(gates.values()), "gates": gates, "kept": kept}
            print(f"  {claim}, {tool}: {'PASS' if all(gates.values()) else 'not passed'} {gates} lowest share kept "
                  f"{min(kept.items(), key=lambda x: x[1], default=None)}")
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
