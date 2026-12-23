#!/usr/bin/env python3
"""Apply the frozen rule of docs/lateral_constraint_holdout.md.

For every run directory of ``--data-root`` that has control and candidate
outputs under ``--results`` (``<run>.<control|candidate>.{pos,att.csv,rtk}``)
this scores the heading with gnss_attitude_eval and the fused position with
score_fused_output, classifies the run and prints the decision.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
ARMS = ("control", "candidate")

USABLE_POSITION_P50_M = 10.0
USABLE_HEADING_FRACTION = 0.5
HEADING_BAND = (0.10, 0.1)  # relative, and deg
POSITION_BAND = (0.25, 0.1)  # relative, and m
MIN_USABLE = 5


def change(control: float, candidate: float, band: tuple[float, float]) -> str:
    """better / worse only if both the relative and the absolute band are exceeded."""
    delta = candidate - control
    if abs(delta) <= band[1] or abs(delta) <= band[0] * control:
        return "equal"
    return "worse" if delta > 0 else "better"


def classify(control: dict, candidate: dict) -> dict:
    usable = (control["p50_m"] <= USABLE_POSITION_P50_M
              and control["heading_within_5deg"] >= USABLE_HEADING_FRACTION)
    return {
        "usable": usable,
        "heading": change(control["heading_p95_deg"], candidate["heading_p95_deg"], HEADING_BAND),
        "position": ("worse" if "worse" in (p := [change(control[k], candidate[k], POSITION_BAND)
                                                    for k in ("p50_m", "p90_m")])
                     else "better" if "better" in p else "equal"),
    }


def decide(verdicts: list[dict], rtk_identical: bool, min_usable: int = MIN_USABLE) -> str:
    usable = [v for v in verdicts if v["usable"]]
    if len(usable) < min_usable:
        return "undecided"
    if not rtk_identical or any("worse" in (v["heading"], v["position"]) for v in usable):
        return "fail"
    return "pass" if 2 * sum(v["heading"] == "better" for v in usable) >= len(usable) else "fail"


def score(reference: Path, stem: Path) -> dict:
    run = lambda *a: json.loads(subprocess.run([sys.executable, *map(str, a)], check=True,  # noqa: E731
                                               capture_output=True, text=True).stdout)
    att = run(ROOT / "apps/commands/diagnostics/gnss_attitude_eval.py", "--attitude", f"{stem}.att.csv",
              "--reference-csv", reference, "--json")
    pos = next(iter(run(ROOT / "scripts/analysis/score_fused_output.py", "--reference", reference,
                        "--pos", f"{stem}.pos")["files"].values()))
    heading = att["axes"]["heading"]
    return {
        "heading_p50_deg": heading["p50_abs_deg"], "heading_p95_deg": heading["p95_abs_deg"],
        "heading_std_deg": heading["std_deg"], "heading_mean_deg": heading["mean_deg"],
        "heading_within_5deg": att["heading_lock"]["moving_fraction_within"],
        "roll_std_deg": att["axes"]["roll"]["std_deg"], "pitch_std_deg": att["axes"]["pitch"]["std_deg"],
        "p50_m": pos["p50_m"], "p90_m": pos["p90_m"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out-json", type=Path)
    parser.add_argument("--min-usable", type=int, default=MIN_USABLE, help="v1 contract: 5, v2: 4")
    args = parser.parse_args()
    out, rtk_identical = {}, True
    for directory in sorted(p for p in args.data_root.iterdir() if (p / "reference.csv").exists()):
        stems = {arm: args.results / f"{directory.name}.{arm}" for arm in ARMS}
        scores = {arm: score(directory / "reference.csv", stem) for arm, stem in stems.items()}
        same = Path(f"{stems['control']}.rtk").read_bytes() == Path(f"{stems['candidate']}.rtk").read_bytes()
        rtk_identical &= same
        verdict = classify(scores["control"], scores["candidate"])
        out[directory.name] = {**scores, "rtk_identical": same, "verdict": verdict}
        c, d = scores["control"], scores["candidate"]
        print(f"{directory.name:34} heading p50 {c['heading_p50_deg']:6.2f}>{d['heading_p50_deg']:6.2f} "
              f"p95 {c['heading_p95_deg']:6.2f}>{d['heading_p95_deg']:6.2f} "
              f"<5deg {100 * c['heading_within_5deg']:5.1f}>{100 * d['heading_within_5deg']:5.1f} "
              f"pos p50 {c['p50_m']:8.3f}>{d['p50_m']:8.3f} p90 {c['p90_m']:9.2f}>{d['p90_m']:9.2f} "
              f"rtk={'same' if same else 'DIFFERENT'} {verdict}")
    decision = decide([r["verdict"] for r in out.values()], rtk_identical, args.min_usable)
    print("decision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "runs": out}, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
