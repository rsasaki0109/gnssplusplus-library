#!/usr/bin/env python3
"""Apply the frozen rule of docs/heading_hold_holdout.md.

Reads ``<run>/reference.csv`` under ``--data-root`` and
``<run>.<control|candidate>.{pos,att.csv,rtk}`` under ``--results``. Moving
heading, position and the usable test are those of
score_lateral_constraint_holdout; this adds the heading error over all epochs
since the heading latch, which is where a hold at rest acts.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys

import score_lateral_constraint_holdout as base

sys.path.insert(0, str(base.ROOT / "apps" / "commands" / "diagnostics"))
import gnss_attitude_eval as attitude_eval  # noqa: E402

LATCHED_SIGMA_DEG = 10.0
REST_SPEED_MPS = 0.05
MIN_STOP_S = 10.0
MIN_REST_S = 60.0
MIN_USABLE = 4
MIN_RESTING = 3


def since_latch(rows: list[dict]) -> list[dict]:
    """Rows from the first epoch whose heading sigma says the heading is known."""
    first = next((i for i, r in enumerate(rows) if r["heading_sigma"] < LATCHED_SIGMA_DEG), len(rows))
    return rows[first:]


def rest_seconds(rows: list[dict]) -> float:
    """Total length of the stand-stills of at least MIN_STOP_S."""
    total, start, last = 0.0, None, None
    for row in [*rows, None]:
        if row is not None and row["speed"] < REST_SPEED_MPS:
            start = row["tow"] if start is None else start
            last = row["tow"]
        elif start is not None:
            total += last - start if last - start >= MIN_STOP_S else 0.0
            start = None
    return total


def heading_since_latch(reference: Path, stem: Path) -> dict:
    estimates, _ = attitude_eval.read_attitude(Path(f"{stem}.att.csv"))
    rows = since_latch(attitude_eval.match(estimates, attitude_eval.read_reference(reference), 0.02))
    errors = sorted(abs(r["heading_err"]) for r in rows)
    return {"all_p95_deg": attitude_eval._percentile(errors, 0.95) if errors else 180.0,
            "rest_s": rest_seconds(rows)}


def classify(control: dict, candidate: dict) -> dict:
    return {
        **base.classify(control, candidate),
        "all": base.change(control["all_p95_deg"], candidate["all_p95_deg"], base.HEADING_BAND),
        "resting": control["rest_s"] >= MIN_REST_S,
    }


def decide(verdicts: list[dict], rtk_identical: bool) -> str:
    usable = [v for v in verdicts if v["usable"]]
    resting = [v for v in usable if v["resting"]]
    if not rtk_identical or any("worse" in (v["heading"], v["all"], v["position"]) for v in usable):
        return "fail"
    if len(usable) < MIN_USABLE or len(resting) < MIN_RESTING:
        return "undecided"
    return "pass" if 2 * sum(v["all"] == "better" for v in resting) >= len(resting) else "fail"


def score_run(job: tuple[str, Path, dict[str, Path]]) -> tuple[str, dict]:
    name, reference, stems = job
    arms = {arm: {**base.score(reference, stem), **heading_since_latch(reference, stem)} for arm, stem in stems.items()}
    same = Path(f"{stems['control']}.rtk").read_bytes() == Path(f"{stems['candidate']}.rtk").read_bytes()
    return name, {**arms, "rtk_identical": same, "verdict": classify(arms["control"], arms["candidate"])}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out-json", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    jobs = [(d.name, d / "reference.csv", {arm: args.results / f"{d.name}.{arm}" for arm in base.ARMS})
            for d in sorted(args.data_root.iterdir()) if (d / "reference.csv").exists()]
    with ProcessPoolExecutor(args.jobs) as pool:
        out = dict(pool.map(score_run, jobs))
    for name, run in out.items():
        c, d = run["control"], run["candidate"]
        columns = (("all p95", "all_p95_deg"), ("moving p95", "heading_p95_deg"), ("pos p50", "p50_m"), ("p90", "p90_m"))
        print(f"{name:30} rest {c['rest_s']:5.0f} s "
              + " ".join(f"{label} {c[key]:.2f}>{d[key]:.2f}" for label, key in columns)
              + f" rtk={'same' if run['rtk_identical'] else 'DIFFERENT'} {run['verdict']}")
    decision = decide([r["verdict"] for r in out.values()], all(r["rtk_identical"] for r in out.values()))
    print("decision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "runs": out}, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
