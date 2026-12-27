#!/usr/bin/env python3
"""Apply the frozen rule of docs/heading_from_positions_holdout.md.

Reads ``<run>/reference.csv`` for every directory under ``--data-root`` and
``<run>.<guard|positions>.{pos,att.csv,rtk}`` under ``--results``.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from statistics import median

import score_fused_output
import score_heading_trust_holdout as trust
import score_lateral_constraint_holdout as base

attitude_eval = trust.attitude_eval
ARMS = ("guard", "positions")
USABLE_POSITION_P50_M = 3.0
REVERSED_DEG = 30.0
MIN_USABLE = 8
# worse: relative and absolute band, both exceeded
BANDS = {"position_p50_m": (0.10, 0.05), "position_p95_m": (0.10, 0.10), "tilt_p95_deg": (0.10, 0.10)}


def score_arm(reference_path: Path, stem: Path) -> dict:
    """Position over all rows; tilt less its own median per axis; vehicle heading while moving after the latch."""
    reference = attitude_eval.read_reference(reference_path)
    path = Path(f"{stem}.att.csv")
    rows = attitude_eval.match(attitude_eval.read_attitude(path)[0], reference, 0.02)
    axes = [[r[f"{axis}_err"] for r in rows] for axis in ("roll", "pitch")]
    centred = [[abs(e - median(axis)) for e in axis] for axis in axes]
    tilt = [max(pair) for pair in zip(*centred)]
    own = trust.reference_mounting_deg(reference)
    mounting = dict(trust.read_mounting(path))
    first = next((i for i, r in enumerate(rows) if r["heading_sigma"] < trust.LATCHED_SIGMA_DEG), len(rows))
    heading = [abs(trust.wrap(r["heading_err"] + own - mounting.get(r["tow"], 0.0)))
               for r in rows[first:] if r["speed"] >= trust.MOVING_MPS]
    position = score_fused_output.errors_3d(Path(f"{stem}.pos"), reference_path)
    q = trust.percentile
    return {"position_p50_m": q(position, 0.5), "position_p95_m": q(position, 0.95), "tilt_p95_deg": q(tilt, 0.95),
            "latched": bool(heading), "heading_p50_deg": q(heading, 0.5), "heading_p95_deg": q(heading, 0.95)}


def score_run(job: tuple[str, Path, Path]) -> tuple[str, dict]:
    name, reference, results = job
    stems = [results / f"{name}.{arm}" for arm in ARMS]
    out: dict = {arm: score_arm(reference, stem) for arm, stem in zip(ARMS, stems)}
    out["rtk_identical"] = len({Path(f"{stem}.rtk").read_bytes() for stem in stems}) == 1
    return name, judge(out)


def judge(run: dict) -> dict:
    guard, option = (run[arm] for arm in ARMS)
    run["usable"] = guard["position_p50_m"] <= USABLE_POSITION_P50_M
    run["reversed"] = option["latched"] and option["heading_p50_deg"] > REVERSED_DEG
    run["change"] = {k: base.change(guard[k], option[k], band) for k, band in BANDS.items()}
    return run


def ratio(runs: list[dict], key: str) -> float:
    return math.exp(sum(math.log(max(r["positions"][key], 1e-3) / max(r["guard"][key], 1e-3)) for r in runs) / len(runs))


def conditions(runs: list[dict]) -> dict[str, bool]:
    """The conditions on the usable runs; all must hold."""
    latched = [r["positions"] for r in runs if r["positions"]["latched"]]
    n = len(runs)
    worse = lambda *keys: sum("worse" in [r["change"][k] for k in keys] for r in runs)  # noqa: E731
    return {
        "latched": 5 * len(latched) >= 4 * n,
        "heading_medians": bool(latched) and median(h["heading_p50_deg"] for h in latched) <= 1.0
        and median(h["heading_p95_deg"] for h in latched) <= 3.0,
        "heading_tail": 10 * sum(h["heading_p95_deg"] <= 5.0 for h in latched) >= 7 * len(latched),
        "position": ratio(runs, "position_p95_m") <= 0.90 and 5 * worse("position_p50_m", "position_p95_m") <= n,
        "tilt": ratio(runs, "tilt_p95_deg") <= 1.0 and 5 * worse("tilt_p95_deg") <= n,
    }


def decide(runs: list[dict]) -> str:
    if any(r["reversed"] or not r["rtk_identical"] for r in runs):
        return "fail"
    usable = [r for r in runs if r["usable"]]
    if len(usable) < MIN_USABLE:
        return "undecided"
    return "pass" if all(conditions(usable).values()) else "fail"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out-json", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    names = sorted(p.parent.name for p in args.data_root.glob("*/reference.csv"))
    with ProcessPoolExecutor(args.jobs) as pool:
        out = dict(pool.map(score_run, [(n, args.data_root / n / "reference.csv", args.results) for n in names]))
    for name, r in out.items():
        g, p = (r[a] for a in ARMS)
        print(f"{name:28} usable={r['usable']!s:5} latched={p['latched']!s:5} reversed={r['reversed']!s:5} "
              f"heading {p['heading_p50_deg']:.2f}/{p['heading_p95_deg']:.2f} | position p50 "
              f"{g['position_p50_m']:.2f}>{p['position_p50_m']:.2f} p95 {g['position_p95_m']:.2f}>{p['position_p95_m']:.2f} | "
              f"tilt p95 {g['tilt_p95_deg']:.2f}>{p['tilt_p95_deg']:.2f} | rtk same {r['rtk_identical']} "
              f"{' '.join(r['change'].values())}")
    usable = [r for r in out.values() if r["usable"]]
    met = conditions(usable) if usable else {}
    decision = decide(list(out.values()))
    print("usable:", len(usable), "conditions:", met, "\ndecision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "conditions": met, "runs": out}, indent=2) + "\n",
                                 encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
