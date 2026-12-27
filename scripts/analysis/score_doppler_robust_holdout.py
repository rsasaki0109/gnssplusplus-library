#!/usr/bin/env python3
"""Apply the frozen rule of docs/doppler_robust_holdout.md.

Reads ``<input>/reference.csv`` for every directory under ``--data-root`` and
``<input>.<base|robust>.{pos,att.csv,rtk}`` under ``--results``. ``<drive>@<receiver>`` names several receivers of
one drive; they are scored as one.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from statistics import geometric_mean

import score_output_options_holdout as options_rule

fused = options_rule.fused
trust = options_rule.trust
base_rule = options_rule.base_rule
ARMS = ("base", "robust")
FIXED = "4"
STATUS_COLUMN = 8
CITY_FIXED_SHARE = 0.50  # a city drive has FIXED on less than this share of its RTK epochs
MIN_USABLE = 6
MIN_CITY = 4
KEYS = ("position_p50_m", "position_p95_m", "heading_p95_deg", "heading_all_p95_deg", "tilt_p95_deg")
BANDS = {**options_rule.BANDS, "heading_all_p95_deg": (0.10, 0.50)}
FLOOR = 0.01
CITY_RATIO = 0.90
CITY_BETTER_SHARE = 1 / 3
SAME_RATIO = 1.02


def fixed_share(path: Path) -> float:
    status = [line.split()[STATUS_COLUMN] for line in path.read_text(encoding="utf-8").splitlines()
              if line.strip() and not line.startswith("%")]
    return status.count(FIXED) / len(status) if status else 0.0


def score_input(job: tuple[str, Path, Path]) -> tuple[str, dict]:
    name, root, results = job
    reference_path = root / name / "reference.csv"
    reference = options_rule.attitude_eval.read_reference(reference_path)
    streams = [(results / f"{name}.{arm}.rtk").read_bytes() for arm in ARMS]
    out: dict = {"same_rtk": streams[0] == streams[1], "fixed_share": fixed_share(results / f"{name}.base.rtk")}
    for arm in ARMS:
        stem = results / f"{name}.{arm}"
        size = [math.hypot(*e) for e in options_rule.position_errors(stem, reference_path)]
        out[arm] = {"epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                    "position_p95_m": trust.percentile(size, 0.95), **options_rule.attitude_scores(stem, reference),
                    "heading_all_p95_deg": options_rule.attitude_scores(stem, reference, -1.0)["heading_p95_deg"]}
    return name, out


def judge(inputs: list[dict]) -> dict:
    run: dict = {arm: {k: geometric_mean([max(i[arm][k], FLOOR) for i in inputs]) for k in KEYS} for arm in ARMS}
    run["fixed_share"] = sum(i["fixed_share"] for i in inputs) / len(inputs)
    run["city"] = run["fixed_share"] < CITY_FIXED_SHARE
    run["usable"] = (min(run[a]["position_p50_m"] for a in ARMS) <= options_rule.UNUSABLE_P50_M
                     and any(i[a]["latched"] for i in inputs for a in ARMS))
    run["other_rtk"] = not all(i["same_rtk"] for i in inputs)
    run["lost_epochs"] = any(i["robust"]["epochs"] < fused.MIN_EPOCH_SHARE * i["base"]["epochs"] for i in inputs)
    run["lost_heading"] = any(i["base"]["latched"] and not i["robust"]["latched"] for i in inputs)
    limit = options_rule.REVERSED_DEG
    run["reversed"] = any(i["robust"]["latched"] and i["robust"]["heading_p50_deg"] > limit
                          and not (i["base"]["latched"] and i["base"]["heading_p50_deg"] > limit) for i in inputs)
    b, r = (run[a]["position_p95_m"] for a in ARMS)
    run["runaway"] = run["usable"] and r > options_rule.RUNAWAY[0] * b and r - b > options_rule.RUNAWAY[1]
    run["change"] = {k: base_rule.change(run["base"][k], run["robust"][k], BANDS[k]) for k in KEYS}
    return run


AT_ONCE = ("other_rtk", "lost_epochs", "lost_heading", "reversed", "runaway")


def ratio(runs: list[dict], key: str) -> float:
    return geometric_mean([r["robust"][key] / r["base"][key] for r in runs]) if runs else 1.0


def count(runs: list[dict], what: str, *keys: str) -> int:
    return sum(what in [r["change"][k] for k in keys] for r in runs)


def conditions(runs: list[dict]) -> dict[str, bool]:
    """The conditions on the usable drives; all must hold."""
    city = [r for r in runs if r["city"]]
    few = max(1, len(runs) // 5)
    return {
        "city_position": ratio(city, "position_p95_m") <= CITY_RATIO,
        "city_better": count(city, "better", "position_p95_m") >= CITY_BETTER_SHARE * len(city),
        "position": ratio(runs, "position_p95_m") <= 1.0 and ratio(runs, "position_p50_m") <= SAME_RATIO
        and count(runs, "worse", "position_p50_m", "position_p95_m") <= few,
        "heading": all(ratio(runs, k) <= 1.0 for k in ("heading_p95_deg", "heading_all_p95_deg"))
        and count(runs, "worse", "heading_p95_deg", "heading_all_p95_deg") <= few,
        "tilt": ratio(runs, "tilt_p95_deg") <= SAME_RATIO and count(runs, "worse", "tilt_p95_deg") <= few,
    }


def decide(runs: list[dict]) -> str:
    if any(r[k] for r in runs for k in AT_ONCE):
        return "fail"
    usable = [r for r in runs if r["usable"]]
    if len(usable) < MIN_USABLE or sum(r["city"] for r in usable) < MIN_CITY:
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
        inputs = dict(pool.map(score_input, [(n, args.data_root, args.results) for n in names]))
    drives: dict[str, list[dict]] = {}
    for name, scores in inputs.items():
        drives.setdefault(name.split("@")[0], []).append(scores)
    runs = {drive: judge(members) for drive, members in drives.items()}
    for drive, r in runs.items():
        print(f"{drive:26} fixed {r['fixed_share']:.2f} city={r['city']!s:5} usable={r['usable']!s:5}", " | ".join(
            f"{k.rsplit('_', 1)[0]} {r['base'][k]:.2f}>{r['robust'][k]:.2f} {r['change'][k]}" for k in KEYS),
            *[k for k in AT_ONCE if r[k]])
    usable = [r for r in runs.values() if r["usable"]]
    for label, group in (("city", [r for r in usable if r["city"]]), ("all", usable)):
        for k in KEYS:
            print(f"{label:6} {k:20} drives {len(group)} ratio {ratio(group, k):.3f} "
                  f"better {count(group, 'better', k)} worse {count(group, 'worse', k)}")
    met, decision = conditions(usable), decide(list(runs.values()))
    print("conditions:", met, "\ndecision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "conditions": met, "drives": runs, "inputs": inputs},
                                            indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
