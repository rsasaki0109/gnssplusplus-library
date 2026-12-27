#!/usr/bin/env python3
"""Apply the frozen rule of docs/heading_hold_steady_holdout.md.

Reads ``<input>/{reference,imu}.csv`` for every directory under ``--data-root`` and
``<input>.<base|steady>.{pos,att.csv}`` under ``--results``. ``<drive>@<receiver>`` names several receivers of
one drive; they are scored as one.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from pathlib import Path
from statistics import geometric_mean, median

import score_output_options_holdout as options_rule

fused = options_rule.fused
trust = options_rule.trust
base_rule = options_rule.base_rule
ARMS = ("base", "steady")
NOISY_DPS = 0.045  # white noise of the yaw rate averaged over 1 s
STOPPED_MPS = 0.05
STOP_WINDOW_S = 5
MIN_STOPPED_S = 20
MIN_TARGET = 5
KEYS = ("heading_all_p95_deg", "heading_p95_deg", "tilt_p95_deg", "position_p50_m", "position_p95_m")
BANDS = {**options_rule.BANDS, "heading_all_p95_deg": (0.10, 0.50)}
FLOOR = 0.01
TARGET_RATIO = 0.90
SAME_RATIO = 1.02


def imu_noise_dps(times: list[float], yaw_rate: list[float]) -> float:
    """White noise of a 1 s mean, from the differences of successive samples (median over 1 s blocks)."""
    n = max(2, round(1.0 / median(b - a for a, b in zip(times, times[1:]))))
    blocks = [yaw_rate[i:i + n] for i in range(0, len(yaw_rate) - n + 1, n)]
    # mean |difference| of white noise is 2 sigma / sqrt(pi)
    white = median(sum(abs(b - a) for a, b in zip(x, x[1:])) / (n - 1) for x in blocks) * math.sqrt(math.pi) / 2
    return white / math.sqrt(n)


def stopped_seconds(times: list[float], speeds: list[float]) -> float:
    """Time inside stops of at least STOP_WINDOW_S, less that window: what the new test could cover."""
    total, start = 0.0, None
    for i, (t, v) in enumerate(zip(times, speeds)):
        if v < STOPPED_MPS and (start is None or t - times[i - 1] <= 1.5):
            start = t if start is None else start
            if i + 1 < len(times):
                continue
            end = t
        else:
            end = times[i - 1]
        if start is not None:
            total += max(0.0, end - start - STOP_WINDOW_S)
        start = t if v < STOPPED_MPS else None
    return total


def score_input(job: tuple[str, Path, Path]) -> tuple[str, dict]:
    name, root, results = job
    reference_path = root / name / "reference.csv"
    reference = options_rule.attitude_eval.read_reference(reference_path)
    with (root / name / "imu.csv").open(encoding="utf-8", errors="replace") as stream:
        rows = csv.reader(stream)
        next(rows)
        imu = [(float(r[0]), float(r[7])) for r in rows if len(r) > 7]
    truth = options_rule.comparison.read_reference_csv(reference_path)
    out: dict = {"noise_dps": imu_noise_dps(*map(list, zip(*imu))),
                 "stopped_s": stopped_seconds([r["tow"] for r in reference], [r["speed"] for r in reference]),
                 "truth_epochs": len(truth)}
    for arm in ARMS:
        stem = results / f"{name}.{arm}"
        size = [math.hypot(*e) for e in options_rule.position_errors(stem, reference_path)]
        out[arm] = {"epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                    "position_p95_m": trust.percentile(size, 0.95), **options_rule.attitude_scores(stem, reference),
                    "heading_all_p95_deg": options_rule.attitude_scores(stem, reference, -1.0)["heading_p95_deg"]}
    return name, out


def judge(inputs: list[dict]) -> dict:
    run: dict = {arm: {k: geometric_mean([max(i[arm][k], FLOOR) for i in inputs]) for k in KEYS} for arm in ARMS}
    run["noise_dps"] = median(i["noise_dps"] for i in inputs)
    run["stopped_s"] = max(i["stopped_s"] for i in inputs)
    run["target"] = run["noise_dps"] >= NOISY_DPS and run["stopped_s"] >= MIN_STOPPED_S
    run["usable"] = (min(run[a]["position_p50_m"] for a in ARMS) <= options_rule.UNUSABLE_P50_M
                     and any(i[a]["latched"] for i in inputs for a in ARMS))
    run["lost_epochs"] = any(i["steady"]["epochs"] < fused.MIN_EPOCH_SHARE * i["base"]["epochs"] for i in inputs)
    limit = options_rule.REVERSED_DEG
    run["reversed"] = any(i["steady"]["latched"] and i["steady"]["heading_p50_deg"] > limit
                          and not (i["base"]["latched"] and i["base"]["heading_p50_deg"] > limit) for i in inputs)
    b, s = (run[a]["position_p95_m"] for a in ARMS)
    run["runaway"] = run["usable"] and s > options_rule.RUNAWAY[0] * b and s - b > options_rule.RUNAWAY[1]
    run["change"] = {k: base_rule.change(run["base"][k], run["steady"][k], BANDS[k]) for k in KEYS}
    return run


def ratio(runs: list[dict], key: str) -> float:
    return geometric_mean([r["steady"][key] / r["base"][key] for r in runs]) if runs else 1.0


def count(runs: list[dict], what: str, *keys: str) -> int:
    return sum(what in [r["change"][k] for k in keys] for r in runs)


def conditions(runs: list[dict]) -> dict[str, bool]:
    """The conditions on the usable drives; all must hold."""
    target = [r for r in runs if r["target"]]
    few = max(1, len(runs) // 5)
    return {
        "target_heading": ratio(target, "heading_all_p95_deg") <= TARGET_RATIO,
        "target_better": 2 * count(target, "better", "heading_all_p95_deg") >= len(target),
        "heading_moving": ratio(runs, "heading_p95_deg") <= 1.0,
        "heading_worse": count(runs, "worse", "heading_all_p95_deg", "heading_p95_deg") <= few,
        "tilt": ratio(runs, "tilt_p95_deg") <= SAME_RATIO and count(runs, "worse", "tilt_p95_deg") <= few,
        "position": all(ratio(runs, k) <= SAME_RATIO for k in ("position_p50_m", "position_p95_m"))
        and count(runs, "worse", "position_p50_m", "position_p95_m") <= few,
    }


def decide(runs: list[dict]) -> str:
    if any(r["reversed"] or r["runaway"] or r["lost_epochs"] for r in runs):
        return "fail"
    usable = [r for r in runs if r["usable"]]
    if sum(r["target"] for r in usable) < MIN_TARGET:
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
        flags = [k for k in ("reversed", "runaway", "lost_epochs") if r[k]]
        print(f"{drive:26} noise {r['noise_dps']:.4f} stopped {r['stopped_s']:5.0f} target={r['target']!s:5} "
              f"usable={r['usable']!s:5}", " | ".join(
                  f"{k.rsplit('_', 1)[0]} {r['base'][k]:.2f}>{r['steady'][k]:.2f} {r['change'][k]}" for k in KEYS), *flags)
    usable = [r for r in runs.values() if r["usable"]]
    for label, group in (("target", [r for r in usable if r["target"]]), ("all", usable)):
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
