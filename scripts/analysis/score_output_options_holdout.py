#!/usr/bin/env python3
"""Apply the frozen rule of docs/output_options_holdout_v2.md (and of its first version, output_options_holdout.md).

Reads ``<input>/reference.csv`` for every directory under ``--data-root`` and
``<input>.<base|options>.{pos,att.csv}`` under ``--results``. ``<drive>@<receiver>``
names several receivers of one drive; they are scored as one. Inputs whose name
starts with ``MEL`` have the weak truth of the Melbourne dataset; for ``MELC`` that truth has no attitude, its
heading is the course, and roll and pitch are not scored.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from statistics import geometric_mean, median

import score_fused_output as fused
import score_heading_trust_holdout as trust
import score_lateral_constraint_holdout as base_rule

attitude_eval = trust.attitude_eval
comparison = fused.comparison
ARMS = ("base", "options")
WEAK_PREFIX = "MEL"
COURSE_PREFIX = "MELC"
UNUSABLE_P50_M = 10.0
REVERSED_DEG = 30.0
RUNAWAY = (2.0, 5.0)  # position p95: factor and metres over the base arm, both exceeded
MIN_USABLE = 8
MIN_STRONG = 3
KEYS = ("position_p50_m", "position_p95_m", "tilt_p95_deg", "heading_p95_deg")
# worse: relative and absolute band, both exceeded
BANDS = {"position_p50_m": (0.10, 0.10), "position_p95_m": (0.10, 0.30), "tilt_p95_deg": (0.10, 0.20),
         "heading_p95_deg": (0.10, 0.50)}
WEAK_BANDS = {**BANDS, "position_p50_m": (0.10, 0.50), "position_p95_m": (0.10, 1.00)}
FLOOR = {"position_p50_m": 0.01, "position_p95_m": 0.01, "tilt_p95_deg": 0.01, "heading_p95_deg": 0.01}


def weak(name: str) -> bool:
    return name.startswith(WEAK_PREFIX)


def position_errors(stem: Path, reference_path: Path) -> list[tuple[float, float, float]]:
    matched = comparison.match_to_reference(comparison.read_libgnss_pos(Path(f"{stem}.pos")),
                                            comparison.read_reference_csv(reference_path), fused.MATCH_TOLERANCE_S)
    return [(e.east_m, e.north_m, e.up_m) for e in matched[fused.SKIP_EPOCHS:]]


def attitude_scores(stem: Path, reference: list[dict], moving_mps: float = trust.MOVING_MPS) -> dict:
    """Tilt less its own median per axis; vehicle heading above `moving_mps` after the latch."""
    path = Path(f"{stem}.att.csv")
    rows = attitude_eval.match(attitude_eval.read_attitude(path)[0], reference, 0.02)
    axes = [[r[f"{axis}_err"] for r in rows] for axis in ("roll", "pitch")]
    centres = [median(axis) for axis in axes]
    tilt = [max(abs(e - c) for e, c in zip(pair, centres)) for pair in zip(*axes)]
    own = trust.reference_mounting_deg(reference)
    mounting = dict(trust.read_mounting(path))
    first = next((i for i, r in enumerate(rows) if r["heading_sigma"] < trust.LATCHED_SIGMA_DEG), len(rows))
    heading = [abs(trust.wrap(r["heading_err"] + own - mounting.get(r["tow"], 0.0)))
               for r in rows[first:] if r["speed"] >= moving_mps]
    q = trust.percentile
    return {"tilt_p95_deg": q(tilt, 0.95), "latched": bool(heading), "heading_p50_deg": q(heading, 0.5),
            "heading_p95_deg": q(heading, 0.95)}


def score_input(job: tuple[str, Path, Path]) -> tuple[str, dict]:
    name, reference_path, results = job
    errors = {arm: position_errors(results / f"{name}.{arm}", reference_path) for arm in ARMS}
    # A constant offset of a weak truth: the base arm's median, taken from both arms.
    offset = [median(axis) for axis in zip(*errors["base"])] if weak(name) else [0.0] * 3
    reference = attitude_eval.read_reference(reference_path)
    out = {}
    for arm in ARMS:
        size = [math.dist(e, offset) for e in errors[arm]]
        out[arm] = {"epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                    "position_p95_m": trust.percentile(size, 0.95),
                    **attitude_scores(results / f"{name}.{arm}", reference,
                                      trust.COURSE_MPS if name.startswith(COURSE_PREFIX) else trust.MOVING_MPS)}
    return name, out


def judge(drive: str, inputs: list[dict]) -> dict:
    """One drive from its receivers: geometric means, and the changes between the arms."""
    run: dict = {"weak": weak(drive), "inputs": len(inputs), "tilt": not drive.startswith(COURSE_PREFIX)}
    for arm in ARMS:
        run[arm] = {k: geometric_mean([max(i[arm][k], FLOOR[k]) for i in inputs]) for k in KEYS}
    run["usable"] = min(run[a]["position_p50_m"] for a in ARMS) <= UNUSABLE_P50_M
    run["lost_epochs"] = any(i["options"]["epochs"] < fused.MIN_EPOCH_SHARE * i["base"]["epochs"] for i in inputs)
    run["reversed"] = any(i["options"]["latched"] and i["options"]["heading_p50_deg"] > REVERSED_DEG
                          and not (i["base"]["latched"] and i["base"]["heading_p50_deg"] > REVERSED_DEG) for i in inputs)
    run["heading"] = any(i["base"]["latched"] or i["options"]["latched"] for i in inputs)
    b, o = (run[a]["position_p95_m"] for a in ARMS)
    run["runaway"] = run["usable"] and o > RUNAWAY[0] * b and o - b > RUNAWAY[1]
    run["change"] = {k: base_rule.change(run["base"][k], run["options"][k], band)
                     for k, band in (WEAK_BANDS if run["weak"] else BANDS).items()}
    return run


def ratio(runs: list[dict], key: str) -> float:
    return geometric_mean([r["options"][key] / r["base"][key] for r in runs]) if runs else 1.0


def worse(runs: list[dict], *keys: str) -> int:
    return sum("worse" in [r["change"][k] for k in keys] for r in runs)


def conditions(runs: list[dict]) -> dict[str, bool]:
    """The conditions on the usable drives; all must hold."""
    allowed = max(2, len(runs) // 5)
    headed = [r for r in runs if r["heading"]]
    tilted = [r for r in runs if r["tilt"]]
    return {
        "position_p95": ratio(runs, "position_p95_m") <= 0.90,
        "position_p95_strong": ratio([r for r in runs if not r["weak"]], "position_p95_m") <= 1.0,
        "position_p50": ratio(runs, "position_p50_m") <= 1.0,
        "position_worse": worse(runs, "position_p50_m", "position_p95_m") <= allowed,
        "tilt": ratio(tilted, "tilt_p95_deg") <= 1.0 and worse(tilted, "tilt_p95_deg") <= allowed,
        "heading": ratio(headed, "heading_p95_deg") <= 1.0 and worse(headed, "heading_p95_deg") <= allowed,
    }


def decide(runs: list[dict]) -> str:
    if any(r["reversed"] or r["runaway"] or r["lost_epochs"] for r in runs):
        return "fail"
    usable = [r for r in runs if r["usable"]]
    if len(usable) < MIN_USABLE or sum(not r["weak"] for r in usable) < MIN_STRONG:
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
        inputs = dict(pool.map(score_input, [(n, args.data_root / n / "reference.csv", args.results) for n in names]))
    drives: dict[str, list[dict]] = {}
    for name, scores in inputs.items():
        drives.setdefault(name.split("@")[0], []).append(scores)
    runs = {drive: judge(drive, members) for drive, members in drives.items()}
    for drive, r in runs.items():
        flags = [k for k in ("reversed", "runaway", "lost_epochs") if r[k]]
        print(f"{drive:26} usable={r['usable']!s:5}", "" if r["tilt"] else "(tilt not scored)", " | ".join(
            f"{k.rsplit('_', 1)[0]} {r['base'][k]:.2f}>{r['options'][k]:.2f} {r['change'][k]}" for k in KEYS), *flags)
    usable = [r for r in runs.values() if r["usable"]]
    met = conditions(usable)
    for k in KEYS:
        scored = [r for r in usable if r["tilt"] or k != "tilt_p95_deg"]
        better = sum(r["change"][k] == "better" for r in scored)
        print(f"{k:16} drives {len(scored)} ratio {ratio(scored, k):.3f} better {better} worse {worse(scored, k)}")
    decision = decide(list(runs.values()))
    print("usable:", len(usable), "strong:", sum(not r["weak"] for r in usable), "conditions:", met, "\ndecision:", decision)
    if args.out_json:
        args.out_json.write_text(json.dumps({"decision": decision, "conditions": met, "drives": runs, "inputs": inputs},
                                            indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
