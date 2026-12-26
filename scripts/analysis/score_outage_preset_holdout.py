#!/usr/bin/env python3
"""Apply the frozen rule of docs/outage_preset_holdout.md.

``run`` replays every drive under ``--data-root`` (PPC layout) whole and with pseudo tunnels, placed by the truth
alone, with ``--preset vehicle-attitude`` and with ``--preset vehicle-attitude-outage``, and writes the scores to a
JSON file. ``score`` applies the rule to that file. ``list`` prints the tunnels without running anything.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from statistics import median
import tempfile

import replay_outages_holdout as outages

options_rule, trust, attitude_eval = outages.options_rule, outages.trust, outages.attitude_eval

# fuse() names vehicle-attitude first; the last --preset counts.
ARMS = {"base": [], "outage": ["--preset", "vehicle-attitude-outage"]}
KEYS, WHOLE_KEYS = outages.KEYS, outages.WHOLE_KEYS
MIN_TUNNELS, MIN_DRIVES = 12, 3
FAR_M = 50.0
MAX_WORSE_SHARE = 0.20


def replay_whole(job: tuple) -> dict:
    """The whole drive, and how good its RTK positions of the base arm are after the end of each tunnel."""
    drive, binary, lever, own, work, ends = job
    trust.reference_mounting_deg = lambda _: own
    reference = attitude_eval.read_reference(drive / "reference.csv")
    tow, _, place = outages.read_truth(drive / "reference.csv")
    truth = {round(t, 1): p for t, p in zip(tow, place)}
    row = {"drive": drive.name, "kind": "whole", "arms": {}, "open_sky_rtk_p50_m": {}}
    with tempfile.TemporaryDirectory(dir=work) as folder:
        for arm, options in ARMS.items():
            stem = Path(folder) / arm
            outages.fuse(binary, options, drive, lever, stem)
            size = [math.hypot(*e) for e in options_rule.position_errors(stem, drive / "reference.csv")]
            rtk = outages.read_positions(Path(f"{stem}.rtk"))
            errors = {t: math.dist(p, truth[t]) for t, p in rtk.items() if t in truth}
            row["arms"][arm] = {"epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                                "position_p95_m": trust.percentile(size, 0.95),
                                "rtk_p95_m": trust.percentile(list(errors.values()), 0.95) if errors else None,
                                **options_rule.attitude_scores(stem, reference)}
            if arm == "base":
                for end in ends:
                    after = [e for t, e in errors.items() if end <= t <= end + outages.POST_S]
                    row["open_sky_rtk_p50_m"][str(end)] = median(after) if after else None
    return row


def replay(job: tuple) -> dict:
    whole = isinstance(job[-1], list)
    return replay_whole(job) if whole else outages.replay(job, ARMS, standing_heading=True)


def split(rows: list[dict]) -> dict[str, list[dict]]:
    """The usable rows of each kind."""
    wholes = {r["drive"]: r for r in rows if r["kind"] == "whole"}

    def usable(row: dict) -> bool:
        if row["kind"] == "whole":
            return min(a["position_p50_m"] for a in row["arms"].values()) <= options_rule.UNUSABLE_P50_M
        rtk = wholes[row["drive"]]["open_sky_rtk_p50_m"][str(row["end"])]
        return rtk is not None and rtk <= outages.USABLE_RTK_P50_M

    kept = {kind: [r for r in rows if r["kind"] == kind and usable(r)] for kind in ("stop", "moving", "whole")}
    return {"tunnel": kept["stop"] + kept["moving"], **kept}


def failures(row: dict) -> list[str]:
    """The cases that fail at once, on usable rows."""
    base, own = row["arms"]["base"], row["arms"]["outage"]
    limits = options_rule.RUNAWAY if row["kind"] == "whole" else outages.RUNAWAY
    found = {"runaway": outages.above(own["position_p95_m"], base["position_p95_m"], limits),
             "lost epochs": own["epochs"] < 0.99 * base["epochs"],
             "reversed whole drive": row["kind"] == "whole" and (own["heading_p50_deg"] or 0) > options_rule.REVERSED_DEG
             and (base["heading_p50_deg"] or 0) <= options_rule.REVERSED_DEG}
    return [name for name, hit in found.items() if hit]


def few(rows: list[dict]) -> float:
    return max(1.0, MAX_WORSE_SHARE * len(rows))


def judge(rows: list[dict]) -> dict:
    kinds = split(rows)
    failed = {f"{r['drive']} {r['kind']} {r.get('begin', '')} {r.get('end', '')}".strip(): f
              for r in kinds["tunnel"] + kinds["whole"] if (f := failures(r))}
    table = {kind: {key: outages.compare(kept, "outage", key, options_rule.BANDS if kind == "whole" else outages.BANDS)
                    for key in (WHOLE_KEYS if kind == "whole" else KEYS)} for kind, kept in kinds.items()}
    tunnels = kinds["tunnel"]
    count = {name: {arm: sum((r["arms"][arm][key] or 0) > limit for r in tunnels) for arm in ARMS}
             for name, key, limit in (("position", "position_p95_m", FAR_M),
                                      ("heading", "heading_p95_deg", options_rule.REVERSED_DEG))}
    tunnel, whole = table["tunnel"], table["whole"]
    met = {
        "position": all(tunnel[k]["ratio"] <= 0.80 and tunnel[k]["better"] > tunnel[k]["worse"]
                        for k in ("exit_m", "position_p95_m")),
        "attitude": all(tunnel[k]["ratio"] <= 1.05 for k in ("tilt_p95_deg", "heading_p95_deg")),
        "few worse": all(tunnel[k]["worse"] <= few(tunnels) for k in KEYS),
        "no more far off": all(c["outage"] <= c["base"] for c in count.values()),
        "whole": all(whole[k]["ratio"] <= 1.10 and whole[k]["worse"] <= few(kinds["whole"]) for k in WHOLE_KEYS),
    }
    enough = len(tunnels) >= MIN_TUNNELS and len({r["drive"] for r in tunnels}) >= MIN_DRIVES
    decision = "fail" if failed else "undecided" if not enough else "pass" if all(met.values()) else "fail"
    return {"decision": decision, "failed_at_once": failed, "conditions": met, "table": table, "far_off": count,
            "usable": {k: [len(v), len({r["drive"] for r in v})] for k, v in kinds.items()},
            "all": {k: sum(r["kind"] == k for r in rows) for k in ("stop", "moving", "whole")}}


def show(rows: list[dict]) -> None:
    result = judge(rows)
    print("windows", result["all"], "usable windows and drives", result["usable"])
    for kind, keys in result["table"].items():
        for key, c in keys.items():
            print(f"{kind:7}{key:17} drives {c['drives']:2} ratio {c['ratio']:.3f} better {c['better']} worse {c['worse']}")
    print("tunnels far off:", result["far_off"], "\nfailed at once:", result["failed_at_once"] or "none",
          "\nconditions:", result["conditions"], "\ndecision:", result["decision"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("command", choices=("list", "run", "score"))
    parser.add_argument("--data-root", type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--lever-arms", type=Path, help='JSON file, {"<drive>": "x,y,z"}')
    parser.add_argument("--work", type=Path, help="existing directory for temporary files")
    parser.add_argument("--results", type=Path, help="JSON file written by run, read by score")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if args.command == "score":
        show(json.loads(args.results.read_text(encoding="utf-8")))
        return 0
    levers = json.loads(args.lever_arms.read_text(encoding="utf-8")) if args.command == "run" else {}
    jobs, wholes = [], []
    for drive in sorted(p.parent for p in args.data_root.glob("*/reference.csv")):
        truth = outages.read_truth(drive / "reference.csv")
        windows = [w for d in outages.DURATIONS_S for w in outages.tunnels(*truth, d)]
        print(drive.name, *(f"{kind} {length} s: {sum(w[0] == kind and w[2] - w[1] == length for w in windows)}"
                            for length in (60, 180) for kind in ("stop", "moving")))
        if args.command == "run":
            own = trust.reference_mounting_deg(attitude_eval.read_reference(drive / "reference.csv"))
            common = (drive, str(args.binary.resolve()), levers[drive.name], own, args.work)
            wholes.append((*common, sorted({w[2] for w in windows})))
            jobs += [(*common, w) for w in windows]
    if args.command == "list":
        return 0
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(replay, wholes + jobs))
    args.results.write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    print(len(rows), "rows; the decision comes from: score")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
