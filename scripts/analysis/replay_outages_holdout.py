#!/usr/bin/env python3
"""Apply the frozen rule of docs/outage_options_holdout.md.

``run`` replays every drive under ``--data-root`` (PPC layout) whole and with pseudo tunnels, stretches without
rover epochs that are placed by the truth alone, in all arms, and writes the scores to a JSON file. ``score`` applies
the rule to that file. ``list`` prints the tunnels without running anything.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
from concurrent.futures import ProcessPoolExecutor
import datetime
import filecmp
import json
import math
from pathlib import Path
from statistics import fmean, median
import subprocess
import tempfile

import replay_starts as starts
import score_output_options_holdout as options_rule

base_rule, trust = options_rule.base_rule, options_rule.trust
attitude_eval = trust.attitude_eval

PAIR = ["--output-outage-return", "10", "--output-rest-by-vibration"]
TRIO = ["--output-rest-level-covariance", "--output-latch-turn-covariance", "--output-latch-course-sigma", "8"]
ARMS = {"base": [], "pair": PAIR, "all": PAIR + TRIO}
DURATIONS_S = (60.0, 180.0)
LEAD_S, POST_S, GRID_S, SETTLED_S = 60.0, 60.0, 10.0, 5.0
STAND_MPS, FIRST_MOTION_MPS, MIN_STAND_S, INTO_STAND_S, MIN_LENGTH_M = 0.5, 2.0, 5.0, 3.0, 200.0
BASE_MARGIN_S = 60.0

USABLE_RTK_P50_M = 10.0
KEYS = ("exit_m", "position_p95_m", "tilt_p95_deg", "heading_p95_deg")
BANDS = {"exit_m": (0.10, 1.0), "position_p95_m": (0.10, 1.0), "tilt_p95_deg": (0.10, 0.20),
         "heading_p95_deg": (0.10, 0.50)}
WHOLE_KEYS = options_rule.KEYS
FLOOR = 0.01
RUNAWAY = (5.0, 50.0)  # position p95 of a tunnel: factor and metres over the base arm, both exceeded
MIN_STOP, MIN_MOVING = (12, 5), (25, 6)  # usable tunnels, drives
MAX_WORSE_SHARE, MAX_WORSE_DRIVES = 0.05, 2


def stands(tow: list[float], speed: list[float]) -> list[tuple[float, float]]:
    out, since = [], None
    for t, v in zip(tow, speed):
        if v <= STAND_MPS:
            since = t if since is None else since
            last = t
        elif since is not None:
            out.append((since, last))
            since = None
    return out + ([(since, last)] if since is not None else [])


def tunnels(tow: list[float], speed: list[float], place: list[tuple], duration: float) -> list[tuple[str, float, float]]:
    """(kind, begin, end) of the pseudo tunnels of one length, from the truth alone."""
    first = next((t for t, v in zip(tow, speed) if v > FIRST_MOTION_MPS), math.inf) + LEAD_S
    if first > tow[-1]:
        return []
    halts = [min(a + INTO_STAND_S, (a + b) / 2) for a, b in stands(tow, speed) if b - a >= MIN_STAND_S]
    grid = [first + GRID_S * k for k in range(int((tow[-1] - first) // GRID_S) + 1)]
    out = []
    for kind, candidates in (("stop", halts), ("moving", grid)):
        free = first
        for begin in candidates:
            i, j = bisect_left(tow, begin), bisect_left(tow, begin + duration)
            if begin < free or begin + duration + POST_S > tow[-1] or math.dist(place[i], place[j]) < MIN_LENGTH_M:
                continue
            if kind == "moving" and speed[i] <= STAND_MPS:
                continue
            out.append((kind, begin, begin + duration))
            free = begin + duration + POST_S
    return out


def read_truth(path: Path) -> tuple[list[float], list[float], list[tuple]]:
    rows = [[float(x) for x in line.split(",")] for line in path.read_text(encoding="utf-8").splitlines()[1:]]
    return [r[0] for r in rows], [math.hypot(r[11], r[12]) for r in rows], [tuple(r[5:8]) for r in rows]


def cut_rinex(source: Path, target: Path, end: float, gap: tuple[float, float] = (math.inf, math.inf)) -> None:
    """Copy a RINEX 3 observation file up to `end`, without the epochs in [gap)."""
    header, keep = True, True
    with source.open(encoding="ascii", errors="replace") as lines, target.open("w", encoding="ascii", errors="replace") as out:
        for line in lines:
            if not header and line.startswith(">"):
                year, month, day, hour, minute, second = line[1:].split()[:6]
                weekday = datetime.date(int(year), int(month), int(day)).toordinal() % 7  # Sunday is 0
                tow = weekday * 86400 + int(hour) * 3600 + int(minute) * 60 + float(second)
                if tow > end + 1e-3:
                    return
                keep = not gap[0] - 1e-3 <= tow < gap[1] - 1e-3
            if keep:
                out.write(line)
            header = header and "END OF HEADER" not in line


def fuse(binary: str, options: list[str], data: Path, lever: str, stem: Path) -> None:
    subprocess.run([binary, "--preset", "vehicle-attitude", *options, "--data-dir", str(data), "--lever-arm", lever,
                    "--out", f"{stem}.pos", "--attitude-csv", f"{stem}.att.csv", "--rtk-pos-out", f"{stem}.rtk"],
                   check=True, capture_output=True, text=True)


def read_positions(path: Path) -> dict[float, tuple]:
    with path.open(encoding="utf-8") as lines:
        rows = [line.split() for line in lines if not line.startswith("%")]
    return {round(float(r[1]), 1): tuple(float(x) for x in r[2:5]) for r in rows}


def score_exit(stem: Path, truth: dict[float, tuple], end: float, reference: list[dict],
               standing_heading: bool = False) -> dict:
    """With `standing_heading` a car that never moves is scored at rest; without, its heading scores are 180 deg."""
    fused = read_positions(Path(f"{stem}.pos"))
    errors = [(t - end, math.dist(fused[t], truth[t])) for t in sorted(fused) if t in truth and t >= end]
    rtk = read_positions(Path(f"{stem}.rtk"))
    solved = [math.dist(rtk[t], truth[t]) for t in rtk if t in truth and t >= end]
    moves = any(r["speed"] >= trust.MOVING_MPS for r in reference)
    attitude = options_rule.attitude_scores(stem, reference, -1.0 if standing_heading and not moves else trust.MOVING_MPS)
    return {"exit_m": errors[0][1], "position_p95_m": trust.percentile([e for t, e in errors if t >= SETTLED_S], 0.95),
            "epochs": len(errors), "rtk_p50_m": median(solved) if solved else None,
            **{k: attitude[k] for k in ("tilt_p95_deg", "heading_p50_deg", "heading_p95_deg")}}


def replay(job: tuple, arms: dict[str, list[str]] = ARMS, standing_heading: bool = False) -> dict:
    drive, binary, lever, own, work, window = job
    trust.reference_mounting_deg = lambda _: own  # of the whole drive, a cut one can be too slow for it
    with tempfile.TemporaryDirectory(dir=work) as folder:
        data = Path(folder)
        if window:
            kind, begin, end = window
            until = end + POST_S
            cut_rinex(drive / "rover.obs", data / "rover.obs", until, (begin, end))
            cut_rinex(drive / "base.obs", data / "base.obs", until + BASE_MARGIN_S)
            starts.ImuCsv(drive / "imu.csv").write(data / "imu.csv", -math.inf, until, False)
            (data / "base.nav").symlink_to((drive / "base.nav").resolve())
            header, *lines = (drive / "reference.csv").read_text(encoding="utf-8").splitlines(keepends=True)
            kept = [line for line in lines if end <= float(line.split(",", 1)[0]) <= until]
            (data / "reference.csv").write_text(header + "".join(kept), encoding="utf-8")
            row = {"drive": drive.name, "kind": kind, "begin": begin, "end": end, "arms": {}}
        else:
            row = {"drive": drive.name, "kind": "whole", "arms": {}}
        source = data if window else drive
        reference = attitude_eval.read_reference(source / "reference.csv")
        if window:
            tow, _, place = read_truth(data / "reference.csv")
            truth = {round(t, 1): p for t, p in zip(tow, place)}
        for arm, options in arms.items():
            stem = data / f"out.{arm}"
            fuse(binary, options, source, lever, stem)
            if window:
                row["arms"][arm] = score_exit(stem, truth, end, reference, standing_heading)
            else:
                size = [math.hypot(*e) for e in options_rule.position_errors(stem, source / "reference.csv")]
                row["arms"][arm] = {"epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                                    "position_p95_m": trust.percentile(size, 0.95),
                                    **options_rule.attitude_scores(stem, reference)}
            row["arms"][arm]["same_rtk"] = filecmp.cmp(data / "out.base.rtk", f"{stem}.rtk", shallow=False)
        return row


def above(value: float, base: float, limits: tuple[float, float]) -> bool:
    return value > limits[0] * base and value - base > limits[1]


def failures(row: dict, arm: str) -> list[str]:
    """The cases that fail at once."""
    base, own = row["arms"]["base"], row["arms"][arm]
    limits = options_rule.RUNAWAY if row["kind"] == "whole" else RUNAWAY
    found = {"runaway": usable(row, arm) and above(own["position_p95_m"], base["position_p95_m"], limits),
             "reversed": usable(row, arm) and (own["heading_p50_deg"] or 0) > options_rule.REVERSED_DEG
             and (base["heading_p50_deg"] or 0) <= options_rule.REVERSED_DEG,
             "lost epochs": own["epochs"] < 0.99 * base["epochs"], "another RTK stream": not own["same_rtk"]}
    return [name for name, hit in found.items() if hit]


def usable(row: dict, arm: str) -> bool:
    if row["kind"] == "whole":
        return min(row["arms"][a]["position_p50_m"] for a in ("base", arm)) <= options_rule.UNUSABLE_P50_M
    rtk = row["arms"]["base"]["rtk_p50_m"]
    return rtk is not None and rtk <= USABLE_RTK_P50_M


def compare(rows: list[dict], arm: str, key: str, bands: dict) -> dict:
    """Ratio over the drives of the geometric means over their windows, and the windows that changed."""
    logs: dict[str, list[float]] = {}
    change = {"better": 0, "worse": 0, "equal": 0}
    for row in rows:
        base, own = row["arms"]["base"][key], row["arms"][arm][key]
        if base is None or own is None:
            continue
        base, own = max(base, FLOOR), max(own, FLOOR)
        logs.setdefault(row["drive"], []).append(math.log(own / base))
        change[base_rule.change(base, own, bands[key])] += 1
    return {"ratio": math.exp(fmean(fmean(v) for v in logs.values())) if logs else 1.0, "drives": len(logs), **change}


def judge(rows: list[dict], arm: str = "pair") -> dict:
    failed = {f"{r['drive']} {r['kind']} {r.get('begin', '')} {r.get('end', '')}": f for r in rows if (f := failures(r, arm))}
    kinds = {k: [r for r in rows if r["kind"] == k and usable(r, arm)] for k in ("stop", "moving", "whole")}
    table = {k: {key: compare(kinds[k], arm, key, options_rule.BANDS if k == "whole" else BANDS)
                 for key in (WHOLE_KEYS if k == "whole" else KEYS)} for k in kinds}
    stop, moving, whole = (table[k] for k in ("stop", "moving", "whole"))
    met = {
        "stop position": all(stop[k]["ratio"] <= 0.70 and stop[k]["better"] > stop[k]["worse"]
                             for k in ("exit_m", "position_p95_m")),
        "stop tilt": stop["tilt_p95_deg"]["ratio"] <= 0.90,
        "moving": all(moving[k]["ratio"] <= 1.02 and
                      moving[k]["worse"] <= max(moving[k]["better"], MAX_WORSE_SHARE * len(kinds["moving"]))
                      for k in ("exit_m", "position_p95_m", "tilt_p95_deg")),
        "moving heading": moving["heading_p95_deg"]["ratio"] <= 1.05,
        "whole": all(whole[k]["ratio"] <= 1.02 and whole[k]["worse"] <= MAX_WORSE_DRIVES for k in WHOLE_KEYS),
    }
    enough = all(len(kinds[k]) >= n and len({r["drive"] for r in kinds[k]}) >= d
                 for k, (n, d) in (("stop", MIN_STOP), ("moving", MIN_MOVING)))
    decision = "fail" if failed else "undecided" if not enough else "pass" if all(met.values()) else "fail"
    return {"decision": decision, "failed_at_once": failed, "conditions": met, "table": table,
            "usable": {k: [len(v), len({r["drive"] for r in v})] for k, v in kinds.items()}}


def show(rows: list[dict]) -> None:
    for arm in ("pair", "all"):
        if any(arm not in r["arms"] for r in rows):
            continue
        result = judge(rows, arm)
        print(f"\n== {arm} against base; usable windows and drives {result['usable']}")
        for kind, keys in result["table"].items():
            for key, c in keys.items():
                print(f"{kind:7}{key:17} drives {c['drives']:2} ratio {c['ratio']:.3f} better {c['better']} worse {c['worse']}")
        print("failed at once:", result["failed_at_once"] or "none", "\nconditions:", result["conditions"])
        print("decision:" if arm == "pair" else "not decided, would be:", result["decision"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("command", choices=("list", "run", "score"))
    parser.add_argument("--data-root", type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--lever-arm")
    parser.add_argument("--work", type=Path, help="existing directory for temporary files")
    parser.add_argument("--results", type=Path, help="JSON file written by run, read by score")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if args.command == "score":
        show(json.loads(args.results.read_text(encoding="utf-8")))
        return 0
    jobs = []
    for drive in sorted(p.parent for p in args.data_root.glob("*/reference.csv")):
        truth = read_truth(drive / "reference.csv")
        windows = [w for d in DURATIONS_S for w in tunnels(*truth, d)]
        print(drive.name, *(f"{kind} {end - begin:.0f} s:{sum(w[0] == kind and w[2] - w[1] == end - begin for w in windows)}"
                            for kind, begin, end in (("stop", 0, 60), ("moving", 0, 60), ("stop", 0, 180), ("moving", 0, 180))))
        if args.command == "run":
            own = trust.reference_mounting_deg(attitude_eval.read_reference(drive / "reference.csv"))
            jobs += [(drive, str(args.binary.resolve()), args.lever_arm, own, args.work, w) for w in [None, *windows]]
    if args.command == "list":
        return 0
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(replay, jobs))
    args.results.write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    print(len(rows), "rows; the decision comes from: score")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
