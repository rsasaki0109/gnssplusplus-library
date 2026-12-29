#!/usr/bin/env python3
"""Apply the rule of docs/outage_vertical_check.md for ``gnss fuse --output-outage-vertical``.

``run`` cuts pseudo outages out of the rover epochs of every drive under ``--data-root`` (PPC layout), placed by the
truth alone, solves it with both vehicle presets, each with and without the option, and writes the scores to a JSON
file. ``score`` applies the rule to that file. ``list`` prints the number of outages without running anything.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
from concurrent.futures import ProcessPoolExecutor
import datetime
import json
import math
from pathlib import Path
import subprocess
import tempfile

import numpy as np

import replay_outages_holdout as outages

PRESETS = {"standard": "vehicle-attitude", "outage": "vehicle-attitude-outage"}
OPTION = "--output-outage-vertical"
DURATIONS_S = (60.0, 180.0)
RUN_IN_S, BETWEEN_S, AFTER_S, MIN_LENGTH_M = 360.0, 180.0, 60.0, 200.0
KNOWN_DEG, MAX_HEIGHT_BEFORE_M = 0.3, 1.0
KEYS = ("height_m", "horizontal_m", "pitch_deg")
FLOOR = {"height_m": 0.1, "horizontal_m": 0.1, "pitch_deg": 0.02}
BAND = 0.10  # better or worse from here on
MAX_RATIO = {"standard": 0.70, "outage": 0.90}
MAX_OTHER_RATIO = 1.05
RUNAWAY = (3.0, 10.0)  # factor and metres of height, both exceeded
MIN_OUTAGES, MIN_DRIVES = 12, 5


def place(tow: list[float], speed: list[float], duration: float) -> list[tuple[float, float]]:
    """(begin, end) of the outages in one drive: they begin while moving and cover at least 200 m."""
    begin = next((t for t, v in zip(tow, speed) if v > outages.FIRST_MOTION_MPS), math.inf) + RUN_IN_S
    out = []
    while begin + duration + AFTER_S < tow[-1]:
        i, j = bisect_left(tow, begin), bisect_left(tow, begin + duration)
        length = sum(speed[k] * (tow[k + 1] - tow[k]) for k in range(i, j))
        if speed[i] > outages.STAND_MPS and length > MIN_LENGTH_M:
            out.append((round(begin, 1), round(begin + duration, 1)))
            begin += duration + BETWEEN_S
        else:
            begin += 10.0
    return out


def cut(source: Path, target: Path, gaps: list[tuple[float, float]]) -> None:
    """Copy a RINEX 3 observation file without the epochs in the gaps."""
    header, keep = True, True
    with source.open(encoding="ascii", errors="replace") as lines, target.open("w", encoding="ascii", errors="replace") as out:
        for line in lines:
            if not header and line.startswith(">"):
                year, month, day, hour, minute, second = line[1:].split()[:6]
                weekday = datetime.date(int(year), int(month), int(day)).toordinal() % 7  # Sunday is 0
                tow = weekday * 86400 + int(hour) * 3600 + int(minute) * 60 + float(second)
                keep = not any(b - 1e-3 <= tow < e - 1e-3 for b, e in gaps)
            if keep:
                out.write(line)
            header = header and "END OF HEADER" not in line


def table(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", skip_header=1)


def scores(stem: Path, truth: np.ndarray, gaps: list[tuple[float, float]]) -> list[dict | None]:
    """Per outage: RMS errors of the position, and of the pitch against its median in the 30 s before."""
    with Path(f"{stem}.pos").open(encoding="utf-8") as lines:
        fused = np.array([line.split()[1:5] for line in lines if not line.startswith("%")], float)
    attitude = table(Path(f"{stem}.att.csv"))
    at = np.column_stack([np.interp(fused[:, 0], truth[:, 0], truth[:, k]) for k in (5, 6, 7)])
    error = fused[:, 1:4] - at
    height = (error * at).sum(1) / np.linalg.norm(at, axis=1)
    horizontal = np.sqrt(np.maximum((error**2).sum(1) - height**2, 0.0))
    t = attitude[:, 1]
    pitch = attitude[:, 3] - np.interp(t, truth[:, 0], truth[:, 9])
    out = []
    for begin, end in gaps:
        during = (fused[:, 0] >= begin) & (fused[:, 0] < end)
        before = (fused[:, 0] >= begin - 10) & (fused[:, 0] < begin)
        inside, lead = (t >= begin + 5) & (t < end), (t >= begin - 30) & (t < begin)
        if not (during.any() and before.any() and inside.any() and lead.any()):
            out.append(None)
            continue
        out.append({"height_m": float(np.sqrt((height[during] ** 2).mean())),
                    "horizontal_m": float(np.sqrt((horizontal[during] ** 2).mean())),
                    "pitch_deg": float(np.sqrt(((pitch[inside] - np.median(pitch[lead])) ** 2).mean())),
                    "height_before_m": float(abs(np.median(height[before]))),
                    "mounting_sigma_deg": float(attitude[lead, -1][-1])})
    return out


def replay(job: tuple) -> list[dict]:
    """One drive with the outages of one length; without any if there is no length."""
    drive, binary, lever, work, duration = job
    tow, speed, _ = outages.read_truth(drive / "reference.csv")
    gaps = place(tow, speed, duration) if duration else []
    if duration and not gaps:
        return []
    truth = table(drive / "reference.csv")
    rows = [{"drive": drive.name, "duration": duration, "begin": b, "scores": {}} for b, _ in gaps]
    whole = {"drive": drive.name, "duration": 0, "scores": {}}
    with tempfile.TemporaryDirectory(dir=work) as folder:
        data = Path(folder)
        for name in ("base.obs", "base.nav", "imu.csv"):
            (data / name).symlink_to((drive / name).resolve())
        if gaps:
            cut(drive / "rover.obs", data / "rover.obs", gaps)
        else:
            (data / "rover.obs").symlink_to((drive / "rover.obs").resolve())
        for preset, name in PRESETS.items():
            for arm, option in (("without", []), ("with", [OPTION])):
                stem = data / f"{preset}.{arm}"
                subprocess.run([binary, "--preset", name, *option, "--attitude-mounting-pitch", "--data-dir", str(data),
                                "--lever-arm", lever, "--out", f"{stem}.pos", "--attitude-csv", f"{stem}.att.csv",
                                *(["--outage-output", "0.2"] if gaps else [])], check=True, capture_output=True, text=True)
                key = f"{preset} {arm}"
                if gaps:
                    for row, score in zip(rows, scores(stem, truth, gaps)):
                        row["scores"][key] = score
                else:
                    with Path(f"{stem}.pos").open(encoding="utf-8") as lines:
                        fused = np.array([line.split()[1:5] for line in lines if not line.startswith("%")], float)
                    at = np.column_stack([np.interp(fused[:, 0], truth[:, 0], truth[:, k]) for k in (5, 6, 7)])
                    height = ((fused[:, 1:4] - at) * at).sum(1) / np.linalg.norm(at, axis=1)
                    known = (fused[:, 0] >= truth[0, 0]) & (fused[:, 0] <= truth[-1, 0])
                    whole["scores"][key] = {"height_p95_m": float(np.percentile(abs(height[known]), 95))}
                for suffix in ("pos", "att.csv"):
                    Path(f"{stem}.{suffix}").unlink()
    return rows if gaps else [whole]


def compare(rows: list[tuple[str, float, float]], floor: float) -> dict:
    """(drive, without, with): ratio over the drives of the geometric means over their outages."""
    logs: dict[str, list[float]] = {}
    better = worse = 0
    for drive, base, own in rows:
        base, own = max(base, floor), max(own, floor)
        logs.setdefault(drive, []).append(math.log(own / base))
        better += own < base * (1 - BAND)
        worse += own > base * (1 + BAND)
    return {"ratio": math.exp(np.mean([np.mean(v) for v in logs.values()])) if logs else 1.0,
            "better": better, "worse": worse,
            "median": [float(np.median([r[k] for r in rows])) for k in (1, 2)] if rows else [math.nan] * 2}


def judge(rows: list[dict]) -> None:
    decisions = {}
    for preset in PRESETS:
        met, enough = [], True
        for duration in DURATIONS_S:
            pairs = [(r, r["scores"][f"{preset} without"], r["scores"][f"{preset} with"])
                     for r in rows if r["duration"] == duration]
            kept = [(r, a, b) for r, a, b in pairs if a and b and a["mounting_sigma_deg"] < KNOWN_DEG
                    and a["height_before_m"] <= MAX_HEIGHT_BEFORE_M]
            drives = len({r["drive"] for r, _, _ in kept})
            enough &= len(kept) >= MIN_OUTAGES and drives >= MIN_DRIVES
            print(f"{preset}, {duration:.0f} s: {len(kept)} of {len(pairs)} outages count, on {drives} drives")
            result = {k: compare([(r["drive"], a[k], b[k]) for r, a, b in kept], FLOOR[k]) for k in KEYS}
            for key, c in result.items():
                print(f"  {key:13} {c['median'][0]:6.2f} -> {c['median'][1]:6.2f}  ratio {c['ratio']:.2f}"
                      f"  better {c['better']} worse {c['worse']}")
            away = [f"{r['drive']} {r['begin']}" for r, a, b in kept if b["height_m"] > RUNAWAY[0] * a["height_m"]
                    and b["height_m"] - a["height_m"] > RUNAWAY[1]]
            height = result["height_m"]
            met += [height["ratio"] <= MAX_RATIO[preset], height["better"] > height["worse"],
                    all(result[k]["ratio"] <= MAX_OTHER_RATIO for k in KEYS[1:]), not away]
            print("  ratio, more better than worse, others kept, no runaway:", met[-4:], *away)
        whole = compare([(r["drive"], r["scores"][f"{preset} without"]["height_p95_m"],
                          r["scores"][f"{preset} with"]["height_p95_m"]) for r in rows if r["duration"] == 0], 0.1)
        met.append(whole["ratio"] <= MAX_OTHER_RATIO and whole["worse"] <= max(1, whole["better"]))
        print(f"  uncut drives, height p95: ratio {whole['ratio']:.3f} better {whole['better']} worse {whole['worse']}:", met[-1])
        decisions[preset] = "undecided" if not enough else "pass" if all(met) else "fail"
    print(decisions)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("command", choices=("list", "run", "score"))
    parser.add_argument("--data-root", type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--lever-arms", type=Path, help='JSON file, {"<drive>": "x,y,z"}; only these drives are run')
    parser.add_argument("--work", type=Path, help="existing directory for temporary files")
    parser.add_argument("--results", type=Path, help="JSON file written by run, read by score")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if args.command == "score":
        judge(json.loads(args.results.read_text(encoding="utf-8")))
        return 0
    levers = json.loads(args.lever_arms.read_text(encoding="utf-8"))
    drives = [args.data_root / name for name in sorted(levers)]
    if args.command == "list":
        for drive in drives:
            tow, speed, _ = outages.read_truth(drive / "reference.csv")
            print(drive.name, *(f"{d:.0f} s: {len(place(tow, speed, d))}" for d in DURATIONS_S))
        return 0
    jobs = [(d, str(args.binary.resolve()), levers[d.name], args.work, length) for d in drives for length in (*DURATIONS_S, 0)]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = [row for part in pool.map(replay, jobs) for row in part]
    args.results.write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    print(len(rows), "rows; the decision comes from: score")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
