#!/usr/bin/env python3
"""Replay `gnss fuse` from every standstill of a run to test the reverse-start check.

Implements docs/reverse_start_replay_holdout.md (first run as of 7dc026b, on
the check it had then). For each run of the PPC layout
(rover.obs, base.obs, base.nav, imu.csv, reference.csv) the truth gives the
standstills (speed below 0.1 m/s for at least 5 s) that end in a start (at least
1 m/s for 3 s within 60 s). Each start is cut out, from up to 30 s before it to
60 s after it moves, and run twice with --heading-latch-direction-check:

- ``plain``: the data as recorded;
- ``mirrored``: the IMU as if mounted turned by 180 deg about its z axis (x and
  y of the accelerometer, the gyro and the lever arm change sign), so that the
  same drive is a reverse start for the filter.

Whether the vehicle moved forward at the heading latch comes from the truth, so
the right number of 180 deg turns is known for every window.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
from concurrent.futures import ThreadPoolExecutor
import csv
import datetime
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile

FLAGS = ("--preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting "
         "--no-arfilter --navi776-tc --output-lateral-constraint --heading-latch-direction-check").split()
STILL_MPS, STILL_S = 0.1, 5.0
MOVING_MPS, MOVING_S, START_WITHIN_S = 1.0, 3.0, 60.0
LEAD_S, TAIL_S = 30.0, 60.0


def read_truth(path: Path) -> list[tuple[float, float, float]]:
    """(tow, speed, velocity along the heading) per row."""
    rows = []
    with path.open(encoding="utf-8") as stream:
        for row in csv.reader(stream):
            try:
                tow = float(row[0])
            except (ValueError, IndexError):
                continue
            heading, east, north = math.radians(float(row[10])), float(row[11]), float(row[12])
            rows.append((tow, math.hypot(east, north), east * math.sin(heading) + north * math.cos(heading)))
    return rows


def find_starts(truth: list[tuple[float, float, float]], lead_s: float = LEAD_S,
                tail_s: float = TAIL_S) -> list[tuple[float, float]]:
    """(window start, window end) of every standstill that ends in a start."""
    gaps = sorted(b[0] - a[0] for a, b in zip(truth, truth[1:]))
    max_gap = 2 * gaps[len(gaps) // 2] + 0.01
    windows, i = [], 0
    while i < len(truth):
        if truth[i][1] >= STILL_MPS:
            i += 1
            continue
        j = i
        while j + 1 < len(truth) and truth[j + 1][1] < STILL_MPS and truth[j + 1][0] - truth[j][0] < max_gap:
            j += 1
        if truth[j][0] - truth[i][0] >= STILL_S:
            since = None
            for tow, speed, _ in truth[j + 1:]:
                if tow - truth[j][0] > START_WITHIN_S:
                    break
                since = (tow if since is None else since) if speed >= MOVING_MPS else None
                if since is not None and tow - since >= MOVING_S:
                    windows.append((max(truth[i][0], truth[j][0] - lead_s), truth[j][0] + tail_s))
                    break
        i = j + 1
    return windows


class RinexObs:
    """A RINEX 3 observation file split into its header and epochs."""

    def __init__(self, path: Path) -> None:
        lines = path.read_text(encoding="ascii", errors="replace").splitlines(keepends=True)
        end = next(i for i, line in enumerate(lines) if "END OF HEADER" in line) + 1
        self.header, self.tow, self.epoch, self.lines = lines[:end], [], [], lines
        for i in range(end, len(lines)):
            if lines[i].startswith(">"):
                year, month, day, hour, minute = (int(v) for v in lines[i][1:].split()[:5])
                second = float(lines[i][1:].split()[5])
                weekday = datetime.date(year, month, day).toordinal() % 7  # Sunday is 0
                self.tow.append(weekday * 86400 + hour * 3600 + minute * 60 + second)
                self.epoch.append(i)
        self.epoch.append(len(lines))

    def write(self, path: Path, start: float, end: float) -> None:
        a, b = bisect_left(self.tow, start - 1e-3), bisect_left(self.tow, end + 1e-3)
        with path.open("w", encoding="ascii", errors="replace") as out:
            out.writelines(self.header)
            out.writelines(self.lines[self.epoch[a]:self.epoch[b]])


class ImuCsv:
    def __init__(self, path: Path) -> None:
        with path.open(encoding="utf-8") as stream:
            self.header = stream.readline()
            self.lines = stream.readlines()
        self.tow = [float(line.split(",", 1)[0]) for line in self.lines]

    def write(self, path: Path, start: float, end: float, mirrored: bool) -> None:
        a, b = bisect_left(self.tow, start), bisect_left(self.tow, end)
        with path.open("w", encoding="utf-8") as out:
            out.write(self.header)
            if not mirrored:
                out.writelines(self.lines[a:b])
                return
            for line in self.lines[a:b]:
                fields = line.rstrip("\r\n").split(",")
                for k in (2, 3, 5, 6):  # acceleration and angular rate, x and y
                    fields[k] = repr(-float(fields[k]))
                out.write(",".join(fields) + "\n")


def parse_log(text: str) -> dict:
    """The output filter's latch and the check's decision, from LIBGNSS_DEBUG_HEADING=1."""
    latch = re.search(r"LATCH tow=(\S+) .*direction_check=1", text)
    decision = re.search(r"DIRECTION tow=(\S+) llr=(\S+) decision=(\w+)", text)
    flips = re.search(r"Heading latch direction check: on \(flips: (\d+)", text)
    return {
        "latch_tow": float(latch.group(1)) if latch else None,
        "decision_tow": float(decision.group(1)) if decision else None,
        "llr": float(decision.group(2)) if decision else None,
        "decision": decision.group(3) if decision else None,
        "flips": int(flips.group(1)) if flips else None,
    }


def summarize(windows: list[dict]) -> dict:
    """Counts by the direction the filter's body frame really moved in at the latch."""
    out = {k: {"latched": 0, "flipped": 0, "undecided": 0} for k in ("forward", "reverse", "mirrored_reverse")}
    for w in windows:
        if w["seen"] or w["latch_tow"] is None or w["truth_v_mps"] is None:
            continue
        backward = w["truth_v_mps"] < 0
        if w["mirrored"]:
            if backward:
                continue  # a real reverse start turned into a forward one; not used
            kind = "mirrored_reverse"
        else:
            kind = "reverse" if backward else "forward"
        out[kind]["latched"] += 1
        out[kind]["flipped"] += w["flips"] or 0
        out[kind]["undecided"] += w["decision"] not in ("forward", "reverse")
    return out


def decide(summary: dict, min_windows: int = 200) -> str:
    forward, mirrored = summary["forward"], summary["mirrored_reverse"]
    if min(forward["latched"], mirrored["latched"]) < min_windows:
        return "undecided"
    return ("pass" if forward["flipped"] <= 0.005 * forward["latched"]
            and mirrored["flipped"] >= 0.9 * mirrored["latched"] else "fail")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--runs-json", type=Path, required=True,
                        help='{name: {"dir": path, "lever": "x,y,z", "seen_latch_tow": tow of the whole-run latch}}')
    parser.add_argument("--only", choices=("all", "seen", "unseen"), default="all")
    parser.add_argument("--min-windows", type=int, default=200, help="latched windows of each kind to decide")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2)))
    parser.add_argument("--out-json", type=Path, required=True)
    args = parser.parse_args()

    results: list[dict] = []
    for name, run in json.loads(args.runs_json.read_text(encoding="utf-8")).items():
        directory = Path(run["dir"])
        truth = read_truth(directory / "reference.csv")
        truth_tow = [row[0] for row in truth]
        windows = [(a, b, a <= run["seen_latch_tow"] <= b) for a, b in find_starts(truth)]
        if args.only != "all":
            windows = [w for w in windows if w[2] == (args.only == "seen")]
        if not windows:
            continue
        rover, base = RinexObs(directory / "rover.obs"), RinexObs(directory / "base.obs")
        imu = ImuCsv(directory / "imu.csv")
        lever = [float(v) for v in run["lever"].split(",")]

        def replay(task: tuple[tuple[float, float, bool], bool]) -> dict:
            (start, end, seen), mirrored = task
            with tempfile.TemporaryDirectory(prefix="replay_start_") as temp:
                work = Path(temp)
                rover.write(work / "rover.obs", start, end)
                base.write(work / "base.obs", start - 2, end + 2)
                imu.write(work / "imu.csv", start, end, mirrored)
                (work / "base.nav").symlink_to((directory / "base.nav").resolve())
                sign = -1 if mirrored else 1
                done = subprocess.run(
                    [str(args.binary), "--data-dir", str(work), "--lever-arm",
                     f"{sign * lever[0]},{sign * lever[1]},{lever[2]}", *FLAGS, "--out", str(work / "out.pos")],
                    env={**os.environ, "LIBGNSS_DEBUG_HEADING": "1"}, capture_output=True, text=True)
            row = {"run": name, "start": start, "end": end, "seen": seen, "mirrored": mirrored,
                   "exit": done.returncode, **parse_log(done.stderr + done.stdout), "truth_v_mps": None}
            if row["latch_tow"] is not None:
                k = min(bisect_left(truth_tow, row["latch_tow"]), len(truth) - 1)
                if k and row["latch_tow"] - truth_tow[k - 1] < truth_tow[k] - row["latch_tow"]:
                    k -= 1
                row["truth_v_mps"] = truth[k][2]
            return row

        with ThreadPoolExecutor(args.jobs) as pool:
            results += pool.map(replay, [(w, m) for w in windows for m in (False, True)])
        print(name, len(windows), "windows", flush=True)
        args.out_json.write_text(json.dumps({"windows": results}, indent=1) + "\n", encoding="utf-8")

    summary = summarize(results)
    decision = decide(summary, args.min_windows)
    args.out_json.write_text(json.dumps({"decision": decision, "summary": summary, "windows": results}, indent=1)
                             + "\n", encoding="utf-8")
    print(json.dumps(summary), "failed runs:", sum(r["exit"] != 0 for r in results), "decision:", decision)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
