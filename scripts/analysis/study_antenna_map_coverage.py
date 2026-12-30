#!/usr/bin/env python3
"""How much of the sky a recording has to cover for a useful antenna map: simulated vehicles, needs the built tools.

Recordings of several lengths and ways of flying give a map each, or none.  Beside the attitude error of another flight with that map
stands the share of the cells of AntennaCoverage in which the antennas received signals.  Vehicles, flights and
errors otherwise as in study_antenna_phase_map.py --lean-deg 25.

    python3 scripts/analysis/study_antenna_map_coverage.py --vehicles 12 --out coverage.csv
"""

from __future__ import annotations

import argparse
import csv
import random
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

import study_antenna_phase_map as study

LEAN, SECONDS, TOW = 25.0, 40.0, 187199.5
RINGS = (24, 22, 19, 15, 9, 3)  # AntennaCoverage::kCells
PLACES = study.layout.standard_layouts(0.5, 0.4, 6)["4 corners"]


def begin_of(obs: Path, seconds: float, out: Path) -> None:
    """The header and the first epochs (ten a second)."""
    epochs = 0
    with obs.open() as file, out.open("w") as part:
        for line in file:
            epochs += line.startswith(">")
            if epochs > 10 * seconds:
                break
            part.write(line)


def cell(directions: np.ndarray) -> np.ndarray:
    """As AntennaCoverage::cell(): -1 below the horizon of the vehicle."""
    x, y, z = directions.T
    ring = np.clip(np.degrees(np.arcsin(np.clip(z, -1, 1))) // 15, 0, len(RINGS) - 1).astype(int)
    count = np.array(RINGS)[ring]
    along = np.minimum(np.floor((np.arctan2(y, x) / (2 * np.pi) % 1.0) * count).astype(int), count - 1)
    return np.where(z >= 0, np.cumsum((0, *RINGS))[ring] + along, -1)


def coverage(folder: Path, seconds: float) -> list[float]:
    """Mean over the antennas: share of all cells seen, then of every ring."""
    if not (folder / "sky.csv").exists():
        study.run(folder, "visibility", "--obs", "0.obs", "--nav", "sky.nav", "--csv", "sky.csv", "--quiet")
    sky = np.genfromtxt(folder / "sky.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
    towards = {}
    for name in np.unique(sky["satellite"]):
        a, e = (np.radians(np.median(sky[k][sky["satellite"] == name])) for k in ("azimuth_deg", "elevation_deg"))
        towards[str(name)] = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), -np.sin(e)])  # north, east, down
    truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
    turns = study.compare.rotation(truth["roll_deg"], truth["pitch_deg"], truth["heading_deg"])
    seen = np.zeros((len(PLACES), sum(RINGS)))
    for k in range(len(PLACES)):
        begin_of(folder / f"{k}.obs", seconds, folder / f"{k}_{seconds}.part")
        epoch = None
        for line in (folder / f"{k}_{seconds}.part").open():
            if line.startswith(">"):
                week_s = float(line.split()[4]) * 3600 + float(line.split()[5]) * 60 + float(line.split()[6])
                epoch = int(round(((week_s - truth["tow"][0]) % 86400) / (truth["tow"][1] - truth["tow"][0])))
            elif epoch is not None and epoch < len(turns) and line[:3] in towards:
                at = cell(((turns[epoch].T @ towards[line[:3]]) * (1, -1, -1))[None])[0]  # forward, left, up
                if at >= 0:
                    seen[k, at] = 1
    cells = seen.mean(0)
    ends = np.cumsum((0, *RINGS))
    return [float(cells.mean()), *(float(cells[a:b].mean()) for a, b in zip(ends, ends[1:]))]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicles", type=int, default=6)
    parser.add_argument("--first", type=int, default=1, help="number of the first vehicle")
    parser.add_argument("--agility", type=float, nargs="+", default=[0.1, 0.3, 1.0], help="ways of flying for the map")
    parser.add_argument("--seconds", type=float, nargs="+", default=[8, 12, 20, 30, 45, 70, 120], help="lengths of the recording")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    rows = []
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:
        flights = {(v, a): Path(tmp) / f"{v}_{a}" for v in range(args.first, args.first + args.vehicles) for a in (0.0, *args.agility)}  # 0: the later flight
        jobs = []
        for (v, a), folder in flights.items():
            seconds, tow, seed = (max(args.seconds), TOW - 3600, 1000 + v) if a else (SECONDS, TOW, v)
            study.fly(folder, seed, PLACES, seconds, a or 1.0, tow)
            study.tilt_reflectors(folder, v, len(PLACES), LEAN)
            jobs += [(folder, v, seed, k, seconds, tow, False, "gps") for k in range(len(PLACES))]
        list(pool.map(lambda j: study.receive(*j), jobs))

        def given(v: int) -> list:
            ruler = random.Random(f"{v} 4 corners")
            return [[x + ruler.gauss(0, 2e-3) for x in p] for p in PLACES]

        def error(v: int, name: str, *more) -> float:
            folder = flights[v, 0.0]
            study.solve(folder, given(v), name, *more)
            solved = np.genfromtxt(folder / name, delimiter=",", names=True)
            solved = solved[(solved["tow"] >= TOW + 5) & (solved["tow"] < TOW + SECONDS - 0.5)]
            truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
            return float(np.percentile(study.compare.difference(solved, truth)[0], 95))

        def one(job) -> list:
            v, a, seconds = job
            folder, work = flights[v, a], Path(tmp) / f"{v}_{a}_{seconds}"
            work.mkdir()
            for name in ("sky.nav", "imu.csv"):
                (work / name).symlink_to(folder / name)
            for k in range(len(PLACES)):
                begin_of(folder / f"{k}.obs", seconds, work / f"{k}.obs")
            seen = coverage(folder, seconds)
            try:
                study.solve(work, given(v), "a.csv", "--imu", "imu.csv", "--antenna-map-out", "map.csv")
            except RuntimeError as problem:
                if "no antenna map from this recording" not in str(problem):
                    raise
                return [v, a, seconds, *seen, None]
            return [v, a, seconds, *seen, error(v, f"{a}_{seconds}.csv", "--antenna-map", work / "map.csv")]

        without = dict(zip(range(args.first, args.first + args.vehicles), pool.map(lambda v: error(v, "without.csv"), range(args.first, args.first + args.vehicles))))
        rows = list(pool.map(one, [(v, a, s) for v in range(args.first, args.first + args.vehicles) for a in args.agility for s in args.seconds]))
    rows = [[*row, without[row[0]]] for row in rows]
    if args.out:
        with args.out.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["vehicle", "agility", "seconds", "seen", *(f"ring{k}" for k in range(len(RINGS))), "p95_with", "p95_without"])
            writer.writerows(rows)
    print("agility seconds | seen (rings from the horizon up) | maps | 95 % error with the map: median, worst | without")
    for a in args.agility:
        for s in args.seconds:
            mine = [r for r in rows if r[1:3] == [a, s]]
            found = [r[-2] for r in mine if r[-2] is not None]
            seen = 100 * np.mean([r[3:10] for r in mine], axis=0)
            print(f"{a:7} {s:7g} | {seen[0]:3.0f} % ({' '.join(f'{x:.0f}' for x in seen[1:])}) | {len(found)} of {len(mine)} | "
                  + (f"{np.median(found):.2f} {max(found):.2f}" if found else "-") + f" | {np.median([r[-1] for r in mine]):.2f}")


if __name__ == "__main__":
    main()
