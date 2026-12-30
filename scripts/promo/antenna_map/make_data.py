#!/usr/bin/env python3
"""Data of the film about the antenna phase map: python3 make_data.py OUT_DIR (needs the built tools).

The vehicles, flights and errors are those of `scripts/analysis/study_antenna_phase_map.py --lean-deg 25`: twelve vehicles, each with
a flight for the map and another one to use it on.  The film shows the vehicle whose errors are nearest to those of all twelve.  How its
map grows is computed anew from the first part of its recording, for ever longer parts.
"""

import json
import math
import random
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "scripts" / "promo" / "antenna_layout")]
import study_antenna_phase_map as study  # noqa: E402
from make_data import turn  # noqa: E402

VEHICLES, LEAN, SECONDS, MAP_SECONDS, TOW = 12, 25.0, 40.0, 120.0, 187199.5
PARTS = [6, 10, 15, 22, 32, 45, 60, 80, 100, 120]  # seconds of the recording
AZIMUTHS, ELEVATIONS = np.arange(0, 360, 7.5), np.arange(0, 90.1, 7.5)
KINDS = ("alone without", "alone with map", "alone nothing to correct")
PLACES = study.layout.standard_layouts(0.5, 0.4, 6)["4 corners"]


def given(vehicle: int) -> list:
    ruler = random.Random(f"{vehicle} 4 corners")
    return [[x + ruler.gauss(0, 2e-3) for x in p] for p in PLACES]


def basis(degree: int, v: np.ndarray) -> np.ndarray:
    """As basis() in src/fusion/antenna_phase_map.cpp: directions by coefficients."""
    x, y, z = v.T
    p = {(0, 0): np.ones(len(v))}
    for m in range(1, degree + 1):
        p[m, m] = p[m - 1, m - 1] * (2 * m - 1)
    for m in range(degree):
        p[m + 1, m] = z * (2 * m + 1) * p[m, m]
        for n in range(m + 2, degree + 1):
            p[n, m] = (z * (2 * n - 1) * p[n - 1, m] - (n + m - 1) * p[n - 2, m]) / (n - m)
    turned = (x + 1j * y)[:, None] ** np.arange(degree + 1)
    out = []
    for n in range(1, degree + 1):
        out.append(math.sqrt(2 * n + 1) * p[n, 0])
        for m in range(1, n + 1):
            scale = math.sqrt(2 * (2 * n + 1) * math.factorial(n - m) / math.factorial(n + m)) * p[n, m]
            out += [scale * turned[:, m].real, scale * turned[:, m].imag]
    return np.array(out).T


def dome(path: Path) -> list:
    """What the map adds at every antenna (mm), against the mean of the antennas: elevations by azimuths (from the front to the left)."""
    lines = [line for line in path.read_text().splitlines() if line and not line.startswith("#")]
    degree, count = map(int, lines[0].split(","))
    e, a = (np.radians(k).ravel() for k in np.meshgrid(ELEVATIONS, AZIMUTHS, indexing="ij"))
    if degree == 0:
        return [[0.0] * len(e)] * count
    metres = np.array([[float(k) for k in line.split(",")] for line in lines[1:]])
    values = basis(degree, np.column_stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])) @ metres
    return np.round(1e3 * (values - values.mean(1, keepdims=True)), 2).T.tolist()


def begin_of(obs: Path, seconds: float, out: Path) -> None:
    """The header and the first epochs (ten a second)."""
    epochs = 0
    with obs.open() as file, out.open("w") as part:
        for line in file:
            epochs += line.startswith(">")
            if epochs > 10 * seconds:
                break
            part.write(line)


def sky(folder: Path) -> dict:
    """Unit vectors to the satellites (east, north, up) in the middle of a recording; they hardly move in two minutes."""
    study.run(folder, "visibility", "--obs", "0.obs", "--nav", "sky.nav", "--csv", "sky.csv", "--quiet")
    rows = np.atleast_1d(np.genfromtxt(folder / "sky.csv", delimiter=",", names=True, dtype=None, encoding="utf-8"))
    out = {}
    for name in np.unique(rows["satellite"]):
        mine = rows[rows["satellite"] == name]
        a, e = (np.radians(np.median(mine[k])) for k in ("azimuth_deg", "elevation_deg"))
        out[str(name)] = [float(np.cos(e) * np.sin(a)), float(np.cos(e) * np.cos(a)), float(np.sin(e))]
    return out


def flight(folder: Path, step: int = 4) -> dict:
    truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)[::step]
    return {"t": np.round(truth["tow"] - truth["tow"][0], 3).tolist(), "R": np.round(turn(truth), 5).reshape(-1, 9).tolist(), "sats": sky(folder)}


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    antennas = range(len(PLACES))
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:
        folders = {v: (Path(tmp) / f"{v}map", Path(tmp) / f"{v}") for v in range(1, VEHICLES + 1)}
        jobs = []
        for v, (first, second) in folders.items():
            study.fly(first, 1000 + v, PLACES, MAP_SECONDS, 1.0, TOW - 3600)
            study.fly(second, v, PLACES, SECONDS, 1.0, TOW)
            for folder in (first, second):
                study.tilt_reflectors(folder, v, len(PLACES), LEAN)
            for k in antennas:
                jobs += [(first, v, 1000 + v, k, MAP_SECONDS, TOW - 3600, False, "gps"), (second, v, v, k, SECONDS, TOW, False, "gps"),
                         (second, v, v, k, SECONDS, TOW, True, "gps")]
        list(pool.map(lambda j: study.receive(*j), jobs))

        def solve(v: int) -> dict:
            first, second = folders[v]
            study.solve(first, given(v), "a.csv", "--imu", "imu.csv", "--antenna-map-out", second / "map.csv")
            study.solve(second, given(v), KINDS[0] + ".csv")
            study.solve(second, given(v), KINDS[1] + ".csv", "--antenna-map", "map.csv")
            study.solve(second, PLACES, KINDS[2] + ".csv", clean=True)
            truth = np.genfromtxt(second / "truth.csv", delimiter=",", names=True)
            angles = {}
            for kind in KINDS:
                rows = np.genfromtxt(second / f"{kind}.csv", delimiter=",", names=True)
                rows = rows[(rows["tow"] >= TOW + 5) & (rows["tow"] < TOW + SECONDS - 0.5)]
                angles[kind] = study.compare.difference(rows, truth)[0]
            return angles

        errors = dict(zip(folders, pool.map(solve, folders)))
        p95 = {kind: float(np.percentile(np.concatenate([errors[v][kind] for v in folders]), 95)) for kind in KINDS}
        own = {v: sum(abs(math.log(np.percentile(errors[v][kind], 95) / p95[kind])) for kind in KINDS) for v in folders}
        chosen = min(own, key=own.get)
        first, second = folders[chosen]

        def grow(seconds: float) -> list:
            work = Path(tmp) / f"part{seconds}"
            work.mkdir()
            for name in ("sky.nav", "imu.csv"):
                (work / name).symlink_to(first / name)
            for k in antennas:
                begin_of(first / f"{k}.obs", seconds, work / f"{k}.obs")
            try:
                study.solve(work, given(chosen), "a.csv", "--imu", "imu.csv", "--antenna-map-out", "map.csv")
            except RuntimeError as error:
                if "no antenna map from this recording" not in str(error):
                    raise
                return [[0.0] * (len(AZIMUTHS) * len(ELEVATIONS))] * len(PLACES)  # too little to foretell anything yet
            return dome(work / "map.csv")

        spots = [random.Random(100 * chosen + k) for k in antennas]
        depth = [spot.uniform(0.03, 0.10) for spot in spots]
        ways = [random.Random(1000 * chosen + k).uniform(0, 2 * math.pi) for k in antennas]
        s, c = math.sin(math.radians(LEAN)), math.cos(math.radians(LEAN))
        data = {"vehicle": chosen, "p95": p95, "own": {kind: float(np.percentile(errors[chosen][kind], 95)) for kind in KINDS},
                "places": PLACES, "depth": depth, "normal": [[s * math.cos(w), -s * math.sin(w), c] for w in ways],
                "azimuths": AZIMUTHS.tolist(), "elevations": ELEVATIONS.tolist(), "parts": PARTS, "domes": list(pool.map(grow, PARTS)),
                "map_flight": flight(first), "flight": flight(second), "found": []}
        assert data["domes"][-1] == dome(second / "map.csv")  # the whole recording
        for kind in KINDS[:2]:
            rows = np.genfromtxt(second / f"{kind}.csv", delimiter=",", names=True)
            data["found"].append({"t": np.round(rows["tow"] - np.genfromtxt(second / "truth.csv", delimiter=",", names=True)["tow"][0], 3).tolist(),
                                  "R": np.round(turn(rows), 5).reshape(-1, 9).tolist()})
    (out / "map.json").write_text(json.dumps(data, separators=(",", ":")))
    print("vehicle", chosen, {k: round(x, 2) for k, x in p95.items()}, "own", {k: round(x, 2) for k, x in data["own"].items()})
    for seconds, part in zip(PARTS, data["domes"]):
        print(f"{seconds:4} s", "largest per antenna (mm)", [round(float(np.abs(a).max()), 1) for a in part],
              "off the whole", round(float(np.sqrt(np.mean((np.array(part) - np.array(data["domes"][-1])) ** 2))), 2))


if __name__ == "__main__":
    main()
