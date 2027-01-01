#!/usr/bin/env python3
"""Data of the film about rotors that shake the IMU: python3 make_data.py OUT_DIR

The 12 vehicles of the table in docs/multi_antenna_attitude.md, computed again by scripts/analysis/study_vibration.py with vibration
of 30 m/s^2. Writes shake.json: the 95 % errors of all, the flight of the vehicle that is nearest to them with its attitudes, and a
moment of its vibration at 4000 steps a second. Needs the built tools; about a minute.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

STUDY = Path(__file__).resolve().parents[2] / "analysis" / "study_vibration.py"
sys.path.insert(0, str(STUDY.parent))
import study_vibration as vibration  # noqa: E402

FIRST, COUNT, LEVEL, MOMENT = 101, 12, 30, 0.1  # m/s^2, s
RUNS = {"calm": "no_vibration_0 with IMU", "antennas": "samples_30 antennas", "moments": "samples_30 with IMU", "checked": "samples_30 with IMU, checked", "means": "means_30 with IMU"}
NED = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])  # and back
FRD = np.diag([1, -1, -1])
flex = vibration.flex


def world(rows) -> list:
    """Vehicle (forward, left, up) to east, north, up, row by row."""
    return np.round(NED @ flex.study.compare.rotation(rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"]) @ FRD, 5).reshape(-1, 9).tolist()


def moment(folder: Path, vehicle: int) -> dict:
    """The tenth of a second in which the samples see the largest turn that is not there, about the forward or the left axis."""
    load, _ = flex.loads(folder)
    shaking = vibration.Shaking(load, np.random.default_rng([vehicle, 5]), vibration.HOVER_HZ)
    fine, many = vibration.FINE, int(MOMENT * 200)
    samples = LEVEL * np.degrees(shaking.rate[::fine, :2])
    sums = np.cumsum(np.vstack([np.zeros(2), samples]), 0)
    seen = np.abs(sums[many:] - sums[:-many])
    seen[:8 * 200] = seen[-3 * 200:] = 0
    row, axis = np.unravel_index(seen.argmax(), seen.shape)
    part = slice(row * fine, (row + many) * fine + 1)
    return {"t": row / 200, "seconds": MOMENT, "axis": int(axis), "rate": np.round(LEVEL * np.degrees(shaking.rate[part, axis]), 2).tolist(), "every": fine,
            "turn": np.round(LEVEL * shaking.turn[part], 8).tolist(), "shift": np.round(LEVEL * shaking.shift[part], 8).tolist()}


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        parts = [subprocess.Popen([sys.executable, str(STUDY), "--first", str(FIRST + k), "--vehicles", "3", "--jobs", "1", "--cases", "samples", "means", "--keep", tmp],
                                  stdout=subprocess.DEVNULL) for k in range(0, COUNT, 3)]
        if any([p.wait() for p in parts]):
            raise RuntimeError("the study failed")
        flights = []
        for v in range(FIRST, FIRST + COUNT):
            truth = np.genfromtxt(Path(tmp) / str(v) / "truth.csv", delimiter=",", names=True)
            runs = {}
            for run, name in RUNS.items():
                rows = np.genfromtxt(Path(tmp) / str(v) / f"{name}.csv", delimiter=",", names=True)
                rows = rows[(rows["tow"] >= flex.TOW + 5) & (rows["tow"] < flex.TOW + flex.SECONDS - 0.5)]
                runs[run] = {"t": np.round(rows["tow"] - flex.TOW, 3).tolist(), "R": world(rows), "off": np.round(flex.study.compare.difference(rows, truth)[0], 3).tolist()}
            path = truth[::4]
            flights.append({"vehicle": v, "runs": runs, "flight": {"t": np.round(path["tow"] - flex.TOW, 3).tolist(), "R": world(path)}})
        p95 = {run: float(np.percentile(np.concatenate([f["runs"][run]["off"] for f in flights]), 95)) for run in RUNS}
        own = [{run: float(np.percentile(f["runs"][run]["off"], 95)) for run in RUNS} for f in flights]
        k = min(range(COUNT), key=lambda i: sum(abs(math.log(own[i][run] / p95[run])) for run in RUNS))
        data = {**flights[k], "p95": p95, "own": own[k], "level": LEVEL, "places": flex.PLACES, "moment": moment(Path(tmp) / str(flights[k]["vehicle"]), flights[k]["vehicle"])}
    (out / "shake.json").write_text(json.dumps(data, separators=(",", ":")))
    print("vehicle", data["vehicle"], {r: round(x, 2) for r, x in p95.items()}, "own", {r: round(x, 2) for r, x in own[k].items()}, "moment at", data["moment"]["t"])


if __name__ == "__main__":
    main()
