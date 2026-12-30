#!/usr/bin/env python3
"""Data of the film about the places of the antennas: python3 make_data.py OUT_DIR (needs the built tools).

The flights are those of `gnss antenna-layout --size 0.5x0.4`; the shown errors are over all twelve. The film shows a part of
the one flight whose errors are nearest to these, the same part for every layout.
"""

import json
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import gnss_antenna_layout as layout  # noqa: E402

SHOTS = [("4 half size", False), ("4 corners", False), ("3 corners", False), ("2 diagonal", False), ("3 corners", True)]
SEEDS = list(range(1, 13))
layout.ALONE_EPOCH_S = 0.1  # every epoch of the receivers, for the film


def turn(rows) -> np.ndarray:
    """Forward-left-up to east-north-up."""
    r, p, y = (np.radians(rows[k]) for k in ("roll_deg", "pitch_deg", "heading_deg"))
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    ned = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                    [-sp, cp * sr, cp * cr]]).transpose(2, 0, 1)
    return np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]) @ ned @ np.diag([1.0, -1.0, -1.0])


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    study = layout.Study(layout.standard_layouts(0.5, 0.4, 4), "drone", 40.0, 2e-3)
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:
        work = Path(tmp)
        study.make_flights(SEEDS, work)
        list(pool.map(lambda j: study.receive(work / str(j[0]), *j), [(s, k) for s in SEEDS for k in range(len(study.places))]))
        jobs = [(shot, seed) for shot in SHOTS if shot != ("2 diagonal", False) for seed in SEEDS]
        solved = dict(zip(jobs, pool.map(lambda j: study.solve(work / str(j[1]), j[1], j[0][0], "open", j[0][1], None), jobs)))
        shots = list(dict.fromkeys(shot for shot, _ in jobs))
        pooled = {shot: layout.percentile95([solved[shot, s]["angle"] for s in SEEDS]) for shot in shots}
        own = {s: sum(abs(np.log(np.percentile(solved[shot, s]["angle"], 95) / pooled[shot])) for shot in shots) for s in SEEDS}
        seed = min(own, key=own.get)
        folder = work / str(seed)
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)[::4]
        zero = truth["tow"][0]
        data = {"seed": seed, "t": np.round(truth["tow"] - zero, 3).tolist(), "R": np.round(turn(truth), 5).reshape(-1, 9).tolist(), "shots": []}
        for name, imu in SHOTS:
            shot = {"name": name, "imu": imu, "places": study.layouts[name], "p95": None, "t": [], "R": []}
            if (name, imu) in pooled:
                tag = f"{list(study.layouts).index(name)}_open_{'imu' if imu else 'alone'}_None.csv"
                rows = np.genfromtxt(folder / tag, delimiter=",", names=True)
                shot.update(p95=pooled[name, imu], own_p95=float(np.percentile(solved[(name, imu), seed]["angle"], 95)),
                            t=np.round(rows["tow"] - zero, 3).tolist(), R=np.round(turn(rows), 5).reshape(-1, 9).tolist())
            data["shots"].append(shot)
    (out / "layout.json").write_text(json.dumps(data, separators=(",", ":")))
    print("flight", seed, [(s["name"], s["imu"], s["p95"] and round(s["p95"], 2), round(s.get("own_p95", 0), 2), len(s["t"])) for s in data["shots"]])


if __name__ == "__main__":
    main()
