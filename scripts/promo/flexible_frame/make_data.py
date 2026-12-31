#!/usr/bin/env python3
"""Data of the film about arms that bend and phase centres that wander: python3 make_data.py OUT_DIR

Twelve simulated vehicles and flights as in scripts/analysis/study_flexible_frame.py, but without reflections off the vehicle,
so that what is seen comes from the frame and the antennas alone. Writes frame.json: the 95 % errors of all, and the flight of
the vehicle that is nearest to them, with its attitude computed in every case. Needs the built tools; some 2 minutes.
"""
import json
import math
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "analysis"))
import study_flexible_frame as flex  # noqa: E402

VEHICLES, AGILITY = range(1, 13), 2.0
CASES = {"straight": ("", 0), "one": ("one arm", 20), "all": ("all arms", 20), "centres": ("centres", 8)}  # mm
NED = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])  # and back
FRD = np.diag([1, -1, -1])


def world(rows) -> list:
    """Vehicle (forward, left, up) to east, north, up, row by row."""
    return np.round(NED @ flex.study.compare.rotation(rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"]) @ FRD, 5).reshape(-1, 9).tolist()


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    study, seconds = flex.study, flex.SECONDS
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:

        def fly(v: int) -> dict:
            folders = Path(tmp) / f"{v}map", Path(tmp) / f"{v}"
            parts = []
            for folder, seed, length, tow, agility in ((folders[0], 1000 + v, flex.MAP_SECONDS, flex.TOW - 3600, 1.0), (folders[1], v, seconds, flex.TOW, AGILITY)):
                for k in range(4):
                    study.receive(folder, v, seed, k, length, tow, True, "gps")
                    (folder / f"{k}_clean.obs").rename(folder / f"{k}.obs")
                load, turns = flex.loads(folder)
                towards = flex.directions(folder)
                parts.append((folder, load, [flex.Receiver(folder, k, towards, turns) for k in range(4)]))
            truth = np.genfromtxt(folders[1] / "truth.csv", delimiter=",", names=True)
            runs, p95 = {}, {}
            for name, (what, mm) in CASES.items():
                for folder, load, receivers in parts[0 if name == "centres" else 1:]:
                    for k, r in enumerate(receivers):
                        if what in flex.WHICH_ARMS:
                            extra = -1e-3 * mm * flex.WHICH_ARMS[what][k] * load[r.row, k] * r.direction[:, 2]
                        else:
                            extra = 1e-3 * mm * flex.cubic(r.direction) @ flex.wandering(v, k)
                        r.write(folder / f"{name}{k}.obs", extra)
                antennas = [x for k, p in enumerate(flex.PLACES) for x in ("--obs", f"{name}{k}.obs", "--antenna", ",".join(map(str, p)))]
                solve = lambda folder, file, *more: study.run(folder, "multi-antenna", "--nav", "sky.nav", "--out", file, "--quiet", *antennas, *more)  # noqa: B023,E731
                more = {name: []}
                if name == "centres":
                    solve(folders[0], "map.csv", "--imu", "imu.csv", "--antenna-map-out", folders[1] / "found.map")
                    more["mapped"] = ["--antenna-map", "found.map"]
                for run, options in more.items():
                    solve(folders[1], f"{run}.csv", *options)
                    rows = np.genfromtxt(folders[1] / f"{run}.csv", delimiter=",", names=True)
                    rows = rows[(rows["tow"] >= flex.TOW + 5) & (rows["tow"] < flex.TOW + seconds - 0.5)]
                    angle = study.compare.difference(rows, truth)[0]
                    runs[run] = {"t": np.round(rows["tow"] - flex.TOW, 3).tolist(), "R": world(rows), "off": np.round(angle, 3).tolist()}
                    p95[run] = float(np.percentile(angle, 95))
            path = truth[::4]
            return {"vehicle": v, "p95": p95, "runs": runs, "wander": [flex.wandering(v, k).tolist() for k in range(4)],
                    "sats": [(NED @ d).tolist() for d in flex.directions(folders[1]).values()],
                    "flight": {"t": np.round(path["tow"] - flex.TOW, 3).tolist(), "R": world(path), "load": np.round(parts[1][1][::4], 4).tolist()}}

        for v in VEHICLES:  # it changes sys.argv for a moment: one after the other
            study.fly(Path(tmp) / f"{v}map", 1000 + v, flex.PLACES, flex.MAP_SECONDS, 1.0, flex.TOW - 3600)
            study.fly(Path(tmp) / f"{v}", v, flex.PLACES, seconds, AGILITY, flex.TOW)
        flights = list(pool.map(fly, VEHICLES))
    every = {run: float(np.percentile(np.concatenate([f["runs"][run]["off"] for f in flights]), 95)) for run in flights[0]["runs"]}
    chosen = min(flights, key=lambda f: sum(abs(math.log(f["p95"][run] / every[run])) for run in every))
    (out / "frame.json").write_text(json.dumps({**chosen, "own": chosen["p95"], "p95": every, "places": flex.PLACES, "mm": {k: c[1] for k, c in CASES.items()}},
                                               separators=(",", ":")))
    print("vehicle", chosen["vehicle"], {k: round(x, 2) for k, x in every.items()}, "own", {k: round(x, 2) for k, x in chosen["p95"].items()})


if __name__ == "__main__":
    main()
