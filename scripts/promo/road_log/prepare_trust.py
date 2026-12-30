#!/usr/bin/env python3
"""Build the data of trust.html: what a robot is told while RTK says FIX, by demo5 and by libgnss++.

    prepare_trust.py --why <work>/why --reference reference.csv --robot robot.pos \\
        --demo5 septentrio.pos trimble.pos f9p.pos --signals signals.json \\
        --steps step0.pos ... step4.pos --models models --out <work>/trust

Run prepare_why.py first: the map, the photo and the models are taken from its folder.
FieldNav log 12-04-19. robot.pos is `gnss solve --preset robot`; the demo5 files are rnx2rtkp
of RTKLIB EX 2.5.1 with the urban configurations it ships (-p 2, out-timeform=tow).
The steps are the FIX rate built up, each with the options of the one before (docs/rtk_robot_preset.md):
`--preset low-cost`; the slip test on the common motion; the position carried over (time update,
coast, phase gate, ambiguity noise, no prefit restart); the third band, shared reference and C/N0
mask; `--preset robot`, which adds the satellites left out and the rules for a FIX.
signals.json has one row per carrier signal at SECOND: satellite, band, distance in metres of the phase
change since the second before from the Doppler prediction, and from the common motion of all
signals (the residuals inside RTKProcessor::detectPhaseMotionSlips()).
"""

import argparse
import csv
import json
import math
from pathlib import Path

import city_models
import numpy as np

SPAN, SECOND, WRONG_M = (103040, 103066), 103055, 0.5


def solution(path, fix, column):
    with open(path) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith("%")]
    return {round(float(r[1])): (float(r[column]), float(r[column + 1]), r[column + 3] == fix) for r in rows}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("why", "reference", "robot", "signals", "models", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    ap.add_argument("--demo5", type=Path, nargs=3, required=True)
    ap.add_argument("--steps", type=Path, nargs=5, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    why = json.loads((a.why / "data.json").read_text())
    with open(a.reference, newline="") as f:
        ref = np.array([[float(r[i]) for i in (0, 2, 3)] for r in list(csv.reader(f))[1:]])
    whole = ref[abs(ref[:, 0] - ref[:, 0].round()) < 0.001]
    lat0, lon0 = ((whole[:, i].min() + whole[:, i].max()) / 2 for i in (1, 2))
    kn, ke = 111320.0, 111320.0 * math.cos(math.radians(lat0))
    errors, totals = [], []
    for path, fix, column in [*((p, "1", 2) for p in a.demo5), (a.robot, "4", 5)]:
        found = solution(path, fix, column)
        off = {t: [(lon - np.interp(t, ref[:, 0], ref[:, 2])) * ke, (lat - np.interp(t, ref[:, 0], ref[:, 1])) * kn, int(ok)]
               for t, (lat, lon, ok) in found.items()}
        size = [math.hypot(*v[:2]) for v in off.values() if v[2]]
        totals.append({"share": len(size) / why["epochs"], "wrong": sum(e > WRONG_M for e in size), "max_m": max(size)})
        errors.append([[round(v, 3) for v in off[t]] for t in range(SPAN[0], SPAN[1] + 1)])
    path = ref[(ref[:, 0] >= SPAN[0]) & (ref[:, 0] <= SPAN[1])]
    path = [[round(t, 2), (lon - lon0) * ke, (lat - lat0) * kn] for t, lat, lon in path]
    level = why["models"]["level"]
    height = city_models.ground(a.models, why["models"]["origin"], [p[1:] for p in path])
    path = [[t, round(x, 3), round(y, 3), round(float(np.median(height)) - level, 2)] for t, x, y in path]
    steps = [sum(v[2] for v in solution(p, "4", 5).values()) / why["epochs"] for p in a.steps]
    data = {"span": SPAN, "steps": steps, "second": SECOND, "path": path, "errors": errors, "totals": totals,
            "signals": json.loads(a.signals.read_text())}
    (a.out / "data.json").write_text(json.dumps(data))
    print(totals, steps, "ground", np.ptp(height), len(path), "positions")


if __name__ == "__main__":
    main()
