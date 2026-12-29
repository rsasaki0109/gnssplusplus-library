#!/usr/bin/env python3
"""Make drone.json for film.js: python3 prepare.py --radio FLIGHT --nav-obs vis.csv --hold 14 --output DIR/drone.json

FLIGHT is a simulated flight as for ../render_drone_attitude.py, --nav-obs the CSV of `gnss visibility`.
At --hold seconds this also finds the attitudes that fit the measured double differences of the first 2, 3, ... satellites:
least-squares answers with RMS below --fit-mm, more than 4 degrees from each other, not upside down.  With two satellites they
form unbroken curves and the list only samples them.  The count is made here, not by `gnss multi-antenna`; antennas.html counts the same way.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

PROMO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PROMO), str(PROMO.parent / "analysis")]

import render_attitude_opening as opening  # noqa: E402
import render_drone_attitude as rda  # noqa: E402

APART_DEG, STARTS, REFINED = 4.0, 60000, 12000


def rotations(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q.T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                     2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                     2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)


def turns(v: np.ndarray) -> np.ndarray:
    a = np.linalg.norm(v, axis=1, keepdims=True) + 1e-12
    return rotations(np.concatenate([np.cos(a / 2), np.sin(a / 2) * v / a], 1))


def candidates(flight: rda.Flight, hold: float, fit_mm: float) -> dict:
    i = flight.epoch(hold)
    t = float(flight.obs_t[i])
    ref, table = flight.phases(i, flight.rot[flight.index(t)])
    others = range(1, len(flight.places))
    names = [ref] + [s for s in flight.sats if s != ref and all((s, k) in table for k in others)]
    arms = flight.places[1:] - flight.places[0]

    def misfit(rot: np.ndarray, sats: list[str]) -> np.ndarray:
        u = np.array([flight.sats[s] - flight.sats[ref] for s in sats])
        measured = np.array([[table[s, k][0] for k in others] for s in sats])
        r = measured[None] + np.einsum("si,nij,kj->nsk", u, rot, arms) / rda.LAMBDA
        return (r - np.round(r)).reshape(len(rot), -1) * rda.LAMBDA * 1000

    q = np.random.default_rng(3).normal(size=(STARTS, 4))
    starts = rotations(q / np.linalg.norm(q, axis=1, keepdims=True))
    starts = starts[starts[:, 2, 2] > 0]
    found = {}
    for n in range(2, len(names) + 1):
        sats = names[1:n]
        rot = starts[np.argsort((misfit(starts, sats) ** 2).mean(1))[:REFINED]]
        for _ in range(25):
            r = misfit(rot, sats)
            slope = np.stack([(misfit(turns(np.tile(1e-4 * axis, (len(rot), 1))) @ rot, sats) - r) / 1e-4 for axis in np.eye(3)], 2)
            normal = np.einsum("nmi,nmj->nij", slope, slope) + np.eye(3)
            step = -np.linalg.solve(normal, np.einsum("nmi,nm->ni", slope, r)[..., None])[..., 0]
            size = np.linalg.norm(step, axis=1, keepdims=True)
            rot = turns(step * np.minimum(1, 0.1 / np.maximum(size, 1e-9))) @ rot
        rms = np.sqrt((misfit(rot, sats) ** 2).mean(1))
        good = (rms < fit_mm) & (rot[:, 2, 2] > 0) & ((size[:, 0] < 1e-4) | (n == 2))  # still sliding is not an answer
        rot = rot[good][np.argsort(rms[good])]
        kept = []
        while len(rot):
            kept.append(rot[0])
            angle = np.degrees(np.arccos(np.clip((np.einsum("nij,ij->n", rot, rot[0]) - 1) / 2, -1, 1)))
            rot = rot[angle > APART_DEG]
        found[n] = [k.round(4).tolist() for k in kept]
        print(n, "satellites:", len(kept), "samples of the curves" if n == 2 else "attitudes")
    return {"t": t, "names": names, "cand": found}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--radio", type=Path, required=True)
    parser.add_argument("--nav-obs", type=Path, required=True)
    parser.add_argument("--hold", type=float, default=14.0)
    parser.add_argument("--fit-mm", type=float, default=8.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    flight = rda.Flight(args.radio, opening.directions_of(args.nav_obs), True)
    truth = np.genfromtxt(args.radio / "truth.csv", delimiter=",", names=True)
    place = np.stack([truth["east_m"], truth["north_m"], truth["up_m"]], 1)
    begin, step = 3.0, 0.02
    times = np.arange(begin, 39.4, step)
    index = [flight.index(t) for t in times]
    solved = []
    for t, i in zip(times, index):
        miss = flight.miss("antennas", t)
        if miss is None:
            raise SystemExit(f"no attitude of the antennas at {t:.1f} s")
        solved.append(rda.turn(miss) @ flight.rot[i])
    args.output.write_text(json.dumps({
        "t0": begin, "dt": step, "pos": place[index].round(3).tolist(),
        "rot": flight.rot[index].round(4).reshape(-1, 9).tolist(), "est": np.round(solved, 4).reshape(-1, 9).tolist(),
        "places": flight.places.tolist(), "sats": {s: np.round(u, 4).tolist() for s, u in flight.sats.items()},
        "obs_t": flight.obs_t.round(2).tolist(), "state": [{s: sum(s in a for a in e) for s in flight.sats} for e in flight.obs],
        "cand": candidates(flight, args.hold, args.fit_mm),
        "p95": {"antennas": float(flight.arms["antennas"]["p95"]), "imu": float(flight.arms["antennas+imu"]["p95"])}}))


if __name__ == "__main__":
    main()
