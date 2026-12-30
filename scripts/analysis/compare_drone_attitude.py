#!/usr/bin/env python3
"""Compare attitude methods on the same simulated drone flights.

For every condition and seed: a flight (simulate_drone_flight.py), one receiver
per antenna (`gnss signal-sim --obs-out`), then `gnss multi-antenna` as

    antennas+imu   all antennas at once, with the IMU
    antennas       all antennas at once, every epoch on its own
    pairs          pairs of antennas fixed one by one, then RANSAC and Wahba
    2 antennas+imu the two antennas farthest apart, with the IMU
    1 antenna+imu  Doppler velocity and IMU, started at the true heading

    compare_drone_attitude.py --bin build/apps --nav nav.rnx --work out/ --seeds 101-110
"""
from __future__ import annotations

import argparse
import json
import random
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
START_S = 5.0  # scored from here on: take-off is at 3 s
WRONG_DEG = 10.0
METHODS = ("antennas+imu", "antennas", "pairs", "2 antennas+imu", "1 antenna+imu")
# shape, seconds, agility, reflection loss (dB), elevation mask (deg)
CONDITIONS = {
    "open sky": ("quad", 60, 1.0, 16, 10),
    "open sky, aggressive": ("quad", 60, 2.0, 16, 10),
    "open sky, hovering": ("quad", 180, 0.15, 16, 10),
    "strong reflections": ("quad", 60, 2.0, 10, 10),
    "5 satellites": ("quad", 60, 2.0, 16, 32),
    "4 satellites": ("quad", 60, 2.0, 16, 38),
    "small frame (0.2 m)": ("mini", 60, 1.0, 16, 10),
    "6 antennas": ("hexa", 60, 1.0, 16, 10),
}


def rotation(roll, pitch, heading):
    """Body (forward, right, down) to north, east, down; angles in degrees."""
    r, p, y = np.radians([roll, pitch, heading])
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]]).transpose(2, 0, 1)


def difference(a: np.ndarray, t: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Angle, tilt and heading error (deg) of the rows `a` against the truth `t`, which has a row at each of their times."""
    i = np.rint((a["tow"] - t["tow"][0]) / (t["tow"][1] - t["tow"][0])).astype(int)
    est = rotation(a["roll_deg"], a["pitch_deg"], a["heading_deg"])
    ref = rotation(t["roll_deg"][i], t["pitch_deg"][i], t["heading_deg"][i])
    e = est @ ref.transpose(0, 2, 1)
    vee = np.stack([e[:, 2, 1] - e[:, 1, 2], e[:, 0, 2] - e[:, 2, 0], e[:, 1, 0] - e[:, 0, 1]], 1) / 2
    length = np.linalg.norm(vee, axis=1)
    angle = np.arctan2(length, (np.trace(e, axis1=1, axis2=2) - 1) / 2)
    vector = np.degrees(vee * (angle / np.maximum(length, 1e-12))[:, None])
    return np.degrees(angle), np.hypot(vector[:, 0], vector[:, 1]), np.abs(vector[:, 2])


def errors(estimate: Path, truth: Path) -> dict:
    """Angle, tilt and heading error (deg) at every epoch, and the share of epochs."""
    a = np.atleast_1d(np.genfromtxt(estimate, delimiter=",", names=True))
    t = np.genfromtxt(truth, delimiter=",", names=True)
    begin = t["tow"][0] + START_S
    epochs = int(round((t["tow"][-1] - begin) * 10))
    a = a[(a["tow"] >= begin) & (a["tow"] < begin + epochs / 10 - 1e-6)] if a.size else a
    if not a.size:
        return {"epochs": epochs, "angle": [], "tilt": [], "heading": []}
    angle, tilt, heading = difference(a, t)
    return {"epochs": epochs, "angle": angle.tolist(), "tilt": tilt.tolist(), "heading": heading.tolist()}


def receive(args, out: Path, info: dict, k: int, seed: int, loss: float, mask: float) -> Path:
    """What the receiver at antenna k of the flight in `out` measures, as RINEX."""
    # Every antenna stands on its own spot of the frame, with its own reflection.
    spot = random.Random(100 * seed + k)
    command = [args.bin / "gnss_signal_sim", "--nav", args.nav, "--motion", out / f"ant{k}.csv", "--gps-week", info["week"],
               "--tow", info["tow"], "--duration", info["seconds"], "--elevation-mask-deg", mask, "--antenna-edge-loss", 6,
               "--body-reflector", f"{spot.uniform(0.03, 0.10):.4f},{loss + spot.uniform(-2, 2):.1f}",
               "--seed", 10 * seed + k, "--obs-out", out / f"{k}.obs", "--quiet"]
    subprocess.run([str(c) for c in command], check=True, stdout=subprocess.DEVNULL)
    return out / f"{k}.obs"


def fly(job) -> dict:
    condition, seed, args = job
    shape, seconds, agility, loss, mask = CONDITIONS[condition]
    out = args.work / f"{condition.replace(' ', '_').replace(',', '').strip()}_{seed}"
    run = lambda *cmd: subprocess.run([str(c) for c in cmd], check=True, stdout=subprocess.DEVNULL)
    run(sys.executable, HERE / "simulate_drone_flight.py", "--out", out, "--shape", shape, "--seconds", seconds,
        "--agility", agility, "--seed", seed)
    info = json.loads((out / "flight.json").read_text())
    places = info["antennas_m"]
    antennas = []
    for k, place in enumerate(places):
        obs = receive(args, out, info, k, seed, loss, mask)
        antennas.append(["--obs", obs, "--antenna", ",".join(map(str, place))])
    far = max(((a, b) for a in range(len(places)) for b in range(a)),
              key=lambda ab: np.linalg.norm(np.subtract(places[ab[0]], places[ab[1]])))
    heading = np.genfromtxt(out / "truth.csv", delimiter=",", names=True)["heading_deg"][0]
    every = [x for a in antennas for x in a]
    imu = ["--imu", out / "imu.csv"]
    options = {"antennas+imu": every + imu, "antennas": every, "pairs": every + ["--method", "baselines"],
               "2 antennas+imu": antennas[far[1]] + antennas[far[0]] + imu,
               "1 antenna+imu": antennas[0] + imu + ["--initial-heading", heading]}
    row = {"condition": condition, "seed": seed}
    for method in METHODS:
        csv = out / f"{method.replace(' ', '_')}.csv"
        run(args.bin / "gnss_multi_antenna", "--nav", args.nav, *options[method], "--out", csv, "--quiet")
        row[method] = errors(csv, out / "truth.csv")
    return row


def table(rows: list[dict]) -> str:
    lines = ["| Condition | Method | Epochs with attitude | Tilt p50 / p95 | Heading p50 / p95 | Angle p95 | Off by > 10° |",
             "|---|---|---|---|---|---|---|"]
    for condition in CONDITIONS:
        mine = [r for r in rows if r["condition"] == condition]
        for method in METHODS if mine else ():
            data = {k: np.concatenate([np.asarray(r[method][k], float) for r in mine]) for k in ("angle", "tilt", "heading")}
            have, epochs = len(data["angle"]), sum(r[method]["epochs"] for r in mine)
            q = lambda k, p: f"{np.percentile(data[k], p):.2f}°" if have else "–"
            lines.append(f"| {condition} | {method} | {100 * have / epochs:.1f} % | {q('tilt', 50)} / {q('tilt', 95)} | "
                         f"{q('heading', 50)} / {q('heading', 95)} | {q('angle', 95)} | {int((data['angle'] > WRONG_DEG).sum())} |")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", type=Path, required=True, help="directory of gnss_signal_sim and gnss_multi_antenna")
    ap.add_argument("--nav", type=Path, required=True)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--seeds", default="101-110", help="first-last")
    ap.add_argument("--conditions", nargs="*", choices=list(CONDITIONS), default=list(CONDITIONS))
    ap.add_argument("--jobs", type=int, default=2)
    args = ap.parse_args()
    first, last = map(int, args.seeds.split("-"))
    args.work.mkdir(parents=True, exist_ok=True)
    jobs = [(c, s, args) for c in args.conditions for s in range(first, last + 1)]
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(fly, jobs))
    (args.work / "errors.json").write_text(json.dumps(rows))
    print(table(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
