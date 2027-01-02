#!/usr/bin/env python3
"""Does `gnss multi-antenna` warn of a sound IMU in a real car? Needs scipy and the PPC-Dataset.

    python3 scripts/analysis/study_imu_misfit_car.py <PPC-Dataset>
    python3 scripts/analysis/study_imu_misfit_car.py <PPC-Dataset> --canyon

There is no recording with three antennas or more and an IMU at hand. So four simulated antennas (1.0 m by 0.8 m) move as the reference
of the real car says, and the IMU is the recorded one. Every part is 180 s long and begins at rest. Also with a turn that is not there,
3 deg/s back and forth about the forward axis from 10 s on. --canyon: streets 20 m wide between walls of 30 m.
The first five parts of every drive served to choose the rule of the warning; --later takes those after them, which did not.
Prints of how many parts the program warned, and the 95th percentile of the angle error in the median part.
"""

import argparse
import math
import random
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

sys.path.insert(0, str(Path(__file__).resolve().parent))
import study_antenna_phase_map as study  # noqa: E402

SECONDS = 180
PLACES = [[0.5, 0.4, 0], [0.5, -0.4, 0], [-0.5, -0.4, 0], [-0.5, 0.4, 0]]
HEADER = "GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)"


def write_imu(path: Path, rows: np.ndarray) -> None:
    np.savetxt(path, rows, fmt="%.4f,%d" + ",%.6f" * 6, header=HEADER, comments="")


def cut(source: Path, out: Path, later: bool = False) -> None:
    """The first five parts of a run, or those after them."""
    ref, imu = (np.genfromtxt(source / name, delimiter=",", skip_header=1) for name in ("reference.csv", "imu.csv"))
    speed, rows = np.linalg.norm(ref[:, 11:14], axis=1), 5 * SECONDS
    starts, i = [], 0
    while i + rows < len(ref) and (later or len(starts) < 5):
        good = (speed[i:i + 15] < 0.03).all() and speed[i:i + rows].max() > 5
        starts += [i] if good else []
        i += rows if good else 5
    for start in starts[5:] if later else starts:
        part = ref[start:start + rows + 1]
        when = part[:, 0] - part[0, 0]
        if not np.allclose(np.diff(when), 0.2, atol=0.01):
            continue
        folder = out / f"{source.parent.name}{source.name}_{start}"
        folder.mkdir()
        lat, lon = np.radians(part[0, 2:4])
        enu = np.array([[-math.sin(lon), math.cos(lon), 0], [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
                        [math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)]])
        turns = Rotation.from_euler("ZYX", np.column_stack([90 - part[:, 10], -part[:, 9], part[:, 8]]), degrees=True)
        fine = np.arange(0, when[-1], 0.01)
        body = enu.T @ RotationSpline(when, turns)(fine).as_matrix()  # forward, left, up
        path = CubicSpline(when, part[:, 5:8])(fine)
        for k, place in enumerate(PLACES):
            np.savetxt(folder / f"ant{k}.csv", np.column_stack([fine, path + body @ np.array(place), body[:, :, 2]]), fmt="%.4f" + ",%.5f" * 3 + ",%.7f" * 3)
        np.savetxt(folder / "truth.csv", part[:, [0, 8, 9, 10]], delimiter=",", header="tow,roll_deg,pitch_deg,heading_deg", comments="", fmt="%.4f")
        mine = imu[(imu[:, 0] >= part[0, 0] - 0.005) & (imu[:, 0] <= part[-1, 0])]
        write_imu(folder / "imu.csv", mine)
        since = mine[:, 0] - mine[0, 0]
        mine[:, 5] += 3 * np.sin(1.5 * since) * (since > 10)
        write_imu(folder / "false turns.csv", mine)
        (folder / "sky.nav").write_bytes((source / "base.nav").read_bytes())


def receive(folder: Path, k: int, canyon: bool) -> None:
    spot = random.Random(f"{folder.name}{k}")
    tow, week = np.genfromtxt(folder / "imu.csv", delimiter=",", skip_header=1, max_rows=1)[:2]
    study.run(folder, "signal-sim", "--nav", "sky.nav", "--motion", f"ant{k}.csv", "--gps-week", int(week), "--tow", round(float(tow), 1),
              "--duration", SECONDS - 1, "--elevation-mask-deg", 10, "--antenna-edge-loss", 6,
              "--body-reflector", f"{spot.uniform(0.03, 0.1):.4f},{16 + spot.uniform(-2, 2):.1f}", "--seed", spot.randrange(10**6),
              "--obs-interval", 0.2, "--obs-out", f"{k}.obs", "--quiet", *(["--urban-canyon", 20, 30, 45] if canyon else []))


def solve(folder: Path, imu: str | None) -> tuple[bool, float]:
    out = f"out {imu}.csv"
    antennas = [x for k, place in enumerate(PLACES) for x in ("--obs", f"{k}.obs", "--antenna", ",".join(map(str, place)))]
    said = study.run(folder, "multi-antenna", "--nav", "sky.nav", "--out", out, "--quiet", *antennas, *(["--imu", imu] if imu else []))
    truth, rows = (np.genfromtxt(folder / name, delimiter=",", names=True) for name in ("truth.csv", out))
    angle = study.compare.difference(rows[rows["tow"] >= truth["tow"][0] + 5], truth)[0]
    return "IMU does not fit" in said, float(np.percentile(angle, 95))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--canyon", action="store_true")
    parser.add_argument("--later", action="store_true")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(lambda run: cut(run, Path(tmp), args.later), sorted(args.dataset.glob("*/run*"))))
        folders = sorted(Path(tmp).iterdir())
        list(pool.map(lambda job: receive(*job, args.canyon), [(f, k) for f in folders for k in range(4)]))
        for name, imu in (("antennas alone", None), ("real IMU", "imu.csv"), ("with false turns", "false turns.csv")):
            results = list(pool.map(lambda f: solve(f, imu), folders))
            print(f"{name:18} warned of {sum(r[0] for r in results):2d} of {len(results)}, error {np.median([r[1] for r in results]):.2f} deg")


if __name__ == "__main__":
    main()
