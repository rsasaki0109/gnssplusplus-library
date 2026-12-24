#!/usr/bin/env python3
"""Turn a FoMo run folder into the imu.csv that bridge_track.py reads.

Uses vectornav.csv (gyro in rad/s, z up) and the forward speed of odom.csv, which
comes from the wheels. Both carry Unix time synchronised to GNSS by the recorder.

    fomo_imu.py --run red_2024-11-28-09-30 --out imu.csv
"""

import argparse
import csv
from pathlib import Path

import numpy as np

RATE_HZ = 20
WEEK = 604800
UNIX_TO_GPS = 315964800 - 18  # leap seconds since 2017


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    gyro = np.loadtxt(a.run / "vectornav.csv", delimiter=",", skiprows=1)
    wheel = np.loadtxt(a.run / "odom.csv", delimiter=",", skiprows=1, usecols=(0, 8))
    gyro = gyro[np.concatenate([[True], np.diff(gyro[:, 0]) > 0])]
    # Average to 20 Hz.
    start = int(gyro[0, 0])
    t = (gyro[:, 0] - start) * 1e-6
    cell = np.floor(t * RATE_HZ).astype(np.int64)
    first = np.flatnonzero(np.concatenate([[True], np.diff(cell) > 0]))
    size = np.diff(np.append(first, len(t)))
    x = np.add.reduceat(np.column_stack([t, gyro[:, 1:]]), first) / size[:, None]
    speed = np.interp(x[:, 0], (wheel[:, 0] - start) * 1e-6, wheel[:, 1])
    gps = start // 1000000 - UNIX_TO_GPS
    tow = gps % WEEK + start % 1000000 * 1e-6
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["GPS TOW (s)", "GPS Week", "Acceleration X (m/s^2)", "Acceleration Y (m/s^2)", "Acceleration Z (m/s^2)",
                    "Angular rate X (rad/s)", "Angular rate Y (rad/s)", "Angular rate Z (rad/s)", "Wheel velocity (m/s)"])
        for r, v in zip(x, speed):
            # The z axis is up here and down in imu.csv.
            w.writerow([f"{r[0] + tow:.4f}", gps // WEEK, *(f"{q:.5f}" for q in (r[4], -r[5], -r[6])),
                        *(f"{q:.7f}" for q in (r[1], -r[2], -r[3])), f"{v:.4f}"])


if __name__ == "__main__":
    main()
