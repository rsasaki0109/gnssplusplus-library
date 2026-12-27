#!/usr/bin/env python3
"""Turn a FieldNav imu_odometer file into the imu.csv that bridge_track.py reads.

The file has Unix stamps from the robot's own clock, a gyro in deg/s with z up
and the wheel speed. The clock offset to GPS time comes from comparing the wheel
speed with the speed of the solved track, so no reference is involved.

    fieldnav_imu.py --imu-odometer imu_odometer_GNSSpos.txt --pos track.pos --out imu.csv
"""

import argparse
import csv
import math

import numpy as np

RATE_HZ = 20
WEEK = 604800
UNIX_TO_GPS = 315964800 - 18  # leap seconds since 2017


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--imu-odometer", required=True)
    ap.add_argument("--pos", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    raw = np.loadtxt(a.imu_odometer, usecols=(0, 1, 2, 3, 4, 5, 6, 7), comments="#")
    raw = raw[np.concatenate([[True], np.diff(raw[:, 0]) > 0])]
    # Average to 20 Hz.
    cell = np.floor(raw[:, 0] * RATE_HZ).astype(np.int64)
    first = np.flatnonzero(np.concatenate([[True], np.diff(cell) > 0]))
    size = np.diff(np.append(first, len(raw)))
    t0 = math.floor(raw[0, 0])
    x = np.add.reduceat(np.column_stack([raw[:, 0] - t0, raw[:, 1:]]), first) / size[:, None]

    pos = np.array([[float(v) for v in line.split()[:9]] for line in open(a.pos) if line[0] != "%"])
    # Speed of consecutive FIX epochs, at their middle.
    ok = (pos[1:, 8] == 4) & (pos[:-1, 8] == 4) & (np.diff(pos[:, 1]) < 1.5)
    dt = np.diff(pos[:, 1])[ok]
    speed = np.linalg.norm(np.diff(pos[:, 2:5], axis=0)[ok], axis=1) / dt
    mid = (pos[1:, 1] + pos[:-1, 1])[ok] / 2
    # The robot's clock may be hours off, by a time zone: whole hours first, then the rest.
    path = np.concatenate([[0], np.cumsum(np.abs(x[1:, 7]) * np.minimum(np.diff(x[:, 0]), 0.5))])

    def misfit(shift):
        lo, hi = mid - dt / 2 - shift, mid + dt / 2 - shift
        inside = (lo > x[0, 0]) & (hi < x[-1, 0])
        if inside.sum() < 100:
            return math.inf
        wheel = (np.interp(hi, x[:, 0], path) - np.interp(lo, x[:, 0], path))[inside] / dt[inside]
        return float(np.mean(np.abs(wheel - speed[inside])))

    base = (t0 - UNIX_TO_GPS) % WEEK
    shifts = [base + 3600 * h + s for h in range(-14, 15) for s in np.arange(-30, 30.1, 0.5)]
    best = min(shifts, key=misfit)
    for width, step in ((0.6, 0.05), (0.06, 0.005)):
        best = min(np.arange(best - width, best + width + 1e-9, step), key=misfit)
    print(f"clock offset {best - base:.3f} s, wheel against track speed {misfit(best):.3f} m/s on {len(mid)} intervals")

    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["GPS TOW (s)", "GPS Week", "Acceleration X (m/s^2)", "Acceleration Y (m/s^2)", "Acceleration Z (m/s^2)",
                    "Angular rate X (rad/s)", "Angular rate Y (rad/s)", "Angular rate Z (rad/s)", "Wheel velocity (m/s)"])
        for r in x:
            # The z axis is up here and down in imu.csv.
            rate = np.radians([r[1], -r[2], -r[3]])
            w.writerow([f"{r[0] + best:.4f}", int(pos[0, 0]), *(f"{v:.5f}" for v in (r[4], -r[5], -r[6])),
                        *(f"{v:.7f}" for v in rate), f"{r[7]:.4f}"])


if __name__ == "__main__":
    main()
