#!/usr/bin/env python3
"""A plain vehicle localizer that plays the customer's software in the sample report.

Extended Kalman filter over east, north, heading and gyro bias, driven by wheel
speed and yaw rate and corrected by the GNSS positions of an RTK receiver, with
an outlier gate. It is a textbook filter with round-number settings chosen
before its first run; no fault is injected and it is not tuned on the
reference. It is not part of libgnss++.

    example_localizer.py --gnss gnss.pos --imu imu.csv --out localizer.csv
"""

import argparse
import csv
import math

import numpy as np

SIGMA = {4: 0.1, 3: 0.5}      # GNSS position sigma by status: FIX, FLOAT
SIGMA_OTHER = 3.0             # any other status
GATE = 13.8                   # chi-square, 2 degrees of freedom, 99.9 %
SPEED_SIGMA, GYRO_SIGMA, BIAS_WALK = 0.2, 0.01, 1e-5


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gnss", required=True)
    ap.add_argument("--imu", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--recover-after", type=float, default=0, metavar="S",
                    help="go back to the GNSS position once FIX has been rejected for S seconds without a break (default: never)")
    a = ap.parse_args()
    gnss = [(float(f[1]), float(f[5]), float(f[6]), int(f[8])) for f in
            (x.split() for x in open(a.gnss) if x[0] != "%")]
    rows = list(csv.reader(open(a.imu)))[1:]
    # Sensor axes are forward-right-down: +Z rate turns the heading clockwise.
    imu = [(float(r[0]), float(r[7]), float(r[8])) for r in rows]
    lat0, lon0 = gnss[0][1], gnss[0][2]
    n = math.radians(1) * 6378137 * 0.9975
    e = math.radians(1) * 6378137 * math.cos(math.radians(lat0)) * 1.0011
    x = P = None
    anchor, i, rejected, used, since, recovered = None, 0, 0, 0, None, 0
    H = np.eye(2, 4)
    with open(a.out, "w", newline="") as handle:
        w = csv.writer(handle)
        w.writerow(["gps_tow", "lat_deg", "lon_deg"])
        prev = imu[0][0]
        for t, rate, speed in imu:
            dt, prev = t - prev, t
            if x is not None and dt > 0:
                h = x[2] + 0.5 * (rate - x[3]) * dt
                s, c = math.sin(h), math.cos(h)
                x += np.array([speed * s * dt, speed * c * dt, (rate - x[3]) * dt, 0])
                F = np.eye(4)
                F[0, 2], F[1, 2], F[2, 3] = speed * c * dt, -speed * s * dt, -dt
                g = np.array([s, c, 0, 0]) * SPEED_SIGMA * (speed > 0)
                P = F @ P @ F.T + np.outer(g, g) * dt + np.diag([1e-6, 1e-6, GYRO_SIGMA ** 2 * dt, BIAS_WALK ** 2 * dt])
            while i < len(gnss) and gnss[i][0] <= t:
                _, la, lo, status = gnss[i]
                i += 1
                z = np.array([(lo - lon0) * e, (la - lat0) * n])
                if x is None:
                    # Heading from the first 5 m between FIX positions.
                    if status == 4:
                        anchor = z if anchor is None else anchor
                        d = z - anchor
                        if np.hypot(*d) > 5:
                            x = np.array([*z, math.atan2(d[0], d[1]), 0.0])
                            P = np.diag([0.01, 0.01, 0.03, 1e-4])
                    continue
                R = np.eye(2) * SIGMA.get(status, SIGMA_OTHER) ** 2
                v = z - x[:2]
                S = P[:2, :2] + R
                if v @ np.linalg.solve(S, v) > GATE:
                    rejected += 1
                    since = (since if since is not None else gnss[i - 1][0]) if status == 4 else None
                    if not (a.recover_after and since is not None and gnss[i - 1][0] - since >= a.recover_after):
                        continue
                    P[:2, :] = P[:, :2] = 0
                    P[0, 0] = P[1, 1] = 100.0
                    P[2, 2] += 0.1
                    S = P[:2, :2] + R
                    recovered += 1
                since = None
                used += 1
                K = P @ H.T @ np.linalg.inv(S)
                x = x + K @ v
                P = (np.eye(4) - K @ H) @ P
            if x is not None:
                w.writerow([f"{t:.3f}", f"{lat0 + x[1] / n:.9f}", f"{lon0 + x[0] / e:.9f}"])
    print(f"GNSS updates used {used}, rejected {rejected}, recoveries {recovered}")


if __name__ == "__main__":
    main()
