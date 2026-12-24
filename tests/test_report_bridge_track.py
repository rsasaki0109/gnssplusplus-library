#!/usr/bin/env python3
"""bridge_track.py on simulated robots, against their true path."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
LAT0, LON0 = 22.3, 114.15
M = math.radians(1) * 6378137


def simulate(folder, motion, seconds=300, right=0.0):
    """20 Hz wheel and gyro, 1 Hz fixes graded A for 15 s out of every 60, the antenna
    `right` metres off the middle. Returns the true path of the antenna."""
    e = n = h = 0.0
    truth, imu = {}, []
    for k in range(seconds * 20 + 1):
        t = k / 20
        speed, rate = motion(t)
        h += rate / 20
        e += speed * math.sin(h) / 20
        n += speed * math.cos(h) / 20
        imu.append([f"{t:.2f}", 0, 0, 0, 0, 0, 0, f"{rate + 0.002:.6f}", f"{speed:.4f}"])
        if k % 20 == 0:
            truth[k // 20] = (e + right * math.cos(h), n - right * math.sin(h))
    with open(folder / "imu.csv", "w", newline="") as f:
        csv.writer(f).writerows([["header"], *imu])
    with open(folder / "graded.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["gps_tow", "lat_deg", "lon_deg", "grade"])
        for t, (x, y) in truth.items():
            good = t % 60 < 15
            w.writerow([f"{t:.1f}", *((f"{LAT0 + y / (M * 0.9975):.9f}",
                                       f"{LON0 + x / (M * math.cos(math.radians(LAT0)) * 1.0011):.9f}") if good else ("", "")),
                        "A" if good else "C"])
    return truth


class BridgeTrackTest(unittest.TestCase):
    def check(self, motion, limit=1.0, **options):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            truth = simulate(folder, motion, **options)
            run = subprocess.run([sys.executable, str(ROOT / "scripts/report/bridge_track.py"), "--graded", str(folder / "graded.csv"),
                                  "--imu", str(folder / "imu.csv"), "--out", str(folder / "out.csv")], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            rows = list(csv.DictReader(open(folder / "out.csv")))
        bridged = [r for r in rows if r["grade"] == "D"]
        self.assertGreater(len(bridged), 150)
        for r in bridged:
            x, y = truth[round(float(r["gps_tow"]))]
            dx = (float(r["lon_deg"]) - LON0) * M * math.cos(math.radians(LAT0)) * 1.0011 - x
            dy = (float(r["lat_deg"]) - LAT0) * M * 0.9975 - y
            self.assertLess(math.hypot(dx, dy), limit, r)

    def test_forward(self):
        self.check(lambda t: (1.0, 0.1 * math.sin(t / 7)))

    def test_turns_on_the_spot_during_the_first_metres(self):
        # 2 m ahead, 126 degrees standing, then on: the chord to 5 m is no heading.
        self.check(lambda t: (1.0, 0) if t < 2 else (0, 0.55) if t < 6 else (1.0, 0.1 * math.sin(t / 7)))

    def test_starts_in_reverse(self):
        self.check(lambda t: (-1.0 if t < 12 else 1.0, 0.1 * math.sin(t / 7)))

    def test_antenna_beside_the_middle(self):
        # Turning on the spot swings the antenna; 0.1 m needs the offset and the bias from standing.
        self.check(lambda t: (0, 0) if t % 30 < 5 else (0, 0.5) if t % 30 < 9 else (1.0, 0.1 * math.sin(t / 7)),
                   limit=0.1, right=0.5)


if __name__ == "__main__":
    unittest.main()
