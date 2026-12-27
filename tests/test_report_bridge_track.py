#!/usr/bin/env python3
"""bridge_track.py on simulated robots, against their true path."""

import csv
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
LAT0, LON0 = 22.3, 114.15
M = math.radians(1) * 6378137


def simulate(folder, motion, seconds=300, right=0.0, slip=lambda t: 0.0):
    """20 Hz wheel and gyro, 1 Hz fixes graded A for 15 s out of every 60, the antenna
    `right` metres off the middle; `slip` is the share of the wheel speed lost. Returns the true path of the antenna."""
    e = n = h = 0.0
    truth, imu = {}, []
    for k in range(seconds * 20 + 1):
        t = k / 20
        speed, rate = motion(t)
        h += rate / 20
        e += speed * (1 - slip(t)) * math.sin(h) / 20
        n += speed * (1 - slip(t)) * math.cos(h) / 20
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
    def check(self, motion, limit=1.0, epochs=150, in_radius=0.0, tested=False, **options):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            truth = simulate(folder, motion, **options)
            run = subprocess.run([sys.executable, str(ROOT / "scripts/report/bridge_track.py"), "--graded", str(folder / "graded.csv"),
                                  "--imu", str(folder / "imu.csv"), "--out", str(folder / "out.csv")], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            rows = list(csv.DictReader(open(folder / "out.csv")))
        # 15 s of A out of every 60: at 1 Hz too, a run is hidden whole and not epoch by epoch.
        found = re.search(r"(\d+) hidden runs of A", run.stdout)
        self.assertTrue(found or not tested, run.stdout)
        if found:
            self.assertLessEqual(int(found[1]), len(truth) // 60 + 1)
        bridged = [r for r in rows if r["grade"] == "D"]
        self.assertGreater(len(bridged), epochs)
        inside = 0
        for r in bridged:
            x, y = truth[round(float(r["gps_tow"]))]
            dx = (float(r["lon_deg"]) - LON0) * M * math.cos(math.radians(LAT0)) * 1.0011 - x
            dy = (float(r["lat_deg"]) - LAT0) * M * 0.9975 - y
            self.assertLess(math.hypot(dx, dy), limit, r)
            inside += math.hypot(dx, dy) <= float(r["radius_m"])
        self.assertGreaterEqual(inside, in_radius * len(bridged))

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

    def test_radius_holds_when_the_ground_changes(self):
        # Slip of 0 to 6 %, different in every stretch without GNSS.
        self.check(lambda t: (1.0, 0.1 * math.sin(t / 7)), epochs=60, in_radius=0.95, seconds=600, tested=True,
                   slip=lambda t: 0.03 + 0.03 * math.sin(t / 23))


class FomoImuTest(unittest.TestCase):
    def test_time_axes_and_rate(self):
        # A left turn at 0.3 rad/s, gyro z up, from the Unix time of a known GPS time of week.
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            start = 1732804200000000
            (run / "vectornav.csv").write_text("t,wx,wy,wz,ax,ay,az\n" + "".join(
                f"{start + 5000 * i},0,0,0.3,0,0,9.8\n" for i in range(2000)))
            (run / "odom.csv").write_text("t,px,py,pz,qx,qy,qz,qw,tlx\n" + "".join(
                f"{start + 100000 * i},0,0,0,0,0,0,1,1.5\n" for i in range(101)))
            subprocess.run([sys.executable, str(ROOT / "scripts/report/fomo_imu.py"), "--run", tmp, "--out", str(run / "imu.csv")],
                           check=True)
            rows = [[float(v) for v in r] for r in list(csv.reader(open(run / "imu.csv")))[1:]]
        self.assertEqual(len(rows), 200)
        self.assertEqual(rows[0][1], 2342)
        self.assertAlmostEqual(rows[0][0], 397818.0225, delta=0.005)  # one gyro sample
        self.assertAlmostEqual(rows[10][0] - rows[0][0], 0.5, delta=0.005)
        self.assertAlmostEqual(rows[50][7], -0.3)
        self.assertAlmostEqual(rows[50][8], 1.5)


if __name__ == "__main__":
    unittest.main()
