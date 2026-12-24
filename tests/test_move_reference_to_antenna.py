#!/usr/bin/env python3
"""Tests for scripts/move_reference_to_antenna.py, against the two independent conversions of the repository."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts" / "analysis")]
import estimate_antenna_offset as antenna  # noqa: E402
import move_reference_to_antenna as mover  # noqa: E402

HEADER = ["GPS TOW (s)", "GPS Week", mover.LAT, mover.LON, mover.HEIGHT, *mover.XYZ, "Roll (deg)", "Pitch (deg)",
          "Heading (deg)", "East Velocity (m/s)", "North Velocity (m/s)", "Up Velocity (m/s)", "Truth Quality (Q)"]


def ecef(lat: float, lon: float, height: float) -> tuple[float, float, float]:
    lat, lon = math.radians(lat), math.radians(lon)
    n = mover.A / math.sqrt(1 - mover.E2 * math.sin(lat) ** 2)
    return ((n + height) * math.cos(lat) * math.cos(lon), (n + height) * math.cos(lat) * math.sin(lon),
            (n * (1 - mover.E2) + height) * math.sin(lat))


class MoveTest(unittest.TestCase):
    def test_simple_directions(self) -> None:
        # on the equator at longitude 0: up is x, east is y, north is z
        for args, want in (((1, 0, 0), (0, 0, 1)), ((0, 1, 0), (0, -1, 0)), ((0, 0, 1), (1, 0, 0))):
            got = mover.shift_ecef(args, 0, 0, 0, 0, 0)
            self.assertTrue(all(abs(a - b) < 1e-12 for a, b in zip(got, want)), (args, got))
        nose_up = mover.shift_ecef((1, 0, 0), 0, 0, 0, 90, 0)
        self.assertAlmostEqual(nose_up[0], 1.0)
        right_down = mover.shift_ecef((0, 1, 0), 0, 0, 90, 0, 0)  # the left side goes up
        self.assertAlmostEqual(right_down[0], 1.0)

    def test_file(self) -> None:
        offset = (-0.56, 0.1, -0.21)
        rows = []
        for i, heading in enumerate((-170.0, -60.0, 5.0, 100.0)):
            lat, lon, height = 22.3 + i * 1e-3, 114.2, 3.0
            rows.append([f"{i}.000", "2158", f"{lat:.10f}", f"{lon:.10f}", f"{height:.4f}",
                         *(f"{v:.4f}" for v in ecef(lat, lon, height)), "3.0", "-4.0", str(heading), "1", "2", "3", "1"])
        with tempfile.TemporaryDirectory() as folder:
            old, new = Path(folder) / "old.csv", Path(folder) / "new.csv"
            with old.open("w", newline="") as stream:
                csv.writer(stream, lineterminator="\n").writerows([HEADER, *rows])
            command = [sys.executable, str(ROOT / "scripts" / "move_reference_to_antenna.py"), "--reference", str(old),
                       "--out", str(new), "--offset-flu=" + ",".join(map(str, offset))]
            subprocess.run(command, check=True)
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)  # never overwrites
            before, after = antenna.read_reference(old), antenna.read_reference(new)
            with new.open() as stream:
                self.assertEqual([r[8:] for r in csv.reader(stream)][1:], [r[8:] for r in rows])
        for a, b in zip(before, after):
            got = antenna.to_vehicle(tuple(b[k] - a[k] for k in "xyz"), a)
            for g, w in zip(got, offset):
                self.assertAlmostEqual(g, w, delta=2e-4)
            self.assertLess(math.dist(mover.geodetic(b["x"], b["y"], b["z"])[:2], (b["lat"], b["lon"])), 2e-9)


if __name__ == "__main__":
    unittest.main()
