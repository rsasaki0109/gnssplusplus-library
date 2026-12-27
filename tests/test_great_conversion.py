#!/usr/bin/env python3
"""Tests for scripts/convert_great_to_ppc_layout.py on synthetic text."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import convert_great_to_ppc_layout as great  # noqa: E402

HEADER = ("# Week GPSTime X-ECEF Y-ECEF Z-ECEF Latitude Longitude H-Ell VX-ECEF VY-ECEF VZ-ECEF Heading Pitch Roll Q\n"
          "# (weeks) (sec) (m)\n")


class GreatConversionTest(unittest.TestCase):
    def test_lever_follows_the_attitude(self) -> None:
        for angles, vector, expected in (
                ((90.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)),    # forward points east
                ((0.0, 90.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),    # nose up
                ((0.0, 0.0, 90.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))):  # right side down
            for value, want in zip(great.rfu_to_enu(vector, *angles), expected):
                self.assertAlmostEqual(value, want)

    def test_truth(self) -> None:
        # Latitude 0, longitude 0: east = +Y, north = +Z, up = +X.
        row = "2129.0 {} 6378137.0 0.0 0.0 0 0 0 0 0 0 0.0 0.5 3.0 4.0 -90.0 0.0 0.0 1\n"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.txt"
            path.write_text(HEADER + row.format("10.00") + row.format("11.00") + "\nErrors/warnings:\nW102: text\n")
            rows = great.parse_truth(path, (0.0, 2.0, 0.0))
        self.assertEqual([float(r["tow"]) for r in rows], [10.0, 11.0])
        self.assertEqual(float(rows[0]["heading"]), 270.0)
        self.assertEqual([round(v, 6) for v in rows[0]["vel_enu"]], [3.0, 4.0, 0.5])
        self.assertAlmostEqual(float(rows[0]["ecef"][1]), -2.0)  # two metres to the west

    def test_imu_axes_grid_and_gap(self) -> None:
        lines = ["#Time\n", "0.005 1 2 3 4 5 6\n", "0.015 3 2 3 4 5 6\n", "1.0 1 2 3 4 5 6\n"]
        with tempfile.TemporaryDirectory() as directory:
            source, target = Path(directory) / "in", Path(directory) / "out"
            source.write_text("".join(lines))
            stats, grid, _ = great.convert_imu(source, target, 2129, (0.0, 2.0))
            row = [float(v) for v in target.read_text().splitlines()[1].split(",")]
        self.assertEqual((sorted(grid), stats["gaps"]), ([1, 100], 1))
        self.assertEqual(row, [0.01, 2129.0, 5.0, -4.0, 6.0, 2.0, -2.0, 3.0])  # accel then gyro, forward left up


if __name__ == "__main__":
    unittest.main()
