#!/usr/bin/env python3
"""Tests for scripts/analysis/simulate_drone_flight.py and compare_drone_attitude.py."""

from pathlib import Path
import json
import subprocess
import sys
import tempfile
import unittest

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts" / "analysis"
sys.path.insert(0, str(SCRIPTS))
import compare_drone_attitude as compare  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402


class FlightTest(unittest.TestCase):
    def setUp(self) -> None:
        self.t, self.p, self.a, self.axes = flight.fly(20, 3, 1.0, np.random.default_rng(7), 0.001)

    def test_attitudes_are_rotations_and_rest_is_level(self) -> None:
        eye = self.axes.transpose(0, 2, 1) @ self.axes
        self.assertLess(np.abs(eye - np.eye(3)).max(), 1e-9)
        self.assertGreater(self.axes[self.t < 2.9, 2, 2].min(), 1 - 1e-9)
        self.assertGreater(np.degrees(np.arccos(self.axes[:, 2, 2].min())), 10)

    def test_rates_turn_the_attitude(self) -> None:
        w = flight.rates(self.axes, 0.001)
        k = 12000
        predicted = self.axes[k] @ (np.eye(3) + 0.001 * np.array(
            [[0, -w[k, 2], w[k, 1]], [w[k, 2], 0, -w[k, 0]], [-w[k, 1], w[k, 0], 0]]))
        self.assertLess(np.abs(predicted - self.axes[k + 1]).max(), 1e-5)


class ErrorsTest(unittest.TestCase):
    def test_heading_and_tilt_are_told_apart_and_missing_epochs_count(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            subprocess.run([sys.executable, str(SCRIPTS / "simulate_drone_flight.py"), "--out", d, "--seconds", "10"],
                           check=True, stdout=subprocess.DEVNULL)
            self.assertEqual(len(json.loads((out / "flight.json").read_text())["antennas_m"]), 4)
            t = np.genfromtxt(out / "truth.csv", delimiter=",", names=True)
            rows = [r for r in t[::20]][:-1]

            def write(name, roll, heading, keep):
                with open(out / name, "w", encoding="utf-8") as f:
                    f.write("tow,roll_deg,pitch_deg,heading_deg\n")
                    for r in rows[::keep]:
                        f.write(f"{r['tow']},{r['roll_deg'] + roll},{r['pitch_deg']},{r['heading_deg'] + heading}\n")

            write("a.csv", 0, 2, 1)
            a = compare.errors(out / "a.csv", out / "truth.csv")
            self.assertEqual(len(a["angle"]), a["epochs"])
            self.assertAlmostEqual(np.max(a["heading"]), 2, places=2)
            self.assertLess(np.max(a["tilt"]), 0.01)
            write("b.csv", 3, 0, 2)
            b = compare.errors(out / "b.csv", out / "truth.csv")
            self.assertLessEqual(len(b["angle"]), b["epochs"] / 2 + 1)
            self.assertAlmostEqual(np.median(b["angle"]), 3, places=2)


if __name__ == "__main__":
    unittest.main()
