#!/usr/bin/env python3
"""Tests for scripts/analysis/simulate_drone_flight.py , compare_drone_attitude.py, study_antenna_loss.py and compare_magnetometer.py."""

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
import compare_magnetometer as magnet  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402
import study_antenna_loss as study  # noqa: E402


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


class BiasWalkTest(unittest.TestCase):
    def test_the_bias_drifts_only_when_asked_and_the_flight_stays(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            for name, more in (("a", []), ("b", ["--gyro-bias-walk", "0.5"])):
                subprocess.run([sys.executable, str(SCRIPTS / "simulate_drone_flight.py"), "--out", f"{d}/{name}",
                                "--seconds", "20", *more], check=True, stdout=subprocess.DEVNULL)
            self.assertEqual(*(Path(d, n, "truth.csv").read_bytes() for n in "ab"))
            a, b = (np.genfromtxt(Path(d, n, "imu.csv"), delimiter=",", skip_header=1) for n in "ab")
            apart = np.abs(b - a).max(axis=1)
            self.assertLess(apart[:20].max(), 0.5)
            self.assertGreater(apart[-20:].max(), 0.2)


class StudyTest(unittest.TestCase):
    def test_spans_and_moments(self) -> None:
        self.assertTrue(study.silent((30, 33), 30.0))
        self.assertFalse(study.silent((30, 33), 33.0))
        self.assertFalse(study.silent(None, 31.0))
        row = {"x": {"since": [1.0, 1.1, 1.2], "angle": [5, 6, 7]}}
        self.assertEqual(study.pick(row, "x", 1.1, 1.2).tolist(), [6])
        low, high = study.interval([np.full(50, v) for v in (1.0, 1.0, 1.0, 3.0)])
        self.assertEqual((low, high), (1.0, 3.0))

    def test_report_counts_missing_rows_and_waits(self) -> None:
        def flight_row(seed: int, wait: float) -> dict:
            since = np.round(np.arange(0, 1200) / 10, 1)
            row = {"flight": "calm", "imu": "constant bias", "seed": seed}
            for case in study.CASES:
                keep = since[(since < 30) | (since >= 33 + wait)] if case == "nothing" else since
                value = np.full(len(keep), 0.5).tolist()
                row[case] = {"since": keep.tolist(), "angle": value, "tilt": value, "heading": value}
            return row

        text = study.report([flight_row(1, 0.0), flight_row(2, 4.0)])
        self.assertIn("| calm (2) | constant bias | 2 antennas | 100.0 % | 0.50° | 0.50° (0.50–0.50)", text)
        self.assertIn("| calm (2) | constant bias | 4, silent as well | 2.0 / 4.0 s | 80% |", text)
        self.assertNotIn("aggressive", text)


class MagnetometerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        with tempfile.TemporaryDirectory() as d:
            subprocess.run([sys.executable, str(SCRIPTS / "simulate_drone_flight.py"), "--out", d, "--seconds", "30", "--seed", "4"],
                           check=True, stdout=subprocess.DEVNULL)
            cls.flight = {"flight": "calm", "seed": 4, "truth": np.genfromtxt(Path(d) / "truth.csv", delimiter=",", names=True),
                          "imu": np.loadtxt(Path(d) / "imu.csv", delimiter=",", skiprows=1)}

    def test_axes_and_angles_belong_together(self) -> None:
        truth = self.flight["truth"]
        axes = magnet.body_axes(truth)
        self.assertLess(np.abs(np.linalg.det(axes) - 1).max(), 1e-9)
        for name, values in magnet.angles(axes).items():
            self.assertLess(np.abs((values - truth[name] + 180) % 360 - 180).max(), 1e-6)

    def test_a_clean_field_gives_the_attitude_and_strong_motors_spoil_it(self) -> None:
        name = "mag+imu+gnss, trusting"
        rows = magnet.opponents([self.flight], ["clean", "motors 30 %"], {name: magnet.TUNED[name]}, dark_too=False)
        clean, motors = (np.percentile(r["angle"], 95) for r in rows)
        self.assertLess(clean, 1.5)
        self.assertGreater(motors, 2 * clean)


if __name__ == "__main__":
    unittest.main()
