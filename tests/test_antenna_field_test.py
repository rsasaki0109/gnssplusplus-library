#!/usr/bin/env python3
"""gnss antenna-field-test on a simulated session: what it finds, and what it says when something is wrong."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics"), str(ROOT / "scripts" / "analysis")]
import compare_drone_attitude as compare  # noqa: E402
import gnss_antenna_field_test as field  # noqa: E402

APPS = Path(os.environ.get("GNSSPP_BUILD_DIR", ROOT / "build")) / "apps"
PLACES = ["0.2,0.2,0", "0.2,-0.2,0", "-0.2,-0.2,0", "-0.2,0.2,0"]


class JudgeTest(unittest.TestCase):
    def poses(self, lean=(0.0, 0.0, 0.0), order=(0, 1, 2, 3, 0, 1, 2, 3)):
        ground = compare.rotation(np.array([1.0]), np.array([-2.0]), np.array([33.0]))[0]
        turns = np.concatenate([np.repeat((ground @ field.quarter_turn(k) @ field.small_turn(np.radians(lean)))[None], 40, axis=0) for k in order])
        return np.arange(len(turns), dtype=float), turns

    def test_finds_rest_slope_and_lean(self):
        tow, turns = self.poses(lean=(1.0, -0.5, 0.0))
        found = field.find_poses(tow, turns)
        self.assertEqual(len(found), 8)
        judge = field.Judge(found, tow, turns)
        self.assertEqual(judge.quarters, [0, 1, 2, 3, 0, 1, 2, 3])
        self.assertEqual(judge.rounds(), [[0, 1, 2, 3], [4, 5, 6, 7]])
        laid = field.Laid(judge, judge.rounds()[0], tow, turns, np.ones(len(tow), bool))
        np.testing.assert_allclose(np.degrees(laid.lean()), [1.0, -0.5, 0.0], atol=1e-3)  # not the slope of the ground
        np.testing.assert_allclose(laid.errors(np.zeros(3))[0], 1.25**0.5, atol=1e-3)
        np.testing.assert_allclose(laid.errors(laid.lean())[0], 0.0, atol=1e-3)

    def test_left_turns_and_missing_directions(self):
        judge = field.Judge(*(lambda t, r: (field.find_poses(t, r), t, r))(*self.poses(order=(0, 3, 2, 1))))
        self.assertEqual(judge.to_the_right, [3, 3, 3])
        judge = field.Judge(*(lambda t, r: (field.find_poses(t, r), t, r))(*self.poses(order=(0, 1, 0, 1))))
        self.assertFalse(judge.complete)

    def test_verdicts(self):
        before = [1.0] * 8
        self.assertEqual(field.compare_map(before, [0.4] * 7 + [1.1])["verdict"], "helps")
        self.assertEqual(field.compare_map(before, [0.95] * 8)["verdict"], "unclear")
        self.assertEqual(field.compare_map(before, [0.2] * 5 + [1.1] * 3)["verdict"], "unclear")
        self.assertEqual(field.compare_map(before, [1.5] * 8)["verdict"], "hurts")
        self.assertEqual(field.compare_map([0.05] * 8, [0.02] * 8)["verdict"], "unclear")  # better, but by nothing that matters

    def test_marks_do_not_count_for_roll_and_pitch(self):
        tow, turns = self.poses(lean=(1.0, 0.0, 0.0))
        off = compare.rotation(*(np.array([v]) for v in (0.0, 0.0, 5.0)))[0]
        turns[40:80] = turns[40:80] @ off  # the second direction is 5 degrees off
        judge = field.Judge(field.find_poses(tow, turns), tow, turns)
        laid = field.Laid(judge, list(range(8)), tow, turns, np.ones(len(tow), bool))
        self.assertGreater(max(map(abs, laid.turned())), 3.0)
        np.testing.assert_allclose(laid.errors(laid.lean())[0], 0.0, atol=0.1)


@unittest.skipUnless((APPS / "gnss_multi_antenna").exists(), "gnss_multi_antenna is not built")
class FieldTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.dir = Path(tmp.name)
        subprocess.run([sys.executable, str(ROOT / "scripts" / "analysis" / "simulate_field_test.py"), "--out", str(cls.dir), "--seed", "7", "--ubx",
                        "--pose-seconds", "30", "--hand-seconds", "80", "--interval", "0.5"], check=True, timeout=120)

    def judge(self, files, name, *more):
        command = [sys.executable, str(ROOT / "apps" / "gnss.py"), "antenna-field-test", "--out", str(self.dir / name), *more]
        for k, place in zip(files, PLACES):
            command += ["--ubx", str(self.dir / f"ant{k}.ubx"), "--antenna", place]
        done = subprocess.run(command, capture_output=True, text=True, timeout=120)
        report = self.dir / name / "report.json"
        return done, json.loads(report.read_text()) if report.is_file() else None

    def test_the_whole_session(self):
        done, report = self.judge([1, 2, 3, 4], "good")
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertEqual(report["quarters"], [0, 1, 2, 3, 0, 1, 2, 3])
        self.assertEqual(report["map"]["verdict"], "helps", done.stdout)
        # What it says without a reference is what the truth says.  Of the times and the map in the file too.
        truth = np.genfromtxt(self.dir / "truth.csv", delimiter=",", names=True)
        real = []
        for name in ("without", "with"):
            rows = np.genfromtxt(self.dir / "good" / f"attitude_{name}_map.csv", delimiter=",", names=True)
            rows = rows[np.any([(rows["tow"] >= a) & (rows["tow"] <= b) for a, b in report["poses"]], axis=0)]
            real.append(np.percentile(compare.difference(rows, truth)[1], 95))
        self.assertAlmostEqual(report["map"]["p95_without"], real[0], delta=0.5)
        self.assertAlmostEqual(report["map"]["p95_with"], real[1], delta=0.3)
        self.assertLess(real[1], 0.6 * real[0])

    def test_swapped_antennas_are_not_good(self):
        done, report = self.judge([1, 3, 2, 4], "swapped")
        self.assertEqual(done.returncode, 1, done.stdout + done.stderr)
        self.assertIn("bad", [check["level"] for check in report["checks"]])

    def test_a_cable_that_came_off(self):
        whole = (self.dir / "ant2.ubx").read_bytes()
        (self.dir / "ant9.ubx").write_bytes(whole[:int(0.7 * len(whole))])
        done, report = self.judge([1, 9, 3, 4], "cable")
        self.assertEqual(done.returncode, 1, done.stdout + done.stderr)
        self.assertRegex(done.stdout, r"WRONG +Recordings: +antenna 2 is without signals 3\d %")

    def test_trouble_in_the_simulation(self):
        """An antenna that is knocked in the hands shows as a lean that differs between the rounds."""
        folder = self.dir / "loose"
        subprocess.run([sys.executable, str(ROOT / "scripts" / "analysis" / "simulate_field_test.py"), "--out", str(folder), "--seed", "3", "--pose-seconds", "30",
                        "--hand-seconds", "80", "--interval", "0.5", "--trouble", "loose", "--trouble", "marks"], check=True, timeout=120)
        command = [sys.executable, str(ROOT / "apps" / "gnss.py"), "antenna-field-test", "--out", str(folder / "r"), "--nav", str(folder / "sky.nav")]
        for k, place in enumerate(PLACES, 1):
            command += ["--obs", str(folder / f"ant{k}.obs"), "--antenna", place]
        done = subprocess.run(command, capture_output=True, text=True, timeout=120)
        self.assertRegex(done.stdout, r"LOOK +Both rounds alike", done.stderr)
        self.assertRegex(done.stdout, r"LOOK +Quarter turns")
        self.assertRegex(done.stdout, r"good +Attitude error")

    def test_errors(self):
        for command, message in ((["--ubx", "x"], "one --antenna per recording"), ([], "give the recordings"),
                                 ([x for p in PLACES for x in ("--obs", __file__, "--antenna", p)], "--obs needs --nav")):
            done = subprocess.run([sys.executable, str(ROOT / "apps" / "gnss.py"), "antenna-field-test", *command], capture_output=True, text=True, timeout=60)
            self.assertEqual(done.returncode, 2)
            self.assertIn(message, done.stderr)


if __name__ == "__main__":
    unittest.main()
