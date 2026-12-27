#!/usr/bin/env python3
"""Tests for `gnss attitude-eval` (roll/pitch/heading against a reference.csv)."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest

ROOT_DIR = Path(__file__).resolve().parents[1]
COMMANDS_DIR = ROOT_DIR / "apps" / "commands"
DIAG_DIR = COMMANDS_DIR / "diagnostics"
sys.path.insert(0, str(DIAG_DIR))
SUBPROCESS_ENV = {
    **os.environ,
    "PYTHONPATH": os.pathsep.join(filter(None, (str(COMMANDS_DIR), os.environ.get("PYTHONPATH", "")))),
}

import gnss_attitude_eval as ae  # noqa: E402

REF_HEADER = (
    "GPS TOW (s),GPS Week,Latitude (deg),Longitude (deg),Ellipsoid Height (m),ECEF X (m),ECEF Y (m),"
    "ECEF Z (m),Roll (deg),Pitch (deg),Heading (deg),East Velocity (m/s),North Velocity (m/s),Up Velocity (m/s)"
)


def write_reference(path: Path, rows: list[tuple[float, float, float, float, float]]) -> None:
    """rows: (tow, roll, pitch, heading, speed); speed along north."""
    lines = [REF_HEADER]
    for tow, roll, pitch, heading, speed in rows:
        lines.append(
            f"{tow:.1f}, 2324, 35.0, 139.0, 40.0, 0, 0, 0, {roll:.3f}, {pitch:.3f}, {heading:.3f},"
            f" 0.000, {speed:.3f}, 0.000"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_attitude(path: Path, rows: list[tuple], sigma: bool = True) -> None:
    header = "gps_week,tow,roll_deg,pitch_deg,yaw_deg"
    if sigma:
        header += ",roll_sigma_deg,pitch_sigma_deg,yaw_sigma_deg"
    lines = [header]
    for row in rows:
        values = row if sigma else row[:4]
        lines.append("2324," + ",".join(f"{v:.4f}" for v in values))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


class WrapTest(unittest.TestCase):
    def test_wrap(self) -> None:
        self.assertAlmostEqual(ae.wrap_deg(359.0 - 1.0), -2.0)
        self.assertAlmostEqual(ae.wrap_deg(1.0 - 359.0), 2.0)
        self.assertAlmostEqual(ae.wrap_deg(180.0), -180.0)


class EvaluateTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def scenario(self, sigma: bool = True) -> tuple[Path, Path]:
        rng = random.Random(7)
        ref_rows, est_rows = [], []
        for i in range(400):
            tow = 1000.0 + 0.2 * i
            speed = 0.0 if i < 50 else 5.0
            heading_ref = (350.0 + 0.1 * i) % 360.0  # crosses the 0/360 seam
            ref_rows.append((tow, 1.0, -2.0, heading_ref, speed))
            # Heading wrong by 40 deg while static, then converges; roll/pitch noisy at 0.1 deg.
            heading_err = 40.0 if i < 100 else rng.gauss(0.0, 0.5)
            est_rows.append((
                tow + 0.001,
                1.0 + rng.gauss(0.0, 0.1),
                -2.0 + rng.gauss(0.0, 0.1),
                (heading_ref + heading_err) % 360.0,
                0.1, 0.1, 30.0 if i < 100 else 0.5,
            ))
        ref = self.dir / "reference.csv"
        att = self.dir / "attitude.csv"
        write_reference(ref, ref_rows)
        write_attitude(att, est_rows, sigma)
        return att, ref

    def test_statistics_lock_and_sigma(self) -> None:
        att, ref = self.scenario()
        estimates, has_sigma = ae.read_attitude(att)
        self.assertTrue(has_sigma)
        matched = ae.match(estimates, ae.read_reference(ref), 0.02)
        self.assertEqual(len(matched), 400)
        summary = ae.evaluate(matched, 1.0, 5.0)
        self.assertEqual(summary["epochs_moving"], 350)
        roll = summary["axes"]["roll"]
        self.assertAlmostEqual(roll["rms_deg"], 0.1, delta=0.02)
        self.assertLessEqual(roll["std_deg"], roll["rms_deg"])
        self.assertAlmostEqual(roll["sigma"]["inside"]["1sigma"]["observed"], 0.683, delta=0.06)
        heading = summary["axes"]["heading"]
        # 50 moving-but-unconverged epochs at 40 deg dominate the max, not the median.
        self.assertAlmostEqual(heading["max_abs_deg"], 40.0, delta=0.01)
        self.assertLess(heading["p50_abs_deg"], 1.0)
        # Seam crossing must not create 360-degree errors.
        self.assertLess(max(abs(r["heading_err"]) for r in matched), 40.01)
        self.assertAlmostEqual(summary["heading_lock"]["tow"], 1000.0 + 0.2 * 100 + 0.001, places=6)
        self.assertAlmostEqual(summary["heading_lock"]["seconds_after_start"], 20.0, places=6)
        # 50 of 350 moving epochs are the unconverged 40-degree ones.
        self.assertAlmostEqual(summary["heading_lock"]["moving_fraction_within"], 300 / 350, places=9)
        roll_off, pitch_off, heading_off = summary["suggested_boresight_rpy_deg"]
        self.assertLess(abs(roll_off), 0.05)
        self.assertLess(abs(pitch_off), 0.05)
        self.assertLess(abs(heading_off), 0.2)  # the median ignores the 40-degree epochs

    def test_suggested_boresight_recovers_constant_offset(self) -> None:
        ref = self.dir / "reference.csv"
        att = self.dir / "attitude.csv"
        rows, est = [], []
        for i in range(200):
            tow = 50.0 + 0.2 * i
            rows.append((tow, 0.5, 1.0, 90.0, 5.0))
            est.append((tow, 0.5 + 0.3, 1.0 - 0.4, 90.0 - 1.2, 0.1, 0.1, 1.0))
        write_reference(ref, rows)
        write_attitude(att, est)
        summary = ae.evaluate(ae.match(ae.read_attitude(att)[0], ae.read_reference(ref), 0.02), 1.0, 5.0)
        for got, want in zip(summary["suggested_boresight_rpy_deg"], (0.3, -0.4, -1.2)):
            self.assertAlmostEqual(got, want, places=3)
        # A pure constant offset leaves nothing for the floor.
        for got in summary["suggested_sigma_floor_deg"]:
            self.assertAlmostEqual(got, 0.0, places=3)

    def test_suggested_sigma_floor_is_the_68th_percentile_spread(self) -> None:
        att, ref = self.scenario()
        summary = ae.evaluate(ae.match(ae.read_attitude(att)[0], ae.read_reference(ref), 0.02), 1.0, 5.0)
        roll_floor, pitch_floor, heading_floor = summary["suggested_sigma_floor_deg"]
        self.assertAlmostEqual(roll_floor, 0.1, delta=0.02)   # N(0, 0.1) roll noise
        self.assertAlmostEqual(pitch_floor, 0.1, delta=0.02)
        self.assertAlmostEqual(heading_floor, 0.5, delta=0.08)  # latched epochs only

    def test_constant_offset_shows_as_mean_not_std(self) -> None:
        rows = [{"tow": float(i), "speed": 5.0, "pitch_err": 0.4 + (0.1 if i % 2 else -0.1)} for i in range(100)]
        stats = ae.axis_stats(rows, "pitch")
        self.assertAlmostEqual(stats["mean_deg"], 0.4, places=9)
        self.assertAlmostEqual(stats["std_deg"], 0.1, places=9)
        self.assertAlmostEqual(stats["rms_deg"], math.sqrt(0.17), places=9)

    def test_without_sigma_columns(self) -> None:
        att, ref = self.scenario(sigma=False)
        estimates, has_sigma = ae.read_attitude(att)
        self.assertFalse(has_sigma)
        summary = ae.evaluate(ae.match(estimates, ae.read_reference(ref), 0.02), 1.0, 5.0)
        self.assertNotIn("sigma", summary["axes"]["roll"])

    def test_tolerance_drops_unmatched(self) -> None:
        att, ref = self.scenario()
        estimates, _ = ae.read_attitude(att)
        self.assertEqual(ae.match(estimates, ae.read_reference(ref), 0.0005), [])

    def test_cli_json_and_csv(self) -> None:
        att, ref = self.scenario()
        out_json = self.dir / "summary.json"
        out_csv = self.dir / "matched.csv"
        proc = subprocess.run(
            [sys.executable, str(ROOT_DIR / "apps" / "gnss.py"), "attitude-eval",
             "--attitude", str(att), "--reference-csv", str(ref),
             "--out-json", str(out_json), "--out-csv", str(out_csv)],
            capture_output=True, text=True, env=SUBPROCESS_ENV, check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("heading lock", proc.stdout)
        summary = json.loads(out_json.read_text(encoding="utf-8"))
        self.assertTrue(summary["has_sigma"])
        self.assertTrue(math.isfinite(summary["axes"]["pitch"]["rms_deg"]))
        header = out_csv.read_text(encoding="utf-8").splitlines()[0]
        self.assertIn("heading_sigma", header)

    def test_cli_rejects_missing_columns(self) -> None:
        bad = self.dir / "bad.csv"
        bad.write_text("tow,roll_deg\n1,2\n", encoding="utf-8")
        _, ref = self.scenario()
        proc = subprocess.run(
            [sys.executable, str(DIAG_DIR / "gnss_attitude_eval.py"),
             "--attitude", str(bad), "--reference-csv", str(ref)],
            capture_output=True, text=True, env=SUBPROCESS_ENV, check=False,
        )
        self.assertEqual(proc.returncode, 2)
        self.assertIn("needs columns", proc.stderr)


if __name__ == "__main__":
    unittest.main()
