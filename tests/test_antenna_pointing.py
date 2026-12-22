#!/usr/bin/env python3
"""Tests for `gnss antenna-pointing` (satellite steering from an attitude CSV)."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT_DIR = Path(__file__).resolve().parents[1]
COMMANDS_DIR = ROOT_DIR / "apps" / "commands"
sys.path.insert(0, str(COMMANDS_DIR / "diagnostics"))
ENV = {**os.environ,
       "PYTHONPATH": os.pathsep.join(filter(None, (str(COMMANDS_DIR), os.environ.get("PYTHONPATH", ""))))}

import gnss_antenna_pointing as ap  # noqa: E402


def row(tow, roll, pitch, heading, speed=5.0, course=None):
    c = math.radians(heading if course is None else course)
    return {"tow": tow, "roll": roll, "pitch": pitch, "heading": heading,
            "ve": speed * math.sin(c), "vn": speed * math.cos(c), "speed": speed}


def run(est, ref, az=201.0, el=46.0, **kwargs):
    return ap.simulate(est, ref, ap.Target([0.0], [az], [el], "test"), 0.02, 1.0, 2.5, 20.0, **kwargs)


class GeometryTest(unittest.TestCase):
    def test_body_direction_signs(self) -> None:
        # Facing east, a satellite in the south is 90 deg to the right.
        m = ap.body_to_ned(0.0, 0.0, 90.0)
        az, el = ap.vec_to_azel(ap.rotate_back(m, ap.azel_to_vec(180.0, 30.0)))
        self.assertAlmostEqual(az, 90.0)
        self.assertAlmostEqual(el, 30.0)
        # Nose up 10 deg: a satellite straight ahead sinks towards the deck.
        m = ap.body_to_ned(0.0, 10.0, 0.0)
        self.assertAlmostEqual(ap.vec_to_azel(ap.rotate_back(m, ap.azel_to_vec(0.0, 40.0)))[1], 30.0)
        # Right side down 10 deg: a satellite to the right rises above the deck.
        m = ap.body_to_ned(10.0, 0.0, 0.0)
        self.assertAlmostEqual(ap.vec_to_azel(ap.rotate_back(m, ap.azel_to_vec(90.0, 40.0)))[1], 50.0)

    def test_ecef_velocity(self) -> None:
        lat, lon = math.radians(35.0), math.radians(139.0)
        n = 6378137.0 / math.sqrt(1 - 0.00669437999014 * math.sin(lat) ** 2)
        pos = (n * math.cos(lat) * math.cos(lon), n * math.cos(lat) * math.sin(lon),
               n * (1 - 0.00669437999014) * math.sin(lat))
        ve, vn = 3.0, -4.0
        vel = (-math.sin(lon) * ve - math.sin(lat) * math.cos(lon) * vn,
               math.cos(lon) * ve - math.sin(lat) * math.sin(lon) * vn, math.cos(lat) * vn)
        got = ap.ecef_to_en_velocity(*pos, *vel)
        self.assertAlmostEqual(got[0], ve, places=6)
        self.assertAlmostEqual(got[1], vn, places=6)

    def test_target_interpolates_across_north(self) -> None:
        target = ap.Target([0.0, 10.0], [359.0, 1.0], [45.0, 45.0], "x")
        az, _ = ap.vec_to_azel(target.at(5.0))
        self.assertAlmostEqual(min(az, 360.0 - az), 0.0, places=6)


class SimulateTest(unittest.TestCase):
    def test_perfect_attitude_points_exactly(self) -> None:
        ref = [row(float(i), 4.0, -6.0, 40.0 * i % 360) for i in range(20)]
        out = run(ref, ref)
        self.assertEqual(len(out), 20)
        self.assertLess(max(r["attitude_error"] for r in out), 1e-6)
        self.assertGreater(min(r["course_error"] for r in out), 1.0)  # the tilt it does not know

    def test_heading_error_shrinks_with_elevation(self) -> None:
        ref = [row(0.0, 0.0, 0.0, 10.0)]
        out = run([row(0.0, 0.0, 0.0, 12.0)], ref, el=60.0)[0]
        self.assertAlmostEqual(out["attitude_error"], 2.0 * math.cos(math.radians(60.0)), places=3)
        self.assertAlmostEqual(out["attitude_loss"], 12.0 * (out["attitude_error"] / 2.5) ** 2)

    def test_level_mount_removes_a_constant_tilt(self) -> None:
        ref = [row(float(i), -1.0, 3.0, 15.0 * i, course=15.0 * i - 0.5) for i in range(20)]
        mount = ap.level_mount(run(ref, ref), 1.0)
        for got, want in zip(mount, (-1.0, 3.0, 0.5)):
            self.assertAlmostEqual(got, want)
        out = run(ref, ref, level_mount=tuple(mount))
        self.assertLess(max(r["course_error"] for r in out), 1e-6)

    def test_course_is_held_when_slow_and_is_causal(self) -> None:
        ref = [row(0.0, 0, 0, 10.0, speed=0.0), row(1.0, 0, 0, 10.0), row(2.0, 0, 0, 50.0, speed=0.2)]
        out = run(ref, ref)
        self.assertTrue(math.isnan(out[0]["course_error"]))  # no course yet
        self.assertAlmostEqual(out[1]["course_error"], 0.0, places=6)
        self.assertAlmostEqual(out[2]["course"], 10.0)  # held
        # A velocity series with a gap: the last value before the epoch is used.
        velocity = [row(0.9, 0, 0, 30.0), row(5.0, 0, 0, 90.0)]
        self.assertAlmostEqual(run(ref, ref, velocity=velocity)[2]["course"], 30.0)

    def test_summary_scores_both_laws_on_the_same_epochs(self) -> None:
        ref = [row(float(i), 0, 0, 0.0, speed=0.0 if i < 5 else 5.0) for i in range(20)]
        est = [{**r, "heading_sigma": 180.0 if i < 8 else 1.0} for i, r in enumerate(ref)]
        s = ap.summarize(run(est, ref), 2.5)
        self.assertEqual(s["epochs_matched"], 20)
        self.assertEqual(s["epochs_scored"], 12)
        self.assertEqual({law["epochs"] for law in s["laws"].values()}, {12})


class CliTest(unittest.TestCase):
    def test_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "att.csv").write_text("gps_week,tow,roll_deg,pitch_deg,yaw_deg\n" + "".join(
                f"2324,{i}.0,1.0,2.0,{10 + i}\n" for i in range(10)), encoding="utf-8")
            (d / "ref.csv").write_text(
                "GPS TOW (s),GPS Week,Roll (deg),Pitch (deg),Heading (deg),East Velocity (m/s),North Velocity (m/s)\n"
                + "".join(f"{i}.0,2324,1.0,2.0,{10 + i},1.0,5.0\n" for i in range(10)), encoding="utf-8")
            (d / "vis.csv").write_text("tow,satellite,azimuth_deg,elevation_deg\n0.0,J07,201,46\n9.0,J07,201,46\n",
                                       encoding="utf-8")
            base = [sys.executable, str(ROOT_DIR / "apps" / "gnss.py"), "antenna-pointing",
                    "--attitude", str(d / "att.csv"), "--reference-csv", str(d / "ref.csv")]
            good = subprocess.run([*base, "--satellite", "J07", "--visibility-csv", str(d / "vis.csv"), "--json",
                                   "--out-csv", str(d / "o.csv")], capture_output=True, text=True, env=ENV)
            self.assertEqual(good.returncode, 0, good.stderr)
            summary = json.loads(good.stdout)
            self.assertEqual(summary["laws"]["attitude"]["within_3db"], 1.0)
            self.assertEqual(len((d / "o.csv").read_text(encoding="utf-8").splitlines()), 11)
            for bad in (["--satellite", "J99", "--visibility-csv", str(d / "vis.csv")], ["--satellite", "J07"], [],
                        ["--target-azel", "10"], ["--target-azel", "10,20", "--beamwidth-deg", "0"]):
                self.assertEqual(subprocess.run([*base, *bad], capture_output=True, env=ENV).returncode, 2, bad)


if __name__ == "__main__":
    unittest.main()
