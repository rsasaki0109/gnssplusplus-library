#!/usr/bin/env python3
"""Tests for scripts/report/rtk_plan.py and the options of gnss_city_rtk_sim it drives."""
from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts/report"))
import rtk_plan  # noqa: E402
import score_rtk_plan  # noqa: E402
import why_no_fix  # noqa: E402

NAV = ROOT / "tests/fixtures/sky_forecast/brdc_2024205_thin.nav"
GML = ROOT / "tests/fixtures/plateau/nishishinjuku_lod1.gml"
LAT, LON = 35.69, 139.694


def apps_dir():
    for base in (os.environ.get("GNSSPP_BUILD_DIR"), ROOT / "build", ROOT / "build-ci"):
        if base and (Path(base) / "apps/gnss_city_rtk_sim").is_file() and (Path(base) / "apps/gnss_solve").is_file():
            return Path(base) / "apps"
    return None


APPS = apps_dir()


def street(seconds, stop_at=None):
    """North along the west side of the block at 2 m/s."""
    k = 111320.0 * math.cos(math.radians(LAT))
    return [(float(t), LAT + (-90 + 2.0 * (t if stop_at is None else min(t, stop_at))) / 111320.0, LON - 30 / k)
            for t in range(seconds + 1)]


class GeometryTest(unittest.TestCase):
    def test_shift_moves_to_the_right(self) -> None:
        track = street(20)
        moved = rtk_plan.shifted(track, 3.0)
        east = [(b[2] - a[2]) * 111320.0 * math.cos(math.radians(LAT)) for a, b in zip(track, moved)]
        self.assertTrue(all(abs(e - 3.0) < 1e-3 for e in east))
        self.assertTrue(all(abs(b[1] - a[1]) < 1e-9 for a, b in zip(track, moved)))

    def test_stop_keeps_the_place_and_adds_the_time(self) -> None:
        track = rtk_plan.with_stop(street(20), 10.5, 30.0)
        self.assertEqual(track[-1][0], 50.0)
        self.assertTrue(all(b[0] > a[0] for a, b in zip(track, track[1:])))
        held = [r for r in track if 10.5 <= r[0] <= 40.5]
        self.assertEqual(len({r[1:] for r in held}), 1)
        self.assertAlmostEqual(rtk_plan.distances(track)[-1], 40.0, delta=0.1)

    def test_stretches_longest_first(self) -> None:
        segments = [{"fix": f} for f in (1, 0, 1, 0.2, 0.1, 0.5)]
        self.assertEqual(rtk_plan.stretches(segments, 0.5), [[3, 4], [1, 1]])

    def test_a_stop_counts_as_one_place(self) -> None:
        track = rtk_plan.with_stop(street(50), 10.0, 100.0)
        run = [(t, t < 110, True, 0.0, 5, 0) for t in range(151)]  # usable until the end of the stop
        self.assertGreater(rtk_plan.share([run]), 0.7)
        self.assertAlmostEqual(rtk_plan.route_share([run], track, 10.0), 0.3, delta=0.02)

    def test_track_must_go_forward_in_time(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "plan.csv"
            path.write_text("seconds,lat,lon\n0,35,139\n0,35,139\n")
            with self.assertRaises(SystemExit):
                rtk_plan.read_track(path)


class ScoreTest(unittest.TestCase):
    def test_summary(self) -> None:
        # really FIX, predicted, speed: right but for one pair of similar speed, and speed says nothing
        rows = [(1.0, 0.9, 1.0), (0.0, 0.1, 1.0), (0.6, 0.2, 8.0), (0.0, 0.4, 8.0), (0.4, 0.0, 8.0)]
        r = score_rtk_plan.summary(rows)
        self.assertEqual((r["segments"], r["really_fix"], r["said_fix"], r["said_no_fix"]), (5, 2, 1, 4))
        self.assertAlmostEqual(r["auc"], 5 / 6)
        self.assertAlmostEqual(r["auc_within_speed_bands"], 2 / 3)
        self.assertEqual((r["said_fix_right"], r["said_no_fix_right"]), (1.0, 0.75))
        self.assertIsNone(score_rtk_plan.summary(rows[:1])["auc"])


@unittest.skipIf(APPS is None, "city RTK tools not built")
class DriveTest(unittest.TestCase):
    def simulate(self, out: Path, track, *options) -> subprocess.CompletedProcess:
        out.mkdir()
        (out / "plan.csv").write_text("seconds,lat,lon\n" + "".join(",".join(f"{v:.9f}" for v in r) + "\n" for r in track))
        return subprocess.run([str(x) for x in (
            APPS / "gnss_city_rtk_sim", "--nav", NAV, "--city-model", GML, "--center", LAT, LON, "--start", 2324,
            187200, "--trajectory", out / "plan.csv", "--out-dir", out, *options)], capture_output=True, text=True)

    def test_trajectory_is_driven_as_given(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out, track = Path(tmp) / "a", street(20, stop_at=8)
            done = self.simulate(out, track)
            self.assertEqual(done.returncode, 0, done.stderr)
            rows = list(csv.reader((out / "reference.csv").read_text().splitlines()))[1:]
            self.assertEqual(len(rows), 101)
            for t, lat, lon in track:
                row = rows[round(t * 5)]
                self.assertAlmostEqual(float(row[2]), lat, delta=2e-7)
                self.assertAlmostEqual(float(row[3]), lon, delta=2e-7)
            heights = [float(r[4]) for r in rows]
            self.assertLess(max(abs(b - a) for a, b in zip(heights, heights[1:])), 0.1)
            high = [(*r, 80.0) for r in track]
            done = self.simulate(Path(tmp) / "d", high)
            self.assertEqual(done.returncode, 0, done.stderr)
            rows = list(csv.reader((Path(tmp) / "d/reference.csv").read_text().splitlines()))[1:]
            self.assertTrue(all(abs(float(r[4]) - 80.0) < 0.01 for r in rows))
            bad = self.simulate(Path(tmp) / "b", track, "--route", "0,0;10,0")
            self.assertNotEqual(bad.returncode, 0)
            bad = self.simulate(Path(tmp) / "c", track, "--without", "rain")
            self.assertNotEqual(bad.returncode, 0)

    def test_without_a_cause(self) -> None:
        def states(out):
            return [float(r["los_prob"]) for r in csv.DictReader((out / "nlos_truth.csv").read_text().splitlines())]

        with tempfile.TemporaryDirectory() as tmp:
            seen = {}
            for name, options in (("all", ()), ("nlos", ("--without", "nlos")), ("sky", ("--without", "buildings"))):
                done = self.simulate(Path(tmp) / name, street(20), *options)
                self.assertEqual(done.returncode, 0, done.stderr)
                seen[name] = states(Path(tmp) / name)
            self.assertIn(0.0, seen["all"])
            self.assertNotIn(0.0, seen["nlos"])
            self.assertEqual(len(seen["nlos"]), seen["all"].count(1.0))
            self.assertNotIn(0.0, seen["sky"])
            self.assertGreater(len(seen["sky"]), len(seen["all"]))

    def test_lock_loss(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            rows = {}
            for name, options in (("none", ()), ("zero", ("--lock-loss", 0, 0, 1)), ("some", ("--lock-loss", 0.1, 0, 0.5))):
                done = self.simulate(Path(tmp) / name, street(20), *options)
                self.assertEqual(done.returncode, 0, done.stderr)
                rows[name] = (Path(tmp) / name / "nlos_truth.csv").read_text().splitlines()
            self.assertEqual(rows["zero"], rows["none"])
            self.assertLess(len(rows["some"]), 0.97 * len(rows["none"]))
            self.assertGreater(len(rows["some"]), 0.6 * len(rows["none"]))
            bad = self.simulate(Path(tmp) / "bad", street(20), "--lock-loss", 0.1, 0, 0)
            self.assertNotEqual(bad.returncode, 0)

    def test_plan(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / "plan.csv").write_text("".join("%.2f,%.9f,%.9f\n" % r for r in street(60)))
            done = subprocess.run([sys.executable, str(ROOT / "scripts/report/rtk_plan.py"), *(str(x) for x in (
                "--apps", APPS, "--nav", NAV, "--city-model", GML, "--track", out / "plan.csv", "--start", 2324, 187200,
                "--out-dir", out / "o", "--seeds", 1, "--jobs", 2, "--segment", 40, "--try-shifts", 3))],
                capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            self.assertIn("Predict:", done.stdout)
            result = json.loads((out / "o/plan.json").read_text())
            self.assertEqual(len(result["segments"]), 3)
            self.assertTrue(all(0.0 <= s["fix"] <= 1.0 and s["clear"] > 0 for s in result["segments"]))
            trust = result["trust"]
            self.assertEqual(trust["wrong"], trust["wrong_caught"] + trust["wrong_left"])
            self.assertEqual([(r["kind"], r["value"]) for r in result["recover"]], [("shift", 3.0)])


class WhyNoFixTest(unittest.TestCase):
    LOG = "".join(f"{text:<60}{label}\n" for text, label in (
        ("     3.04           OBSERVATION DATA    M", "RINEX VERSION / TYPE"),
        ("G    4 C1C L1C C2W L2W", "SYS / # / OBS TYPES"), ("", "END OF HEADER"))) + (
        "> 2024 11 04 04 04 38.0000000  0  2\n"
        "G05" + "  20000000.000 7" + " 105000000.00007" + "  20000001.000 7" + "  82000000.00007\n"
        "G 7" + "  21000000.000 7" + " 110000000.00007" + "  21000001.000 7" + "  86000000.00007\n")

    def test_leaves_out_one_satellite_or_one_band(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path, out = Path(tmp) / "r.obs", Path(tmp) / "o.obs"
            path.write_text(self.LOG)
            log = why_no_fix.read_rover(path)
            why_no_fix.write_rover(out, log)
            self.assertEqual(out.read_text(), self.LOG)
            why_no_fix.write_rover(out, log, satellite="G07")
            rows = out.read_text().splitlines()[3:]
            self.assertEqual((rows[0][32:35], len(rows), rows[1][:3]), ("  1", 2, "G05"))
            why_no_fix.write_rover(out, log, system="G")
            row = out.read_text().splitlines()[4]
            self.assertIn("105000000.000", row)
            self.assertNotIn("82000000.000", row)
            self.assertNotIn("20000001.000", row)

    @unittest.skipUnless(APPS, "needs gnss_city_rtk_sim and gnss_solve")
    def test_runs_on_a_log(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / "t.csv").write_text("".join("%.2f,%.9f,%.9f\n" % r for r in street(40)))
            subprocess.run([str(x) for x in (
                APPS / "gnss_city_rtk_sim", "--nav", NAV, "--city-model", GML, "--center", LAT, LON, "--trajectory",
                out / "t.csv", "--start", 2324, 187200, "--without", "buildings", "--out-dir", out / "s", "--quiet")],
                check=True, capture_output=True)
            done = subprocess.run([sys.executable, str(ROOT / "scripts/report/why_no_fix.py"), *(str(x) for x in (
                "--apps", APPS, "--rover", out / "s/rover.obs", "--base", out / "s/base.obs", "--nav", NAV,
                "--reference", out / "s/reference.csv", "--out-dir", out / "w", "--only", "settings"))],
                capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            result = json.loads((out / "w/why.json").read_text())
            self.assertEqual(len(result["tried"]), len(why_no_fix.SETTINGS))
            self.assertGreater(result["as_recorded"]["fix"], 0.5 * result["epochs"])
            self.assertEqual(result["as_recorded"]["wrong_fix"], 0)


if __name__ == "__main__":
    unittest.main()
