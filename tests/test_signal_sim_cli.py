#!/usr/bin/env python3
"""gnss_signal_sim --track: moving receiver options, truth CSV and errors."""

import csv
import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BINARY = Path(os.environ.get("GNSSPP_BUILD_DIR", ROOT / "build")) / "apps" / "gnss_signal_sim"
NAV = ROOT / "tests" / "fixtures" / "signal_sim" / "base.nav"
CITY = ROOT / "tests" / "fixtures" / "plateau" / "marunouchi_lod1.gml"
ROUTE = "lat,lon\n35.681804,139.762637\n35.681438,139.765477\n"


@unittest.skipUnless(BINARY.exists(), "gnss_signal_sim is not built")
class SignalSimTrackTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def sim(self, track, *args):
        path = self.dir / "track.csv"
        path.write_text(track)
        return subprocess.run(
            [str(BINARY), "--nav", str(NAV), "--out", str(self.dir / "iq.bin"), "--gps-week", "2324",
             "--tow", "187199.5", "--track", str(path), *map(str, args)],
            capture_output=True, text=True, timeout=120)

    def truth(self):
        with open(self.dir / "truth.csv", newline="") as f:
            return list(csv.DictReader(f, skipinitialspace=True))

    def test_route_through_the_city(self):
        r = self.sim(ROUTE, "--track-speed", 10, "--track-height", 40, "--duration", 0.5,
                     "--city-model", CITY, "--truth-csv", self.dir / "truth.csv",
                     "--summary-json", self.dir / "s.json")
        self.assertEqual(r.returncode, 0, r.stderr)
        rows = self.truth()
        self.assertEqual(len(rows), 6)
        self.assertEqual(float(rows[-1]["GPS TOW (s)"]), 187200.0)
        self.assertAlmostEqual(float(rows[0]["Latitude (deg)"]), 35.681804, places=8)
        self.assertAlmostEqual(float(rows[0]["Ellipsoid Height (m)"]), 40.0, places=2)
        ends = [[float(row[f"ECEF {a} (m)"]) for a in "XYZ"] for row in (rows[0], rows[-1])]
        moved = sum((a - b) ** 2 for a, b in zip(*ends)) ** 0.5
        self.assertAlmostEqual(moved, 5.0, places=1)
        self.assertTrue(json.loads((self.dir / "s.json").read_text())["moving"])

    def test_timed_track_sets_the_duration(self):
        r = self.sim("10,35.68,139.76,40\n10.25,35.68001,139.76,40\n", "--truth-csv", self.dir / "truth.csv")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual((self.dir / "iq.bin").stat().st_size, 2 * 512000)
        self.assertEqual(len(self.truth()), 3)

    def test_computed_observations(self):
        def rinex(name):
            lines = (self.dir / name).read_text().splitlines()
            end = next(i for i, line in enumerate(lines) if "END OF HEADER" in line)
            return lines[:end], lines[end + 1:]

        flags = ["--track-speed", 10, "--track-height", 40, "--duration", 3,
                 "--obs-interval", 0.5, "--obs-out", self.dir / "d.obs", "--quiet"]
        r = self.sim(ROUTE, *flags, "--obs-bands", "L1,L2,L5", "--obs-runs", 2)
        self.assertEqual(r.returncode, 0, r.stderr)
        header, first = rinex("d_1.obs")
        self.assertTrue(any(line.startswith("G   12 C1C L1C D1C S1C C2L") for line in header), header)
        self.assertNotEqual(first, rinex("d_2.obs")[1])
        self.assertFalse((self.dir / "d.obs").exists())
        # One band is the same whatever the others.
        r = self.sim(ROUTE, *flags, "--obs-bands", "L1")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual([line[:67].rstrip() for line in first],
                         [line.rstrip() for line in rinex("d.obs")[1]])

    def test_errors(self):
        (self.dir / "motion.csv").write_text("0,-3957163,3310186,3737911\n")
        timed = "0,35.68,139.76,40\n1,35.6801,139.76,40\n"
        for track, args, message in (
            (timed, ["--duration", 2], "longer than the track"),
            (timed, ["--receiver-llh", 35, 139, 0], "--track replaces"),
            (timed, ["--motion", self.dir / "motion.csv"], "--track replaces"),
            (timed, ["--obs-out", self.dir / "x.obs", "--jam", "cw"], "no jammer"),
            (timed, ["--obs-bands", "L1"], "--obs-bands needs --obs-out"),
            (timed, ["--obs-out", self.dir / "x.obs", "--obs-bands", "L2,L5"], "needs L1"),
            (timed, ["--obs-out", self.dir / "x.obs", "--obs-bands", "L1,L3"], "takes L1, L2 and L5"),
            (timed, ["--obs-out", self.dir / "x.obs", "--obs-runs", 2], "--obs-runs needs --obs-bands"),
            (timed, ["--track-height", 5], "--track-speed"),
            (timed, ["--urban-canyon", 0, 10, 20], "--city-model"),
            (timed, ["--track-speed", 0], "must be positive"),
            (ROUTE, [], "expected time,lat,lon,height"),
            ("35.68165,139.76384\n35.68065,139.76345\n",
             ["--track-speed", 8, "--track-height", 40, "--city-model", CITY], "enters a building"),
        ):
            with self.subTest(message=message):
                r = self.sim(track, *args)
                self.assertNotEqual(r.returncode, 0)
                self.assertIn(message, r.stderr)


if __name__ == "__main__":
    unittest.main()
