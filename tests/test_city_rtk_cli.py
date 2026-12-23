#!/usr/bin/env python3
"""CLI tests for gnss_city_rtk_sim (urban RTK data simulator) and
gnss_city_nlos (3D-map NLOS detection), on the Nishi-Shinjuku PLATEAU fixture,
and gnss_phase_check (is the FIX wrong or the reference?) on a simulated drive.
"""

from __future__ import annotations

import csv
import statistics
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
NAV = ROOT_DIR / "tests/fixtures/sky_forecast/brdc_2024205_thin.nav"
GML = ROOT_DIR / "tests/fixtures/plateau/nishishinjuku_lod1.gml"
CITY = ["--city-model", str(GML), "--center", "35.69", "139.694"]
ROUTE = "-30,90;-30,-100;95,-100;95,90"


def find_binary(name: str) -> Path | None:
    roots = [Path(os.environ["GNSSPP_BUILD_DIR"])] if os.environ.get("GNSSPP_BUILD_DIR") else []
    roots.append(ROOT_DIR / "build")
    for root in roots:
        for candidate in (root / "apps" / name, root / "apps" / "Release" / f"{name}.exe"):
            if candidate.is_file():
                return candidate
    return None


SIM = find_binary("gnss_city_rtk_sim")
NLOS = find_binary("gnss_city_nlos")
SOLVE = find_binary("gnss_solve")
PHASE = find_binary("gnss_phase_check")


def run(*cmd: object) -> subprocess.CompletedProcess:
    return subprocess.run([str(c) for c in cmd], capture_output=True, text=True)


def load_los(path: Path) -> dict[tuple[float, str], float]:
    with path.open(newline="") as handle:
        return {(round(float(r["tow"]), 1), r["sat"]): float(r["los_prob"]) for r in csv.DictReader(handle)}


@unittest.skipIf(SIM is None or NLOS is None or SOLVE is None, "city RTK tools not built")
class CityRtkCliTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.tmp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls.tmp.name)
        result = run(SIM, "--nav", NAV, *CITY, "--route", ROUTE, "--start", 2324, 187200, "--duration", 60,
                     "--out-dir", cls.dir)
        assert result.returncode == 0, result.stderr
        cls.sim_stdout = result.stdout

    @classmethod
    def tearDownClass(cls) -> None:
        cls.tmp.cleanup()

    def test_simulator_writes_rinex_truth_and_nlos_oracle(self) -> None:
        self.assertIn("NLOS", self.sim_stdout)
        for name in ("rover.obs", "base.obs", "reference.csv", "nlos_truth.csv"):
            self.assertTrue((self.dir / name).is_file(), name)
        with (self.dir / "reference.csv").open() as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(len(rows) - 1, 301)  # 60 s at 5 Hz, both ends
        self.assertEqual(rows[1][1], "2324")
        truth = load_los(self.dir / "nlos_truth.csv")
        nlos = sum(v < 0.5 for v in truth.values())
        self.assertGreater(nlos, 0.05 * len(truth))  # a street canyon has NLOS satellites
        self.assertGreater(len(truth) - nlos, 0.4 * len(truth))
        header = (self.dir / "rover.obs").read_text().split("END OF HEADER")[0]
        self.assertIn("C1C L1C D1C S1C", header)

    def test_rtk_solves_the_simulated_drive(self) -> None:
        pos = self.dir / "solve.pos"
        result = run(SOLVE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
                     "--out", pos, "--no-kml", "--preset", "odaiba", "--pos-uncertainty", "--fixed-covariance",
                     "--max-fix-misfit", 12)
        self.assertEqual(result.returncode, 0, result.stderr)
        statuses = [line.split()[8] for line in pos.read_text().splitlines() if not line.startswith("%")]
        self.assertGreater(statuses.count("4"), len(statuses) // 2)

        weights = self.dir / "map_nlos.csv"
        result = run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", weights)
        self.assertEqual(result.returncode, 0, result.stderr)
        truth, detected = load_los(self.dir / "nlos_truth.csv"), load_los(weights)
        # Epochs the first pass solved (the CSV has no row for the others).
        scored = {k: v for k, v in truth.items() if k in detected}
        self.assertGreater(len(scored), 0.8 * len(truth))
        tp = sum(1 for k, v in scored.items() if v < 0.5 and detected[k] < 0.5)
        fp = sum(1 for k, v in scored.items() if v >= 0.5 and detected[k] < 0.5)
        positives = sum(1 for v in scored.values() if v < 0.5)
        self.assertGreater(tp / positives, 0.9)
        self.assertGreater(tp / max(tp + fp, 1), 0.9)
        self.assertTrue(all(0.0 <= v <= 1.0 for v in detected.values()))

    def test_min_fix_agreement_demotes_only_the_status(self) -> None:
        def solve(*options: object) -> tuple[list[list[str]], str]:
            pos = self.dir / "agreement.pos"
            result = run(SOLVE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
                         "--out", pos, "--no-kml", "--preset", "odaiba", *options)
            self.assertEqual(result.returncode, 0, result.stderr)
            return [line.split() for line in pos.read_text().splitlines() if line[:1] != "%"], result.stdout

        (plain, _), (checked, stdout) = solve(), solve("--min-fix-agreement", 0.9)
        self.assertEqual([row[:8] for row in checked], [row[:8] for row in plain])
        demoted = sum(a[8] == "4" and b[8] == "3" for a, b in zip(plain, checked))
        kept = sum(row[8] == "4" for row in checked)
        self.assertGreater(min(demoted, kept), 0)  # reflections in some epochs, none in others
        self.assertIn(f"FIX few satellites agree with, reported as FLOAT: {demoted}", stdout)
        files = ("--rover", "r.obs", "--base", "b.obs", "--nav", "n.nav")
        self.assertIn("--min-fix-agreement must be 0..1", run(SOLVE, *files, "--min-fix-agreement", -1).stderr)
        self.assertIn("--combined cannot use --min-fix-agreement",
                      run(SOLVE, *files, "--combined", "--min-fix-agreement", 0.5).stderr)

    def test_route_through_a_building_is_refused(self) -> None:
        result = run(SIM, "--nav", NAV, *CITY, "--route", "-30,90;60,0", "--start", 2324, 187200,
                     "--duration", 5, "--out-dir", self.dir / "bad")
        self.assertEqual(result.returncode, 1)
        self.assertIn("building", result.stderr)

    def test_nlos_sigma_spreads_the_probability(self) -> None:
        pos = self.dir / "point.pos"
        run(SOLVE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
            "--out", pos, "--no-kml", "--preset", "odaiba", "--max-epochs", 20)
        sharp, spread = self.dir / "sharp.csv", self.dir / "spread.csv"
        self.assertEqual(run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", sharp, "--sigma", 0,
                             "--quiet").returncode, 0)
        self.assertEqual(run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", spread, "--sigma", 8,
                             "--quiet").returncode, 0)
        self.assertTrue(set(load_los(sharp).values()) <= {0.0, 1.0})
        self.assertTrue(any(0.0 < v < 1.0 for v in load_los(spread).values()))

    def test_paths_out_matches_the_simulated_echoes(self) -> None:
        # The simulated drive's truth as a .pos, at the base's 1 Hz.
        pos = self.dir / "truth.pos"
        with (self.dir / "reference.csv").open() as handle, pos.open("w") as out:
            out.write("% LibGNSS++ Position Solution\n"
                      "% GPS_Week GPS_TOW X(m) Y(m) Z(m) Lat(deg) Lon(deg) Height(m) Status NumSat PDOP Ratio\n")
            for r in list(csv.reader(handle))[1:]:
                if float(r[0]) % 1.0 < 1e-6:
                    out.write(f"{r[1]} {r[0]} {r[5]} {r[6]} {r[7]} {r[2]} {r[3]} {r[4]} 1 0 0 0\n")
        paths = self.dir / "paths.csv"
        result = run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", self.dir / "truth_los.csv",
                     "--sigma", 0, "--order", 1, "--paths-out", paths, "--max-bounces", 2,
                     "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--quiet")
        self.assertEqual(result.returncode, 0, result.stderr)
        with paths.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(list(rows[0]), ["tow", "sat", "el_deg", "az_deg", "los", "clear_deg", "excess1_m",
                                         "excess2_m", "cn0", "sd_code_m"])
        # Clock difference per epoch: the median over line-of-sight rows.
        clock: dict[str, list[float]] = {}
        for r in rows:
            if r["los"] == "1" and r["sd_code_m"] and r["sat"][0] in "GJ":
                clock.setdefault(r["tow"], []).append(float(r["sd_code_m"]))
        echoes = [r for r in rows if r["los"] == "0" and r["excess1_m"] and r["sd_code_m"]
                  and r["sat"][0] in "GJ" and len(clock.get(r["tow"], [])) >= 3]
        self.assertGreater(len(echoes), 10)
        # The echo's measured code excess is the map's shortest single bounce,
        # up to the simulated code noise of a weak signal.
        errors = [float(r["sd_code_m"]) - statistics.median(clock[r["tow"]]) - float(r["excess1_m"]) for r in echoes]
        self.assertGreater(sum(abs(e) < 3.0 for e in errors) / len(errors), 0.8)
        self.assertLess(abs(statistics.median(errors)), 1.0)
        # Depth under the edge, empty beyond 15 deg and for line of sight.
        depths = [float(r["clear_deg"]) for r in rows if r["los"] == "0" and r["clear_deg"]]
        self.assertGreater(len(depths), 10)
        self.assertTrue(all(0.0 < v <= 15.0 for v in depths))
        self.assertTrue(all(not r["clear_deg"] for r in rows if r["los"] == "1"))

    def test_edge_margin_only_adds_line_of_sight(self) -> None:
        pos = self.dir / "edge.pos"
        run(SOLVE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
            "--out", pos, "--no-kml", "--preset", "odaiba", "--max-epochs", 20)
        plain, edge = self.dir / "plain.csv", self.dir / "edge.csv"
        self.assertEqual(run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", plain, "--sigma", 0,
                             "--quiet").returncode, 0)
        self.assertEqual(run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", edge, "--sigma", 0,
                             "--edge-margin-deg", 3, "--quiet").returncode, 0)
        a, b = load_los(plain), load_los(edge)
        self.assertEqual(a.keys(), b.keys())
        self.assertTrue(all(b[k] >= a[k] for k in a))
        self.assertGreater(sum(b[k] > a[k] for k in a), 0)
        refused = run(NLOS, "--pos", pos, "--nav", NAV, *CITY, "--out", edge, "--edge-margin-deg", -1)
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("--edge-margin-deg", refused.stderr)

    def test_cn0_corrects_only_tracked_satellites(self) -> None:
        pos = self.dir / "cn0.pos"
        run(SOLVE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
            "--out", pos, "--no-kml", "--preset", "odaiba", "--max-epochs", 20)
        rover = self.dir / "rover.obs"
        common = ["--pos", pos, "--nav", NAV, *CITY, "--sigma", 0]
        out = {name: self.dir / f"cn0_{name}.csv" for name in ("plain", "edge", "keep", "drop", "shallow", "default")}
        paths = self.dir / "cn0_paths.csv"
        self.assertEqual(run(NLOS, *common, "--out", out["plain"], "--paths-out", paths, "--rover", rover,
                             "--base", self.dir / "base.obs", "--quiet").returncode, 0)
        self.assertEqual(run(NLOS, *common, "--out", out["edge"], "--edge-margin-deg", 3, "--quiet").returncode, 0)
        variants = {"keep": ["--cn0-keep", 0, "--cn0-los-min", 0],
                    "drop": ["--cn0-keep", 999, "--cn0-los-min", 999],
                    "shallow": ["--cn0-keep", 999, "--cn0-los-min", 0, "--cn0-shallow", 3, 0],
                    "default": []}
        for name, extra in variants.items():
            result = run(NLOS, *common, "--out", out[name], "--cn0-obs", rover, *extra)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("C/N0 changed the verdict", result.stdout)
        with paths.open(newline="") as handle:
            tracked = {(round(float(r["tow"]), 1), r["sat"]) for r in csv.DictReader(handle)}
        plain, edge = load_los(out["plain"]), load_los(out["edge"])
        self.assertTrue(tracked and tracked < plain.keys())
        for name in variants:
            got = load_los(out[name])
            self.assertEqual(got.keys(), plain.keys())
            # satellites the rover does not track keep the map's verdict
            self.assertTrue(all(got[k] == plain[k] for k in plain if k not in tracked), name)
        self.assertTrue(all(load_los(out["keep"])[k] == 1.0 for k in tracked))
        self.assertTrue(all(load_los(out["drop"])[k] == 0.0 for k in tracked))
        self.assertTrue(all(load_los(out["shallow"])[k] == edge[k] for k in tracked))
        refused = run(NLOS, *common, "--out", out["plain"], "--cn0-obs", rover, "--cn0-shallow", -1, 35)
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("--cn0-shallow", refused.stderr)


@unittest.skipIf(SIM is None or PHASE is None, "gnss_phase_check not built")
class PhaseCheckCliTest(unittest.TestCase):
    """A FIX track and a reference 1.4 m apart for 20 s: which one is moved decides."""

    SHIFT = (0.9, -0.7, 0.8)

    @classmethod
    def setUpClass(cls) -> None:
        cls.tmp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls.tmp.name)
        result = run(SIM, "--nav", NAV, *CITY, "--route", "95,-100;95,90", "--start", 2324, 187200,
                     "--duration", 40, "--out-dir", cls.dir)
        assert result.returncode == 0, result.stderr
        with (cls.dir / "reference.csv").open() as handle:
            cls.rows = list(csv.reader(handle))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.tmp.cleanup()

    @classmethod
    def moved(cls, row: list[str], move: bool) -> list[float]:
        shift = cls.SHIFT if move and 187210 <= float(row[0]) <= 187230 else (0.0, 0.0, 0.0)
        return [float(v) + d for v, d in zip(row[5:8], shift)]

    def check(self, move: str, *options: object) -> tuple[str, list[dict[str, str]]]:
        """Run on the simulated drive with the FIX or the reference moved."""
        reference, pos, out = (self.dir / f"{move}.{end}" for end in ("ref.csv", "pos", "out.csv"))
        with reference.open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(self.rows[0])
            for row in self.rows[1:]:
                writer.writerow(row[:5] + [f"{v:.4f}" for v in self.moved(row, move == "reference")] + row[8:])
        with pos.open("w") as handle:
            for row in self.rows[1:]:
                xyz = " ".join(f"{v:.4f}" for v in self.moved(row, move == "fix"))
                handle.write(f"{row[1]} {row[0]} {xyz} {row[2]} {row[3]} {row[4]} 4 12 1.5\n")
        result = run(PHASE, "--rover", self.dir / "rover.obs", "--base", self.dir / "base.obs", "--nav", NAV,
                     "--reference", reference, "--pos", pos, "--out", out, "--min-phases", 6, *options)
        self.assertEqual(result.returncode, 0, result.stderr)
        with out.open(newline="") as handle:
            return result.stdout, list(csv.DictReader(handle))

    def test_tells_a_wrong_reference_from_a_wrong_fix(self) -> None:
        for moved in ("reference", "fix"):
            with self.subTest(moved=moved):
                stdout, rows = self.check(moved)
                stretches = [line for line in stdout.splitlines() if line.startswith("stretch:")]
                self.assertTrue(stretches, stdout)
                self.assertTrue(all(line.endswith(f"wrong={moved}") for line in stretches), stdout)
                correct, wrong, left = (int(v) for v in re.search(
                    r"correct=(\d+) wrong=(\d+) .*reference: (\d+) ", stdout).groups())
                self.assertEqual((correct, wrong), (100, 101))
                self.assertEqual(left == 0, moved == "reference", stdout)
                self.assertEqual(len(rows), 41)

    def test_without_search_there_is_no_verdict(self) -> None:
        stdout, rows = self.check("reference", "--search-radius", 0)
        self.assertNotIn("stretch:", stdout)
        self.assertIn("wrong=101 ", stdout)
        self.assertTrue(all(not row["peak_coherence"] for row in rows))

    def test_rejects_bad_arguments(self) -> None:
        self.assertNotEqual(run(PHASE, "--rover", "x").returncode, 0)
        files = [v for name in ("rover", "base", "nav", "reference", "pos") for v in (f"--{name}", "missing")]
        self.assertIn("--search-radius", run(PHASE, *files, "--search-radius", 9).stderr)
        self.assertIn("missing", run(PHASE, *files).stderr)


if __name__ == "__main__":
    unittest.main()
