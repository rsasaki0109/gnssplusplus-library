#!/usr/bin/env python3
"""CLI tests for gnss_city_rtk_sim (urban RTK data simulator) and
gnss_city_nlos (3D-map NLOS detection), on the Nishi-Shinjuku PLATEAU fixture.
"""

from __future__ import annotations

import csv
import os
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


if __name__ == "__main__":
    unittest.main()
