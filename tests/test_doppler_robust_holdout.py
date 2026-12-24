#!/usr/bin/env python3
"""Tests for the decision rule and the antenna offset of docs/doppler_robust_holdout.md."""

import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import estimate_antenna_offset as antenna  # noqa: E402
import score_doppler_robust_holdout as rule  # noqa: E402

BASE = {"epochs": 1000, "position_p50_m": 1.0, "position_p95_m": 10.0, "tilt_p95_deg": 1.0, "latched": True,
        "heading_p50_deg": 0.5, "heading_p95_deg": 5.0, "heading_all_p95_deg": 5.0}


def drive(fixed: float = 0.2, same_rtk: bool = True, base: dict | None = None, **robust) -> dict:
    return rule.judge([{"fixed_share": fixed, "same_rtk": same_rtk, "base": {**BASE, **(base or {})},
                        "robust": {**BASE, "position_p95_m": 7.0, **robust}}])


class RuleTest(unittest.TestCase):
    def test_number_of_drives(self) -> None:
        self.assertEqual(rule.decide([drive()] * 4 + [drive(fixed=0.9)] * 2), "pass")
        self.assertEqual(rule.decide([drive()] * 5), "undecided")
        self.assertEqual(rule.decide([drive()] * 3 + [drive(fixed=0.5)] * 9), "undecided")
        lost = drive(base={"position_p50_m": 11.0}, position_p50_m=11.0)
        self.assertEqual(rule.decide([drive()] * 5 + [lost]), "undecided")

    def test_fail_at_once(self) -> None:
        for bad in (drive(heading_p50_deg=170.0), drive(epochs=980), drive(position_p95_m=21.0), drive(same_rtk=False),
                    drive(latched=False)):
            self.assertEqual(rule.decide([drive()] * 12 + [bad]), "fail")

    def check(self, name: str, good: list[dict], bad: list[dict]) -> None:
        self.assertEqual(rule.decide(good), "pass")
        self.assertEqual([k for k, met in rule.conditions(bad).items() if not met], [name])
        self.assertEqual(rule.decide(bad), "fail")

    def test_conditions(self) -> None:
        same = drive(position_p95_m=10.0)
        self.check("city_position", [drive()] * 2 + [same] * 4,
                   [drive(position_p95_m=8.5)] * 2 + [same] * 4)
        self.check("city_better", [drive(position_p95_m=5.0)] * 2 + [same] * 4, [drive(position_p95_m=2.0)] + [same] * 5)
        worse = drive(position_p95_m=11.5)
        self.check("position", [drive(position_p95_m=5.0)] * 5 + [worse], [drive(position_p95_m=5.0)] * 4 + [worse] * 2)
        self.check("position", [drive(position_p50_m=1.01)] * 6, [drive(position_p50_m=1.03)] * 6)
        better, turned = drive(heading_p95_deg=3.0), drive(heading_p95_deg=6.0)
        self.check("heading", [better] * 5 + [turned], [better] * 4 + [turned] * 2)
        self.check("heading", [drive()] * 6, [drive(heading_all_p95_deg=5.1)] * 6)
        self.check("tilt", [drive(tilt_p95_deg=1.01)] * 6, [drive(tilt_p95_deg=1.03)] * 6)


class AntennaOffsetTest(unittest.TestCase):
    OFFSET = (0.7, -0.3, 1.2)

    def data(self, turn_deg: float, noise_m: float = 0.02, epochs: int = 60) -> tuple[list, list]:
        rng, lat, lon = random.Random(1), math.radians(22.3), math.radians(114.2)
        north = (-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat))
        east = (-math.sin(lon), math.cos(lon), 0.0)
        down = (-math.cos(lat) * math.cos(lon), -math.cos(lat) * math.sin(lon), -math.sin(lat))
        reference, fixes = [], []
        for i in range(epochs):
            heading = turn_deg * i / epochs
            r, p, y = (math.radians(a) for a in (3.0, -4.0, heading))
            f, d, right = self.OFFSET[0], -self.OFFSET[2], -self.OFFSET[1]
            # body (forward, right, down) to north, east, down: Rz(y) Ry(p) Rx(r)
            y1, z1 = math.cos(r) * right - math.sin(r) * d, math.sin(r) * right + math.cos(r) * d
            x2, z2 = math.cos(p) * f + math.sin(p) * z1, -math.sin(p) * f + math.cos(p) * z1
            ned = (math.cos(y) * x2 - math.sin(y) * y1, math.sin(y) * x2 + math.cos(y) * y1, z2)
            at = (10.0 * i, 5.0, 2.0)
            row = dict(zip("xyz", at), tow=float(i), lat=22.3, lon=114.2, roll=3.0, pitch=-4.0, heading=heading)
            reference.append(row)
            fixes.append((i + 0.004, tuple(at[k] + ned[0] * north[k] + ned[1] * east[k] + ned[2] * down[k]
                                           + rng.gauss(0.0, noise_m) for k in range(3))))
        return reference, fixes

    def test_offset(self) -> None:
        reference, fixes = self.data(200.0)
        fixes[7] = (fixes[7][0], (50.0, 60.0, 70.0))  # one wrong FIX
        out = antenna.estimate(reference, fixes)
        self.assertTrue(out["accepted"])
        for got, want in zip(out["offset_flu_m"], self.OFFSET):
            self.assertAlmostEqual(got, want, delta=0.02)

    def test_refused(self) -> None:
        self.assertFalse(antenna.estimate(*self.data(200.0, epochs=29))["accepted"])
        self.assertFalse(antenna.estimate(*self.data(30.0))["accepted"])
        self.assertFalse(antenna.estimate(*self.data(200.0, noise_m=2.0))["accepted"])
        reference, fixes = self.data(200.0, epochs=100)
        # one wrong FIX held at a stop, and a few good ones elsewhere
        still = [dict(row, heading=5.0) if i < 95 else row for i, row in enumerate(reference)]
        self.assertFalse(antenna.estimate(still, [(t, (still[i]["x"] - 1.0, 5.0, 6.0)) for i, (t, _) in enumerate(fixes)])
                         ["accepted"])
        self.assertFalse(antenna.estimate(reference, [])["accepted"])
        self.assertAlmostEqual(antenna.heading_spread_deg([350.0, 0.0, 20.0]), 30.0)


if __name__ == "__main__":
    unittest.main()
