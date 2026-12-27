#!/usr/bin/env python3
"""Tests for the decision rule of docs/heading_hold_steady_holdout.md."""

from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_heading_hold_steady_holdout as rule  # noqa: E402

BASE = {"epochs": 1000, "position_p50_m": 1.0, "position_p95_m": 10.0, "tilt_p95_deg": 1.0, "latched": True,
        "heading_p50_deg": 0.5, "heading_p95_deg": 5.0, "heading_all_p95_deg": 5.0}


def drive(noise: float = 0.05, stopped: float = 60.0, base: dict | None = None, **steady) -> dict:
    return rule.judge([{"noise_dps": noise, "stopped_s": stopped, "base": {**BASE, **(base or {})},
                        "steady": {**BASE, "heading_all_p95_deg": 3.0, **steady}}])


QUIET = {"noise": 0.01, "heading_all_p95_deg": 5.0}


class RuleTest(unittest.TestCase):
    def test_number_of_target_drives(self) -> None:
        self.assertEqual(rule.decide([drive()] * 5), "pass")
        self.assertEqual(rule.decide([drive()] * 4 + [drive(**QUIET)] * 9), "undecided")
        self.assertEqual(rule.decide([drive()] * 4 + [drive(stopped=19.0)]), "undecided")
        lost = drive(base={"position_p50_m": 11.0}, position_p50_m=11.0)
        self.assertEqual(rule.decide([drive()] * 4 + [lost]), "undecided")

    def test_fail_at_once(self) -> None:
        for bad in (drive(heading_p50_deg=170.0), drive(epochs=980), drive(position_p95_m=21.0)):
            self.assertEqual(rule.decide([drive()] * 12 + [bad]), "fail")

    def check(self, name: str, good: list[dict], bad: list[dict]) -> None:
        self.assertEqual(rule.decide(good), "pass")
        self.assertEqual([k for k, met in rule.conditions(bad).items() if not met], [name])
        self.assertEqual(rule.decide(bad), "fail")

    def test_conditions(self) -> None:
        self.check("target_heading", [drive(heading_all_p95_deg=4.45)] * 5,
                   [drive(heading_all_p95_deg=4.45)] * 3 + [drive(heading_all_p95_deg=5.0)] * 2)
        self.check("target_better", [drive()] * 3 + [drive(heading_all_p95_deg=5.0)] * 2,
                   [drive()] * 2 + [drive(heading_all_p95_deg=5.0)] * 3)
        self.check("heading_moving", [drive()] * 5, [drive(heading_p95_deg=5.1)] * 5)
        better = drive(heading_p95_deg=3.0)
        worse = drive(heading_p95_deg=6.0)
        self.check("heading_worse", [better] * 4 + [worse], [better] * 4 + [worse] * 2)
        self.check("tilt", [drive(tilt_p95_deg=1.01)] * 5, [drive(tilt_p95_deg=1.03)] * 5)
        self.check("position", [drive(position_p50_m=1.01)] * 5, [drive(position_p50_m=1.03)] * 5)

    def test_selection_values(self) -> None:
        rng = random.Random(1)
        for rate in (100, 400):
            times = [i / rate for i in range(60 * rate)]
            noise = rule.imu_noise_dps(times, [3.0 + rng.gauss(0.0, 0.5) for _ in times])
            self.assertAlmostEqual(noise, 0.5 / rate**0.5, delta=0.004)
        speeds = [5.0] * 10 + [0.0] * 31 + [5.0] * 10 + [0.0] * 4 + [5.0] + [0.0] * 11
        self.assertEqual(rule.stopped_seconds([float(i) for i in range(len(speeds))], speeds), 25.0 + 5.0)


if __name__ == "__main__":
    unittest.main()
