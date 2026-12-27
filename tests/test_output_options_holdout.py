#!/usr/bin/env python3
"""Tests for the decision rule of docs/output_options_holdout_v2.md."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_output_options_holdout as rule  # noqa: E402

BASE = {"epochs": 1000, "position_p50_m": 1.0, "position_p95_m": 10.0, "tilt_p95_deg": 1.0, "latched": True,
        "heading_p50_deg": 0.5, "heading_p95_deg": 2.0}


def pair(base: dict | None = None, **options) -> dict:
    return {"base": {**BASE, **(base or {})}, "options": {**BASE, "position_p95_m": 6.0, **options}}


def drive(name: str = "HK", base: dict | None = None, **options) -> dict:
    return rule.judge(name, [pair(base, **options)])


class RuleTest(unittest.TestCase):
    def test_whole_set(self) -> None:
        self.assertEqual(rule.decide([drive()] * 8), "pass")
        self.assertEqual(rule.decide([drive()] * 7), "undecided")
        self.assertEqual(rule.decide([drive()] * 3 + [drive("MEL1")] * 5), "pass")
        self.assertEqual(rule.decide([drive()] * 2 + [drive("MEL1")] * 6), "undecided")
        lost = drive(base={"position_p50_m": 11.0}, position_p50_m=11.0)
        self.assertEqual(rule.decide([drive()] * 7 + [lost]), "undecided")

    def test_fail_at_once(self) -> None:
        for bad in (drive(heading_p50_deg=170.0), drive(epochs=980), drive(position_p95_m=21.0)):
            self.assertEqual(rule.decide([drive()] * 12 + [bad]), "fail")
        both = drive(base={"heading_p50_deg": 170.0}, heading_p50_deg=170.0)
        self.assertEqual(rule.decide([drive()] * 12 + [both]), "pass")

    def check(self, name: str, good: list[dict], bad: list[dict]) -> None:
        self.assertEqual(rule.decide(good), "pass")
        self.assertEqual([k for k, met in rule.conditions(bad).items() if not met], [name])
        self.assertEqual(rule.decide(bad), "fail")

    def test_conditions(self) -> None:
        self.check("position_p95", [drive(position_p95_m=8.9)] * 8, [drive(position_p95_m=9.1)] * 8)
        self.check("position_p95_strong", [drive(position_p95_m=9.9)] * 3 + [drive("MEL1")] * 5,
                   [drive(position_p95_m=10.1)] * 3 + [drive("MEL1")] * 5)
        self.check("position_p50", [drive(position_p50_m=1.0)] * 8, [drive(position_p50_m=1.05)] * 8)
        good = drive(position_p50_m=0.5)
        self.check("position_worse", [good] * 6 + [drive(position_p50_m=1.2)] * 2,
                   [good] * 6 + [drive(position_p50_m=1.2)] * 3)
        self.check("tilt", [drive(tilt_p95_deg=0.5)] * 6 + [drive(tilt_p95_deg=1.3)] * 2,
                   [drive(tilt_p95_deg=0.5)] * 6 + [drive(tilt_p95_deg=1.3)] * 3)
        self.check("tilt", [drive()] * 8, [drive(tilt_p95_deg=1.05)] * 8)
        lost = drive(latched=False, heading_p50_deg=180.0, heading_p95_deg=180.0)
        self.check("heading", [drive(heading_p95_deg=1.0)] * 16 + [lost] * 2, [drive(heading_p95_deg=1.0)] * 16 + [lost] * 4)

    def test_course_truth_has_no_tilt(self) -> None:
        self.assertTrue(rule.conditions([drive("MELC1", tilt_p95_deg=9.0)] * 8)["tilt"])
        self.assertFalse(rule.conditions([drive("MEL_1", tilt_p95_deg=9.0)] * 8)["tilt"])
        self.assertFalse(rule.conditions([drive("MELC1", heading_p95_deg=9.0)] * 8)["heading"])

    def test_drive_of_two_receivers(self) -> None:
        run = rule.judge("MEL1", [pair({"position_p95_m": 4.0}, position_p95_m=1.0), pair(position_p95_m=10.0)])
        self.assertAlmostEqual(rule.ratio([run], "position_p95_m"), 0.5)
        self.assertEqual(run["inputs"], 2)
        self.assertEqual(rule.judge("MEL1", [pair(position_p50_m=1.4)])["change"]["position_p50_m"], "equal")
        self.assertEqual(rule.judge("HK", [pair(position_p50_m=1.4)])["change"]["position_p50_m"], "worse")


if __name__ == "__main__":
    unittest.main()
