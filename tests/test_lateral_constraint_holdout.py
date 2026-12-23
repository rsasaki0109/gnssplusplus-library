#!/usr/bin/env python3
"""Tests for the decision rule of docs/lateral_constraint_holdout.md."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_lateral_constraint_holdout as rule  # noqa: E402


def arm(p95=4.0, within=0.9, p50=0.5, p90=2.0):
    return {"heading_p95_deg": p95, "heading_within_5deg": within, "p50_m": p50, "p90_m": p90}


class RuleTest(unittest.TestCase):
    def test_bands_need_both_limits(self) -> None:
        self.assertEqual(rule.change(4.0, 3.5, rule.HEADING_BAND), "better")
        self.assertEqual(rule.change(4.0, 4.3, rule.HEADING_BAND), "equal")
        self.assertEqual(rule.change(0.2, 0.28, rule.HEADING_BAND), "equal")
        self.assertEqual(rule.change(4.0, 4.5, rule.HEADING_BAND), "worse")

    def test_classify(self) -> None:
        self.assertFalse(rule.classify(arm(p50=11.0), arm())["usable"])
        self.assertFalse(rule.classify(arm(within=0.4), arm())["usable"])
        self.assertEqual(rule.classify(arm(), arm(p50=0.3, p90=3.0))["position"], "worse")

    def test_decide(self) -> None:
        good = {"usable": True, "heading": "better", "position": "equal"}
        same = {"usable": True, "heading": "equal", "position": "equal"}
        bad = {"usable": True, "heading": "worse", "position": "equal"}
        self.assertEqual(rule.decide([good] * 3 + [same] * 3, True), "pass")
        self.assertEqual(rule.decide([good] * 2 + [same] * 3, True), "fail")
        self.assertEqual(rule.decide([good] * 5 + [bad], True), "fail")
        self.assertEqual(rule.decide([good] * 5 + [{**bad, "usable": False}], True), "pass")
        self.assertEqual(rule.decide([good] * 5, False), "fail")
        self.assertEqual(rule.decide([good] * 4, True), "undecided")
        self.assertEqual(rule.decide([good] * 4, True, 4), "pass")


if __name__ == "__main__":
    unittest.main()
