#!/usr/bin/env python3
"""Tests for the decision rule of docs/heading_hold_holdout.md."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_heading_hold_holdout as rule  # noqa: E402


def verdict(**changes):
    return {"usable": True, "resting": True, "all": "better", "heading": "equal", "position": "equal", **changes}


class RuleTest(unittest.TestCase):
    def test_only_epochs_since_the_latch(self) -> None:
        rows = [{"heading_sigma": s} for s in (180.0, 9.0, 12.0)]
        self.assertEqual(rule.since_latch(rows), rows[1:])
        self.assertEqual(rule.since_latch(rows[:1]), [])

    def test_rest_counts_long_stops(self) -> None:
        moving = lambda t: not (10 <= t <= 14 or 20 <= t <= 40 or t >= 60)  # noqa: E731
        rows = [{"tow": float(t), "speed": 5.0 if moving(t) else 0.0} for t in range(81)]
        self.assertEqual(rule.rest_seconds(rows), 40.0)  # 4 s stop left out, last one runs to the end

    def test_decide(self) -> None:
        better, equal = verdict(), verdict(all="equal")
        self.assertEqual(rule.decide([better] * 2 + [equal] * 2, True), "pass")
        self.assertEqual(rule.decide([better] + [equal] * 3, True), "fail")
        self.assertEqual(rule.decide([better] * 3, True), "undecided")
        self.assertEqual(rule.decide([better] * 2 + [verdict(resting=False)] * 2, True), "undecided")
        self.assertEqual(rule.decide([better] * 4, False), "fail")
        for key in ("all", "heading", "position"):
            worse = verdict(**{key: "worse"})
            self.assertEqual(rule.decide([better] * 4 + [worse], True), "fail")
            self.assertEqual(rule.decide([worse], True), "fail")  # harm decides even with few runs
            self.assertEqual(rule.decide([better] * 4 + [{**worse, "usable": False}], True), "pass")


if __name__ == "__main__":
    unittest.main()
