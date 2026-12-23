#!/usr/bin/env python3
"""Tests for the decision rules of docs/heading_trust_holdout.md."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_heading_trust_holdout as rule  # noqa: E402


def run(three=0.98, one=0.7, ratio=0.8, **changes):
    return {"usable": True, "rtk_identical": True, "sigma_only": True, "heading": "equal", "position": "ok",
            "control": {"vehicle_p50_deg": 1.0}, "sigma": {"within_3sigma": three, "within_1sigma": one},
            "mount": {"vehicle_p50_deg": ratio}, **changes}


class RuleTest(unittest.TestCase):
    def test_reference_mounting(self) -> None:
        east = {"ve": 10.0, "vn": 0.0}
        rows = [{**east, "heading": 91.0}] * 3 + [{**east, "heading": 270.0}, {"ve": 1.0, "vn": 0.0, "heading": 0.0}]
        self.assertAlmostEqual(rule.reference_mounting_deg(rows), 1.0)

    def test_sigma(self) -> None:
        self.assertEqual(rule.decide_sigma([run()] * 8), "pass")
        self.assertEqual(rule.decide_sigma([run()] * 7 + [run(usable=False)]), "undecided")
        self.assertEqual(rule.decide_sigma([run()] * 8 + [run(three=0.5)] * 2), "pass")
        self.assertEqual(rule.decide_sigma([run()] * 7 + [run(three=0.5)] * 2), "fail")
        self.assertEqual(rule.decide_sigma([run(three=0.94)] * 8), "fail")
        self.assertEqual(rule.decide_sigma([run(one=0.95)] * 8), "fail")  # merely large
        for key in ("rtk_identical", "sigma_only"):
            self.assertEqual(rule.decide_sigma([run()] * 8 + [run(usable=False, **{key: False})]), "fail")

    def test_mount(self) -> None:
        errors = [0.1] * 6
        self.assertEqual(rule.decide_mount([run()] * 8, errors, []), "pass")
        self.assertEqual(rule.decide_mount([run()] * 8, errors[:5], []), "undecided")
        self.assertEqual(rule.decide_mount([run()] * 7, errors, []), "undecided")
        self.assertEqual(rule.decide_mount([run()] * 8, [0.4] * 6, []), "fail")
        self.assertEqual(rule.decide_mount([run()] * 8, [0.0] * 20 + [1.1], []), "fail")
        self.assertEqual(rule.decide_mount([run()] * 8, errors, [0.1] * 4 + [0.6]), "pass")
        self.assertEqual(rule.decide_mount([run()] * 8, errors, [0.1] * 3 + [-0.6]), "fail")
        self.assertEqual(rule.decide_mount([run(ratio=0.97)] * 8, errors, []), "fail")
        self.assertEqual(rule.decide_mount([run()] * 8 + [run(heading="worse"), run(position="worse")], errors, []), "pass")
        self.assertEqual(rule.decide_mount([run()] * 7 + [run(heading="worse"), run(position="worse")], errors, []), "fail")
        self.assertEqual(rule.decide_mount([run()] * 8 + [run(rtk_identical=False)], errors, []), "fail")

    def test_spread(self) -> None:
        self.assertEqual(rule.spread({"a": [1.0, 2.0, 4.0], "b": [9.0, 0.0]}), [-1.0, 0.0, 2.0])


if __name__ == "__main__":
    unittest.main()
