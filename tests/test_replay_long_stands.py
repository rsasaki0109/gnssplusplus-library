#!/usr/bin/env python3
"""Tests for the windows and the decision of scripts/analysis/replay_long_stands.py."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import replay_long_stands as rule  # noqa: E402

ARM = {"epochs": 90, "latched": True, "position_p50_m": 0.5, "position_p95_m": 1.0, "heading_p95_deg": 1.0,
       "tilt_p95_deg": 1.0}


def window(drive: int = 0, same: bool = False, base: dict | None = None, **limit) -> dict:
    return {"input": f"drive{drive}", "moves": 0.0, "same": same, "base": {**ARM, **(base or {})},
            "limit": {**ARM, **limit}}


def decide(extra: list[dict], count: int = 150, drives: int = 15) -> str:
    return rule.decide(rule.summarize([window(k % drives) for k in range(count)] + extra))


class LongStandsTest(unittest.TestCase):
    def test_windows(self) -> None:
        def speed(t: int) -> float:
            return 0.0 if 100 <= t < 110 or 300 <= t < 340 or 600 <= t < 700 else 5.0
        truth = [(float(t), speed(t), speed(t)) for t in range(1000)]
        found = rule.windows(truth, 0.0)
        self.assertEqual(len(found), 2)  # not the stop of 10 s
        for (begin, moves, end), (stop, go) in zip(found, ((300, 340), (600, 700))):
            self.assertAlmostEqual(begin, stop, delta=1)
            self.assertAlmostEqual(moves, go, delta=1)
            self.assertAlmostEqual(end - moves, rule.TAIL_S)
        self.assertEqual(len(rule.windows(truth, 400.0)), 1)  # only after the first latch
        self.assertEqual(rule.windows(truth, float("inf")), [])

    def test_receivers_share_a_drive(self) -> None:
        self.assertEqual({rule.drive_of(n) for n in ("a_100c", "a_i300", "a@f9p", "a")}, {"a"})

    def test_enough_changed_windows(self) -> None:
        self.assertEqual(decide([]), "pass")
        self.assertEqual(decide([], count=99), "undecided")
        self.assertEqual(decide([], drives=14), "undecided")
        self.assertEqual(rule.decide(rule.summarize([window(k % 20, same=True) for k in range(300)])), "undecided")

    def test_fail_at_once(self) -> None:
        self.assertEqual(decide([window(position_p95_m=60.0)]), "fail")
        self.assertEqual(decide([window(tilt_p95_deg=12.0)]), "fail")
        self.assertEqual(decide([window(latched=False)]), "fail")
        self.assertEqual(decide([window(epochs=89)]), "fail")
        self.assertEqual(decide([window(base={"position_p95_m": 60.0, "tilt_p95_deg": 12.0})]), "pass")

    def test_worse_windows(self) -> None:
        def worse(count: int, drives: int, metres: float = 1.4) -> list[dict]:
            return [window(k % drives, position_p95_m=metres) for k in range(count)]
        self.assertEqual(decide(worse(3, 15)), "pass")  # 2 % of 153
        self.assertEqual(decide(worse(4, 15)), "fail")
        self.assertEqual(decide(worse(3, 1, metres=2.0)), "fail")  # few, but the mean over the drives is above 1.01


if __name__ == "__main__":
    unittest.main()
