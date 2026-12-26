#!/usr/bin/env python3
"""Tests for the decision of scripts/analysis/score_outage_preset_holdout.py."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_outage_preset_holdout as rule  # noqa: E402

TUNNEL = {"exit_m": 10.0, "position_p95_m": 10.0, "tilt_p95_deg": 1.0, "heading_p50_deg": 1.0, "heading_p95_deg": 2.0,
          "epochs": 60, "rtk_p50_m": 0.1, "same_rtk": False}
WHOLE = {**TUNNEL, "position_p50_m": 1.0}
BETTER = {"exit_m": 5.0, "position_p95_m": 5.0}


def tunnel(k: int, base: dict | None = None, drives: int = 3, **outage) -> dict:
    common = {**TUNNEL, **(base or {})}
    return {"drive": f"d{k % drives}", "kind": "stop" if k % 4 == 0 else "moving", "begin": 60.0, "end": 120.0,
            "arms": {"base": common, "outage": {**common, **outage}}}


def whole(k: int, rtk: float | None = 0.1, **outage) -> dict:
    return {"drive": f"d{k}", "kind": "whole", "open_sky_rtk_p50_m": {"120.0": rtk},
            "arms": {"base": WHOLE, "outage": {**WHOLE, **outage}}}


def decide(changed: dict | None = None, count: int = 20, extra: list[dict] | None = None, drives: int = 3,
           rtk: float | None = 0.1, **whole_outage) -> str:
    rows = [tunnel(k, drives=drives, **(BETTER if changed is None else changed)) for k in range(count)]
    rows += [whole(k, rtk, **whole_outage) for k in range(3)] + (extra or [])
    return rule.judge(rows)["decision"]


class OutagePresetHoldoutTest(unittest.TestCase):
    def test_arms_are_the_two_presets(self) -> None:
        self.assertEqual(rule.ARMS, {"base": [], "outage": ["--preset", "vehicle-attitude-outage"]})

    def test_decision(self) -> None:
        self.assertEqual(decide(), "pass")  # another RTK stream is no failure
        self.assertEqual(decide({}), "fail")
        self.assertEqual(decide({**BETTER, "heading_p95_deg": 2.2}), "fail")
        self.assertEqual(decide(count=rule.MIN_TUNNELS - 1), "undecided")
        self.assertEqual(decide(drives=2), "undecided")
        self.assertEqual(decide(position_p50_m=1.11), "fail")

    def test_usable_is_judged_without_the_tunnel(self) -> None:
        self.assertEqual(decide(rtk=11.0), "undecided")
        self.assertEqual(decide(rtk=None), "undecided")
        lost = [tunnel(k, {"rtk_p50_m": 500.0}, **BETTER) for k in range(4)]  # RTK gone after the tunnel only
        self.assertEqual(rule.judge([*lost, *(whole(k) for k in range(3))])["usable"]["tunnel"], [4, 3])

    def test_harm(self) -> None:
        few = [tunnel(k, exit_m=20.0, position_p95_m=20.0) for k in range(3)]
        self.assertEqual(decide(extra=few), "pass")
        self.assertEqual(decide(extra=few * 3), "fail")
        self.assertEqual(decide(extra=[tunnel(0, position_p95_m=61.0)]), "fail")  # runs away
        self.assertEqual(decide(extra=[tunnel(0, position_p95_m=55.0)]), "fail")  # one more above 50 m
        self.assertEqual(decide(extra=[tunnel(0, epochs=59)]), "fail")
        self.assertEqual(decide(heading_p50_deg=31.0), "fail")


if __name__ == "__main__":
    unittest.main()
