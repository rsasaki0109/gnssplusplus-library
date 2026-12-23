#!/usr/bin/env python3
"""Tests for the decision rule of docs/heading_from_positions_holdout.md and the Doppler removal."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import score_heading_from_positions_holdout as rule  # noqa: E402
import strip_rinex_doppler  # noqa: E402


def run(guard_p50=1.0, same=True, **option):
    guard = {"position_p50_m": guard_p50, "position_p95_m": 10.0, "tilt_p95_deg": 1.0}
    positions = {**guard, "position_p95_m": 6.0, "tilt_p95_deg": 0.5, "latched": True, "heading_p50_deg": 0.3,
                 "heading_p95_deg": 1.5, **option}
    return rule.judge({"guard": guard, "positions": positions, "rtk_identical": same})


class RuleTest(unittest.TestCase):
    def test_whole_set(self) -> None:
        self.assertEqual(rule.decide([run()] * 8), "pass")
        self.assertEqual(rule.decide([run()] * 7 + [run(guard_p50=3.1)]), "undecided")
        for bad in (run(same=False), run(heading_p50_deg=170.0), run(guard_p50=9.0, heading_p50_deg=31.0)):
            self.assertEqual(rule.decide([run()] * 8 + [bad]), "fail")

    def check(self, name: str, good: list[dict], bad: list[dict]) -> None:
        self.assertEqual(rule.decide(good), "pass")
        self.assertEqual([k for k, met in rule.conditions(bad).items() if not met], [name])
        self.assertEqual(rule.decide(bad), "fail")

    def test_conditions(self) -> None:
        missed = run(latched=False, heading_p50_deg=180.0, heading_p95_deg=180.0)
        self.check("latched", [run()] * 8 + [missed] * 2, [run()] * 7 + [missed] * 2)
        self.check("heading_medians", [run(heading_p50_deg=1.0)] * 8, [run(heading_p50_deg=1.1)] * 8)
        self.check("heading_medians", [run(heading_p95_deg=3.0)] * 8, [run(heading_p95_deg=3.1)] * 8)
        tail = run(heading_p95_deg=5.1)
        self.check("heading_tail", [run()] * 7 + [tail] * 3, [run()] * 6 + [tail] * 3)
        self.check("position", [run(position_p95_m=8.9)] * 8, [run(position_p95_m=9.1)] * 8)
        worse = run(position_p50_m=1.2)
        self.check("position", [run()] * 8 + [worse] * 2, [run()] * 7 + [worse] * 2)
        self.check("tilt", [run(tilt_p95_deg=1.0)] * 8, [run(tilt_p95_deg=1.01)] * 8)
        worse = run(tilt_p95_deg=1.2)
        self.check("tilt", [run()] * 8 + [worse] * 2, [run()] * 7 + [worse] * 2)

    def test_none_latched(self) -> None:
        missed = run(latched=False, heading_p50_deg=180.0, heading_p95_deg=180.0)
        self.assertEqual(rule.decide([missed] * 8), "fail")


class StripTest(unittest.TestCase):
    def test_strip(self) -> None:
        def field(value: float) -> str:
            return f"{value:14.3f} 7"

        lines = [f"{'     3.04           OBSERVATION DATA':60}RINEX VERSION / TYPE\n",
                 f"{'G    3 C1C D1C L1C':60}SYS / # / OBS TYPES \n", f"{'':60}END OF HEADER\n",
                 "> 2023 03 20 01 02  3.0000000  0  2\n",
                 "G01" + field(2.1e7) + field(-1234.5) + field(1.1e8) + "\n", "R01" + field(1.0) + field(2.0) + "\n"]
        out = strip_rinex_doppler.strip(lines)
        self.assertEqual(out[4], "G01" + field(2.1e7) + " " * 16 + field(1.1e8) + "\n")
        self.assertEqual(out[:4] + out[5:], lines[:4] + lines[5:])


if __name__ == "__main__":
    unittest.main()
