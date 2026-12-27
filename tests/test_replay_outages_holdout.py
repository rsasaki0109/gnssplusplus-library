#!/usr/bin/env python3
"""Tests for the tunnels and the decision of scripts/analysis/replay_outages_holdout.py."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import replay_outages_holdout as rule  # noqa: E402

TUNNEL = {"exit_m": 10.0, "position_p95_m": 10.0, "tilt_p95_deg": 1.0, "heading_p50_deg": 1.0, "heading_p95_deg": 2.0,
          "epochs": 60, "rtk_p50_m": 0.1, "same_rtk": True}
WHOLE = {**TUNNEL, "position_p50_m": 1.0}


def row(kind: str, drive: int, base: dict | None = None, **pair) -> dict:
    common = {**(WHOLE if kind == "whole" else TUNNEL), **(base or {})}
    return {"drive": f"d{drive}", "kind": kind, "arms": {"base": common, "pair": {**common, **pair}}}


def rows(stop: dict | None = None, moving: dict | None = None, whole: dict | None = None, stops: int = 12) -> list[dict]:
    better = {"exit_m": 2.0, "position_p95_m": 2.0, "tilt_p95_deg": 0.5}
    return ([row("stop", k % 6, **(better if stop is None else stop)) for k in range(stops)]
            + [row("moving", k % 8, **(moving or {})) for k in range(30)] + [row("whole", k, **(whole or {})) for k in range(12)])


def decide(*args, **kwargs) -> str:
    return rule.judge(rows(*args, **kwargs))["decision"]


class OutagesHoldoutTest(unittest.TestCase):
    def test_tunnels(self) -> None:
        tow = [float(t) for t in range(800)]
        speed = [0.0 if t < 20 or 200 <= t < 230 or 300 <= t < 304 else 10.0 for t in range(800)]
        place = [(sum(speed[:t]), 0.0, 0.0) for t in range(800)]
        found = rule.tunnels(tow, speed, place, 60.0)
        self.assertEqual([w for w in found if w[0] == "stop"], [("stop", 203.0, 263.0)])  # not the stop of 4 s
        moving = [w[1] for w in found if w[0] == "moving"]
        self.assertEqual(moving[:3], [80.0, 230.0, 350.0])  # 200 to 220 s are a stand
        self.assertLessEqual(moving[-1] + 120.0, tow[-1])
        self.assertEqual(rule.tunnels(tow, speed, [(0.0, 0.0, 0.0)] * 800, 60.0), [])  # too short a way

    def test_cut_rinex(self) -> None:
        text = "x END OF HEADER\n" + "".join(f"> 2023 03 20 00 00 {t:010.7f}  0  1\nG01 {t}\n" for t in range(10))
        with tempfile.TemporaryDirectory() as folder:
            source, target = Path(folder) / "a", Path(folder) / "b"
            source.write_text(text, encoding="ascii")
            rule.cut_rinex(source, target, 86400.0 + 8, (86400.0 + 3, 86400.0 + 6))
            self.assertEqual([x.split()[1] for x in target.read_text(encoding="ascii").splitlines() if x[0] == "G"],
                             ["0", "1", "2", "6", "7", "8"])

    def test_decision(self) -> None:
        self.assertEqual(decide(), "pass")
        self.assertEqual(decide(stops=11), "undecided")
        self.assertEqual(decide(stop={}), "fail")
        self.assertEqual(decide(stop={"exit_m": 2.0, "position_p95_m": 2.0}), "fail")  # tilt not better
        self.assertEqual(decide(moving={"exit_m": 10.3}), "fail")
        self.assertEqual(decide(moving={"heading_p95_deg": 2.08}), "pass")
        self.assertEqual(decide(whole={"position_p50_m": 1.03}), "fail")

    def test_failures_at_once(self) -> None:
        for pair, expected in (({"position_p95_m": 61.0}, "fail"), ({"position_p95_m": 59.0}, "pass"),
                               ({"heading_p50_deg": 31.0}, "fail"), ({"epochs": 59}, "fail"), ({"same_rtk": False}, "fail")):
            extra = [row("moving", 0, **pair)] + [row("moving", k, exit_m=5.0, position_p95_m=5.0) for k in range(8)]
            self.assertEqual(rule.judge(rows() + extra)["decision"], expected, pair)
        broken = row("moving", 0, {"rtk_p50_m": 11.0}, position_p95_m=1e6)
        self.assertEqual(rule.judge(rows() + [broken])["decision"], "pass")  # not usable
        self.assertEqual(rule.judge(rows() + [row("whole", 0, position_p95_m=21.0)])["decision"], "fail")


if __name__ == "__main__":
    unittest.main()
