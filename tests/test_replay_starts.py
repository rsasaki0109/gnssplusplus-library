#!/usr/bin/env python3
"""Tests for scripts/analysis/replay_starts.py (no estimator run)."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import replay_starts as replay  # noqa: E402


def window(v=2.0, flips=0, mirrored=False, seen=False, decision="forward", latch=10.0):
    return {"seen": seen, "mirrored": mirrored, "flips": flips, "truth_v_mps": v, "latch_tow": latch, "decision": decision}


class ReplayStartsTest(unittest.TestCase):
    def test_find_starts(self) -> None:
        speed = [0.0] * 40 + [2.0] * 20 + [0.0] * 3 + [2.0] * 20 + [0.0] * 10  # 3 s stop is too short
        self.assertEqual(replay.find_starts([(float(t), v, v) for t, v in enumerate(speed)]), [(9.0, 99.0)])

    def test_cut_and_mirror(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            imu, cut = Path(temp) / "imu.csv", Path(temp) / "cut.csv"
            imu.write_text("header\n1.0, 2032, 1.5, -2, 9.8, 0.1, 0.2, 0.3\n2.0, 2032, 1, 1, 1, 1, 1, 1\n")
            replay.ImuCsv(imu).write(cut, 0.0, 1.5, mirrored=True)
            header, row = cut.read_text().splitlines()
            self.assertEqual(header, "header")
            self.assertEqual([float(v) for v in row.split(",")], [1.0, 2032, -1.5, 2, 9.8, -0.1, -0.2, 0.3])
            obs = Path(temp) / "rover.obs"
            # 2020-06-17 is a Wednesday: day 3 of the GPS week.
            obs.write_text("X   END OF HEADER\n> 2020 06 17 00 00 01.0000000  0  1\nG01 1\n"
                           "> 2020 06 17 00 00 02.0000000  0  1\nG01 2\n")
            replay.RinexObs(obs).write(cut, 3 * 86400 + 2, 3 * 86400 + 9)
            self.assertEqual(cut.read_text().splitlines()[1:], ["> 2020 06 17 00 00 02.0000000  0  1", "G01 2"])

    def test_log(self) -> None:
        text = "[HEADING] LATCH tow=4 nsamples=5\n[HEADING] LATCH tow=5 nsamples=5 direction_check=1\n"
        end = "Heading latch direction check: on (flips: %d, last LLR: x)\n"
        now = replay.parse_log(text + "[HEADING] DIRECTION tow=7 llr=9.5 decision=reverse\n" + end % 1)
        self.assertEqual((now["latch_tow"], now["decision_tow"], now["llr"], now["flips"]), (5.0, 7.0, 9.5, 1))
        self.assertIsNone(replay.parse_log(text + end % 0)["decision"])
        self.assertIsNone(replay.parse_log(end % 0)["latch_tow"])

    def test_rule(self) -> None:
        good = [window() for _ in range(400)] + [window(mirrored=True, flips=1, decision="reverse") for _ in range(400)]
        ignored = [window(seen=True, flips=1), window(latch=None, flips=1), window(v=-1.0, flips=1)]
        self.assertEqual(replay.decide(replay.summarize(good + ignored)), "pass")
        self.assertEqual(replay.summarize(good + ignored)["reverse"]["flipped"], 1)
        wrong = [window(flips=1) for _ in range(3)]
        self.assertEqual(replay.decide(replay.summarize(good + wrong)), "fail")
        missed = [window(mirrored=True) for _ in range(50)]
        self.assertEqual(replay.decide(replay.summarize(good + missed)), "fail")
        self.assertEqual(replay.decide(replay.summarize(good[:100])), "undecided")
        few = good[:50] + good[-50:]
        self.assertEqual(replay.decide(replay.summarize(few)), "undecided")
        self.assertEqual(replay.decide(replay.summarize(few), 30), "pass")
        self.assertEqual(replay.decide(replay.summarize(few + wrong[:1]), 30), "fail")  # 1 of 51 is above 0.5 %


if __name__ == "__main__":
    unittest.main()
