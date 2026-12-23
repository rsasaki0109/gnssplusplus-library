#!/usr/bin/env python3
"""Tests for scripts/analysis/replay_starts.py (no estimator run)."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "analysis"))
import replay_starts as replay  # noqa: E402


def window(v=2.0, flips=0, mirrored=False, seen=False, slope=1.0, latch=10.0):
    return {"seen": seen, "mirrored": mirrored, "flips": flips, "truth_v_mps": v, "latch_tow": latch, "slope": slope}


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
        head = "[HEADING] LATCH tow=5 mean_course_deg=1 regression_pairs=2 regression_sxx=0 regression_slope=%s " \
               "regression_flip=%d regression_deferred=%d\n"
        tail = "Heading latch direction regression: on (flips: %d, last slope: x)\n"
        now = replay.parse_log(head % ("-0.9", 1, 0) + tail % 1)
        self.assertEqual((now["decision_tow"], now["slope"], now["flips"]), (5.0, -0.9, 1))
        later = replay.parse_log(head % ("nan", 0, 1) + "[HEADING] DIRECTION-REGRESSION tow=18 since_latch_s=13 "
                                 "segment_ended=1 pairs=15 sxx=0.3 slope=1.1 flip=0\n" + tail % 0)
        self.assertEqual((later["latch_tow"], later["decision_tow"], later["slope"]), (5.0, 18.0, 1.1))
        self.assertIsNone(replay.parse_log(tail % 0)["latch_tow"])

    def test_rule(self) -> None:
        good = [window() for _ in range(400)] + [window(mirrored=True, flips=1, slope=-1.0) for _ in range(400)]
        ignored = [window(seen=True, flips=1), window(latch=None, flips=1), window(v=-1.0, flips=1)]
        self.assertEqual(replay.decide(replay.summarize(good + ignored)), "pass")
        self.assertEqual(replay.summarize(good + ignored)["reverse"]["flipped"], 1)
        wrong = [window(flips=1) for _ in range(3)]
        self.assertEqual(replay.decide(replay.summarize(good + wrong)), "fail")
        missed = [window(mirrored=True) for _ in range(50)]
        self.assertEqual(replay.decide(replay.summarize(good + missed)), "fail")
        self.assertEqual(replay.decide(replay.summarize(good[:100])), "undecided")


if __name__ == "__main__":
    unittest.main()
