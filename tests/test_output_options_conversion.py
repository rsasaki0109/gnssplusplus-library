#!/usr/bin/env python3
"""Tests for scripts/convert_output_options_holdout_to_ppc_layout.py."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import convert_output_options_holdout_to_ppc_layout as conversion  # noqa: E402


class ConversionTest(unittest.TestCase):
    def test_body_axes(self) -> None:
        east = conversion.body_to_enu(dict(roll=[0.0], pitch=[0.0], heading=[90.0]), 0)
        np.testing.assert_allclose(east, [[1, 0, 0], [0, 1, 0], [0, 0, 1]], atol=1e-12)
        up = conversion.body_to_enu(dict(roll=[0.0], pitch=[10.0], heading=[0.0]), 0) @ (1, 0, 0)
        self.assertGreater(up[2], 0.17)
        right_down = conversion.body_to_enu(dict(roll=[10.0], pitch=[0.0], heading=[0.0]), 0) @ (0, 1, 0)
        self.assertGreater(right_down[2], 0.17)

    def test_misplaced_label(self) -> None:
        types = b"G   12 C1C L1C D1C S1C C2L L2L D2L S2L C2S L2S D2S S2S"
        fixed = conversion.fixed_header_line(types.ljust(76) + b"SYS / # / OBS TYPES\n")
        self.assertEqual(fixed, types.ljust(60) + b"SYS / # / OBS TYPES\n")
        good = types.ljust(60) + b"SYS / # / OBS TYPES\n"
        self.assertEqual(conversion.fixed_header_line(good), good)

    def test_lag(self) -> None:
        t = np.arange(0.0, 120.0, 0.01)
        heading = 30*np.sin(t/3)
        drive = dict(truth=dict(t=t, heading=heading, enu=np.full((len(t), 3), 5.0)), imu_t=t - 0.05,
                     gyro=np.column_stack([t*0, t*0, -np.radians(10*np.cos(t/3))]))
        add, _, best = conversion.imu_lag(drive)
        self.assertAlmostEqual(add, 0.05, places=6)
        self.assertGreater(best, 0.9999)


if __name__ == "__main__":
    unittest.main()
