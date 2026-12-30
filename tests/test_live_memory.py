#!/usr/bin/env python3
"""gnss_live must fit a small board and must not grow while it runs for weeks.

Replays recorded epochs over local TCP (scripts/ci/live_memory_soak.py). The
limits are about twice what the runs need, see docs/edge_devices.md.
"""

from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT_DIR / "scripts" / "ci"))

import live_memory_soak as soak  # noqa: E402

MAX_PEAK_MB = 14.0
MAX_GROWTH_MB = 1.5


class LiveMemoryTest(unittest.TestCase):
    def test_peak_and_growth_over_a_month_of_data_time(self) -> None:
        binary = soak.rt.find_binary("gnss_live", os.environ.get("GNSSPP_BUILD_DIR"))
        result = soak.run_soak(binary, passes=400)
        self.assertGreater(result["data_days"], 30.0)
        self.assertGreater(result["epochs"], 5000)
        self.assertLess(result["peak_mb"], MAX_PEAK_MB, result)
        # Keeping every ephemeris received grew by 8 MB here.
        self.assertLess(result["growth_mb"], MAX_GROWTH_MB, result)


if __name__ == "__main__":
    unittest.main()
