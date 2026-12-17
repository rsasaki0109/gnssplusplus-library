#!/usr/bin/env python3
"""scripts/urbannav_skymask_to_nlos_weights.py on a synthetic two-point skymask."""

from __future__ import annotations

import csv
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
SCRIPT = ROOT_DIR / "scripts" / "urbannav_skymask_to_nlos_weights.py"

try:
    import numpy  # noqa: F401
    import scipy  # noqa: F401
    HAVE_DEPS = True
except ImportError:
    HAVE_DEPS = False


@unittest.skipUnless(HAVE_DEPS, "needs numpy and scipy")
class SkymaskNlosTest(unittest.TestCase):
    def test_mask_lookup(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            # Point A: 60 deg wall to the east (az 45..135), 10 deg elsewhere. Point B (~100 m north): open.
            mask_a = [60.0 if 45 <= az <= 135 else 10.0 for az in range(361)]
            mask_b = [0.0] * 361
            with (d / "sky.csv").open("w") as f:
                f.write("Latitude(deg),Longitude(deg),Altitude(m),Skymask(1*361,deg)\n")
                f.write("22.300000,114.180000,5.0," + ",".join(map(str, mask_a)) + "\n")
                f.write("22.300900,114.180000,5.0," + ",".join(map(str, mask_b)) + "\n")
            with (d / "ref.csv").open("w") as f:
                f.write("GPS TOW (s),GPS Week,Latitude (deg),Longitude (deg),Ellipsoid Height (m)\n")
                f.write("100.0,2158,22.300001,114.180001,5.0\n")   # at A
                f.write("101.0,2158,22.300899,114.180000,5.0\n")   # at B
                f.write("102.0,2158,22.400000,114.180000,5.0\n")   # off the grid
            with (d / "vis.csv").open("w") as f:
                f.write("epoch_index,week,tow,satellite,system,signal,azimuth_deg,elevation_deg\n")
                for i, tow in enumerate((100.0, 101.0, 102.0, 103.0), start=1):
                    f.write(f"{i},2158,{tow:.3f},G01,GPS,GPS_L1CA,90.0,40.0\n")
                    f.write(f"{i},2158,{tow:.3f},G02,GPS,GPS_L1CA,270.0,40.0\n")
            result = subprocess.run(
                [sys.executable, str(SCRIPT), "--skymask", str(d / "sky.csv"), "--visibility",
                 str(d / "vis.csv"), "--positions", str(d / "ref.csv"), "--out", str(d / "out.csv")],
                capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0, msg=result.stderr)
            rows = {(float(r["tow"]), r["sat"]): float(r["los_prob"])
                    for r in csv.DictReader((d / "out.csv").open())}
            self.assertEqual(rows, {(100.0, "G01"): 0.0, (100.0, "G02"): 1.0,
                                    (101.0, "G01"): 1.0, (101.0, "G02"): 1.0})
            self.assertIn("off grid 1", result.stdout)


if __name__ == "__main__":
    unittest.main()
