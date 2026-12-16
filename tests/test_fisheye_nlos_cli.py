#!/usr/bin/env python3
"""CLI tests for gnss_fisheye_nlos (fisheye camera -> NLOS weight CSV).

The binary needs OpenCV; without it the build skips the target and these
tests skip as well.
"""

from __future__ import annotations

import csv
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[1]
CAMERA_XML = ROOT_DIR / "tests" / "fixtures" / "visibility" / "fishcam.xml"
SIZE = 600  # fishcam.xml: 600x600, centre (300, 300), r = 300 (1 - el / 90)


def find_binary() -> Path | None:
    roots = []
    if os.environ.get("GNSSPP_BUILD_DIR"):
        roots.append(Path(os.environ["GNSSPP_BUILD_DIR"]))
    roots.append(ROOT_DIR / "build")
    for root in roots:
        for candidate in (root / "apps" / "gnss_fisheye_nlos", root / "apps" / "Release" / "gnss_fisheye_nlos.exe"):
            if candidate.is_file():
                return candidate
    return None


BINARY = find_binary()


def write_east_obstacle_mask(path: Path, bright_is_obstacle: bool = True) -> None:
    """Binary PGM: the east half of the image (x >= 300) is a building."""
    obstacle, sky = (255, 0) if bright_is_obstacle else (0, 255)
    row = bytes([sky] * (SIZE // 2) + [obstacle] * (SIZE // 2))
    with path.open("wb") as handle:
        handle.write(f"P5\n{SIZE} {SIZE}\n255\n".encode("ascii"))
        handle.write(row * SIZE)


@unittest.skipIf(BINARY is None, "gnss_fisheye_nlos not built (needs OpenCV)")
class FisheyeNlosCliTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        write_east_obstacle_mask(self.dir / "mask_east.pgm")
        write_east_obstacle_mask(self.dir / "sky_west.pgm", bright_is_obstacle=False)
        with (self.dir / "vis.csv").open("w") as handle:
            handle.write("epoch_index,week,tow,satellite,system,signal,azimuth_deg,elevation_deg\n")
            for index, tow in enumerate((100.0, 101.0, 105.0), start=1):
                handle.write(f"{index},2300,{tow:.3f},G01,GPS,GPS_L1CA,90.0,30.0\n")   # east
                handle.write(f"{index},2300,{tow:.3f},G02,GPS,GPS_L1CA,270.0,30.0\n")  # west
                handle.write(f"{index},2300,{tow:.3f},E03,Galileo,GAL_E1,0.0,30.0\n")  # on the edge
                handle.write(f"{index},2300,{tow:.3f},J04,QZSS,QZS_L1CA,90.0,5.0\n")   # low east

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def run_tool(self, images: str, *extra: str) -> tuple[subprocess.CompletedProcess, dict]:
        (self.dir / "images.csv").write_text(images)
        out = self.dir / "nlos.csv"
        result = subprocess.run(
            [str(BINARY), "--visibility", str(self.dir / "vis.csv"),
             "--images", str(self.dir / "images.csv"), "--camera", str(CAMERA_XML),
             "--out", str(out), *extra],
            capture_output=True, text=True, check=False)
        rows = {}
        if out.exists():
            with out.open() as handle:
                for row in csv.DictReader(handle):
                    rows[(float(row["tow"]), row["sat"])] = float(row["los_prob"])
        return result, rows

    def test_mask_lookup_pairs_epochs_with_the_nearest_image(self) -> None:
        result, rows = self.run_tool("tow,image\n100.2,mask_east.pgm\n")
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        # tow 101 is 0.8 s away (> 0.5 default) and tow 105 has no image: no rows.
        self.assertEqual({tow for tow, _ in rows}, {100.0})
        self.assertEqual(rows[(100.0, "G01")], 0.0)
        self.assertEqual(rows[(100.0, "G02")], 1.0)
        self.assertEqual(rows[(100.0, "J04")], 0.0)
        self.assertIn("with image: 1", result.stdout)

        result, rows = self.run_tool("tow,image\n100.2,mask_east.pgm\n", "--max-image-dt", "1.0")
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertEqual({tow for tow, _ in rows}, {100.0, 101.0})

    def test_heading_rotates_the_sky(self) -> None:
        # Image top faces south: the east satellite appears on the image's west (sky) side.
        _, rows = self.run_tool("tow,image,heading_deg\n100.0,mask_east.pgm,180\n")
        self.assertEqual(rows[(100.0, "G01")], 1.0)
        self.assertEqual(rows[(100.0, "G02")], 0.0)
        _, rows = self.run_tool("tow,image\n100.0,mask_east.pgm\n", "--heading-deg", "180")
        self.assertEqual(rows[(100.0, "G01")], 1.0)

    def test_sky_is_bright_masks_and_patch_fraction(self) -> None:
        _, rows = self.run_tool("tow,image\n100.0,sky_west.pgm\n", "--sky-is-bright")
        self.assertEqual(rows[(100.0, "G01")], 0.0)
        self.assertEqual(rows[(100.0, "G02")], 1.0)
        # Satellite on the building edge: a patch gives a fractional probability.
        _, rows = self.run_tool("tow,image\n100.0,mask_east.pgm\n", "--patch-radius", "6")
        self.assertGreater(rows[(100.0, "E03")], 0.2)
        self.assertLess(rows[(100.0, "E03")], 0.8)
        self.assertEqual(rows[(100.0, "G02")], 1.0)

    def test_opensky_difference_mask(self) -> None:
        sky_pixel = bytes([200, 150, 90])  # BGR order does not matter for the difference
        wall_pixel = bytes([80, 80, 80])

        def write_ppm(path: Path, east_pixel: bytes) -> None:
            row = sky_pixel * (SIZE // 2) + east_pixel * (SIZE // 2)
            with path.open("wb") as handle:
                handle.write(f"P6\n{SIZE} {SIZE}\n255\n".encode("ascii"))
                handle.write(row * SIZE)

        write_ppm(self.dir / "opensky.ppm", sky_pixel)
        write_ppm(self.dir / "frame.ppm", wall_pixel)
        result, rows = self.run_tool("tow,image\n100.0,frame.ppm\n",
                                     "--opensky", str(self.dir / "opensky.ppm"))
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertEqual(rows[(100.0, "G01")], 0.0)
        self.assertEqual(rows[(100.0, "G02")], 1.0)

    def test_errors_are_reported_without_crashing(self) -> None:
        result, _ = self.run_tool("tow,image\n100.0,missing.pgm\n")
        self.assertEqual(result.returncode, 1)
        self.assertIn("failed to read mask image", result.stderr)
        result = subprocess.run([str(BINARY), "--visibility", "x.csv"],
                                capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 1)
        self.assertIn("--images is required", result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2 if "-v" in sys.argv else 1)
