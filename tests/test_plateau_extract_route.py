#!/usr/bin/env python3
"""extract_plateau_lod1.py --route keeps the buildings near a drive."""
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "signal" / "extract_plateau_lod1.py"
SOURCE = ROOT / "tests" / "fixtures" / "plateau" / "marunouchi_lod1.gml"
BUILDING = re.compile(r'<bldg:Building gml:id="([^"]+)">')


def extract(out: Path, *where: str) -> set[str]:
    subprocess.run([sys.executable, str(SCRIPT), str(SOURCE), str(out), *where],
                   check=True, capture_output=True, text=True)
    return set(BUILDING.findall(out.read_text()))


class ExtractRouteTest(unittest.TestCase):
    def test_route_corridor_is_a_subset_that_grows_with_the_radius(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            route = tmp / "reference.csv"
            # PPC reference.csv layout: TOW, week, lat, lon, ...; a 150 m drive north
            rows = ["GPS TOW (s),GPS Week,Latitude (deg),Longitude (deg),Ellipsoid Height (m)"]
            rows += [f"{100 + i},2324,{35.6800 + i * 0.0001:.6f},139.7650,40.0" for i in range(15)]
            route.write_text("\n".join(rows) + "\n")
            everything = set(BUILDING.findall(SOURCE.read_text()))
            near = extract(tmp / "near.gml", "--route", str(route), "--radius", "30")
            wide = extract(tmp / "wide.gml", "--route", str(route), "--radius", "120")
            self.assertTrue(near, "a 30 m corridor through Marunouchi holds buildings")
            self.assertLess(len(near), len(wide))
            self.assertLess(len(wide), len(everything))
            self.assertTrue(near <= wide <= everything)
            # the corridor is not just a circle around the first point
            first_only = extract(tmp / "first.gml", "--center", "35.6800", "139.7650", "--radius", "30")
            self.assertTrue(first_only < near)


if __name__ == "__main__":
    unittest.main()
