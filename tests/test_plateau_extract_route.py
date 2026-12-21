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


    def test_lod2_keeps_wall_roof_and_installation_outer_rings(self) -> None:
        def ring(*pts: tuple[float, float, float], tag: str = "exterior") -> str:
            pos = " ".join(f"{lat} {lon} {h}" for lat, lon, h in pts + pts[:1])
            return (f"<gml:{tag}><gml:LinearRing><gml:posList>{pos}</gml:posList></gml:LinearRing></gml:{tag}>")

        box = "".join(f"<gml:surfaceMember><gml:Polygon>{ring((35.68, 139.76, z), (35.68, 139.7601, z), (35.6801, 139.7601, z))}"
                      "</gml:Polygon></gml:surfaceMember>" for z in (0, 10))
        wall = ("<bldg:boundedBy><bldg:WallSurface gml:id=\"w\"><bldg:lod2MultiSurface><gml:MultiSurface>"
                "<gml:surfaceMember><gml:Polygon>"
                + ring((35.68, 139.76, 0), (35.68, 139.7601, 0), (35.68, 139.7601, 10), (35.68, 139.76, 10))
                + ring((35.68, 139.76002, 2), (35.68, 139.76004, 2), (35.68, 139.76004, 4), tag="interior")
                + "</gml:Polygon></gml:surfaceMember></gml:MultiSurface></bldg:lod2MultiSurface>"
                "</bldg:WallSurface></bldg:boundedBy>")
        roof = ("<bldg:boundedBy><bldg:RoofSurface gml:id=\"r\"><bldg:lod2MultiSurface><gml:MultiSurface>"
                "<gml:surfaceMember><gml:Polygon>"
                + ring((35.68, 139.76, 10), (35.68, 139.7601, 10), (35.6801, 139.7601, 12))
                + "</gml:Polygon></gml:surfaceMember></gml:MultiSurface></bldg:lod2MultiSurface>"
                "</bldg:RoofSurface></bldg:boundedBy>")
        sign = ("<bldg:outerBuildingInstallation><bldg:BuildingInstallation gml:id=\"i\"><bldg:lod2Geometry>"
                "<gml:MultiSurface><gml:surfaceMember><gml:Polygon>"
                + ring((35.68, 139.76, 3), (35.68, 139.76001, 3), (35.68, 139.76001, 5))
                + "</gml:Polygon></gml:surfaceMember></gml:MultiSurface></bldg:lod2Geometry>"
                "</bldg:BuildingInstallation></bldg:outerBuildingInstallation>")
        source_text = ('<core:CityModel><core:cityObjectMember><bldg:Building gml:id="b1">'
                       f"<bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>{box}"
                       "</gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid>"
                       f"{wall}{roof}{sign}</bldg:Building></core:cityObjectMember></core:CityModel>")
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            source = tmp / "src.gml"
            source.write_text(source_text)
            where = ["--center", "35.68", "139.76", "--radius", "100"]
            plain = subprocess.run([sys.executable, str(SCRIPT), str(source), str(tmp / "a.gml"), *where],
                                   check=True, capture_output=True, text=True)
            self.assertNotIn("LOD2", plain.stdout)
            self.assertNotIn("WallSurface", (tmp / "a.gml").read_text())
            with_lod2 = subprocess.run([sys.executable, str(SCRIPT), str(source), str(tmp / "b.gml"), *where,
                                        "--lod2"], check=True, capture_output=True, text=True)
            self.assertIn("1 buildings (1 with LOD2 walls)", with_lod2.stdout)
            out = (tmp / "b.gml").read_text()
            for tag in ("bldg:WallSurface", "bldg:RoofSurface", "bldg:BuildingInstallation", "bldg:lod1Solid"):
                self.assertIn(f"<{tag}>", out)
            self.assertNotIn("interior", out)  # the window hole is dropped
            # Re-extracting the cut keeps it (fetch_plateau_area.py merges cuts this way).
            subprocess.run([sys.executable, str(SCRIPT), str(tmp / "b.gml"), str(tmp / "c.gml"), *where, "--lod2"],
                           check=True, capture_output=True, text=True)
            self.assertEqual((tmp / "c.gml").read_text().split("\n")[3:], out.split("\n")[3:])

if __name__ == "__main__":
    unittest.main()
