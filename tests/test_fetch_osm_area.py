#!/usr/bin/env python3
"""scripts/signal/fetch_osm_area.py on a hand-made OpenStreetMap response (no network)."""
from __future__ import annotations

import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "signal" / "fetch_osm_area.py"
sys.path.insert(0, str(SCRIPT.parent))

import fetch_osm_area as osm  # noqa: E402

LAT0, LON0 = 51.5, 0.0
D = 0.0002  # about 22 m north-south, 14 m east-west


def square(first_id: int, lat: float, lon: float, size: float = D, clockwise: bool = False) -> tuple[str, list[str]]:
    corners = [(lat, lon), (lat, lon + size), (lat + size, lon + size), (lat + size, lon)]
    if clockwise:
        corners.reverse()
    ids = [str(first_id + k) for k in range(4)]
    nodes = "".join(f'<node id="{i}" lat="{a}" lon="{b}"/>' for i, (a, b) in zip(ids, corners))
    return nodes, ids + [ids[0]]


def way(way_id: int, refs: list[str], tags: dict[str, str]) -> str:
    nds = "".join(f'<nd ref="{r}"/>' for r in refs)
    tg = "".join(f'<tag k="{k}" v="{v}"/>' for k, v in tags.items())
    return f'<way id="{way_id}">{nds}{tg}</way>'


def sample_osm() -> str:
    parts = []
    # 1: tower with a height in feet, drawn clockwise.
    n, r = square(100, LAT0, LON0, clockwise=True)
    parts += [n, way(1, r, {"building": "office", "height": "300 ft"})]
    # 2: storeys only.
    n, r = square(200, LAT0 + 3 * D, LON0)
    parts += [n, way(2, r, {"building": "yes", "building:levels": "5", "roof:levels": "1"})]
    # 3: no height at all.
    n, r = square(300, LAT0, LON0 + 3 * D)
    parts += [n, way(3, r, {"building": "yes"})]
    # 4: a canopy and 5: an underground garage: left out.
    n, r = square(400, LAT0 - 3 * D, LON0)
    parts += [n, way(4, r, {"building": "roof"})]
    n, r = square(500, LAT0 - 3 * D, LON0 + 3 * D)
    parts += [n, way(5, r, {"building": "yes", "layer": "-1"})]
    # 6: an outline holding a part: the part (no height of its own) replaces it.
    n, r = square(600, LAT0 + 3 * D, LON0 + 3 * D, size=2 * D)
    parts += [n, way(6, r, {"building": "yes", "height": "40"})]
    n, r = square(700, LAT0 + 3.5 * D, LON0 + 3.5 * D, size=D)
    parts += [n, way(7, r, {"building:part": "yes"})]
    # 8: a multipolygon building of two half rings.
    lat, lon = LAT0 + 6 * D, LON0 + 6 * D
    parts.append(f'<node id="800" lat="{lat}" lon="{lon}"/><node id="801" lat="{lat}" lon="{lon + D}"/>'
                 f'<node id="802" lat="{lat + D}" lon="{lon + D}"/><node id="803" lat="{lat + D}" lon="{lon}"/>')
    parts += [way(81, ["800", "801", "802"], {}), way(82, ["802", "803", "800"], {})]
    parts.append('<relation id="9"><member type="way" ref="81" role="outer"/>'
                 '<member type="way" ref="82" role="outer"/><tag k="type" v="multipolygon"/>'
                 '<tag k="building" v="yes"/><tag k="height" v="25 m"/></relation>')
    # 10: far outside the radius.
    n, r = square(1000, LAT0 + 0.01, LON0)
    parts += [n, way(10, r, {"building": "yes", "height": "99"})]
    return '<?xml version="1.0"?><osm version="0.6">' + "".join(parts) + "</osm>"


class FetchOsmAreaTest(unittest.TestCase):
    def test_parsers(self) -> None:
        self.assertAlmostEqual(osm.parse_length("300 ft"), 91.44)
        self.assertAlmostEqual(osm.parse_length("12'6\""), 3.81)
        self.assertEqual(osm.parse_length("45.5m"), 45.5)
        self.assertIsNone(osm.parse_length("tall"))
        h, src = osm.building_height({"building:levels": "5", "roof:levels": "1"}, 3.2, 10.0)
        self.assertAlmostEqual(h, 19.2)
        self.assertEqual(src, "levels")
        self.assertEqual(osm.building_height({}, 3.2, 10.0), (10.0, "default"))
        self.assertEqual(osm.join_rings([["1", "2", "3"], ["1", "4", "3"]]), [["1", "2", "3", "4", "1"]])

    def test_convert(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "area.osm"
            out = Path(tmp) / "area.gml"
            src.write_text(sample_osm(), encoding="utf-8")
            run = subprocess.run([sys.executable, str(SCRIPT), str(out), "--center", str(LAT0), str(LON0),
                                  "--radius", "200", "--input", str(src)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertIn("5 buildings (3 height, 1 levels, 1 default)", run.stderr)
            gml = out.read_text(encoding="utf-8")
        ids = re.findall(r'gml:id="osm_([^"]+)"', gml)
        self.assertEqual(sorted(ids), ["r9_0", "w1", "w2", "w3", "w7"])
        heights = dict(zip(ids, map(float, re.findall(r'<bldg:measuredHeight uom="m">([\d.]+)<', gml))))
        self.assertEqual(heights, {"w7": 40.0, "w1": 91.4, "w2": 19.2, "w3": 10.0, "r9_0": 25.0})
        self.assertIn("OpenStreetMap contributors", gml)
        # Floor, roof and four walls each; walls face outwards (anticlockwise footprint).
        tower = gml.split('osm_w1"')[1].split("</bldg:Building>")[0]
        self.assertEqual(tower.count("<gml:surfaceMember>"), 6)
        roof = [tuple(map(float, p.split()[:2])) for p in
                re.findall(r"(\S+ \S+) 91\.44", tower.split("<gml:posList>")[2].split("</gml:posList>")[0])]
        xy = [((lon - LON0) * 1e5, (lat - LAT0) * 1e5) for lat, lon in
              [(float(a), float(b)) for a, b in (p for p in roof)]]
        self.assertGreater(osm.signed_area(xy), 0)


if __name__ == "__main__":
    unittest.main()
