#!/usr/bin/env python3
"""Cut the LOD1 building solids around a point out of a PLATEAU CityGML file.

PLATEAU bldg files (EPSG:6697: latitude, longitude, height above Tokyo Bay
mean sea level) are 100+ MB per 1 km mesh and carry LOD0-LOD2 geometry and
many attributes. libgnss++ only needs the LOD1 solids (extruded footprints)
for ray tracing, so this writes a small CityGML holding just those, for the
buildings with any vertex within --radius metres of --center.

  extract_plateau_lod1.py 53394611_bldg_6697_op.gml out.gml \\
      --center 35.6812 139.7650 --radius 250

Source data: Project PLATEAU, MLIT (CC BY 4.0).
"""
from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

BUILDING = re.compile(r'<bldg:Building gml:id="([^"]+)">(.*?)</bldg:Building>', re.S)
SOLID = re.compile(r"<bldg:lod1Solid>(.*?)</bldg:lod1Solid>", re.S)
POSLIST = re.compile(r"<gml:posList[^>]*>([^<]+)</gml:posList>")
HEIGHT = re.compile(r'<bldg:measuredHeight uom="m">([^<]+)</bldg:measuredHeight>')


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--center", nargs=2, type=float, required=True, metavar=("LAT", "LON"))
    ap.add_argument("--radius", type=float, default=250.0, help="metres (default 250)")
    args = ap.parse_args()

    lat0, lon0 = args.center
    m_lat = 111_320.0
    m_lon = 111_320.0 * math.cos(math.radians(lat0))
    text = args.source.read_text(encoding="utf-8-sig")
    kept = []
    for match in BUILDING.finditer(text):
        gid, body = match.group(1), match.group(2)
        solid = SOLID.search(body)
        if not solid:
            continue
        rings = [list(map(float, p.split())) for p in POSLIST.findall(solid.group(1))]
        near = any(math.hypot((r[i] - lat0) * m_lat, (r[i + 1] - lon0) * m_lon) <= args.radius
                   for r in rings for i in range(0, len(r), 3))
        if not near:
            continue
        height = HEIGHT.search(body)
        kept.append((gid, height.group(1) if height else None, rings))

    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           "<!-- LOD1 building solids extracted from Project PLATEAU (MLIT), CC BY 4.0. -->",
           f"<!-- Source: {args.source.name}; center {lat0} {lon0}; radius {args.radius} m. -->",
           '<core:CityModel xmlns:core="http://www.opengis.net/citygml/2.0" '
           'xmlns:bldg="http://www.opengis.net/citygml/building/2.0" xmlns:gml="http://www.opengis.net/gml">',
           '<gml:boundedBy><gml:Envelope srsName="http://www.opengis.net/def/crs/EPSG/0/6697" srsDimension="3"/></gml:boundedBy>']
    for gid, height, rings in kept:
        out.append(f'<core:cityObjectMember><bldg:Building gml:id="{gid}">')
        if height:
            out.append(f'<bldg:measuredHeight uom="m">{height}</bldg:measuredHeight>')
        out.append("<bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>")
        for r in rings:
            pos = " ".join(f"{r[i]:.9f} {r[i + 1]:.9f} {r[i + 2]:.2f}" for i in range(0, len(r), 3))
            out.append(f"<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>{pos}"
                       "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>")
        out.append("</gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid></bldg:Building></core:cityObjectMember>")
    out.append("</core:CityModel>")
    args.output.write_text("\n".join(out) + "\n", encoding="utf-8")
    print(f"{len(kept)} buildings -> {args.output} ({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
