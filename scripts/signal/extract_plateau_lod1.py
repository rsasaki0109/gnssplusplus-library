#!/usr/bin/env python3
"""Cut the LOD1 building solids (and bridges) around a point out of PLATEAU CityGML.

PLATEAU bldg files (EPSG:6697: latitude, longitude, height above Tokyo Bay
mean sea level) are 100+ MB per 1 km mesh and carry LOD0-LOD2 geometry and
many attributes. libgnss++ only needs the LOD1 solids (extruded footprints)
for ray tracing, so this writes a small CityGML holding just those, for the
buildings with any vertex within --radius metres of --center, or inside
--box (south west north east, degrees). Several mesh files can be merged
into one output; a building found in more than one is written once.

PLATEAU brid files (bridges and elevated roads, LOD2 surfaces) can be given
as sources too: every surface of a bridge with a vertex in the selection is
kept, and libgnss++ uses them to block signals from above.

  extract_plateau_lod1.py 53394611_bldg_6697_op.gml out.gml \\
      --center 35.6812 139.7650 --radius 250
  extract_plateau_lod1.py 53394611_bldg_6697_op.gml 53394621_bldg_6697_op.gml \\
      out.gml --box 35.6800 139.7610 35.6870 139.7760
  extract_plateau_lod1.py *_bldg_6697_op.gml *_brid_6697_op.gml out.gml \\
      --route PPC-Dataset/tokyo/run1/reference.csv --radius 300

--route keeps what lies within --radius metres of a drive: a CSV whose third
and fourth columns are latitude and longitude (PPC reference.csv layout),
several files allowed.

--lod2 also keeps each building's LOD2 surfaces where the source has them:
the WallSurface and RoofSurface polygons and the outer building
installations (balconies, eaves, signs, rooftop equipment), outer
boundaries only (window holes are dropped, so a wall stays closed). The
LOD1 solid is kept as well; `gnss city-nlos --lod2` then traces against the
LOD2 walls and still takes the footprint from LOD1.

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
BRIDGE = re.compile(r'<brid:Bridge gml:id="([^"]+)">(.*?)</brid:Bridge>', re.S)
HEIGHT = re.compile(r'<bldg:measuredHeight uom="m">([^<]+)</bldg:measuredHeight>')
EXTERIOR = re.compile(r"<gml:exterior>\s*<gml:LinearRing[^>]*>\s*<gml:posList[^>]*>([^<]+)</gml:posList>")
LOD2_PARTS = {
    "WallSurface": re.compile(r"<bldg:WallSurface[ >].*?</bldg:WallSurface>", re.S),
    "RoofSurface": re.compile(r"<bldg:RoofSurface[ >].*?</bldg:RoofSurface>", re.S),
    "BuildingInstallation": re.compile(r"<bldg:BuildingInstallation[ >].*?</bldg:BuildingInstallation>", re.S),
}


def lod2_surfaces(body: str) -> dict[str, list[list[float]]]:
    """Outer rings of the LOD2 wall / roof / installation polygons of one building."""
    out: dict[str, list[list[float]]] = {}
    for kind, pattern in LOD2_PARTS.items():
        rings = []
        for part in pattern.findall(body):
            if "lod2" not in part:
                continue
            rings += [list(map(float, p.split())) for p in EXTERIOR.findall(part)]
        if rings:
            out[kind] = rings
    return out


def poslist(r: list[float]) -> str:
    return " ".join(f"{r[i]:.9f} {r[i + 1]:.9f} {r[i + 2]:.3f}" for i in range(0, len(r), 3))


def polygons(rings: list[list[float]]) -> str:
    return "".join(f"<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>{poslist(r)}"
                   "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>" for r in rings)


def read_route(paths: list[Path]) -> list[tuple[float, float]]:
    """(lat, lon) of every row of the route CSVs (columns 3 and 4, header skipped)."""
    points = []
    for path in paths:
        for line in path.read_text().splitlines()[1:]:
            cols = line.split(",")
            if len(cols) >= 4:
                points.append((float(cols[2]), float(cols[3])))
    return points


def route_corridor(points: list[tuple[float, float]], radius_m: float):
    """inside(lat, lon): within radius_m of any route point (bucketed by a radius_m grid)."""
    lat0 = points[0][0]
    m_lat = 111_320.0
    m_lon = 111_320.0 * math.cos(math.radians(lat0))
    cells: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for lat, lon in points:
        n, e = lat * m_lat, lon * m_lon
        cells.setdefault((int(n // radius_m), int(e // radius_m)), []).append((n, e))

    def inside(lat: float, lon: float) -> bool:
        n, e = lat * m_lat, lon * m_lon
        cn, ce = int(n // radius_m), int(e // radius_m)
        return any(math.hypot(n - pn, e - pe) <= radius_m
                   for i in (-1, 0, 1) for j in (-1, 0, 1) for pn, pe in cells.get((cn + i, ce + j), ()))
    return inside


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", type=Path, nargs="+", metavar="SOURCE... OUTPUT",
                    help="one or more PLATEAU bldg files, then the output file")
    where = ap.add_mutually_exclusive_group(required=True)
    where.add_argument("--center", nargs=2, type=float, metavar=("LAT", "LON"))
    where.add_argument("--box", nargs=4, type=float, metavar=("SOUTH", "WEST", "NORTH", "EAST"))
    where.add_argument("--route", type=Path, nargs="+", metavar="CSV",
                       help="drive(s) to keep a corridor around (lat, lon in columns 3 and 4)")
    ap.add_argument("--radius", type=float, default=250.0,
                    help="metres around --center or around the --route (default 250)")
    ap.add_argument("--lod2", action="store_true",
                    help="also keep the LOD2 wall, roof and installation surfaces")
    args = ap.parse_args()
    if len(args.files) < 2:
        ap.error("give at least one source file and the output file")
    sources, args.output = args.files[:-1], args.files[-1]

    if args.center:
        lat0, lon0 = args.center
        m_lat = 111_320.0
        m_lon = 111_320.0 * math.cos(math.radians(lat0))

        def inside(lat: float, lon: float) -> bool:
            return math.hypot((lat - lat0) * m_lat, (lon - lon0) * m_lon) <= args.radius
        selection = f"center {lat0} {lon0}; radius {args.radius} m"
    elif args.route:
        inside = route_corridor(read_route(args.route), args.radius)
        selection = f"route {' '.join(p.name for p in args.route)}; corridor {args.radius} m"
    else:
        south, west, north, east = args.box

        def inside(lat: float, lon: float) -> bool:
            return south <= lat <= north and west <= lon <= east
        selection = f"box {south} {west} {north} {east}"

    kept = []
    seen = set()
    for source in sources:
        text = source.read_text(encoding="utf-8-sig")
        for match in BUILDING.finditer(text):
            gid, body = match.group(1), match.group(2)
            if gid in seen:
                continue
            solid = SOLID.search(body)
            if not solid:
                continue
            rings = [list(map(float, p.split())) for p in POSLIST.findall(solid.group(1))]
            if not any(inside(r[i], r[i + 1]) for r in rings for i in range(0, len(r), 3)):
                continue
            seen.add(gid)
            height = HEIGHT.search(body)
            kept.append((gid, height.group(1) if height else None, rings,
                         lod2_surfaces(body) if args.lod2 else {}))

    bridges = []
    for source in sources:
        text = source.read_text(encoding="utf-8-sig")
        for match in BRIDGE.finditer(text):
            gid, body = match.group(1), match.group(2)
            if gid in seen:
                continue
            rings = [list(map(float, p.split())) for p in POSLIST.findall(body)]
            if not any(inside(r[i], r[i + 1]) for r in rings for i in range(0, len(r), 3)):
                continue
            seen.add(gid)
            bridges.append((gid, rings))

    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           ("<!-- LOD1 and LOD2 building geometry and bridge surfaces extracted from Project PLATEAU (MLIT), "
            "CC BY 4.0. -->" if args.lod2 else
            "<!-- LOD1 building solids and bridge surfaces extracted from Project PLATEAU (MLIT), CC BY 4.0. -->"),
           f"<!-- Source: {', '.join(s.name for s in sources)}; {selection}. -->",
           '<core:CityModel xmlns:core="http://www.opengis.net/citygml/2.0" '
           'xmlns:bldg="http://www.opengis.net/citygml/building/2.0" '
           'xmlns:brid="http://www.opengis.net/citygml/bridge/2.0" xmlns:gml="http://www.opengis.net/gml">',
           '<gml:boundedBy><gml:Envelope srsName="http://www.opengis.net/def/crs/EPSG/0/6697" srsDimension="3"/></gml:boundedBy>']
    with_lod2 = 0
    for gid, height, rings, lod2 in kept:
        out.append(f'<core:cityObjectMember><bldg:Building gml:id="{gid}">')
        if height:
            out.append(f'<bldg:measuredHeight uom="m">{height}</bldg:measuredHeight>')
        out.append("<bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>")
        for r in rings:
            pos = " ".join(f"{r[i]:.9f} {r[i + 1]:.9f} {r[i + 2]:.2f}" for i in range(0, len(r), 3))
            out.append(f"<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>{pos}"
                       "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>")
        out.append("</gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid>")
        for kind in ("WallSurface", "RoofSurface"):
            if kind in lod2:
                out.append(f"<bldg:boundedBy><bldg:{kind}><bldg:lod2MultiSurface><gml:MultiSurface>"
                           f"{polygons(lod2[kind])}</gml:MultiSurface></bldg:lod2MultiSurface></bldg:{kind}>"
                           "</bldg:boundedBy>")
        if "BuildingInstallation" in lod2:
            out.append("<bldg:outerBuildingInstallation><bldg:BuildingInstallation><bldg:lod2Geometry>"
                       f"<gml:MultiSurface>{polygons(lod2['BuildingInstallation'])}</gml:MultiSurface>"
                       "</bldg:lod2Geometry></bldg:BuildingInstallation></bldg:outerBuildingInstallation>")
        with_lod2 += "WallSurface" in lod2
        out[-1] += "</bldg:Building></core:cityObjectMember>"
    for gid, rings in bridges:
        out.append(f'<core:cityObjectMember><brid:Bridge gml:id="{gid}"><brid:lod2MultiSurface><gml:MultiSurface>')
        for r in rings:
            pos = " ".join(f"{r[i]:.9f} {r[i + 1]:.9f} {r[i + 2]:.2f}" for i in range(0, len(r), 3))
            out.append(f"<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>{pos}"
                       "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>")
        out.append("</gml:MultiSurface></brid:lod2MultiSurface></brid:Bridge></core:cityObjectMember>")
    out.append("</core:CityModel>")
    args.output.write_text("\n".join(out) + "\n", encoding="utf-8")
    lod2_note = f" ({with_lod2} with LOD2 walls)" if args.lod2 else ""
    print(f"{len(kept)} buildings{lod2_note}, {len(bridges)} bridges -> {args.output} "
          f"({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
