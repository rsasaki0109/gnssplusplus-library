#!/usr/bin/env python3
"""Cut LOD1 building solids out of OpenStreetMap around a point, as CityGML.

PLATEAU (fetch_plateau_area.py) covers Japan only. For anywhere else this
reads the OpenStreetMap buildings within --radius metres of --center and
extrudes each footprint from the ground to its height, in the same LOD1
CityGML subset that `libgnss::CityModel::loadCityGml` reads:

  fetch_osm_area.py out.gml --center 40.7553 -73.9855 --radius 250

The data comes from the OpenStreetMap API `map` call (one bounding box, at
most 50000 nodes; keep the radius to a few hundred metres), or from a saved
response with --input. Heights, in order: `height`, `building:levels`
(x --level-height, plus `roof:levels`), else --default-height. Footprints
are ways and multipolygon relations tagged `building` or `building:part`
(outer rings only; courtyards are filled). Where a building outline holds
parts (the tower and its podium), the parts replace it, and a part without
a height of its own takes the outline's. Every solid stands on the ground
(`min_height` is ignored), which is flat at height 0 (OpenStreetMap has no
terrain): pass the receiver's height relative to that ground.
Roofs and canopies on pillars (`building=roof`, ...) and underground
buildings (negative `layer`) are left out.

Source data: (c) OpenStreetMap contributors, ODbL 1.0
(https://www.openstreetmap.org/copyright). Files written by this script are a
derived database under the same licence.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

API = "https://api.openstreetmap.org/api/0.6/map"
USER_AGENT = "gnssplusplus-library fixture fetch (scripts/signal/fetch_osm_area.py)"
EARTH_RADIUS_M = 6378137.0


def parse_length(value: str | None) -> float | None:
    """A length tag in metres: "45", "45 m", "45.5m", "150'", "150 ft", "12'6\"". None if unreadable."""
    if not value:
        return None
    v = value.strip().lower().replace(",", ".")
    m = re.fullmatch(r"(\d+(?:\.\d+)?)\s*(m|meters?|metres?)?", v)
    if m:
        return float(m.group(1))
    m = re.fullmatch(r"(\d+(?:\.\d+)?)\s*(ft|feet|')", v)
    if m:
        return float(m.group(1)) * 0.3048
    m = re.fullmatch(r"(\d+)\s*'\s*(\d+(?:\.\d+)?)\s*\"", v)
    if m:
        return float(m.group(1)) * 0.3048 + float(m.group(2)) * 0.0254
    return None


def parse_count(value: str | None) -> float | None:
    if not value:
        return None
    m = re.fullmatch(r"\s*(\d+(?:\.\d+)?)\s*", value.replace(",", "."))
    return float(m.group(1)) if m else None


def building_height(tags: dict[str, str], level_height: float, default_height: float) -> tuple[float, str]:
    """(height in metres, which tag gave it)."""
    h = parse_length(tags.get("height"))
    if h is not None and h > 0:
        return h, "height"
    levels = parse_count(tags.get("building:levels"))
    if levels is not None and levels > 0:
        roof = parse_count(tags.get("roof:levels")) or 0.0
        return (levels + roof) * level_height, "levels"
    return default_height, "default"


# Not walls down to the street: canopies and roofs on pillars, and anything underground.
OPEN_BELOW = {"roof", "canopy", "carport"}


def is_building(tags: dict[str, str], key: str = "building") -> bool:
    b = tags.get(key)
    if b is None or b == "no" or b in OPEN_BELOW:
        return False
    if tags.get("location") == "underground" or (parse_count(tags.get("layer", "").lstrip("+")) is None
                                                  and tags.get("layer", "").startswith("-")):
        return False
    return True


def join_rings(ways: list[list[int]]) -> list[list[int]]:
    """Join way node lists into closed rings (relation outer members)."""
    rings = []
    pending = [list(w) for w in ways if len(w) >= 2]
    while pending:
        ring = pending.pop(0)
        changed = True
        while ring[0] != ring[-1] and changed:
            changed = False
            for i, w in enumerate(pending):
                if w[0] == ring[-1]:
                    ring += w[1:]
                elif w[-1] == ring[-1]:
                    ring += w[-2::-1]
                elif w[-1] == ring[0]:
                    ring = w[:-1] + ring
                elif w[0] == ring[0]:
                    ring = w[:0:-1] + ring
                else:
                    continue
                pending.pop(i)
                changed = True
                break
        if ring[0] == ring[-1] and len(ring) >= 4:
            rings.append(ring)
    return rings


def footprints(root: ET.Element, level_height: float, default_height: float, key: str = "building"):
    """Yield (id, [(lat, lon), ...] closed ring, height, source) for every `key` (building or building:part)."""
    nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in root.iter("node")}
    ways = {}
    way_tags = {}
    for w in root.iter("way"):
        ways[w.get("id")] = [nd.get("ref") for nd in w.iter("nd")]
        way_tags[w.get("id")] = {t.get("k"): t.get("v") for t in w.iter("tag")}

    def coords(refs):
        if any(r not in nodes for r in refs):
            return None
        return [nodes[r] for r in refs]

    for wid, refs in ways.items():
        tags = way_tags[wid]
        if not is_building(tags, key) or len(refs) < 4 or refs[0] != refs[-1]:
            continue
        ring = coords(refs)
        if ring:
            h, src = building_height(tags, level_height, default_height)
            yield f"w{wid}", ring, h, src

    for rel in root.iter("relation"):
        tags = {t.get("k"): t.get("v") for t in rel.iter("tag")}
        if tags.get("type") != "multipolygon" or not is_building(tags, key):
            continue
        outer = [ways[m.get("ref")] for m in rel.iter("member")
                 if m.get("type") == "way" and m.get("role") in ("outer", "") and m.get("ref") in ways]
        h, src = building_height(tags, level_height, default_height)
        for k, refs in enumerate(join_rings(outer)):
            ring = coords(refs)
            if ring:
                yield f"r{rel.get('id')}_{k}", ring, h, src


def local_xy(lat0: float, lon0: float):
    k_lat = math.pi / 180.0 * EARTH_RADIUS_M
    k_lon = k_lat * math.cos(math.radians(lat0))
    return lambda lat, lon: ((lon - lon0) * k_lon, (lat - lat0) * k_lat)


def signed_area(xy: list[tuple[float, float]]) -> float:
    return 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(xy, xy[1:]))


def solid_gml(ring: list[tuple[float, float]], height: float) -> str:
    """LOD1 solid: floor, roof and one wall per edge; ring closed and anticlockwise (east-north)."""
    def pos(points):
        return " ".join(f"{lat:.9f} {lon:.9f} {h:.2f}" for lat, lon, h in points)

    def surface(points):
        return (f"<gml:surfaceMember><gml:Polygon><gml:exterior><gml:LinearRing><gml:posList>{pos(points)}"
                "</gml:posList></gml:LinearRing></gml:exterior></gml:Polygon></gml:surfaceMember>")

    floor = [(lat, lon, 0.0) for lat, lon in reversed(ring)]
    roof = [(lat, lon, height) for lat, lon in ring]
    parts = [surface(floor), surface(roof)]
    for (a_lat, a_lon), (b_lat, b_lon) in zip(ring, ring[1:]):
        parts.append(surface([(a_lat, a_lon, 0.0), (b_lat, b_lon, 0.0), (b_lat, b_lon, height),
                              (a_lat, a_lon, height), (a_lat, a_lon, 0.0)]))
    return "\n".join(parts)


def inside(point: tuple[float, float], polygon: list[tuple[float, float]]) -> bool:
    x, y = point
    hit = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


def centroid(xy: list[tuple[float, float]]) -> tuple[float, float]:
    pts = xy[:-1]
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def solids(root: ET.Element, to_xy, level_height: float, default_height: float):
    """Outlines and parts merged: (id, ring, height, source); parts replace the outline they sit in."""
    outlines = [(bid, ring, h, src, [to_xy(*p) for p in ring])
                for bid, ring, h, src in footprints(root, level_height, default_height)]
    parts = [[bid, ring, h, src, [to_xy(*p) for p in ring]]
             for bid, ring, h, src in footprints(root, level_height, default_height, "building:part")]
    owner = [None] * len(parts)
    for k, part in enumerate(parts):
        c = centroid(part[4])
        for j, outline in enumerate(outlines):
            if inside(c, outline[4]):
                owner[k] = j
                break
    replaced = set(j for j in owner if j is not None)
    for k, part in enumerate(parts):
        j = owner[k]
        if part[3] == "default" and j is not None and outlines[j][3] != "default":
            part[2], part[3] = outlines[j][2], outlines[j][3]
        yield part[0], part[1], part[2], part[3]
    for j, outline in enumerate(outlines):
        if j not in replaced:
            yield outline[0], outline[1], outline[2], outline[3]


def convert(root: ET.Element, lat0: float, lon0: float, radius: float, level_height: float,
            default_height: float, source_note: str) -> tuple[str, dict[str, int]]:
    to_xy = local_xy(lat0, lon0)
    members = []
    stats = {"height": 0, "levels": 0, "default": 0}
    for bid, ring, height, src in solids(root, to_xy, level_height, default_height):
        xy = [to_xy(lat, lon) for lat, lon in ring]
        if not any(math.hypot(x, y) <= radius for x, y in xy):
            continue
        if abs(signed_area(xy)) < 1.0:
            continue
        if signed_area(xy) < 0:
            ring = ring[::-1]
        stats[src] += 1
        members.append(
            f'<core:cityObjectMember><bldg:Building gml:id="osm_{bid}">\n'
            f'<bldg:measuredHeight uom="m">{height:.1f}</bldg:measuredHeight>\n'
            "<bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>\n"
            f"{solid_gml(ring, height)}\n"
            "</gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid>\n"
            "</bldg:Building></core:cityObjectMember>")
    text = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<!-- LOD1 building solids extruded from OpenStreetMap footprints. (c) OpenStreetMap contributors, "
        "ODbL 1.0 (https://www.openstreetmap.org/copyright). -->\n"
        f"<!-- {source_note}; center {lat0} {lon0}; radius {radius} m; heights: {stats['height']} from height, "
        f"{stats['levels']} from building:levels x {level_height} m, {stats['default']} default {default_height} m; "
        "ground flat at 0. -->\n"
        '<core:CityModel xmlns:core="http://www.opengis.net/citygml/2.0" '
        'xmlns:bldg="http://www.opengis.net/citygml/building/2.0" xmlns:gml="http://www.opengis.net/gml">\n'
        + "\n".join(members)
        + "\n</core:CityModel>\n")
    return text, stats


def fetch(lat0: float, lon0: float, radius: float) -> bytes:
    margin = radius + 60.0
    dlat = margin / (math.pi / 180.0 * EARTH_RADIUS_M)
    dlon = dlat / math.cos(math.radians(lat0))
    bbox = f"{lon0 - dlon:.6f},{lat0 - dlat:.6f},{lon0 + dlon:.6f},{lat0 + dlat:.6f}"
    request = urllib.request.Request(f"{API}?bbox={bbox}", headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(request, timeout=120) as r:
        return r.read()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path, help="CityGML file to write")
    parser.add_argument("--center", nargs=2, type=float, required=True, metavar=("LAT", "LON"))
    parser.add_argument("--radius", type=float, default=250.0, help="metres (default 250)")
    parser.add_argument("--input", type=Path, help="a saved OSM API XML response instead of fetching")
    parser.add_argument("--save", type=Path, help="also keep the fetched OSM XML here")
    parser.add_argument("--level-height", type=float, default=3.2, help="metres per storey (default 3.2)")
    parser.add_argument("--default-height", type=float, default=10.0,
                        help="metres, for buildings with neither height nor levels (default 10)")
    args = parser.parse_args(argv)
    lat0, lon0 = args.center
    if args.input:
        data = args.input.read_bytes()
        note = f"Source: {args.input.name}"
    else:
        data = fetch(lat0, lon0, args.radius)
        note = "Source: OpenStreetMap API 0.6 map"
        if args.save:
            args.save.write_bytes(data)
    text, stats = convert(ET.fromstring(data), lat0, lon0, args.radius, args.level_height,
                          args.default_height, note)
    args.out.write_text(text, encoding="utf-8")
    total = sum(stats.values())
    print(f"{args.out}: {total} buildings ({stats['height']} height, {stats['levels']} levels, "
          f"{stats['default']} default)", file=sys.stderr)
    return 0 if total else 1


if __name__ == "__main__":
    sys.exit(main())
