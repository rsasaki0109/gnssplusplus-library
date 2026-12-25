#!/usr/bin/env python3
"""Build the data of why.html: why a robot got so little RTK FIX, found on its own log.

    prepare_why.py --gml hk.gml --pbf hong_kong.osm.pbf --reference reference.csv \\
        --before old/track.pos --after new/track.pos --why why.json --numbers numbers.json --out <work>/why

FieldNav log 12-04-19 (https://github.com/Baoshan-Song/FieldNav), solved with the
Doppler slip check before and after it used the Dopplers at both ends of the interval
("after" with --max-consec-nonfix-reset 60).
why.json is from scripts/report/why_no_fix.py with the solver before the change.
reference.csv is the robot's reference at the antenna (tow,week,lat,lon).
numbers.json holds "flagged" (share of phases the check called a slip, standing and with a
change of speed) and "drives" (the check on other logs). The ground is OpenStreetMap, drawn
flat. Needs numpy, trimesh, mapbox_earcut, shapely, osmium and Pillow.
"""

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
from trimesh.creation import extrude_polygon

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "report"))
from osm_map import cut, draw  # noqa: E402

HALF_M, ZOOM = 520.0, 18
NEAR_M = 10.0  # "right beside a building"


def buildings(path, lat0, lon0, half):
    """LOD1 solids as (footprint in metres east and north of the centre, height)."""
    k = 111320.0
    text = Path(path).read_text(encoding="utf-8")
    out = []
    for block in re.findall(r"<bldg:Building .*?</bldg:Building>", text, re.S):
        rings = [np.array(p.split(), float).reshape(-1, 3) for p in re.findall(r"<gml:posList>(.*?)</gml:posList>", block)]
        if not rings:
            continue
        low, top = min(r[:, 2].min() for r in rings), max(r[:, 2].max() for r in rings)
        floor = [r for r in rings if np.ptp(r[:, 2]) < 0.01 and r[0, 2] - low < 0.01]
        for r in floor:
            p = np.column_stack([(r[:, 1] - lon0) * k * math.cos(math.radians(lat0)), (r[:, 0] - lat0) * k])
            if abs(p).max(1).min() > half or top - low < 2:
                continue
            shape = Polygon(p).buffer(0)
            out.extend((q, top - low) for q in getattr(shape, "geoms", [shape]) if q.area > 4)
    return out


def ground(pbf, lat0, lon0, out):
    """Draw the map; returns its corners (sw, se, nw, ne) in metres."""
    k, c = 111320.0, math.cos(math.radians(lat0))
    n = 256 * 2 ** ZOOM
    x, y = (lon0 + 180) / 360 * n, (1 - math.asinh(math.tan(math.radians(lat0))) / math.pi) / 2 * n
    half = HALF_M / (40075016.7 * c / n)
    x0, x1, y0, y1 = x - half, x + half, y - half, y + half

    def geo(px, py):
        return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * py / n)))), px / n * 360 - 180

    (s, w), (north, e) = geo(x0, y1), geo(x1, y0)
    draw(cut(pbf, (s, w, north, e)), (x0, y0, x1, y1), ZOOM, "night", (4096, 4096), buildings=False).save(out / "city.png")
    return [[round((q[1] - lon0) * k * c, 2), round((q[0] - lat0) * k, 2)] for q in (geo(x0, y1), geo(x1, y1), geo(x0, y0), geo(x1, y0))]


def solution(path):
    with open(path) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith("%")]
    return {round(float(r[1])): (float(r[5]), float(r[6]), int(r[8]) == 4) for r in rows}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("gml", "pbf", "reference", "before", "after", "why", "numbers", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    with open(a.reference, newline="") as f:
        rows = [[float(r[i]) for i in (0, 2, 3)] for r in list(csv.reader(f))[1:]]
    rows = [r for r in rows if abs(r[0] - round(r[0])) < 0.001]
    lat0, lon0 = ((min(r[i] for r in rows) + max(r[i] for r in rows)) / 2 for i in (1, 2))
    k, c = 111320.0, math.cos(math.radians(lat0))
    truth = {round(t): ((lon - lon0) * k * c, (lat - lat0) * k) for t, lat, lon in rows}
    why = json.loads(a.why.read_text())
    sides = {}
    for name in ("before", "after"):
        found = solution(getattr(a, name))
        off = [math.hypot((lon - lon0) * k * c - truth[t][0], (lat - lat0) * k - truth[t][1])
               for t, (lat, lon, fix) in found.items() if fix and t in truth]
        sides[name] = {"fix": len(off), "share": len(off) / why["epochs"], "wrong": sum(e > 0.5 for e in off),
                       "median_m": float(np.median(off)), "max_m": max(off), "at": found}
    shapes = buildings(a.gml, lat0, lon0, HALF_M)
    beside = {t for t, p in truth.items() if min(q.distance(Point(p)) for q, _ in shapes) < NEAR_M}
    near = {"limit_m": NEAR_M, "seconds": len(beside)}
    for name, side in sides.items():
        off = [math.hypot((lon - lon0) * k * c - truth[t][0], (lat - lat0) * k - truth[t][1])
               for t, (lat, lon, fix) in side["at"].items() if fix and t in beside]
        near[name] = {"share": len(off) / len(beside), "median_m": float(np.median(off)), "wrong": sum(e > 0.5 for e in off)}
    track = [[t, *(round(v, 2) for v in truth[t]), 0,
              *(int(sides[n]["at"].get(t, (0, 0, False))[2]) for n in ("before", "after")), int(t in beside)] for t in sorted(truth)]
    for side in sides.values():
        del side["at"]
    tried = [{"name": r["change"], "share": r["fix"] / why["epochs"]} for r in why["tried"]]
    data = {"track": track, "epochs": why["epochs"], "tried": tried, "helps": why["helps"], "near": near, **sides,
            **json.loads(a.numbers.read_text())}
    tri = np.concatenate([m.vertices[m.faces] for m in (extrude_polygon(q, h, engine="earcut") for q, h in shapes)])
    tri.astype("<f4").tofile(a.out / "city.bin")
    (a.out / "data.json").write_text(json.dumps(data, ensure_ascii=False))
    city = a.out / "city.json"
    if not (city.exists() and json.loads(city.read_text()).get("center") == [lat0, lon0]):  # the map takes a minute
        city.write_text(json.dumps({"center": [lat0, lon0], "basemap": ground(a.pbf, lat0, lon0, a.out)}))
    print(f"{len(shapes)} footprints, {len(track)} s of track, {json.dumps(sides)}, {json.dumps(near)}, {len(tried)} changes")


if __name__ == "__main__":
    main()
