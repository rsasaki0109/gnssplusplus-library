#!/usr/bin/env python3
"""Build the data of why.html: why a robot got so little RTK FIX, found on its own log.

    prepare_why.py --gml hk.gml --not-a-wall 22.30091,114.15572 --reference reference.csv \\
        --before old/track.pos --after new/track.pos --why why.json --numbers numbers.json \\
        --visibility visibility.csv --rover rover.24O --base base_1s.24o \\
        --models models --out <work>/why

FieldNav log 12-04-19 (https://github.com/Baoshan-Song/FieldNav), solved with the
Doppler slip check before and after it used the Dopplers at both ends of the interval
("after" with --max-consec-nonfix-reset 60).
why.json is from scripts/report/why_no_fix.py with the solver before the change.
reference.csv is the robot's reference at the antenna (tow,week,lat,lon).
visibility.csv is from gnss_visibility. numbers.json holds "drives" (the check on other logs). The picture is the aerial photo of
the Imagery Map API of the Lands Department of Hong Kong; its terms ask for the logo and
"Aerial Photograph from Lands Department" on the picture. models holds the 3D models of
city_models.py. --not-a-wall drops the footprint at
that point: the photo shows the edge of a raised square there. Needs curl, numpy, shapely, trimesh and Pillow.
"""

import argparse
import csv
import json
import math
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import city_models
import numpy as np
from PIL import Image
from shapely.geometry import Point, Polygon
from wall_sky import sky

HALF_M, ZOOM, TILE = 520.0, 20, 256
API = "https://mapapi.hkmapservice.gov.hk/gs/api/v1.0.0/xyz/imagery/WGS84"
LOGO = "https://api.hkmapservice.gov.hk/mapapi/landsdlogo.jpg"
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


def fetch(url, path):
    if not path.exists():
        subprocess.run(["curl", "-sfS", "-m", "30", "--retry", "2", "-o", str(path), url], check=True)
    return path


def photo(truth, lat0, lon0, out):
    """Join the photo tiles around the drive; returns metres of its west and north edges and per pixel."""
    k, c, n = 111320.0, math.cos(math.radians(lat0)), TILE * 2 ** ZOOM
    x = [((p[0] / k / c + lon0) + 180) / 360 * n for p in truth.values()]
    y = [(1 - math.asinh(math.tan(math.radians(p[1] / k + lat0))) / math.pi) / 2 * n for p in truth.values()]
    x0, x1, y0, y1 = int(min(x) // TILE) - 3, int(max(x) // TILE) + 3, int(min(y) // TILE) - 6, int(max(y) // TILE) + 3
    cache = out / "tiles"
    cache.mkdir(exist_ok=True)
    spots = [(i, j) for i in range(x0, x1 + 1) for j in range(y0, y1 + 1)]
    with ThreadPoolExecutor(3) as pool:
        files = list(pool.map(lambda t: fetch(f"{API}/{ZOOM}/{t[0]}/{t[1]}.png", cache / f"{t[0]}_{t[1]}.png"), spots))
    whole = Image.new("RGB", ((x1 - x0 + 1) * TILE, (y1 - y0 + 1) * TILE))
    for (i, j), f in zip(spots, files):
        whole.paste(Image.open(f).convert("RGB"), ((i - x0) * TILE, (j - y0) * TILE))
    whole.save(out / "photo.jpg", quality=92)
    fetch(LOGO, out / "logo.jpg")
    north = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y0 * TILE / n))))
    return {"west": (x0 * TILE / n * 360 - 180 - lon0) * k * c, "north": (north - lat0) * k,
            "m_per_px": 360 / n * k * c, "size": whole.size}


def solution(path):
    with open(path) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith("%")]
    return {round(float(r[1])): (float(r[5]), float(r[6]), int(r[8]) == 4) for r in rows}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("gml", "reference", "before", "after", "why", "numbers", "visibility", "rover", "base", "models", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    ap.add_argument("--not-a-wall", metavar="LAT,LON", action="append", default=[])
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
    for spot in a.not_a_wall:
        lat, lon = map(float, spot.split(","))
        kept = [s for s in shapes if not s[0].contains(Point((lon - lon0) * k * c, (lat - lat0) * k))]
        assert len(kept) == len(shapes) - 1, f"{spot}: {len(shapes) - len(kept)} footprints"
        shapes = kept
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
    runs = np.split(sorted(beside), np.flatnonzero(np.diff(sorted(beside)) > 1) + 1)
    first, last = (int(t) for t in max(runs, key=len)[[0, -1]])  # the longest stretch beside one building
    wall = min((q for q, _ in shapes), key=lambda q: q.distance(Point(truth[(first + last) // 2])))
    origin = city_models.hk1980(lat0, lon0)
    height = city_models.ground(a.models, origin, [r[1:3] for r in track])
    level = float(np.median([z for r, z in zip(track, height) if first <= r[0] <= last]))
    for r, z in zip(track, height):
        r[3] = round(z - level, 2)
    beside_wall = {r[0]: (r[1], r[2], r[3] + level) for r in track if first <= r[0] <= last}
    data["sky"] = sky(a.visibility, a.rover, a.base, beside_wall, city_models.near(a.models, origin, wall), first, last)
    data["wall"] = {"span": [first, last]}
    data["models"] = {"origin": [round(v, 2) for v in origin], "level": round(level, 2)}
    print(city_models.copy(a.models, a.out / "models"), "models")
    print({k: v for k, v in data["sky"].items() if k not in ("rows", "skyline")}, data["wall"]["span"])
    data["photo"] = photo(truth, lat0, lon0, a.out)
    (a.out / "data.json").write_text(json.dumps(data, ensure_ascii=False))
    print(f"{len(shapes)} footprints, {len(track)} s of track, {json.dumps(sides)}, {json.dumps(near)}, {len(tried)} changes")


if __name__ == "__main__":
    main()
