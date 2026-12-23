#!/usr/bin/env python3
"""Write the robot shot of blame.html into the scene made by prepare_blame.py.

A stretch of the FieldNav drive (AgileX Scout-Mini, West Kowloon, Hong Kong):
positions solved without corrections (gnss_spp) and with the base station
(gnss_solve), and the ground and buildings from OpenStreetMap. Lengths are
multiplied by SCALE so that both shots share camera and pin sizes; the printed
gap stays in metres. The 1 Hz positions are joined by a cubic, not smoothed.

    build/apps/gnss_spp --obs $ROVER --nav $NAV --out spp.pos
    build/apps/gnss_solve --rover $ROVER --base $BASE --nav $NAV --preset low-cost --no-kml --out rtk.pos
    prepare_robot.py --spp spp.pos --rtk rtk.pos --truth 1104gugong_xsens.txt --pbf hong_kong.osm.pbf --out <work>/blame

ROVER and NAV come from https://github.com/Baoshan-Song/FieldNav. BASE is
station HKSC at 1 s (Lands Department, Hong Kong; CSDI Portal). The bundled
30 s base file solves only one epoch in 30.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from trimesh.creation import extrude_polygon

from prepare_scene import ecef

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "report"))
from osm_map import cut, draw  # noqa: E402

T0, T1, STEP = 101078 + 840, 101078 + 896, 0.2  # GPS time of week
SCALE, HALF_M, ZOOM, LEVEL_M = 3.0, 200.0, 19, 3.5


def positions(path):
    rows = np.array([[float(x) for x in line.split()[:5]] for line in open(path) if line[0] != "%"])
    return rows[(rows[:, 1] >= T0 - 3) & (rows[:, 1] <= T1 + 3), 1:]


def truth(path):
    out = []
    for line in open(path):
        f = line.split()
        if len(f) == 14 and f[0].isdigit() and T0 - 3 <= float(f[1]) <= T1 + 3:
            out.append([float(x) for x in f[1:5]])
    return np.array(out)


def solids(pbf, bbox, enu):
    """Buildings as ENU triangles, extruded to their tagged height or level count."""
    import osmium
    from shapely.geometry import Polygon

    s, w, n, e = bbox
    tris = []

    def metres(tags):
        try:
            if "height" in tags:
                return float(tags["height"].split()[0].rstrip("m"))
            return float(tags["building:levels"]) * LEVEL_M
        except (KeyError, ValueError):
            return 8.0

    class Handler(osmium.SimpleHandler):
        def area(self, o):
            if o.tags.get("building", "no") == "no":
                return
            for ring in o.outer_rings():
                pts = [(p.lat, p.lon) for p in ring]
                if not any(s < a < n and w < b < e for a, b in pts):
                    continue
                shape = Polygon(enu(pts), [enu([(p.lat, p.lon) for p in h]) for h in o.inner_rings(ring)]).buffer(0)
                for part in getattr(shape, "geoms", [shape]):
                    if part.area > 4:
                        mesh = extrude_polygon(part, metres(o.tags), engine="earcut")
                        tris.append(mesh.vertices[mesh.faces])

    Handler().apply_file(str(pbf), locations=True)
    return np.concatenate(tris)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("spp", "rtk", "truth", "pbf", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    a = ap.parse_args()
    spp, rtk, ref = positions(a.spp), positions(a.rtk), truth(a.truth)
    mid = ref[len(ref) // 2, 1:]
    lon0, r = math.atan2(mid[1], mid[0]), math.hypot(mid[0], mid[1])
    lat0 = math.atan2(mid[2], r * (1 - 6.69437999014e-3))
    for _ in range(5):
        nu = 6378137 / math.sqrt(1 - 6.69437999014e-3 * math.sin(lat0) ** 2)
        h0 = r / math.cos(lat0) - nu
        lat0 = math.atan2(mid[2] + 6.69437999014e-3 * nu * math.sin(lat0), r)
    la, lo = lat0, lon0
    lat0, lon0 = math.degrees(la), math.degrees(lo)
    rot = np.array([[-math.sin(lo), math.cos(lo), 0],
                    [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)]])

    def flat(xyz):
        return (np.asarray(xyz) - mid) @ rot.T

    def enu(points):
        p = np.array(points, float)
        return flat(ecef(p[:, 0], p[:, 1], h0))

    t = np.arange(T0, T1 + 1e-6, STEP)
    red, white = (CubicSpline(x[:, 0], flat(x[:, 1:]))(t) for x in (spp, rtk))
    for name, x in (("without corrections", spp), ("with base station", rtk)):
        err = np.hypot(*(flat(x[:, 1:]) - np.stack([np.interp(x[:, 0], ref[:, 0], c) for c in flat(ref[:, 1:]).T], 1)).T)
        print(f"{name}: {len(x)} epochs, error median {np.median(err):.2f}, max {err.max():.2f} m")
    gap = np.hypot(*(red - white).T)
    n = 256 * 2 ** ZOOM
    x, y = (lon0 + 180) / 360 * n, (1 - math.asinh(math.tan(la)) / math.pi) / 2 * n
    half = HALF_M / (40075016.7 * math.cos(la) / n)
    x0, x1, y0, y1 = x - half, x + half, y - half, y + half

    def geo(px, py):
        return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * py / n)))), px / n * 360 - 180

    (s, w), (nn, e) = geo(x0, y1), geo(x1, y0)
    draw(cut(a.pbf, (s, w, nn, e)), (x0, y0, x1, y1), ZOOM, "night", (4096, 4096), buildings=False).save(a.out / "street.png")
    d = 0.004
    tri = solids(a.pbf, (lat0 - d, lon0 - d, lat0 + d, lon0 + d), enu) * SCALE
    tri.astype("<f4").tofile(a.out / "street.bin")
    scene = json.loads((a.out / "scene.json").read_text())
    rows = lambda p, *more: np.column_stack([t - T0, p * SCALE, *more]).round(3).tolist()  # noqa: E731
    scene["clips"]["street"] = {
        "scale": SCALE, "track": rows(white), "localizer": rows(red, gap),
        "basemap": (enu([geo(x0, y1), geo(x1, y1), geo(x0, y0), geo(x1, y0)]) * SCALE).tolist()}
    (a.out / "scene.json").write_text(json.dumps(scene))
    print(len(tri), "triangles; gap every 5 s:", gap[::25].round(1).tolist())


if __name__ == "__main__":
    main()
