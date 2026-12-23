#!/usr/bin/env python3
"""Build the data of blame.html from the sample localizer report.

    prepare_blame.py --score base.json --graded track_bridged.csv \\
        --gnss-input receiver.pos --osm osm.json --out <work>/blame

The UrbanNav Shinjuku drive, an excerpt ("street") and whole ("all"), each in a
local ENU frame: the localizer and our track, unmodified, plus the PLATEAU LOD2
buildings and a map drawn from OpenStreetMap data (scripts/report/osm_map.py).
Needs numpy, trimesh, scipy, DracoPy and Pillow.
"""

import argparse
import csv
import json
import math
import sys
import urllib.request
from pathlib import Path

import numpy as np

from prepare_scene import buildings, ecef

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "report"))
from osm_map import draw  # noqa: E402

TILESET = ("https://assets.cms.plateau.reearth.io/assets/60/2ddca9-285f-422c-b8e6-70661dfc6d49/13104_shinjuku-ku_pref_"
           "2025_citygml_1_op_bldg_3dtiles_13104_shinjuku-ku_lod2_no_texture/tileset.json")
CAR = "https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/CarConcept/glTF-Binary/CarConcept.glb"  # CC BY 4.0
CLIPS = {"street": (974.0, 1024.0), "all": (0.0, 1e9)}  # seconds from the log start
ANTENNA_M, ZOOM, HALF_M = 2.0, 18, {"street": 330.0, "all": 1150.0}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--score", type=Path, required=True)
    ap.add_argument("--graded", type=Path, required=True)
    ap.add_argument("--gnss-input", type=Path, required=True)
    ap.add_argument("--osm", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    cache = a.out / "cache"
    cache.mkdir(parents=True, exist_ok=True)
    if not (a.out / "car.glb").exists():
        urllib.request.urlretrieve(CAR, a.out / "car.glb")
    osm = json.loads(a.osm.read_text())
    score = json.loads(a.score.read_text())
    graded = list(csv.DictReader(open(a.graded)))
    t0 = float(graded[0]["gps_tow"])
    gnss = [(float(f[1]) - t0, float(f[5]), float(f[6]), float(f[7])) for f in (x.split() for x in open(a.gnss_input) if x[0] != "%")]
    out = {"clips": {}}
    for name, (b, e) in CLIPS.items():
        rows = [r for r in graded if b <= float(r["gps_tow"]) - t0 <= e and r["grade"] in "AD"]
        mid = rows[len(rows) // 2]
        lat0, lon0 = float(mid["lat_deg"]), float(mid["lon_deg"])
        if name == "all":
            lat0, lon0 = ((max(v) + min(v)) / 2 for v in ([float(r[k]) for r in rows] for k in ("lat_deg", "lon_deg")))
        h0 = float(np.median([g[3] for g in gnss if b <= g[0] <= e])) - ANTENNA_M
        origin = ecef(lat0, lon0, h0)
        la, lo = math.radians(lat0), math.radians(lon0)
        rot = np.array([[-math.sin(lo), math.cos(lo), 0],
                        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                        [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])

        def enu(points):
            p = np.array(points, float)
            return ((ecef(p[:, 0], p[:, 1], h0) - origin) @ rot.T)[:, :2].round(3).tolist()

        track = [[round(float(r["gps_tow"]) - t0, 2), *q] for r, q in zip(rows, enu([(r["lat_deg"], r["lon_deg"]) for r in rows]))]
        s = [r for r in score["series"] if b <= r["t"] <= e]
        loc = [[r["t"], *q, r["err"], r["input_err"]] for r, q in zip(s, enu([(r["lat"], r["lon"]) for r in s]))]
        n = 256 * 2 ** ZOOM
        x, y = (lon0 + 180) / 360 * n, (1 - math.asinh(math.tan(la)) / math.pi) / 2 * n
        half = HALF_M[name] / (40075016.7 * math.cos(la) / n)
        x0, x1, y0, y1 = x - half, x + half, y - half, y + half
        draw(osm, (x0, y0, x1, y1), ZOOM, "night", (4096, 4096), buildings=False).save(a.out / f"{name}.png")
        geo = lambda px, py: (math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * py / n)))), px / n * 360 - 180)
        buildings(TILESET, lat0, lon0, origin, rot, cache, a.out / f"{name}.bin", HALF_M[name] * (1 if name == "all" else 2))
        if name == "all":
            # The usable stretches from our track, the rest where the localizer put it; about one point per 3 m.
            ours, line = {r[0]: r[1:] for r in track}, []
            for r in loc:
                ok = round(r[0], 2) in ours
                q = ours[round(r[0], 2)] if ok else r[1:3]
                if not line or line[-1][3] != ok or math.dist(line[-1][1:3], q) > 3:
                    line.append([r[0], *q, ok])
            out["usable"] = [score["counts"]["judged"], score["counts"]["epochs"]]
            track, loc = line, []
        out["clips"][name] = {"track": track, "localizer": loc,
                              "basemap": enu([geo(x0, y1), geo(x1, y1), geo(x0, y0), geo(x1, y0)])}
        print(name, len(track), len(loc))
    (a.out / "scene.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()
