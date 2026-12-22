#!/usr/bin/env python3
"""Build the data of blame.html from the sample localizer report.

    prepare_blame.py --score base.json --graded track_bridged.csv \\
        --gnss-input receiver.pos --out <work>/blame

Two excerpts of the UrbanNav Shinjuku drive, each in its own ENU frame: the
localizer, its GNSS input and our track, unmodified, plus the PLATEAU LOD2
buildings and the GSI map around them. Needs numpy, trimesh, scipy, DracoPy
and Pillow.
"""

import argparse
import csv
import io
import json
import math
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

from prepare_scene import buildings, ecef

TILESET = ("https://assets.cms.plateau.reearth.io/assets/60/2ddca9-285f-422c-b8e6-70661dfc6d49/13104_shinjuku-ku_pref_"
           "2025_citygml_1_op_bldg_3dtiles_13104_shinjuku-ku_lod2_no_texture/tileset.json")
CLIPS = {"gnss": (974.0, 1024.0), "software": (1902.0, 1982.0)}  # seconds from the log start
ANTENNA_M, ZOOM, HALF_M = 2.0, 18, 330.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--score", type=Path, required=True)
    ap.add_argument("--graded", type=Path, required=True)
    ap.add_argument("--gnss-input", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    cache = a.out / "cache"
    cache.mkdir(parents=True, exist_ok=True)
    score = json.loads(a.score.read_text())
    graded = list(csv.DictReader(open(a.graded)))
    t0 = float(graded[0]["gps_tow"])
    gnss = [(float(f[1]) - t0, float(f[5]), float(f[6]), float(f[7])) for f in (x.split() for x in open(a.gnss_input) if x[0] != "%")]
    out = {"deviations": [{k: d[k] for k in ("start_s", "end_s", "max_m", "cause")} for d in score["deviations"]],
           "check": score["check"], "clips": {}}
    for name, (b, e) in CLIPS.items():
        rows = [r for r in graded if b <= float(r["gps_tow"]) - t0 <= e and r["grade"] in "AD"]
        mid = rows[len(rows) // 2]
        lat0, lon0 = float(mid["lat_deg"]), float(mid["lon_deg"])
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
        g = [r for r in gnss if b <= r[0] <= e]
        n = 256 * 2 ** ZOOM
        x, y = (lon0 + 180) / 360 * n, (1 - math.asinh(math.tan(la)) / math.pi) / 2 * n
        half = HALF_M / (40075016.7 * math.cos(la) / n)
        tx, ty = range(int((x - half) // 256), int((x + half) // 256) + 1), range(int((y - half) // 256), int((y + half) // 256) + 1)
        img = Image.new("RGB", (len(tx) * 256, len(ty) * 256))
        for i in tx:
            for j in ty:
                path = cache / f"gsi_{ZOOM}_{i}_{j}.png"
                if not path.exists():
                    path.write_bytes(urllib.request.urlopen(f"https://cyberjapandata.gsi.go.jp/xyz/pale/{ZOOM}/{i}/{j}.png", timeout=30).read())
                img.paste(Image.open(io.BytesIO(path.read_bytes())).convert("RGB"), ((i - tx[0]) * 256, (j - ty[0]) * 256))
        img.save(a.out / f"{name}.png")
        geo = lambda px, py: (math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * py / n)))), px / n * 360 - 180)
        x0, x1, y0, y1 = tx[0] * 256, (tx[-1] + 1) * 256, ty[0] * 256, (ty[-1] + 1) * 256
        buildings(TILESET, lat0, lon0, origin, rot, cache, a.out / f"{name}.bin")
        out["clips"][name] = {"track": track, "localizer": loc, "gnss": [[round(r[0], 2), *q] for r, q in zip(g, enu([(r[1], r[2]) for r in g]))],
                              "basemap": enu([geo(x0, y1), geo(x1, y1), geo(x0, y0), geo(x1, y0)])}
        print(name, len(track), len(loc), len(g))
    (a.out / "scene.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()
