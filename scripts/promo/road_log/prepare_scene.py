#!/usr/bin/env python3
"""Build scene.json and buildings.bin for the road-log promo video.

Reads the tracked Odaiba replay (docs/odaiba_hero_{trace,sky}.json) and fetches
the PLATEAU LOD2 buildings around it. Everything is written in a local ENU
frame (metres) whose origin is the first reference epoch at 42 m ellipsoidal
height. Solver positions are never shifted, scaled or smoothed.

Needs numpy, trimesh, scipy and DracoPy.
"""

import argparse
import hashlib
import io
import json
import math
import struct
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urljoin

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[3]
A, E2 = 6378137.0, 6.69437999014e-3
RADIUS_M = 650.0


def ecef(lat, lon, h):
    lat, lon = np.radians(lat), np.radians(lon)
    n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return np.stack([(n + h) * np.cos(lat) * np.cos(lon), (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1 - E2) + h) * np.sin(lat)], -1)


def buildings(tileset, lat0, lon0, origin, rot, cache, target, radius=RADIUS_M):
    """Write the PLATEAU buildings around a point as ENU triangles (float32)."""
    def fetch(url):
        path = cache / hashlib.sha256(url.encode()).hexdigest()
        if not path.exists():
            req = urllib.request.Request(url, headers={"User-Agent": "promo-scene-builder"})
            with urllib.request.urlopen(req, timeout=60) as r:
                path.write_bytes(r.read())
        return path.read_bytes()

    la = math.radians(lat0)
    d = math.degrees(radius / 6.37e6)
    box = np.radians([lon0 - d / math.cos(la), lat0 - d, lon0 + d / math.cos(la), lat0 + d])
    urls = []

    def collect(node, refine="REPLACE"):
        r = node["boundingVolume"]["region"]
        if r[2] < box[0] or r[0] > box[2] or r[3] < box[1] or r[1] > box[3]:
            return
        refine = node.get("refine", refine)
        kids = node.get("children", [])
        if "content" in node and (not kids or refine == "ADD"):
            urls.append(urljoin(tileset, node["content"].get("uri") or node["content"]["url"]))
        for k in kids:
            collect(k, refine)

    collect(json.loads(fetch(tileset))["root"])
    yup = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    tris = []
    for blob in ThreadPoolExecutor(4).map(fetch, urls):
        ftj, ftb, btj, btb = struct.unpack("<4I", blob[12:28])
        feature = json.loads(blob[28:28 + ftj])
        glb = blob[28 + ftj + ftb + btj + btb:]
        gltf = json.loads(glb[20:20 + struct.unpack("<I", glb[12:16])[0]])
        center = gltf.get("extensions", {}).get("CESIUM_RTC", {}).get(
            "center", feature.get("RTC_CENTER", [0, 0, 0]))
        m = trimesh.load_scene(io.BytesIO(glb), file_type="glb", process=False).to_mesh()
        v = (m.vertices @ yup.T + np.array(center) - origin) @ rot.T
        tris.append(v[m.faces])
    tri = np.concatenate(tris)
    tri = tri[np.linalg.norm(tri.mean(1)[:, :2], axis=1) < radius]
    tri.astype("<f4").tofile(target)
    print(len(urls), "tiles,", len(tri), "triangles, z", tri[..., 2].min(), tri[..., 2].max())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    out = p.parse_args().out
    cache = out / "cache"
    cache.mkdir(parents=True, exist_ok=True)

    trace = json.loads((ROOT / "docs/odaiba_hero_trace.json").read_text())
    sky = json.loads((ROOT / "docs/odaiba_hero_sky.json").read_text())
    t0, t1 = trace["start"], trace["end"]
    first = next(r for r in trace["reference"] if r[0] >= t0)
    lat0, lon0, h0 = first[2], first[1], trace["groundHeight"]
    origin = ecef(lat0, lon0, h0)
    la, lo = math.radians(lat0), math.radians(lon0)
    rot = np.array([[-math.sin(lo), math.cos(lo), 0],
                    [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                    [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])

    def enu(lat, lon, h=h0):
        return (ecef(np.asarray(lat, float), np.asarray(lon, float), h) - origin) @ rot.T

    def track(rows):
        rows = [r for r in rows if t0 - 1e-6 <= r[0] <= t1 + 1e-6]
        xy = enu([r[2] for r in rows], [r[1] for r in rows])
        return [[round(r[0] - t0, 3), round(float(x[0]), 4), round(float(x[1]), 4), r[4], r[5]]
                for r, x in zip(rows, xy)]

    w, s, e, n = trace["basemapBounds"]
    corners = enu([s, s, n, n], [w, e, w, e])[:, :2].round(3).tolist()  # SW SE NW NE
    scene = {
        "duration": t1 - t0,
        "reference": track(trace["reference"]),  # last column: heading, deg
        "rtklib": track(trace["rtklib"]),        # last column: horizontal error, m
        "libgnss": track(trace["libgnss"]),
        "metrics": trace["metrics"],
        "basemap": corners,
        "sky": [{"t": round(f["time"] - t0, 3),
                 "sats": [[q["id"], q["az_deg"], q["el_deg"], q["model_status"]] for q in f["satellites"]]}
                for f in sky["frames"]],
    }
    (out / "scene.json").write_text(json.dumps(scene))

    buildings(trace["tilesetUrl"], lat0, lon0, origin, rot, cache, out / "buildings.bin")


if __name__ == "__main__":
    main()
