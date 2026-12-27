"""Real buildings, trees and terrain for why.html: Open3Dhk of the Lands Department, Hong Kong.

The models are the textured glTF of the 3D Visualisation Map, one zip per 1:1000 map sheet. The
download page (https://3d.map.gov.hk/mapviewer/app/download-api) makes the link after its terms
are accepted; they ask for the source and the Government's ownership to be shown. Unzip the
sheets into one directory, <models>/<TYPE>/<id>/<id>.gltf. Needs numpy, trimesh and Pillow.
"""

import json
import math
import shutil
from pathlib import Path

import numpy as np
from PIL import Image

Image.MAX_IMAGE_PIXELS = None


def hk1980(lat, lon):
    """WGS 84 degrees to Hong Kong 1980 Grid (east, north) in metres, good to about a metre."""
    a, e2 = 6378388.0, 2 / 297.0 - 1 / 297.0**2
    lat0, lon0 = math.radians(22 + 18 / 60 + 43.68 / 3600), math.radians(114 + 10 / 60 + 42.80 / 3600)
    p, d = math.radians(lat + 5.5 / 3600), math.radians(lon - 8.8 / 3600) - lon0

    def meridian(x):
        return a * ((1 - e2 / 4 - 3 * e2**2 / 64) * x - (3 * e2 / 8 + 3 * e2**2 / 32) * math.sin(2 * x)
                    + 15 * e2**2 / 256 * math.sin(4 * x))

    nu = a / math.sqrt(1 - e2 * math.sin(p) ** 2)
    psi = (1 - e2 * math.sin(p) ** 2) / (1 - e2)
    east = nu * d * math.cos(p) + nu * d**3 / 6 * math.cos(p) ** 3 * (psi - math.tan(p) ** 2)
    return 836694.05 + east, 819069.80 + meridian(p) - meridian(lat0) + nu * math.sin(p) * d * d / 2 * math.cos(p)


def load(path, origin):
    """Vertices (metres east, north of the origin and above the datum) and faces of one model."""
    import trimesh
    m = trimesh.load(path, process=False).to_geometry()
    v = m.vertices
    return np.column_stack([v[:, 0] - origin[0], -v[:, 2] - origin[1], v[:, 1]]), m.faces


def hit(triangles, start, way):
    """Metres along a ray to the first triangle, or None."""
    e1, e2 = triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    h = np.cross(way, e2)
    det = (e1 * h).sum(1)
    ok = abs(det) > 1e-9
    f, s = 1 / np.where(ok, det, 1), start - triangles[:, 0]
    q = np.cross(s, e1)
    u, v, t = f * (s * h).sum(1), f * (q @ way), f * (e2 * q).sum(1)
    t = t[ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0.2)]
    return float(t.min()) if len(t) else None


def ground(models, origin, points):
    """Height of the terrain under each point: the nearest vertex (they are about 2 m apart)."""
    v = np.concatenate([load(p, origin)[0] for p in sorted(models.glob("TERRAIN*/*/*.gltf"))])
    return [float(v[np.argmin(((v[:, :2] - p) ** 2).sum(1)), 2]) for p in np.asarray(points)]


def near(models, origin, shape, margin=60):
    """Triangles of the buildings within margin metres of the shape."""
    from shapely.geometry import box
    found = []
    for path in sorted(models.glob("BUILDING/*/*.gltf")):
        v, faces = load(path, origin)
        if box(*v[:, :2].min(0), *v[:, :2].max(0)).distance(shape) < margin:
            found.append(v[faces])
    return np.concatenate(found)


def copy(models, out):
    """Copy the models for the page, with pictures that fit in memory."""
    pixels = {"TERRAIN": 8192, "VEGETATION": 1024}
    shutil.rmtree(out, ignore_errors=True)
    names = []
    for path in sorted(models.glob("*/*/*.gltf")):
        kind = path.parts[-3].split("(")[0]
        if kind == "WATERBODY":
            continue
        to = out / path.stem
        to.mkdir(parents=True)
        for f in path.parent.iterdir():
            if f.suffix.lower() in (".jpg", ".png"):
                im = Image.open(f)
                im.thumbnail((pixels.get(kind, 2048),) * 2)
                im.save(to / f.name, quality=90)
            elif f.suffix == ".gltf":
                g = json.loads(f.read_text())
                for m in g.get("materials", []):  # some name a picture that is not in the file
                    skin = m.get("pbrMetallicRoughness", {})
                    use = skin.get("baseColorTexture")
                    if use and g["textures"][use["index"]]["source"] >= len(g["images"]):
                        del skin["baseColorTexture"]
                (to / f.name).write_text(json.dumps(g))
            else:
                shutil.copy(f, to / f.name)
        names.append([kind, path.stem])
    (out / "models.json").write_text(json.dumps(names))
    return len(names)
