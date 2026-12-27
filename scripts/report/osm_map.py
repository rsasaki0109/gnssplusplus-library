#!/usr/bin/env python3
"""Draw a street map from an OpenStreetMap extract, without a tile server.

    osm_map.py --pbf Tokyo.osm.pbf --bbox S W N E --out osm.json

cuts the roads, railways, water, parks, buildings and station names of an area
out of an extract (e.g. https://download.bbbike.org/osm/bbbike/Tokyo/); draw()
turns them into an image. The OSM tile servers do not allow fetching tiles
ahead of time, hence the data. The map must carry "(c) OpenStreetMap
contributors" and openstreetmap.org/copyright. Cutting needs osmium, drawing
Pillow.
"""

import argparse
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

# Drawn width in metres where the way has no lane count, and rank (0 = major).
ROADS = {"motorway": (14, 0), "trunk": (14, 0), "primary": (13, 0), "secondary": (11, 1), "tertiary": (8, 1),
         "motorway_link": (6, 0), "trunk_link": (6, 0), "primary_link": (6, 0), "secondary_link": (6, 1), "tertiary_link": (6, 1),
         "unclassified": (5.5, 2), "residential": (5, 2), "living_street": (4, 2), "service": (3, 2),
         "pedestrian": (4, 3), "footway": (1.6, 3), "path": (1.6, 3), "steps": (1.6, 3), "cycleway": (1.6, 3)}
STYLES = {
    "light": {"land": "#f4f5f7", "park": "#e3efdf", "water": "#cfe0ee", "building": "#e6e8ec", "rail": "#b9bfc9", "case": "#bcc4d0",
              "road": ["#ffffff"] * 3 + ["#eceef2"], "text": "#5a6577", "halo": "#ffffff"},
    "night": {"land": "#121c2f", "park": "#13242f", "water": "#0d1a35", "building": "#17243c", "rail": "#24324d", "case": "#33476c",
              "road": ["#202e49", "#1e2b45", "#1b2740", "#182338"], "text": None, "halo": None},
}


def cut(pbf, bbox):
    """Features of the area as {"areas": [...], "lines": [...], "names": [...]}, coordinates [lat, lon]."""
    import osmium

    s, w, n, e = bbox

    def near(pts):
        return (min(p[0] for p in pts) <= n and max(p[0] for p in pts) >= s
                and min(p[1] for p in pts) <= e and max(p[1] for p in pts) >= w)

    out = {"areas": [], "lines": [], "names": []}

    class Handler(osmium.SimpleHandler):
        def node(self, o):
            if o.tags.get("railway") == "station" and "name" in o.tags and near([(o.location.lat, o.location.lon)]):
                out["names"].append([o.tags["name"], o.location.lat, o.location.lon])

        def way(self, o):
            t = o.tags
            road = t.get("highway") in ROADS and t.get("area") != "yes"
            rail = t.get("railway") in ("rail", "light_rail", "monorail")
            if not (road or rail) or t.get("tunnel") == "yes" and not road:
                return
            pts = [(round(p.lat, 7), round(p.lon, 7)) for p in o.nodes if p.location.valid()]
            if len(pts) < 2 or not near(pts):
                return
            width, rank = ROADS[t["highway"]] if road else (1.5, 9)
            if road and t.get("lanes", "").isdigit():
                width = max(width if rank == 3 else 3, 3.2 * int(t["lanes"]))
            layer = t.get("layer", "0")
            layer = int(layer) if layer.lstrip("-").isdigit() else 0
            if t.get("tunnel") == "yes" and layer < 0:
                return
            out["lines"].append({"rank": rank, "width": width, "layer": layer, "pts": pts})

        def area(self, o):
            t = o.tags
            kind = ("building" if t.get("building", "no") != "no" else "water" if t.get("natural") == "water" else
                    "park" if t.get("leisure") in ("park", "garden", "pitch") or t.get("landuse") in ("grass", "forest")
                    or t.get("natural") == "wood" else None)
            if not kind:
                return
            for outer in o.outer_rings():
                pts = [(round(p.lat, 7), round(p.lon, 7)) for p in outer]
                if near(pts):
                    out["areas"].append({"kind": kind, "pts": pts,
                                         "holes": [[(round(p.lat, 7), round(p.lon, 7)) for p in r] for r in o.inner_rings(outer)]})

    Handler().apply_file(str(pbf), locations=True)
    return out


def draw(data, box, zoom, style, size, font=None, buildings=True):
    """Image of box = (x0, y0, x1, y1) in Web Mercator pixels of this zoom, size[0] pixels wide."""
    c, (x0, y0, x1, y1), n = STYLES[style], box, 256 * 2 ** zoom
    ss = 2  # drawn larger, then reduced
    k = size[0] * ss / (x1 - x0)
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - (y0 + y1) / n))))
    px_per_m = k * n / (40075016.7 * math.cos(math.radians(lat)))

    def xy(p):
        return (((p[1] + 180) / 360 * n - x0) * k,
                ((1 - math.asinh(math.tan(math.radians(p[0]))) / math.pi) / 2 * n - y0) * k)

    img = Image.new("RGB", (size[0] * ss, size[1] * ss), c["land"])
    d = ImageDraw.Draw(img)
    for kind in ("park", "water", "building"):
        for a in data["areas"]:
            if a["kind"] == kind and (buildings or kind != "building"):
                if not a["holes"]:
                    d.polygon([xy(p) for p in a["pts"]], fill=c[kind])
                    continue
                mask = Image.new("1", img.size)
                m = ImageDraw.Draw(mask)
                m.polygon([xy(p) for p in a["pts"]], fill=1)
                for h in a["holes"]:
                    m.polygon([xy(p) for p in h], fill=0)
                img.paste(c[kind], (0, 0), mask)

    def line(pts, width, fill):
        width = max(1, round(width))
        d.line(pts, fill=fill, width=width, joint="curve")
        if width > 3:
            for x, y in (pts[0], pts[-1]):
                d.ellipse((x - width / 2, y - width / 2, x + width / 2, y + width / 2), fill=fill)

    for layer in sorted({q["layer"] for q in data["lines"]}):
        ways = [(q, [xy(p) for p in q["pts"]]) for q in sorted(data["lines"], key=lambda q: -q["rank"]) if q["layer"] == layer]
        for q, pts in ways:
            if q["rank"] < 3:
                line(pts, q["width"] * px_per_m + 2 * max(ss * 0.8, 0.35 * px_per_m), c["case"])
        for q, pts in ways:
            line(pts, max(q["width"] * px_per_m, ss), c["rail"] if q["rank"] == 9 else c["road"][q["rank"]])
    if c["text"] and font:
        f, used = ImageFont.truetype(str(font), round(size[0] * ss / 62)), []
        for name, *p in data["names"]:
            b = d.textbbox(xy(p), name, font=f, anchor="mm")
            if b[0] < 0 or b[1] < 0 or b[2] > img.width or b[3] > img.height or any(
                    b[0] < u[2] and u[0] < b[2] and b[1] < u[3] and u[1] < b[3] for u in used):
                continue
            used.append(b)
            d.text(xy(p), name, font=f, anchor="mm", fill=c["text"], stroke_width=3 * ss, stroke_fill=c["halo"])
    return img.resize(size, Image.LANCZOS)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pbf", type=Path, required=True)
    ap.add_argument("--bbox", type=float, nargs=4, metavar=("S", "W", "N", "E"), required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    data = cut(a.pbf, a.bbox)
    a.out.write_text(json.dumps(data, ensure_ascii=False))
    print({k: len(v) for k, v in data.items()})


if __name__ == "__main__":
    main()
