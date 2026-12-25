#!/usr/bin/env python3
"""Build the data of four.html: a robot's route simulated through a 3D city before it is driven.

    prepare_four.py --gml shinjuku.gml --pbf Tokyo.osm.pbf --result <rtk_plan.py out dir> --track plan.csv \\
        --clock 13:00 --drives drives.json --out <work>/four

Writes the ground (OpenStreetMap) and the buildings (PLATEAU LOD1, from
scripts/signal/fetch_plateau_area.py) around the plan's centre, and copies the
plan. drives.json holds the figures from recorded drives: "proof" and "trust"
(see from_result). The ground is drawn flat: every building stands on height 0. Bridges are
left out of the picture. Without --result it writes one with made-up numbers,
marked "placeholder", to lay out the page. Needs numpy, trimesh, mapbox_earcut,
shapely, osmium and Pillow.
"""

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from trimesh.creation import extrude_polygon

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "report"))
import rtk_plan  # noqa: E402
from osm_map import cut, draw  # noqa: E402

HALF_M, ZOOM = 520.0, 18
CENTRE = (35.6900, 139.6940)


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


def placeholder(shapes):
    """A plan with made-up numbers. Only the route and the walls are real."""
    rng = np.random.default_rng(4)
    line = LineString([(-30, 90), (-30, -100), (95, -100), (95, 90), (-30, 90)])
    speed, sats = 1.5, [(f"G{i:02d}", az, el) for i, (az, el) in enumerate(
        [(20, 62), (55, 31), (80, 48), (110, 22), (135, 57), (170, 35), (200, 71), (225, 28), (250, 44), (285, 60), (310, 25), (340, 40)], 1)]

    def hit(x, y, az, el):
        """Distance to a wall that blocks the direction, or None."""
        ray = LineString([(x, y), (x + 250 * math.sin(az), y + 250 * math.cos(az))])
        best = None
        for q, h in shapes:
            if q.intersects(ray):
                d = Point(x, y).distance(q.intersection(ray))
                if d * math.tan(el) < h - 1 and (best is None or d < best):
                    best = d
        return best

    def drive(boost):
        track, rays, chance = [], [], 0.5
        for t in range(int(line.length / speed)):
            p = line.interpolate(t * speed)
            if t % 2 == 0:
                count = [0, 0, 0]
                for sat, a, e in sats:
                    az, el = math.radians(a), math.radians(e)
                    d, r, state = hit(p.x, p.y, az, el), [0, 0, 0], 2
                    if d is not None:
                        back = hit(p.x, p.y, az + math.pi, el)
                        state = 1 if back and back < 45 else 0
                        if state:
                            r = [p.x - back * math.sin(az), p.y - back * math.cos(az), 1.5 + back * math.tan(el)]
                    count[state] += 1
                    rays.append([t, sat, a, e, state, *(round(v, 1) for v in r)])
            chance = 0.85 * chance + 0.15 * (1 if count[2] + boost > 6.5 else 0)
            track.append([t, round(p.x, 2), round(p.y, 2), 1.5, round(chance, 2), count[2], count[1], count[0]])
        return track, rays

    track, rays = drive(0)
    better, _ = drive(2.5)
    good = np.array([r[4] for r in track]) >= 0.5
    edge = np.flatnonzero(np.diff(np.r_[0, ~good, 0]))
    a, b = max(zip(edge[::2], edge[1::2]), key=lambda q: q[1] - q[0])
    share, best = float(good.mean()), float(np.mean([r[4] >= 0.5 for r in better]))
    return {"placeholder": True, "center": list(CENTRE), "start": "2026-01-01T10:00", "track": track, "rays": rays,
            "fix_share": share,
            "diagnosis": {"t0": int(a), "t1": int(b) - 1, "base": 0.11, "cause": "反射", "without": [
                {"name": "反射", "share": 0.77}, {"name": "追尾の途切れ", "share": 0.22}, {"name": "建物", "share": 0.99}]},
            "trust": {"t": int(np.flatnonzero(good)[rng.integers(20, 40)]), "error_m": 1.11, "drives": 9, "fix_epochs": 99999, "wrong": 111, "wrong_after": 11, "fix_lost_pct": 9},
            "recover": {"base": share, "best": 1, "track": better, "options": [
                {"kind": "time", "label": "11:11 発", "share": 0.55}, {"kind": "time", "label": "22:22 発", "share": best},
                {"kind": "wait", "label": "33 秒 待つ", "share": 0.66}, {"kind": "shift", "label": "4.4 m 寄せる", "share": 0.44}]},
            "proof": {"drives": 9, "km": 99.9, "segments": 999, "auc": 0.99, "fix_right_pct": 99, "nofix_right_pct": 99}}


CAUSES = {"nlos": "反射", "lock-breaks": "追尾の途切れ", "buildings": "建物"}


def from_result(folder, track_file, clock, drives):
    """The page's data from what rtk_plan.py wrote, and the figures from recorded drives."""
    plan = json.loads((folder / "plan.json").read_text())
    route = rtk_plan.read_track(track_file)
    lat0, lon0 = (round((min(r[i] for r in route) + max(r[i] for r in route)) / 2, 6) for i in (1, 2))
    k, runs, tow = 111320.0, folder / "runs", plan["start"]["tow"]

    def rows(name, file):
        with open(runs / name / file, newline="") as f:
            return list(csv.DictReader(f))

    def places(name):
        return {round(float(r["GPS TOW (s)"]), 1): r for r in rows(name, "reference.csv")}

    def east_north(r, lat="Latitude (deg)", lon="Longitude (deg)"):
        return (float(r[lon]) - lon0) * k * math.cos(math.radians(lat0)), (float(r[lat]) - lat0) * k

    def drive(name, route):
        """The route once a second with the chance of FIX of its segment."""
        graded = [{round(float(r["gps_tow"]), 1): r["grade"] == "A" for r in rows(f"{name}_{s + 1}", "track_graded.csv")}
                  for s in range(plan["seeds"])]
        truth = places(f"{name}_1")
        start = min(truth)
        epochs = [[(t - start, g.get(t, False), False, None, 0, 0) for t in sorted(truth)] for g in graded]
        segments = rtk_plan.segment_rows(epochs, route, 50.0)
        seen = {}
        for r in rows(f"{name}_1", "rays.csv"):
            n = seen.setdefault(round(float(r["tow"]), 1), [0, 0])
            n[r["los"] == "0"] += 1
        out = []
        for t in sorted(truth)[::5]:
            x, y = east_north(truth[t])
            part = next(q for q in segments if t - start <= q["to_s"] + 1e-6)
            clear, echo = seen.get(t, (0, 0))
            out.append([round(t - start, 1), round(x, 2), round(y, 2), round(float(truth[t]["Up (m)"]), 2),
                        round(part["fix"], 3), clear, echo, 0])
        return out

    track, sky = drive("plan", route), {}
    for r in rows("without_buildings_1", "rays.csv"):
        sky.setdefault(round(float(r["tow"]) - tow, 1), {})[r["sat"]] = r
    got = {}
    for r in rows("plan_1", "rays.csv"):
        got.setdefault(round(float(r["tow"]) - tow, 1), {})[r["sat"]] = r
    rays = []
    for q in track:  # a satellite of the open sky that is missing between the walls is blocked
        open_sky, seen = sky.get(q[0], {}), got.get(q[0], {})
        q[7] = len(set(open_sky) - set(seen))
        if q[0] % 2 == 0:
            for sat, r in sorted((open_sky | seen).items()):
                state = 0 if sat not in seen else 2 if r["los"] == "1" else 1
                rays.append([q[0], sat, float(r["azimuth_deg"]), float(r["elevation_deg"]), state,
                             *(round(float(r[c]), 1) if state == 1 else 0 for c in ("refl_e", "refl_n", "refl_u"))])

    worst = None  # the largest wrong FIX of the simulated drives
    for s in range(plan["seeds"]):
        truth = places(f"plan_{s + 1}")
        for r in rows(f"plan_{s + 1}", "track_graded.csv"):
            t = round(float(r["gps_tow"]), 1)
            if r["status"] == "4" and t in truth:
                (x, y), (u, v) = east_north(truth[t]), east_north(r, "lat_deg", "lon_deg")
                if worst is None or math.hypot(u - x, v - y) > worst[0]:
                    worst = (math.hypot(u - x, v - y), t - tow, [round(u - x, 2), round(v - y, 2)])
    wrong = worst is not None and worst[0] > plan["trust"]["limit_m"]
    stretch = plan["no_fix"][0]
    hour, minute = map(int, clock.split(":"))
    label = {"start": lambda v: f"{(hour + int(v)) % 24}:{minute:02d} 発", "stop": lambda v: f"{v:g} 秒 待つ",
             "shift": lambda v: f"{abs(v):g} m {'右' if v > 0 else '左'}へ"}
    # The best of each kind, best first.
    options = [next(o for o in plan["recover"] if o["kind"] == kind) for kind in label
               if any(o["kind"] == kind for o in plan["recover"])]
    options.sort(key=lambda o: -o["fix"])
    best = options[0]
    moved = {"start": lambda v: route, "shift": lambda v: rtk_plan.shifted(route, v),
             "stop": lambda v: rtk_plan.with_stop(route, max(0.1, stretch["from_s"]), v)}[best["kind"]](best["value"])
    return {"placeholder": False, "center": [lat0, lon0], "start": clock, "track": track, "rays": rays,
            "fix_share": plan["fix"],
            "diagnosis": {"t0": stretch["from_s"], "t1": stretch["to_s"], "base": stretch["fix"],
                          "cause": {v: CAUSES[k] for k, v in rtk_plan.CAUSES.items()}.get(stretch["cause"]),
                          "without": [{"name": CAUSES[c], "share": v} for c, v in stretch["fix_without"].items()]},
            "trust": {"t": worst[1] if wrong else track[len(track) // 2][0], "error_m": worst[0] if wrong else None,
                      **({"error_en": worst[2]} if wrong else {}), **drives["trust"]},
            "recover": {"base": plan["fix"], "best": 0, "track": drive(f"{best['kind']}_{best['value']:g}", moved),
                        "options": [{"kind": o["kind"], "label": label[o["kind"]](o["value"]), "share": o["fix"]}
                                    for o in options]},
            "proof": drives["proof"]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("gml", "pbf", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    ap.add_argument("--result", type=Path, help="--out-dir of rtk_plan.py; made-up numbers without it")
    ap.add_argument("--track", type=Path, help="the planned track given to rtk_plan.py")
    ap.add_argument("--drives", type=Path, help="figures from recorded drives")
    ap.add_argument("--clock", default="13:00", help="local time of the planned start (default 13:00)")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    plan = from_result(a.result, a.track, a.clock, json.loads(a.drives.read_text())) if a.result else None
    lat0, lon0 = plan["center"] if plan else CENTRE
    shapes = buildings(a.gml, lat0, lon0, HALF_M)
    plan = plan or placeholder(shapes)
    inside = sum(any(q.contains(Point(r[1:3])) for q, _ in shapes) for r in plan["track"])
    tri = np.concatenate([m.vertices[m.faces] for m in (extrude_polygon(q, h, engine="earcut") for q, h in shapes)])
    tri.astype("<f4").tofile(a.out / "city.bin")
    (a.out / "plan.json").write_text(json.dumps(plan, ensure_ascii=False))
    city = a.out / "city.json"
    if not (city.exists() and json.loads(city.read_text()).get("center") == [lat0, lon0]):  # the map takes a minute
        city.write_text(json.dumps({"center": [lat0, lon0], "basemap": ground(a.pbf, lat0, lon0, a.out)}))
    print(f"{len(shapes)} footprints, {len(tri)} triangles, {len(plan['track'])} s of track, {inside} points inside a building"
          + (", MADE-UP NUMBERS" if plan.get("placeholder") else ""))


if __name__ == "__main__":
    main()
