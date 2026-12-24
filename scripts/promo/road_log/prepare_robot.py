#!/usr/bin/env python3
"""Build the data of blame.html from the FieldNav robot log.

AgileX Scout-Mini, West Kowloon, Hong Kong. A stretch with
positions solved without corrections (gnss_spp) and with the base station
(track_bridged.csv), the whole drive by grade, and the ground and buildings from OpenStreetMap. Lengths are
multiplied by a scale that suits the camera and pin sizes; the printed
gap stays in metres. The uncorrected 1 Hz positions are smoothed for the picture
(SMOOTH_M); the count of epochs inside the building uses them as computed.

    build/apps/gnss_spp --obs $ROVER --nav $NAV --out spp.pos
    prepare_robot.py --spp spp.pos --graded track_bridged.csv --imu imu.csv --truth 1104gugong_xsens.txt --pbf hong_kong.osm.pbf --out <work>/blame

ROVER and NAV come from https://github.com/Baoshan-Song/FieldNav. BASE is
station HKSC at 1 s (Lands Department, Hong Kong; CSDI Portal). The bundled
30 s base file solves only one epoch in 30. scripts/report/README.md makes
track_bridged.csv. Needs numpy, scipy, trimesh, mapbox_earcut, shapely, osmium and Pillow.
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline, UnivariateSpline
from shapely.geometry import Point, Polygon
from trimesh.creation import extrude_polygon

from prepare_scene import ecef

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "report"))
import bridge_track  # noqa: E402
from osm_map import cut, draw  # noqa: E402

T0, T1, STEP = 101078 + 944, 101078 + 1012, 0.2  # GPS time of week
SMOOTH_M = 0.7
# Antenna from the point the truth describes, ahead and to the right: the lever arms in the head of the truth file.
AHEAD_M, RIGHT_M = 0.13, -0.17
FIX_RADIUS_M = 2.4477 * 0.05  # 95 % of the 5 cm bridge_track.py gives a FIX
SCALE, HALF_M, ZOOM, LEVEL_M = 3.0, 200.0, 19, 3.5
WHOLE_SCALE, WHOLE_HALF_M = 3.3, 460.0
E2 = 6.69437999014e-3
EXAMPLE = 104172  # the hidden FIX shown
GAP = 102144  # the last FIX before the stretch shown


def positions(path, t0=T0 - 3, t1=T1 + 3):
    rows = np.array([[float(x) for x in line.split()[:5]] for line in open(path) if line[0] != "%"])
    return rows[(rows[:, 1] >= t0) & (rows[:, 1] <= t1), 1:]


def truth(path, t0=T0 - 3, t1=T1 + 3):
    out = []
    for line in open(path):
        f = line.split()
        if len(f) == 14 and f[0].isdigit() and t0 <= float(f[1]) <= t1:
            out.append([float(f[i]) for i in (1, 2, 3, 4, 8)])
    return np.array(out)


def antenna(ref, t, flat):
    """True antenna positions at t."""
    at = flat(np.column_stack([np.interp(t, ref[:, 0], ref[:, i]) for i in (1, 2, 3)]))
    h = np.interp(t, ref[:, 0], np.unwrap(np.radians(ref[:, 4])))
    return at + AHEAD_M * np.column_stack([np.sin(h), np.cos(h)]) + RIGHT_M * np.column_stack([np.cos(h), -np.sin(h)])


def footprints(pbf, bbox, enu):
    """Buildings as (ENU polygon, tagged height or level count in metres)."""
    import osmium

    s, w, n, e = bbox
    out = []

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
                if any(s < a < n and w < b < e for a, b in pts):
                    shape = Polygon(enu(pts), [enu([(p.lat, p.lon) for p in h]) for h in o.inner_rings(ring)]).buffer(0)
                    out.extend((part, metres(o.tags)) for part in getattr(shape, "geoms", [shape]) if part.area > 4)

    Handler().apply_file(str(pbf), locations=True)
    return out


def solids(shapes):
    meshes = [extrude_polygon(shape, height, engine="earcut") for shape, height in shapes]
    return np.concatenate([m.vertices[m.faces] for m in meshes])


def hidden_tests(graded, imu_file):
    """The runs of FIX bridge_track.py hides to test its own circle, and one of them as a picture.
    Assumes a noise scale of 1, what bridge_track.py prints for this log."""
    _, imu, _, fixes, times, (_, _, e, n) = bridge_track.load(graded, imu_file)
    found = bridge_track.check_runs(imu, fixes, times, (e, n), 1.0)
    tests = [(-off / radius).round(3).tolist() for _, off, radius, *_ in found]
    print(f"hidden runs of FIX: {len(tests)}, inside the circle {sum(math.hypot(*q) <= 1 for q in tests)}")
    seen, _, radius, pos, sig = next(f for f in found if times[f[0][0]] == EXAMPLE)
    k = seen[0]
    t = np.array([q[0] for q in imu])
    near = np.flatnonzero((abs(t - EXAMPLE) < 75) & np.isfinite(sig))[::10]
    others = [q for q in fixes if abs(times[q] - EXAMPLE) < 75 and q not in seen]
    return {"tests": tests, "radius": round(radius, 3), "answer": (np.array(fixes[k]) - pos[k]).round(3).tolist(),
            "path": np.column_stack([t[near] - EXAMPLE, pos[near] - pos[k]]).round(3).tolist(),
            "fixes": [[round(times[q] - EXAMPLE, 1), *(np.array(fixes[q]) - pos[k]).round(3).tolist()] for q in others]}


def gaps(graded, imu_file, error):
    """Every stretch of 35 to 150 s without FIX that is usable throughout: the measured error with the
    FIX before it alone, and after the smoother; the one after GAP in full. error(t, lat/lon) in metres."""
    rows, imu, _, fixes, times, (lat0, lon0, e, n) = bridge_track.load(graded, imu_file)
    both, sig = bridge_track.smooth(imu, fixes, (e, n))
    keys, found = sorted(fixes), []
    for p, q in zip(keys, keys[1:]):
        inside = [r["grade"] for r in rows if times[p] < float(r["gps_tow"]) < times[q]]
        if not 35 <= times[q] - times[p] <= 150 or len(inside) < 0.9 * (times[q] - times[p]) or set(inside) != {"D"}:
            continue
        try:
            ahead, _ = bridge_track.smooth(imu[:q], {k: v for k, v in fixes.items() if k <= p}, (e, n))
        except StopIteration:  # not 5 m from the start yet
            continue
        pick = np.arange(p, q, 10)
        t = np.array([imu[k][0] for k in pick])
        one, two = (error(t, np.column_stack([lat0 + x[pick, 1] / n, lon0 + x[pick, 0] / e])) for x in (ahead, both))
        radius = bridge_track.RADIUS95 * np.hypot(sig[pick], bridge_track.A_SIGMA)
        length = float(np.hypot(*np.diff(both[p:q + 1], axis=0).T).sum())
        found.append((times[p], times[q] - times[p], length, one, two, np.column_stack([t - times[p], one, two, radius])))
    _, seconds, length, one, two, lines = next(f for f in found if f[0] == GAP)
    median = [float(np.median(np.concatenate([f[i] for f in found]))) for i in (3, 4)]
    print(f"{len(found)} gaps, error median {median[0]:.3f} m from one side, {median[1]:.3f} m smoothed; "
          f"shown: {seconds:.0f} s, {length:.0f} m, error up to {one.max():.3f} and {two.max():.3f} m")
    return {"s": seconds, "m": round(length, 1), "lines": lines.round(3).tolist(), "count": len(found), "median": median}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("spp", "graded", "imu", "truth", "pbf", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    def clip(name, mid, half_m, zoom, scale):
        """Draw the ground, extrude the buildings; returns the frame's functions and the clip."""
        r = math.hypot(mid[0], mid[1])
        lo, la = math.atan2(mid[1], mid[0]), math.atan2(mid[2], r * (1 - E2))
        for _ in range(5):
            nu = 6378137 / math.sqrt(1 - E2 * math.sin(la) ** 2)
            h0 = r / math.cos(la) - nu
            la = math.atan2(mid[2] + E2 * nu * math.sin(la), r)
        lat0, lon0 = math.degrees(la), math.degrees(lo)
        rot = np.array([[-math.sin(lo), math.cos(lo), 0],
                        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)]])

        def flat(xyz):
            return (np.asarray(xyz) - mid) @ rot.T

        def enu(points):
            p = np.array(points, float)
            return flat(ecef(p[:, 0], p[:, 1], h0))

        n = 256 * 2 ** zoom
        x, y = (lon0 + 180) / 360 * n, (1 - math.asinh(math.tan(la)) / math.pi) / 2 * n
        half = half_m / (40075016.7 * math.cos(la) / n)
        x0, x1, y0, y1 = x - half, x + half, y - half, y + half

        def geo(px, py):
            return math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * py / n)))), px / n * 360 - 180

        (s, w), (nn, e) = geo(x0, y1), geo(x1, y0)
        draw(cut(a.pbf, (s, w, nn, e)), (x0, y0, x1, y1), zoom, "night", (4096, 4096), buildings=False).save(a.out / f"{name}.png")
        d = 1.3 * half_m / 111000
        tri = solids(footprints(a.pbf, (lat0 - d, lon0 - d, lat0 + d, lon0 + d), enu)) * scale
        tri.astype("<f4").tofile(a.out / f"{name}.bin")
        print(f"{name}: {len(tri)} triangles")
        return flat, enu, {"scale": scale, "basemap": (enu([geo(x0, y1), geo(x1, y1), geo(x0, y0), geo(x1, y0)]) * scale).tolist()}

    # The street shot.
    spp, ref = positions(a.spp), truth(a.truth)
    flat, enu, street = clip("street", ref[len(ref) // 2, 1:4], HALF_M, ZOOM, SCALE)
    t = np.arange(T0, T1 + 1e-6, STEP)
    good = [r for r in csv.DictReader(open(a.graded)) if r["grade"] in "AD" and T0 - 3 <= float(r["gps_tow"]) <= T1 + 3]
    spp = np.column_stack([spp[:, 0], flat(spp[:, 1:])])
    ours = np.column_stack([[float(r["gps_tow"]) for r in good], enu([(r["lat_deg"], r["lon_deg"]) for r in good])])
    white = CubicSpline(ours[:, 0], ours[:, 1:])(t)
    red = np.stack([UnivariateSpline(spp[:, 0], c, s=len(spp) * SMOOTH_M ** 2)(t) for c in spp[:, 1:].T], 1)
    for name, x in (("without corrections", spp), ("solved again", ours)):
        err = np.hypot(*(x[:, 1:] - antenna(ref, x[:, 0], flat)).T)
        print(f"{name}: {len(x)} epochs, error median {np.median(err):.2f}, max {err.max():.2f} m")
    gap = np.hypot(*(red - white).T)
    # The 95 % circle around our position, and where the antenna really was.
    circle = np.interp(t, ours[:, 0], [float(r["radius_m"]) or FIX_RADIUS_M for r in good])
    real = antenna(ref, t, flat)
    off = np.hypot(*(real - white).T)
    print(f"circle: radius {circle.min():.2f} to {circle.max():.2f} m, true position inside {np.mean(off <= circle):.1%}, "
          f"uncorrected inside {np.mean(gap <= circle):.1%}, at least {(gap - circle).min():.1f} m outside")

    def rows(p, *more):
        return np.column_stack([t - T0, p * SCALE, *more]).round(3).tolist()

    # Where the red path enters a building, and on which side the other one passes.
    shapes = footprints(a.pbf, (22.29, 114.14, 22.31, 114.17), enu)
    inside, building = max(((np.array([s.contains(Point(p)) for p in red]), s) for s, _ in shapes), key=lambda x: x[0].sum())
    raw = [building.contains(Point(p)) for p in spp[:, 1:]]
    print(f"uncorrected: {sum(raw)} epochs inside the building, {spp[raw][-1, 0] - spp[raw][0, 0]:.0f} s; "
          f"solved again: {sum(building.contains(Point(p)) for p in ours[:, 1:])}")
    i = int(np.argmax(inside))
    d = red[i + 4] - red[i - 4]
    side = np.mean(white[inside] - red[inside], 0)
    street |= {"track": rows(white), "localizer": rows(red, gap), "circle": rows(real, circle), "view": (side / np.hypot(*side)).round(4).tolist(),
               "wall": {"t": round(t[i] - T0, 2), "p": (red[i] * SCALE).round(2).tolist(), "h": round(math.atan2(d[0], d[1]), 4),
                        "outline": [[0, *p] for p in (np.array(building.exterior.coords) * SCALE).round(2).tolist()]}}

    # The whole drive: usable epochs, and the rest at the position it was solved to; about one point per metre.
    graded = [r for r in csv.DictReader(open(a.graded))]
    solved = [r for r in graded if r["lat_deg"]]
    geodetic = np.array([[float(r["lat_deg"]), float(r["lon_deg"])] for r in solved])
    centre = (geodetic.max(0) + geodetic.min(0)) / 2
    flat, enu, whole = clip("all", ecef(centre[0], centre[1], 3.0), WHOLE_HALF_M, 18, WHOLE_SCALE)
    line = []
    for r, p in zip(solved, enu(geodetic)):
        ok = {"A": 2, "D": 1}.get(r["grade"], 0)
        if not line or line[-1][3] != ok or math.dist(line[-1][1:3], p * WHOLE_SCALE) > WHOLE_SCALE:
            line.append([float(r["elapsed_s"]), *(p * WHOLE_SCALE).round(2).tolist(), ok])
    usable = sum(r["grade"] in "AD" for r in graded)
    fixed = sum(r["grade"] == "A" for r in graded)
    print(f"{fixed} epochs from satellites alone, {usable} of {len(graded)} usable")
    # Horizontal error over the whole drive; the reference is used only here.
    spp, ref = positions(a.spp, 0, 1e9), truth(a.truth, 0, 1e9)
    good = [r for r in graded if r["grade"] in "AD"]
    ours = np.column_stack([[float(r["gps_tow"]) for r in good], enu([(r["lat_deg"], r["lon_deg"]) for r in good])])

    def error(t, p):
        return np.hypot(*(p - antenna(ref, t, flat)).T)

    raw, new = error(spp[:, 0], flat(spp[:, 1:])), error(ours[:, 0], ours[:, 1:])
    same = np.isin(spp[:, 0].round(), ours[:, 0].round())
    print(f"error median: uncorrected {np.median(raw):.2f} m ({np.median(raw[same]):.2f} m at the usable epochs), "
          f"usable {np.median(new):.2f} m, max {new.max():.2f} m")
    start = float(graded[0]["gps_tow"])
    errors = {"raw": np.column_stack([spp[:, 0] - start, raw]).round(3).tolist(),
              "new": np.column_stack([ours[:, 0] - start, new, [float(r["radius_m"]) for r in good]]).round(3).tolist()}
    (a.out / "scene.json").write_text(json.dumps(
        {"errors": errors, "hidden": hidden_tests(a.graded, a.imu), "gap": gaps(a.graded, a.imu, lambda t, p: error(t, enu(p))), "usable": [fixed, usable, len(graded)], "clips": {"street": street, "all": whole | {"track": line}}}))


if __name__ == "__main__":
    main()
