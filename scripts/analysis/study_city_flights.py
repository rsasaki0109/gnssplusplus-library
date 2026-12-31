#!/usr/bin/env python3
"""Attitude from several antennas on simulated drone flights between real buildings, over many flights.

    python3 scripts/analysis/study_city_flights.py --city nishishinjuku --flights 0-19 --work DIR --set "default" --set "strict: --min-cn0 38"

A flight takes a way through the streets of a city model (tests/fixtures/plateau and osm), found at random but clear of the buildings.
`gnss signal-sim --city-model` computes what the four antennas receive past and off the walls, and `gnss multi-antenna --imu` the attitude
with every set of options.  The recordings stay in DIR and are used again.  Also used by scripts/promo/city_flight.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).resolve().parent), str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import compare_drone_attitude as compare  # noqa: E402
import gnss_antenna_layout as layout  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402

# "towers" is the flight of scripts/promo/city_flight: always the same way (east, north, height above the ground), other weaving and noise.
TOWERS = [(4, -330, 46), (4, -250, 44), (10, -190, 40), (2, -125, 48), (-45, -95, 58), (-105, -55, 74), (-125, 5, 92), (-100, 75, 104), (-30, 105, 100), (60, 110, 96)]
CITIES = {"nishishinjuku": (35.6900, 139.6940), "marunouchi": (35.6812, 139.7650), "shibuya": (35.6595, 139.7005), "umeda": (34.7025, 135.4959), "towers": (35.6900, 139.6940),
          "midtown": (40.7553, -73.9855), "cityoflondon": (51.5134, -0.0890), "central": (22.2819, 114.1580), "rafflesplace": (1.2840, 103.8514)}  # OpenStreetMap
GEOID, WEEK, TOW, REST, SPEED, FINE = 36.7, 2324, 187199.5, 3.0, 12.0, 0.001
PLACES = [(0.2, 0.2, 0.0), (0.2, -0.2, 0.0), (-0.2, -0.2, 0.0), (-0.2, 0.2, 0.0)]
GNSS = [sys.executable, str(ROOT / "apps" / "gnss.py")]


class Place:
    """The buildings of a city model, east, north and up of its centre (m), up from `ground`."""

    def __init__(self, name: str) -> None:
        self.name = name
        file = f"{'nishishinjuku' if name == 'towers' else name}_lod1.gml"
        self.model = next(p for p in (ROOT / "tests" / "fixtures" / source / file for source in ("plateau", "osm")) if p.exists())
        lat, lon = map(math.radians, CITIES[name])
        self.origin, self.world = flight.ecef(lat, lon, 0.0), flight.enu_axes(lat, lon)
        found, self.blocks = [], []
        for solid in re.findall(r"<bldg:lod1Solid>(.*?)</bldg:lod1Solid>", self.model.read_text(), re.S):
            faces = []
            for text in re.findall(r"<gml:posList[^>]*>(.*?)</gml:posList>", solid, re.S):
                corners = np.array(text.split(), float).reshape(-1, 3)
                faces.append(np.array([self.world.T @ (flight.ecef(math.radians(a), math.radians(b), h + GEOID) - self.origin) for a, b, h in corners]))
            flat = [f for f in faces if np.ptp(f[:, 2]) < 0.3]
            heights = [f[:, 2].mean() for f in flat]
            low, high = min(heights), max(heights)
            found += [(f[:-1, :2], low, h) for f, h in zip(flat, heights) if h > low + 0.3]  # some have several parts
            self.blocks += [(f[:-1, :2], high) for f in flat]
        self.ground = float(np.median([b for _, b, _ in found])) if name != "towers" else 66.0
        self.buildings = [(ring, float(b - self.ground), float(t - self.ground)) for ring, b, t in found]
        self.blocks = [(ring, float(t - self.ground)) for ring, t in self.blocks]  # to keep clear of

    def ecef(self, p: np.ndarray) -> np.ndarray:
        return self.origin + (p + np.array([0, 0, self.ground])) @ self.world.T


def inside(ring: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    out = np.zeros(x.shape, bool)
    for (x0, y0), (x1, y1) in zip(ring, np.roll(ring, -1, 0)):
        if y0 != y1:
            out ^= ((y0 > y) != (y1 > y)) & (x < x0 + (y - y0) * (x1 - x0) / (y1 - y0))
    return out


def clearance(place: Place, height: float | np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Distance (m) to the nearest building as high as `height`; below zero inside."""
    out = np.full(x.shape, 1e3)
    for ring, top in place.blocks:
        if top < np.min(height):
            continue
        near = np.full(x.shape, 1e3)
        for a, b in zip(ring, np.roll(ring, -1, 0)):
            d = b - a
            s = np.clip(((x - a[0]) * d[0] + (y - a[1]) * d[1]) / max(d @ d, 1e-9), 0, 1)
            near = np.minimum(near, np.hypot(x - a[0] - s * d[0], y - a[1] - s * d[1]))
        out = np.where(top >= height, np.minimum(out, np.where(inside(ring, x, y), -near, near)), out)
    return out


def route(place: Place, seed: int) -> list[tuple[float, float, float]]:
    """A way of 300 to 420 m through the streets, among buildings, at 15 to 45 m above the ground."""
    rng = np.random.default_rng(1000 + seed)
    height = rng.uniform(15, 45)
    step = 4.0
    axis = np.arange(-220, 220.1, step)
    x, y = np.meshgrid(axis, axis, indexing="ij")
    free = clearance(place, height - 6, x, y)
    cells = np.argwhere(free > 11)
    price = 1 + 30 * np.exp(-np.clip(free, 0, None) / 5) + 0.6 * (free > 45)  # not too near, but in the streets
    for _ in range(200):
        a, b = (tuple(cells[i]) for i in rng.integers(len(cells), size=2))
        if math.dist(a, b) * step < 230:
            continue
        cost, back, queue = {a: 0.0}, {}, [(0.0, a)]
        while queue:
            c, now = heapq.heappop(queue)
            if now == b:
                break
            if c > cost[now]:
                continue
            for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n = (now[0] + i, now[1] + j)
                if 0 <= n[0] < len(axis) and 0 <= n[1] < len(axis) and free[n] > 9:
                    new = c + math.hypot(i, j) * price[n]
                    if new < cost.get(n, math.inf):
                        cost[n], back[n] = new, now
                        heapq.heappush(queue, (new, n))
        if b not in back:
            continue
        way = [b]
        while way[-1] != a:
            way.append(back[way[-1]])
        way = np.array([(axis[i], axis[j]) for i, j in way[::-1]])
        length = np.sum(np.linalg.norm(np.diff(way, axis=0), axis=1))
        if 300 <= length <= 420 and np.mean([free[int(round((p + 220) / step)), int(round((q + 220) / step))] < 40 for p, q in way]) > 0.7:
            return [(float(p), float(q), float(height)) for p, q in way[:-1:3]] + [(float(way[-1][0]), float(way[-1][1]), float(height))]
    raise RuntimeError("no way through this city")


def fly(way: list, weave: np.ndarray, sway: float = 3.2, rest: float = REST, look: int = 3) -> tuple[np.ndarray, ...]:
    """Times, places (east, north, up), accelerations and body axes every millisecond.  The rounding starts the flight 2 to 3 s before `rest` is over."""
    way = np.array(way, float)
    along = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(way, axis=0), axis=1))])
    seconds = rest + along[-1] / SPEED + 2.0
    t = np.arange(0.0, seconds, FINE)
    s = np.clip(t - rest, 0, None)
    s = SPEED * np.where(s < 4.0, s * s / 8.0, s - 2.0)
    p = np.stack([np.interp(s, along, way[:, k]) for k in range(3)], 1)
    width = 1.3  # s; rounds the corners
    kernel = np.exp(-0.5 * (np.arange(-4 * width, 4 * width + FINE, FINE) / width) ** 2)
    kernel /= kernel.sum()
    half = len(kernel) // 2
    held = np.vstack([np.repeat(p[:1], half, 0), p, p[-1:] + np.outer(np.arange(1, half + 1), p[-1] - p[-2])])
    size = 2 ** math.ceil(math.log2(len(held) + len(kernel)))
    p = np.stack([np.fft.irfft(np.fft.rfft(held[:, k], size) * np.fft.rfft(kernel, size), size)[2 * half:2 * half + len(t)] for k in range(3)], 1)
    ease = np.clip((t - rest - 1.0) / 4.0, 0, 1)
    ease = ease**3 * (10 - 15 * ease + 6 * ease**2)
    u = t - rest
    v = np.gradient(p, FINE, axis=0)
    first = way[look, :2] - way[0, :2]  # where the nose points at rest
    ahead = v[:, :2] + 0.5 * first / np.linalg.norm(first)
    ahead /= np.linalg.norm(ahead, axis=1, keepdims=True)
    side = np.stack([-ahead[:, 1], ahead[:, 0]], 1)
    p[:, :2] += side * (ease * sway * np.sin(2 * math.pi * u / 4.6 + weave[0]))[:, None]  # weaves, as pilots do for fun
    p[:, 2] += ease * 2.2 * np.sin(2 * math.pi * u / 6.1 + weave[1])
    v = np.gradient(p, FINE, axis=0)
    a = np.gradient(v, FINE, axis=0)
    thrust = a + np.array([0, 0, flight.G]) + 0.15 * v
    up = thrust / np.linalg.norm(thrust, axis=1, keepdims=True)
    left = np.cross(up, np.column_stack([ahead, 0 * u]))
    left /= np.linalg.norm(left, axis=1, keepdims=True)
    axes = np.stack([np.cross(left, up), left, up], 2)
    keep = slice(20, len(t) - int(4 * 1000 * 0.1))
    return t[keep] - t[20], p[keep], a[keep], axes[keep]


def towers(seed: int, rest: float = REST) -> tuple:
    return fly(TOWERS, 2 * math.pi * np.random.default_rng(seed).random(2) if seed else np.zeros(2), rest=rest, look=1)


def record(place: Place, flown: tuple, work: Path, noise: int, seeds: int, tow: float = TOW, more: tuple = ()) -> tuple:
    """Writes sky.nav, the observations of each antenna, imu.csv and truth.csv.  Returns times, places and axes every 5 ms, and the seconds."""
    t, p, a, axes = flown
    rng = np.random.default_rng(noise)
    w = flight.rates(axes, FINE)
    force = np.einsum("nji,nj->ni", axes, a + np.array([0, 0, flight.G]))
    t, p, axes, w, force = (x[::5] for x in (t, p, axes, w, force))
    seconds = float(t[-1]) - 0.5
    layout.write_navigation(work / "sky.nav", "gps+galileo")
    for k, q in enumerate(PLACES):
        np.savetxt(work / f"{k}.csv", np.hstack([t[:, None], place.ecef(p + axes @ np.array(q)), axes[:, :, 2] @ place.world.T]), fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f")
        subprocess.run([*GNSS, "signal-sim", "--nav", str(work / "sky.nav"), "--motion", str(work / f"{k}.csv"), "--gps-week", str(WEEK), "--tow", str(tow), "--duration", f"{seconds:.1f}",
                        "--city-model", str(place.model), "--elevation-mask-deg", "10", "--antenna-edge-loss", "6", "--galileo", "--seed", str(seeds + k), "--obs-interval", "0.1",
                        "--obs-out", str(work / f"{k}.obs"), "--quiet", *more], check=True)
    quiet = np.where(t < REST, 0.2, 1.0)[:, None]
    gyro = np.degrees(w) + rng.normal(0, 0.5, 3) + quiet * rng.normal(0, 0.2, w.shape)
    accel = force + rng.normal(0, 0.05, 3) + quiet * rng.normal(0, 0.4, w.shape)
    np.savetxt(work / "imu.csv", np.hstack([tow + t[:, None], np.full((len(t), 1), WEEK), accel, gyro]), fmt="%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", comments="",
               header="GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)")
    f, l, u = axes[:, :, 0], axes[:, :, 1], axes[:, :, 2]
    real = np.column_stack([tow + t, np.degrees(np.arctan2(l[:, 2], u[:, 2])), np.degrees(np.arcsin(np.clip(f[:, 2], -1, 1))), np.degrees(np.arctan2(f[:, 0], f[:, 1])) % 360])
    np.savetxt(work / "truth.csv", real, fmt="%.4f,%.5f,%.5f,%.5f", comments="", header="tow,roll_deg,pitch_deg,heading_deg")
    return t, p, axes, seconds


def solve(work: Path, out: Path, options: list[str]) -> tuple[np.ndarray, np.ndarray]:
    """The rows of `gnss multi-antenna --imu` and their errors (deg)."""
    given = [x for k, q in enumerate(PLACES) for x in ("--obs", str(work / f"{k}.obs"), "--antenna", ",".join(map(str, q)))]
    subprocess.run([*GNSS, "multi-antenna", "--nav", str(work / "sky.nav"), "--out", str(out), "--quiet", *given, "--imu", str(work / "imu.csv"), *options], check=True)
    rows = np.genfromtxt(out, delimiter=",", names=True)
    rows = np.atleast_1d(rows)
    if not rows.size:
        return rows, np.zeros(0)
    return rows, compare.difference(rows, np.genfromtxt(work / "truth.csv", delimiter=",", names=True))[0]


def make(place: Place, seed: int, work: Path, hurried: bool = False) -> None:
    if (work / "done").exists():
        return
    work.mkdir(parents=True, exist_ok=True)
    if place.name == "towers":
        record(place, towers(seed), work, 4 + seed, 40 + 10 * seed)
        (work / "done").write_text("")
        return
    rng = np.random.default_rng(2000 + seed)
    still = REST + 3.5  # at rest for the 2 s from which the tool takes the gyro bias
    if hurried:
        still -= 3.5 * np.random.default_rng(5000 + seed).random()
    for attempt in range(40):  # until the rounded and weaving flight keeps clear of the walls too
        try:
            way = route(place, seed + 100 * attempt)
        except RuntimeError:  # the streets are too narrow at this height
            continue
        flown = fly(way, 2 * math.pi * rng.random(2), 2.5, still)
        p = flown[1][::50]
        if clearance(place, p[:, 2] - 1.5, p[:, 0], p[:, 1]).min() > 2.0:
            break
    else:
        raise RuntimeError("no clear flight")
    record(place, flown, work, 3000 + seed, 10 * seed, TOW + 60 * float(rng.integers(-50, 51)))
    (work / "done").write_text("")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", action="append", choices=CITIES, required=True)
    parser.add_argument("--flights", default="0-9", help="first-last (default: 0-9)")
    parser.add_argument("--work", type=Path, required=True, help="recordings are kept here and used again")
    parser.add_argument("--hurried", action="store_true", help="lift off up to 3.5 s earlier, during the 2 s of rest (needs its own --work)")
    parser.add_argument("--set", action="append", dest="sets", metavar="NAME: OPTIONS", help='options of `gnss multi-antenna`; repeat for each set (default: "default")')
    parser.add_argument("--json", type=Path, help="write the errors of every flight")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    first, _, last = args.flights.partition("-")
    seeds = range(int(first), int(last or first) + 1)
    places = {name: Place(name) for name in args.city}
    sets = [(s.partition(":")[0].strip(), s.partition(":")[2].split()) for s in args.sets or ["default"]]
    jobs = [(name, seed) for name in places for seed in seeds]
    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(lambda job: make(places[job[0]], job[1], args.work / job[0] / str(job[1]), args.hurried), jobs))

        def run(job: tuple) -> dict:
            name, seed, k = job
            work = args.work / name / str(seed)
            rows, off = solve(work, work / f"out_{k}.csv", sets[k][1])
            truth = np.genfromtxt(work / "truth.csv", delimiter=",", names=True)["tow"]
            epochs = int((truth[-1] - truth[0] - 2.0) * 10) - 4  # after the rest
            if rows.size < 20:
                return {"city": name, "flight": seed, "set": sets[k][0], "p50": math.nan, "p95": math.nan, "worst": math.nan, "over10": 0.0, "unsaid": 0.0, "share": 0.0}
            after = rows["tow"] > rows["tow"][0] + 1.0
            return {"share": min(1.0, len(rows) / epochs), "city": name, "flight": seed, "set": sets[k][0], "p50": float(np.median(off[after])), "p95": float(np.percentile(off[after], 95)), "worst": float(off[after].max()), "over10": float(np.mean(off[after] > 10)),
                    "unsaid": float(np.mean(off[after] > np.maximum(3 * np.sqrt(rows["roll_sigma_deg"] ** 2 + rows["pitch_sigma_deg"] ** 2 + rows["heading_sigma_deg"] ** 2), 1.0)[after]))}

        found = list(pool.map(run, [(*job, k) for k in range(len(sets)) for job in jobs]))
    print(f"{'city':14} {'options':18} flights  >10deg  >60deg   median of p50 / p95 / worst   largest p95 / worst  time over 10 deg  time with attitude, least  above 3 sigma and 1 deg")
    for name in places:
        for title, _ in sets:
            rows = [r for r in found if r["city"] == name and r["set"] == title]
            p50, p95, worst = (np.array([r[k] for r in rows]) for k in ("p50", "p95", "worst"))
            print(f"{name:14} {title:18} {len(rows):7} {np.sum(worst > 10):7} {np.sum(worst > 60):7}   {np.nanmedian(p50):5.2f} / {np.nanmedian(p95):5.2f} / {np.nanmedian(worst):5.2f}        {np.nanmax(p95):6.2f} / {np.nanmax(worst):6.2f}      {100 * np.mean([r['over10'] for r in rows]):5.1f} %          {100 * np.mean([r['share'] for r in rows]):5.1f} %, {100 * min(r['share'] for r in rows):3.0f} %   {100 * np.mean([r['unsaid'] for r in rows]):5.1f} %")
    if args.json:
        args.json.write_text(json.dumps(found, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
