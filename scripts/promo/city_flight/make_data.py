#!/usr/bin/env python3
"""Data of the film of a drone between the towers of Nishi-Shinjuku: python3 make_data.py OUT_DIR (needs the built tools).

The buildings are those of Project PLATEAU (tests/fixtures/plateau).  A made-up flight goes between them, `gnss signal-sim --city-model`
computes what each of the four antennas receives past and off the walls, and `gnss multi-antenna --imu` finds the attitude, once as it is and
once without the weak signals (--min-cn0 38).  The paths drawn in the film are traced here with the same rules: straight, stopped by a wall, or off one wall.
"""

import json
import math
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics"), str(ROOT / "scripts" / "promo" / "antenna_layout")]
import compare_drone_attitude as compare  # noqa: E402
import gnss_antenna_layout as layout  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402
from make_data import turn  # noqa: E402

CITY = ROOT / "tests" / "fixtures" / "plateau" / "nishishinjuku_lod1.gml"
LAT, LON, GEOID, GROUND = math.radians(35.6900), math.radians(139.6940), 36.7, 66.0
WEEK, TOW, REST, SPEED, FINE = 2324, 187199.5, 3.0, 12.0, 0.001
PLACES = [(0.2, 0.2, 0.0), (0.2, -0.2, 0.0), (-0.2, -0.2, 0.0), (-0.2, 0.2, 0.0)]
# East, north, height above the ground (m)
WAY = [(4, -330, 46), (4, -250, 44), (10, -190, 40), (2, -125, 48), (-45, -95, 58), (-105, -55, 74), (-125, 5, 92), (-100, 75, 104), (-30, 105, 100), (60, 110, 96)]
GNSS = [sys.executable, str(ROOT / "apps" / "gnss.py")]
ORIGIN, WORLD = flight.ecef(LAT, LON, 0.0), flight.enu_axes(LAT, LON)


def buildings() -> list[tuple[np.ndarray, float, float]]:
    """Outline (east, north), bottom and top above the ground."""
    out = []
    for solid in re.findall(r"<bldg:lod1Solid>(.*?)</bldg:lod1Solid>", CITY.read_text(), re.S):
        faces = []
        for text in re.findall(r"<gml:posList[^>]*>(.*?)</gml:posList>", solid, re.S):
            corners = np.array(text.split(), float).reshape(-1, 3)
            faces.append(np.array([WORLD.T @ (flight.ecef(math.radians(a), math.radians(b), h + GEOID) - ORIGIN) for a, b, h in corners]))
        flat = [f for f in faces if np.ptp(f[:, 2]) < 0.3]
        top, bottom = max(flat, key=lambda f: f[:, 2].mean()), min(flat, key=lambda f: f[:, 2].mean())
        out.append((top[:-1, :2], float(bottom[:, 2].mean() - GROUND), float(top[:, 2].mean() - GROUND)))
    return out


def fly(seed: int = 0) -> tuple[np.ndarray, ...]:
    """Times, places (east, north, up) and body axes every millisecond."""
    way = np.array(WAY, float)
    along = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(way, axis=0), axis=1))])
    seconds = REST + along[-1] / SPEED + 2.0
    t = np.arange(0.0, seconds, FINE)
    s = np.clip(t - REST, 0, None)
    s = SPEED * np.where(s < 4.0, s * s / 8.0, s - 2.0)
    p = np.stack([np.interp(s, along, way[:, k]) for k in range(3)], 1)
    width = 1.3  # s; rounds the corners
    kernel = np.exp(-0.5 * (np.arange(-4 * width, 4 * width + FINE, FINE) / width) ** 2)
    kernel /= kernel.sum()
    half = len(kernel) // 2
    held = np.vstack([np.repeat(p[:1], half, 0), p, p[-1:] + np.outer(np.arange(1, half + 1), p[-1] - p[-2])])
    size = 2 ** math.ceil(math.log2(len(held) + len(kernel)))
    p = np.stack([np.fft.irfft(np.fft.rfft(held[:, k], size) * np.fft.rfft(kernel, size), size)[2 * half:2 * half + len(t)] for k in range(3)], 1)
    ease = np.clip((t - REST - 1.0) / 4.0, 0, 1)
    ease = ease**3 * (10 - 15 * ease + 6 * ease**2)
    u = t - REST
    weave = 2 * math.pi * np.random.default_rng(seed).random(2) if seed else np.zeros(2)
    v = np.gradient(p, FINE, axis=0)
    ahead = v[:, :2] + np.array([0.0, 0.5])
    ahead /= np.linalg.norm(ahead, axis=1, keepdims=True)
    side = np.stack([-ahead[:, 1], ahead[:, 0]], 1)
    p[:, :2] += side * (ease * 3.2 * np.sin(2 * math.pi * u / 4.6 + weave[0]))[:, None]  # weaves, as pilots do for fun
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


class City:
    def __init__(self, found: list) -> None:
        a, b, low, top = [], [], [], []
        for ring, bottom, height in found:
            area = np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1])
            ring = ring if area > 0 else ring[::-1]
            a.extend(ring), b.extend(np.roll(ring, -1, 0)), low.extend([bottom] * len(ring)), top.extend([height] * len(ring))
        self.a, self.b, self.low, self.top = np.array(a), np.array(b), np.array(low), np.array(top)
        d = self.b - self.a
        self.normal = np.stack([d[:, 1], -d[:, 0]], 1) / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)

    def hits(self, p: np.ndarray, d: np.ndarray) -> np.ndarray:
        """How far along d from p each wall is met (inf: not)."""
        e, w = self.b - self.a, self.a - p[:2]
        cross = d[0] * e[:, 1] - d[1] * e[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            r = (w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]) / cross
            s = (w[:, 0] * d[1] - w[:, 1] * d[0]) / cross
        z = p[2] + r * d[2]
        good = np.isfinite(r) & (r > 1e-3) & (s >= 0) & (s <= 1) & (z >= self.low) & (z <= self.top)
        return np.where(good, r, np.inf)

    def paths(self, p: np.ndarray, d: np.ndarray) -> tuple[float, list | None]:
        """How far the straight way is free, and where the shortest way off one wall touches it."""
        free, best, spot = float(self.hits(p, d).min()), np.inf, None
        n = self.normal
        gap = np.einsum("ij,ij->i", p[:2] - self.a, n)  # in front of the wall by
        across = n @ d[:2]
        for i in np.flatnonzero((gap > 0.05) & (across > 0.02) & (gap < 150)):
            out = np.array([d[0] - 2 * across[i] * n[i, 0], d[1] - 2 * across[i] * n[i, 1], d[2]])  # from the antenna to the wall
            r = gap[i] / across[i]
            at = p + r * out
            along = (at[:2] - self.a[i]) @ (self.b[i] - self.a[i]) / np.sum((self.b[i] - self.a[i]) ** 2)
            if not (0 <= along <= 1 and self.low[i] <= at[2] <= self.top[i]) or r * np.linalg.norm(out[:2]) > 150 or 2 * gap[i] * across[i] >= best:
                continue
            if self.hits(p, out).min() < r - 0.01 or np.isfinite(self.hits(at + 0.02 * np.array([*n[i], 0]), d)).any():
                continue
            best, spot = 2 * gap[i] * across[i], at
        return free, None if spot is None else np.round(spot, 2).tolist()


def main() -> None:
    out, seed = Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 0  # the film is of seed 0; the others are to see whether it is a chance
    out.mkdir(parents=True, exist_ok=True)
    found = buildings()
    city = City(found)
    t, p, a, axes = fly(seed)
    rng = np.random.default_rng(4 + seed)
    w = flight.rates(axes, FINE)
    force = np.einsum("nji,nj->ni", axes, a + np.array([0, 0, flight.G]))
    t, p, axes, w, force = (x[::5] for x in (t, p, axes, w, force))
    seconds = float(t[-1]) - 0.5
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:
        work = Path(tmp)
        layout.write_navigation(work / "sky.nav", "gps+galileo")
        level = p + np.array([0, 0, GROUND])

        def receive(k: int) -> None:
            np.savetxt(work / f"{k}.csv", np.hstack([t[:, None], ORIGIN + (level + axes @ np.array(PLACES[k])) @ WORLD.T, axes[:, :, 2] @ WORLD.T]), fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f")
            subprocess.run([*GNSS, "signal-sim", "--nav", str(work / "sky.nav"), "--motion", str(work / f"{k}.csv"), "--gps-week", str(WEEK), "--tow", str(TOW), "--duration", f"{seconds:.1f}",
                            "--city-model", str(CITY), "--elevation-mask-deg", "10", "--antenna-edge-loss", "6", "--galileo", "--seed", str(40 + 10 * seed + k), "--obs-interval", "0.1", "--obs-out", str(work / f"{k}.obs"), "--quiet"], check=True)

        list(pool.map(receive, range(4)))
        quiet = np.where(t < REST, 0.2, 1.0)[:, None]
        gyro = np.degrees(w) + rng.normal(0, 0.5, 3) + quiet * rng.normal(0, 0.2, w.shape)
        accel = force + rng.normal(0, 0.05, 3) + quiet * rng.normal(0, 0.4, w.shape)
        np.savetxt(work / "imu.csv", np.hstack([TOW + t[:, None], np.full((len(t), 1), WEEK), accel, gyro]), fmt="%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", comments="",
                   header="GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)")
        f, l, u = axes[:, :, 0], axes[:, :, 1], axes[:, :, 2]
        real = np.column_stack([TOW + t, np.degrees(np.arctan2(l[:, 2], u[:, 2])), np.degrees(np.arcsin(np.clip(f[:, 2], -1, 1))), np.degrees(np.arctan2(f[:, 0], f[:, 1])) % 360])
        np.savetxt(work / "truth.csv", real, fmt="%.4f,%.5f,%.5f,%.5f", comments="", header="tow,roll_deg,pitch_deg,heading_deg")
        truth = np.genfromtxt(work / "truth.csv", delimiter=",", names=True)
        given = [x for k, q in enumerate(PLACES) for x in ("--obs", str(work / f"{k}.obs"), "--antenna", ",".join(map(str, q)))]
        solved = {}
        for name, more in (("plain", ["--imu", str(work / "imu.csv")]), ("strict", ["--imu", str(work / "imu.csv"), "--min-cn0", "38"])):
            subprocess.run([*GNSS, "multi-antenna", "--nav", str(work / "sky.nav"), "--out", str(work / f"out_{name}.csv"), "--quiet", *given, *more], check=True)
            rows = np.genfromtxt(work / f"out_{name}.csv", delimiter=",", names=True)
            off = compare.difference(rows, truth)[0]
            after = rows["tow"] > TOW + REST
            print(name, seed, len(rows), "of", int(seconds * 10), "95 %:", round(float(np.percentile(off[after], 95)), 2), "worst:", round(float(off[after].max()), 2))
            solved[name] = {"t": np.round(rows["tow"] - TOW, 2).tolist(), "R": np.round(turn(rows), 5).reshape(-1, 9).tolist(), "off": np.round(off, 2).tolist(), "used": rows["satellites"].astype(int).tolist()}
        subprocess.run([*GNSS, "signal-sim", "--nav", str(work / "sky.nav"), "--motion", str(work / "0.csv"), "--gps-week", str(WEEK), "--tow", str(TOW), "--duration", "1", "--obs-interval", "0.5",
                        "--elevation-mask-deg", "10", "--galileo", "--obs-out", str(work / "open.obs"), "--quiet"], check=True)
        subprocess.run([*GNSS, "visibility", "--obs", str(work / "open.obs"), "--nav", str(work / "sky.nav"), "--csv", str(work / "sky.csv"), "--quiet"], check=True)
        rows = np.genfromtxt(work / "sky.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
        sats = {}
        for name in np.unique(rows["satellite"]):
            z, e = (math.radians(float(np.median(rows[rows["satellite"] == name][k]))) for k in ("azimuth_deg", "elevation_deg"))
            sats[str(name)] = [math.cos(e) * math.sin(z), math.cos(e) * math.cos(z), math.sin(e)]
        # Received by antenna 1 at each epoch, to hold the traced paths against
        heard, now = {}, None
        for line in (work / "0.obs").read_text().partition("END OF HEADER")[2].splitlines()[1:]:
            if line.startswith(">"):
                now = round(float(line.split()[6]) + 60 * float(line.split()[5]) + 3600 * float(line.split()[4]) - 14399.5 if float(line.split()[4]) >= 3 else 0, 1)
                heard[now] = set()
            else:
                heard[now].add(line[:3])
        steps = np.arange(0.0, seconds, 0.1)
        ways, agree, total = {name: [] for name in sats}, 0, 0
        for step in steps:
            i = int(round(step / (5 * FINE)))
            for name, d in sats.items():
                free, spot = city.paths(p[i] + axes[i] @ np.array(PLACES[0]), np.array(d))
                ways[name].append([0 if math.isinf(free) else round(free, 1), spot or 0])
                if round(step, 1) in heard and axes[i][:, 2] @ np.array(d) > 0.05:
                    total += 1
                    agree += (math.isinf(free) or spot is not None) == (name in heard[round(step, 1)])
        print("traced as simulated:", agree, "of", total)
    data = {"t": np.round(t[::10], 3).tolist(), "p": np.round(p[::10], 3).tolist(), "R": np.round(axes[::10], 5).reshape(-1, 9).tolist(), "places": PLACES, "sats": {k: np.round(v, 5).tolist() for k, v in sats.items()},
            "ways": ways, "buildings": [[np.round(r, 2).tolist(), round(b, 1), round(h, 1)] for r, b, h in found], "seconds": seconds, **solved}
    (out / "city.json").write_text(json.dumps(data, separators=(",", ":")))
    tilt = np.degrees(np.arccos(np.clip(axes[:, 2, 2], -1, 1)))
    print("seconds", seconds, "tilt up to", round(float(tilt.max())), "satellites", len(sats))


if __name__ == "__main__":
    main()
