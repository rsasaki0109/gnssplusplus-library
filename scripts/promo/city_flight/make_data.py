#!/usr/bin/env python3
"""Data of the film of a drone between the towers of Nishi-Shinjuku: python3 make_data.py OUT_DIR (needs the built tools).

`python3 make_data.py OUT_DIR 0 SAMPLE_DIR` also writes the first 34 s for web/echo.html (tests/fixtures/multi_antenna_city).

The buildings are those of Project PLATEAU (tests/fixtures/plateau).  A made-up flight goes between them, `gnss signal-sim --city-model`
computes what each of the four antennas receives past and off the walls, and `gnss multi-antenna --imu` finds the attitude, once as it is and
once without the signals it finds to be reflected (--reflections drop, --reflections-out).  The paths drawn in the film are traced here with the same rules: straight, stopped by a wall, or off one wall.
"""

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics"), str(ROOT / "scripts" / "promo" / "antenna_layout")]
import study_city_flights as study  # noqa: E402
from make_data import turn  # noqa: E402

GNSS = study.GNSS
WEEK, TOW, REST, FINE, PLACES = study.WEEK, study.TOW, study.REST, study.FINE, study.PLACES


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


def write_sample(work: Path, out: Path, data: dict, seconds: float = 34.0) -> None:
    """The recordings of the antennas and the IMU up to `seconds`, and what the page draws around them."""
    out.mkdir(parents=True, exist_ok=True)
    for k in range(4):
        head, end, body = (work / f"{k}.obs").read_text().partition("END OF HEADER")
        epochs = body.split("\n> ")
        text = head + end + "\n> ".join(epochs[: int(seconds * 10) + 2]).rstrip("\n") + "\n"
        (out / f"ant{k + 1}.obs").write_text("\n".join(line.rstrip() if line[:1] in "GE" and line[1:3].isdigit() else line for line in text.split("\n")))
    lines = (work / "imu.csv").read_text().splitlines()
    rows = [line.split(",") for line in lines[1:] if float(line.split(",")[0]) <= TOW + seconds]
    (out / "imu.csv").write_text("\n".join([lines[0], *(",".join([r[0][:-1], r[1], *(f"{float(v):.3f}" for v in r[2:])]) for r in rows)]) + "\n")
    (out / "sky.nav").write_text((work / "sky.nav").read_text())
    many = int(seconds / 0.05) + 1
    ways = {name: [[free, [round(v, 1) for v in spot] if spot else 0] for free, spot in way[: int(seconds * 10) + 1]] for name, way in data["ways"].items()}
    scene = {"tow": TOW, "step": 0.05, "p": [[round(v, 2) for v in p] for p in data["p"][:many]], "R": [[round(v, 4) for v in r] for r in data["R"][:many]],
             "places": data["places"], "sats": data["sats"], "ways": ways, "buildings": data["buildings"]}
    (out / "scene.json").write_text(json.dumps(scene, separators=(",", ":")) + "\n")


def main() -> None:
    out, seed = Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 0  # the film is of seed 0; the others are to see whether it is a chance
    out.mkdir(parents=True, exist_ok=True)
    place = study.Place("towers")
    found = place.buildings
    city = City(found)
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        t, p, axes, seconds = study.record(place, study.towers(seed, REST + 3.5), work, 4 + seed, 40 + 10 * seed)
        solved = {}
        for name, more in (("plain", []), ("drop", ["--reflections", "drop", "--reflections-out", str(work / "left.csv")])):
            rows, off = study.solve(work, work / f"out_{name}.csv", more)
            after = rows["tow"] > TOW + REST + 3.5
            print(name, seed, len(rows), "of", int(seconds * 10), "95 %:", round(float(np.percentile(off[after], 95)), 2), "worst:", round(float(off[after].max()), 2))
            solved[name] = {"t": np.round(rows["tow"] - TOW, 2).tolist(), "R": np.round(turn(rows), 5).reshape(-1, 9).tolist(), "off": np.round(off, 2).tolist(), "used": rows["satellites"].astype(int).tolist()}
        left = {}  # by tenths of a second
        for line in (work / "left.csv").read_text().splitlines()[1:]:
            tow, name = line.split(",")
            left.setdefault(name, []).append(int(round(10 * (float(tow) - TOW))))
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
                "ways": ways, "buildings": [[np.round(r, 2).tolist(), round(b, 1), round(h, 1)] for r, b, h in found], "seconds": seconds, "left": left, **solved}
        if len(sys.argv) > 3:
            write_sample(work, Path(sys.argv[3]), data)
    (out / "city.json").write_text(json.dumps(data, separators=(",", ":")))
    tilt = np.degrees(np.arccos(np.clip(axes[:, 2, 2], -1, 1)))
    print("seconds", seconds, "tilt up to", round(float(tilt.max())), "satellites", len(sats))


if __name__ == "__main__":
    main()
