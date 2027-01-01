#!/usr/bin/env python3
"""How much a map of the reflections off the vehicle (gnss multi-antenna --antenna-map) helps, on simulated vehicles.

    python3 scripts/analysis/study_antenna_phase_map.py --vehicles 12

Every vehicle has its own reflections and its own errors of the antenna places. It makes one flight to find the map, an hour
before the flight that is scored, with other satellites and other movements. Prints the 95th percentile and the median of the
angle error without and with the map, and with the reflections and place errors left out of the simulation.
"""

import argparse
import contextlib
import io
import math
import random
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import compare_drone_attitude as compare  # noqa: E402
import gnss_antenna_layout as layout  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402

GNSS = [sys.executable, str(ROOT / "apps" / "gnss.py")]


def run(folder: Path, *command) -> str:
    done = subprocess.run([*GNSS, *map(str, command)], cwd=folder, capture_output=True, text=True)
    if done.returncode:
        raise RuntimeError(done.stderr[-500:])
    return done.stderr


def fly(folder: Path, seed: int, places, seconds: float, agility: float, tow: float) -> None:
    flight.SHAPES["quad"] = [list(p) for p in places]
    argv, sys.argv = sys.argv, ["flight", "--out", str(folder), "--seconds", str(seconds), "--seed", str(seed), "--agility", str(agility), "--tow", str(tow)]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            flight.main()
    finally:
        sys.argv = argv
    layout.write_navigation(folder / "sky.nav", "gps+galileo")


def tilt_reflectors(folder: Path, vehicle: int, count: int, degrees: float) -> None:
    """Lean the plane that reflects, another way below every antenna: what it adds then depends on the azimuth too."""
    truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
    r, p, y = (np.radians(truth[k]) for k in ("roll_deg", "pitch_deg", "heading_deg"))
    forward = np.column_stack([np.sin(y) * np.cos(p), np.cos(y) * np.cos(p), np.sin(p)])
    right = np.column_stack([np.sin(r) * np.sin(p) * np.sin(y) + np.cos(r) * np.cos(y), np.sin(r) * np.sin(p) * np.cos(y) - np.cos(r) * np.sin(y), -np.sin(r) * np.cos(p)])
    lat, lon = math.radians(35.6812), math.radians(139.7671)
    world = flight.enu_axes(lat, lon)
    for k in range(count):
        way = random.Random(1000 * vehicle + k).uniform(0, 2 * math.pi)
        rows = np.loadtxt(folder / f"ant{k}.csv", delimiter=",")
        side = (math.cos(way) * forward + math.sin(way) * right) @ world.T
        rows[:, 4:7] = math.cos(math.radians(degrees)) * rows[:, 4:7] + math.sin(math.radians(degrees)) * side
        np.savetxt(folder / f"ant{k}.csv", rows, fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f")


def receive(folder: Path, vehicle: int, seed: int, k: int, seconds: float, tow: float, clean: bool, systems: str) -> None:
    spot = random.Random(100 * vehicle + k)
    reflector = f"{spot.uniform(0.03, 0.10):.4f},{16 + spot.uniform(-2, 2):.1f}"
    run(folder, "signal-sim", "--nav", "sky.nav", "--motion", f"ant{k}.csv", "--gps-week", 2324, "--tow", tow, "--duration", seconds,
        "--elevation-mask-deg", 10, "--antenna-edge-loss", 6, *([] if clean else ["--body-reflector", reflector]), "--seed", 100 * seed + k,
        "--obs-interval", 0.1, "--obs-out", f"{k}{'_clean' if clean else ''}.obs", "--quiet", *(["--galileo"] if systems == "gps+galileo" else []))


def solve(folder: Path, given, name: str, *more, clean: bool = False) -> None:
    antennas = [x for k, g in enumerate(given) for x in ("--obs", f"{k}{'_clean' if clean else ''}.obs", "--antenna", ",".join(f"{v:.5f}" for v in g))]
    run(folder, "multi-antenna", "--nav", "sky.nav", "--out", name, "--quiet", *antennas, *more)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicles", type=int, default=12)
    parser.add_argument("--layout", default="4 corners")
    parser.add_argument("--systems", choices=list(layout.SATELLITES), default="gps")
    parser.add_argument("--map-seconds", type=float, default=120.0, help="length of the flight for the map")
    parser.add_argument("--map-agility", type=float, default=1.0)
    parser.add_argument("--lean-deg", type=float, default=0.0, help="lean of the reflecting planes")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    places = layout.standard_layouts(0.5, 0.4, 6)[args.layout]
    seconds, tow = 40.0, 187199.5
    errors: dict[str, list] = {}
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:
        vehicles = range(1, args.vehicles + 1)
        folders = {v: (Path(tmp) / f"{v}map", Path(tmp) / f"{v}") for v in vehicles}
        jobs = []
        for v in vehicles:
            first, second = folders[v]
            fly(first, 1000 + v, places, args.map_seconds, args.map_agility, tow - 3600)
            fly(second, v, places, seconds, 1.0, tow)
            if args.lean_deg:
                for folder in (first, second):
                    tilt_reflectors(folder, v, len(places), args.lean_deg)
            for k in range(len(places)):
                jobs += [(first, v, 1000 + v, k, args.map_seconds, tow - 3600, False, args.systems), (second, v, v, k, seconds, tow, False, args.systems),
                         (second, v, v, k, seconds, tow, True, args.systems)]
        list(pool.map(lambda j: receive(*j), jobs))

        def one(v: int) -> dict[str, np.ndarray]:
            first, second = folders[v]
            ruler = random.Random(f"{v} {args.layout}")
            given = [[x + ruler.gauss(0, 2e-3) for x in p] for p in places]
            solve(first, given, "a.csv", "--imu", "imu.csv", "--antenna-map-out", second / "map.csv")
            for mode, imu in (("alone", []), ("imu", ["--imu", "imu.csv"])):
                solve(second, given, f"{mode} without.csv", *imu)
                solve(second, given, f"{mode} with map.csv", *imu, "--antenna-map", "map.csv")
                solve(second, places, f"{mode} nothing to correct.csv", *imu, clean=True)
            truth = np.genfromtxt(second / "truth.csv", delimiter=",", names=True)
            out = {}
            for path in sorted(second.glob("* *.csv")):
                rows = np.genfromtxt(path, delimiter=",", names=True)
                rows = rows[(rows["tow"] >= tow + 5) & (rows["tow"] < tow + seconds - 0.5)]
                out[path.stem] = compare.difference(rows, truth)[0]
            return out

        for v, result in zip(vehicles, pool.map(one, vehicles)):
            for name, angle in result.items():
                errors.setdefault(name, []).append(angle)
    for name in ("alone without", "alone with map", "alone nothing to correct", "imu without", "imu with map", "imu nothing to correct"):
        every = np.concatenate(errors[name])
        print(f"{name:26} p95 {np.percentile(every, 95):.2f}  median {np.median(every):.2f}  epochs {len(every)}  per vehicle "
              + " ".join(f"{np.percentile(a, 95):.1f}" for a in errors[name]))


if __name__ == "__main__":
    main()
