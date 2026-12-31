#!/usr/bin/env python3
"""What arms that bend and antennas whose phase centre wanders do to the attitude of `gnss multi-antenna`, simulated.

    python3 scripts/analysis/study_flexible_frame.py --vehicles 12

Every vehicle has four antennas on a square of 0.4 m, its own reflections, and two flights: one for the map of
`--antenna-map-out`, an hour later the one that is scored. To what its receivers measured is added

    all arms N   every arm bends up, by N mm in the hover
    one arm N    only the arm of antenna 1 bends, by N mm in the hover
    twist N      arms 1 and 3 bend up by N mm in the hover, 2 and 4 down
    centres N    every antenna's phase centre moves with the direction of the signal, N mm RMS over the upper half
                 of its sky: a polynomial of the third degree of the direction, random for each antenna

A bend follows the load: the thrust in units of the weight, and what each rotor adds to turn the vehicle. It is a slow bend, without
vibration. The true attitude is that of the plate in the middle. Prints the 95th percentile of the angle error, the share of
epochs with an attitude, and the epochs more than 10 deg off.
"""

import argparse
import csv
import math
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import study_antenna_phase_map as study  # noqa: E402

PLACES = [[0.2, 0.2, 0.0], [0.2, -0.2, 0.0], [-0.2, -0.2, 0.0], [-0.2, 0.2, 0.0]]
TOW, SECONDS, MAP_SECONDS = 187199.5, 40.0, 120.0
WAVELENGTH = 299792458.0 / 1575.42e6
# kg m^2 / (kg m m/s^2): how much of a rotor's share of the weight one rad/s^2 takes on a 1.5 kg vehicle with this frame.
TURNING = 0.02 / (4 * 0.2) / (1.5 * 9.80665 / 4)
CASES = [("as designed", 0), ("all arms", 5), ("all arms", 20), ("one arm", 2), ("one arm", 5), ("one arm", 10), ("one arm", 20),
         ("twist", 2), ("twist", 5), ("twist", 10), ("centres", 1), ("centres", 2), ("centres", 4), ("centres", 8)]
WHICH_ARMS = {"all arms": (1, 1, 1, 1), "one arm": (1, 0, 0, 0), "twist": (1, -1, 1, -1)}
RUNS = {"antennas": [], "with IMU": ["--imu", "imu.csv"]}


def loads(folder: Path) -> tuple[np.ndarray, np.ndarray]:
    """Rows of truth.csv by arms: load of each rotor, 1 in the hover, 0 before the take-off; and the turns, vehicle to north-east-down."""
    truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
    turns = study.compare.rotation(truth["roll_deg"], truth["pitch_deg"], truth["heading_deg"])
    dt = truth["tow"][1] - truth["tow"][0]
    path = np.column_stack([truth["north_m"], truth["east_m"], -truth["up_m"]])
    smooth = lambda x: np.apply_along_axis(lambda c: np.convolve(np.pad(c, 20, "edge"), np.ones(41) / 41, "valid"), 0, x)  # noqa: E731
    velocity = np.gradient(smooth(path), dt, axis=0)
    thrust = np.linalg.norm(np.gradient(velocity, dt, axis=0) + 0.15 * velocity - [0, 0, study.flight.G], axis=1) / study.flight.G
    step = np.einsum("nji,njk->nik", turns[:-1], turns[1:])
    rate = np.stack([step[:, 2, 1] - step[:, 1, 2], step[:, 0, 2] - step[:, 2, 0]], 1) / (2 * dt)  # about forward and right
    turning = np.gradient(smooth(np.vstack([rate, rate[-1:]])), dt, axis=0)
    out = np.empty((len(truth), len(PLACES)))
    for k, (x, y, _) in enumerate(PLACES):  # left up is a roll to the right, nose up a pitch up
        out[:, k] = thrust + TURNING * (turning[:, 0] * np.sign(y) + turning[:, 1] * np.sign(x))
    out[-40:] = out[-41]  # the differences are poor at the end
    out[truth["tow"] < truth["tow"][0] + 3.0] = 0.0
    return out, turns


class Receiver:
    """One antenna's RINEX file, to be written again with other carrier phases."""

    def __init__(self, folder: Path, k: int, towards: dict[str, np.ndarray], turns: np.ndarray) -> None:
        self.lines = (folder / f"{k}.obs").read_text().splitlines(keepends=True)
        self.at, self.row, self.phase, sky, epoch = [], [], [], [], -1
        first = None
        for i, line in enumerate(self.lines):
            if line.startswith(">"):
                f = line.split()
                second = float(f[4]) * 3600 + float(f[5]) * 60 + float(f[6]) + 86400 * float(f[3])
                first = second if first is None else first
                epoch = int(round((second - first) * 200))
            elif epoch >= 0 and epoch < len(turns) and line[:3] in towards:
                self.at.append(i)
                self.row.append(epoch)
                self.phase.append(float(line[19:33]))
                sky.append(towards[line[:3]])
        # The direction of the signal in the vehicle: forward, left, up.
        self.direction = np.einsum("nji,nj->ni", turns[self.row], np.array(sky)) * (1, -1, -1)

    def write(self, path: Path, metres: np.ndarray) -> None:
        lines = list(self.lines)
        for i, phase in zip(self.at, np.array(self.phase) + metres / WAVELENGTH):
            lines[i] = f"{lines[i][:19]}{phase:14.3f}{lines[i][33:]}"
        path.write_text("".join(lines))


def cubic(u: np.ndarray) -> np.ndarray:
    x, y, z = u.T
    return np.stack([x, y, z, x * x - y * y, x * y, x * z, y * z, z * z, x * (x * x - 3 * y * y), y * (3 * x * x - y * y), z * (x * x - y * y),
                     x * y * z, x * z * z, y * z * z, z**3], 1)


def wandering(vehicle: int, k: int) -> np.ndarray:
    """Coefficients of cubic(), 1 RMS over the upper half of the sky without its mean, which is the receiver's clock."""
    rng = np.random.default_rng([vehicle, k, 77])
    z, a = np.meshgrid(np.linspace(0.02, 0.98, 25), np.arange(48) * 2 * np.pi / 48)
    r = np.sqrt(1 - z**2)
    f = cubic(np.stack([(r * np.cos(a)).ravel(), (r * np.sin(a)).ravel(), z.ravel()], 1))
    f -= f.mean(0)
    c = rng.normal(size=f.shape[1]) / f.std(0)
    return c / (f @ c).std()


def directions(folder: Path) -> dict[str, np.ndarray]:
    study.run(folder, "visibility", "--obs", "0.obs", "--nav", "sky.nav", "--csv", "sky.csv", "--quiet")
    sky = np.genfromtxt(folder / "sky.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
    out = {}
    for name in np.unique(sky["satellite"]):
        a, e = (np.radians(np.median(sky[c][sky["satellite"] == name])) for c in ("azimuth_deg", "elevation_deg"))
        out[str(name)] = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), -np.sin(e)])  # north, east, down
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicles", type=int, default=12)
    parser.add_argument("--first", type=int, default=1, help="number of the first vehicle")
    parser.add_argument("--agility", type=float, default=2.0, help="of the flight that is scored")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path, help="CSV of every vehicle")
    args = parser.parse_args()
    results: list[dict] = []

    def one(vehicle: int, tmp: Path, pool: ThreadPoolExecutor) -> None:
        folders = tmp / f"{vehicle}map", tmp / f"{vehicle}"
        parts = []
        for folder, seed, seconds, tow, agility in ((folders[0], 1000 + vehicle, MAP_SECONDS, TOW - 3600, 1.0), (folders[1], vehicle, SECONDS, TOW, args.agility)):
            study.fly(folder, seed, PLACES, seconds, agility, tow)
            list(pool.map(lambda k: study.receive(folder, vehicle, seed, k, seconds, tow, False, "gps"), range(4)))
            load, turns = loads(folder)
            towards = directions(folder)
            parts.append((folder, load, [Receiver(folder, k, towards, turns) for k in range(4)]))
        truth = np.genfromtxt(folders[1] / "truth.csv", delimiter=",", names=True)

        def case(what: str, size: float) -> None:
            name = f"{what} {size}".replace(" ", "_")
            for folder, load, receivers in parts:
                for k, receiver in enumerate(receivers):
                    if what in WHICH_ARMS:
                        extra = -1e-3 * size * WHICH_ARMS[what][k] * load[receiver.row, k] * receiver.direction[:, 2]
                    elif what == "centres":
                        extra = 1e-3 * size * cubic(receiver.direction) @ wandering(vehicle, k)
                    else:
                        extra = np.zeros(len(receiver.row))
                    receiver.write(folder / f"{name}{k}.obs", extra)
            antennas = [x for k, p in enumerate(PLACES) for x in ("--obs", f"{name}{k}.obs", "--antenna", ",".join(map(str, p)))]
            solve = lambda folder, out, *more: study.run(folder, "multi-antenna", "--nav", "sky.nav", "--out", out, "--quiet", *antennas, *more)  # noqa: E731
            chart = folders[1] / f"{name}.map"
            solve(folders[0], f"{name}.csv", "--imu", "imu.csv", "--antenna-map-out", chart)
            for run, imu in RUNS.items():
                for mapped in (False, True):
                    out = f"{name} {run} {mapped}.csv"
                    solve(folders[1], out, *imu, *(["--antenna-map", chart] if mapped else []))
                    rows = np.atleast_1d(np.genfromtxt(folders[1] / out, delimiter=",", names=True))
                    rows = rows[(rows["tow"] >= TOW + 5) & (rows["tow"] < TOW + SECONDS - 0.5)] if rows.size else rows
                    angle = study.compare.difference(rows, truth)[0] if rows.size else np.array([])
                    results.append({"what": what, "mm": size, "run": run, "map": int(mapped), "vehicle": vehicle, "epochs": len(angle),
                                    "wrong": int((angle > 10).sum()), "p50": np.median(angle) if len(angle) else math.nan,
                                    "p95": np.percentile(angle, 95) if len(angle) else math.nan, "angle": angle})
        list(pool.map(lambda c: case(*c), CASES))

    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:
        for vehicle in range(args.first, args.first + args.vehicles):
            one(vehicle, Path(tmp), pool)
            print(f"vehicle {vehicle}", file=sys.stderr, flush=True)
    whole = args.vehicles * int(round((SECONDS - 5.5) * 10))
    print(f"{'':16}" + "".join(f"{run + (', map' if m else ''):>28}" for run in RUNS for m in (0, 1)))
    for what, size in CASES:
        text = f"{what + (f' {size} mm' if size else ''):16}"
        for run in RUNS:
            for m in (0, 1):
                mine = [r for r in results if (r["what"], r["mm"], r["run"], r["map"]) == (what, size, run, m)]
                angle = np.concatenate([r["angle"] for r in mine])
                text += f"{np.percentile(angle, 95) if len(angle) else math.nan:9.2f} deg {100 * len(angle) / whole:4.0f} % {int((angle > 10).sum()):4d}"
        print(text)
    if args.out:
        with args.out.open("w", newline="") as file:
            writer = csv.DictWriter(file, ["what", "mm", "run", "map", "vehicle", "epochs", "wrong", "p50", "p95"], extrasaction="ignore")
            writer.writeheader()
            writer.writerows(sorted(results, key=lambda r: (r["vehicle"], CASES.index((r["what"], r["mm"])), r["run"], r["map"])))


if __name__ == "__main__":
    main()
