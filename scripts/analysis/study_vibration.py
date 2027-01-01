#!/usr/bin/env python3
"""What the vibration of the rotors does to the attitude of `gnss multi-antenna`, simulated.

    python3 scripts/analysis/study_vibration.py --vehicles 12

Vehicles, reflections and flights as in study_flexible_frame.py. Added is one of

    samples N    the rigid vehicle shakes by N m/s^2 (standard deviation, of the axis of the accelerometer that shakes most), the
                 IMU gives its state at the moment of each of its 200 samples a second
    means N      the same, but the IMU gives the mean over the time between two samples
    arms N       every arm swings on its own near 47 Hz, by N mm RMS at the antenna
    shift N      the gyro reads N deg/s more, and the accelerometer N/65 g, from the moment the rotors run

Every rotor turns 85 times a second in the hover (10 inch, 1.5 kg), faster by the root of its load. It is out of balance by a random
amount, and its two blades push up and down twice a turn, half as hard. From these forces, the mass and the inertia follow the
motion of vehicle and antennas and what an IMU at the middle feels. The receivers follow all of it, which no real one does.
The blades then push some 200 times a second in the faster parts of a flight: what 200 samples a second make of that is a slow turn that
is not there. --hover-hz 60 keeps clear of it.
Prints the 95th percentile of the angle error, the share of epochs with an attitude, and the epochs more than 10 deg off.
"""

import argparse
import contextlib
import csv
import math
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import study_flexible_frame as flex  # noqa: E402

study = flex.study
CASES = [("no vibration", 0), ("samples", 15), ("samples", 30), ("samples", 60), ("means", 15), ("means", 30), ("means", 60),
         ("arms", 0.3), ("arms", 1), ("arms", 3), ("shift", 1), ("shift", 3), ("shift", 13)]
UNITS = {"samples": "m/s2", "means": "m/s2", "arms": "mm", "shift": "deg/s"}
RUNS = {"antennas": None, "with IMU": [], "with IMU, checked": ["--imu-check", "on"]}
FINE = 20  # steps between two samples of the IMU, 200 a second
MASS, INERTIA, HOVER_HZ, ARM_HZ = 1.5, np.array([0.02, 0.02, 0.035]), 85.0, 47.0
ARMS = np.array(flex.PLACES)


class Shaking:
    """The vibration of one flight for 1 m/s^2: at every fine step the acceleration (forward, left, up), the turn (rad) and the rate."""

    def __init__(self, load: np.ndarray, rng: np.random.Generator, hover: float, only: tuple = (1, 2)) -> None:
        steps = len(load) * FINE
        when = np.arange(steps) / FINE
        dt = 1 / (200 * FINE)
        self.accel, self.turn, self.rate = (np.zeros((steps, 3)) for _ in range(3))
        self.shift = np.zeros((steps, 3))
        for k in range(4):
            soft = np.convolve(np.pad(load[:, k], 30, "edge"), np.ones(61) / 61, "valid")
            spin = hover * np.sqrt(np.interp(when, np.arange(len(load)), np.clip(soft, 0, None)))
            angle = 2 * np.pi * np.cumsum(spin) * dt + rng.uniform(0, 2 * np.pi)
            size = rng.uniform(0.5, 1.5) * (spin / hover) ** 2
            way = 1 if k % 2 else -1  # neighbours turn against each other
            blades = rng.uniform(0, 2 * np.pi)
            for times, forces in ((1, (np.array([1, 0, 0]), np.array([0, way, 0]))), (2, (np.array([0, 0, 0.5]), np.zeros(3)))):
                if times not in only:
                    continue
                phase = times * angle + (blades if times == 2 else 0)
                c, s = np.cos(phase) * size, np.sin(phase) * size
                w = np.maximum(2 * np.pi * times * spin, 2 * np.pi * 5)  # rad/s; below 5 turns a second it hardly shakes
                force = np.outer(c, forces[0]) + np.outer(s, forces[1])
                quarter = np.outer(s, forces[0]) - np.outer(c, forces[1])  # its integral, times w
                torque, torque_quarter = np.cross(ARMS[k], force), np.cross(ARMS[k], quarter)
                self.accel += force / MASS
                self.shift -= force / MASS / w[:, None] ** 2
                self.rate += torque_quarter / INERTIA / w[:, None]
                self.turn -= torque / INERTIA / w[:, None] ** 2
        flying = slice(5 * 200 * FINE, -200 * FINE)
        one = 1 / self.accel[flying].std(0).max()
        for x in (self.accel, self.turn, self.rate, self.shift):
            x *= one

    def feel(self, accel: np.ndarray, gyro: np.ndarray, level: float, means: bool) -> tuple[np.ndarray, np.ndarray]:
        """What the IMU adds to the calm specific force (m/s^2) and rate (rad/s), a row per sample."""
        turn, rate = level * self.turn, level * self.rate
        force = np.repeat(accel, FINE, 0)
        more = level * self.accel - np.cross(turn, force)
        spin = rate - 0.5 * np.cross(turn, rate) - np.cross(turn, np.repeat(gyro, FINE, 0))
        if not means:
            return more[::FINE], spin[::FINE]
        def mean(x: np.ndarray) -> np.ndarray:  # centred on the sample
            sums = np.vstack([np.zeros(3), np.cumsum(np.vstack([np.repeat(x[:1], FINE // 2, 0), x, np.repeat(x[-1:], FINE // 2, 0)]), 0)])
            return ((sums[FINE:] - sums[:-FINE]) / FINE)[:-1:FINE]
        return mean(more), mean(spin)

    def antenna(self, k: int, level: float) -> np.ndarray:
        """Where the vibration moves antenna k (m), a row per sample of the IMU."""
        return level * (self.shift + np.cross(self.turn, ARMS[k]))[::FINE]


def swinging(load: np.ndarray, k: int, rng: np.random.Generator) -> np.ndarray:
    """An arm hit at random that rings near 47 Hz with 2 % damping, 1 RMS in flight; a row per sample of the IMU."""
    w, zeta, dt = 2 * np.pi * ARM_HZ * rng.uniform(0.9, 1.1), 0.02, 1 / 200
    pole = np.exp((-zeta + 1j * math.sqrt(1 - zeta**2)) * w * dt)
    hits = rng.normal(size=(len(load), 2)) @ [1, 1j] * (load[:, k] > 0)
    out, x = np.empty(len(load)), 0j
    for i, hit in enumerate(hits):
        x = pole * x + hit
        out[i] = x.real
    return out / out[1000:].std()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicles", type=int, default=12)
    parser.add_argument("--first", type=int, default=1, help="number of the first vehicle")
    parser.add_argument("--agility", type=float, default=2.0)
    parser.add_argument("--hover-hz", type=float, default=HOVER_HZ, help="turns of a rotor per second in the hover")
    parser.add_argument("--only", type=int, nargs="+", default=[1, 2], help="1: rotors out of balance, 2: blades passing (default: both)")
    parser.add_argument("--cases", nargs="+", help="only these, for example samples")
    parser.add_argument("--imu-options", nargs="+", default=[], help="for the run with IMU, without the dashes: gyro-noise 0.03")
    parser.add_argument("--keep", type=Path, help="a folder for the files of the flights, which are left there")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path, help="CSV of every vehicle")
    args = parser.parse_args()
    results: list[dict] = []
    cases = [c for c in CASES if not args.cases or c[0] in args.cases or not c[1]]
    options = [x for name, value in zip(args.imu_options[::2], args.imu_options[1::2]) for x in (f"--{name}", value)]

    def one(vehicle: int, folder: Path, pool: ThreadPoolExecutor) -> None:
        study.fly(folder, vehicle, flex.PLACES, flex.SECONDS, args.agility, flex.TOW)
        list(pool.map(lambda k: study.receive(folder, vehicle, vehicle, k, flex.SECONDS, flex.TOW, False, "gps"), range(4)))
        load, turns = flex.loads(folder)
        towards = flex.directions(folder)
        receivers = [flex.Receiver(folder, k, towards, turns) for k in range(4)]
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
        header, *_ = (folder / "imu.csv").read_text().split("\n", 1)
        imu = np.loadtxt(folder / "imu.csv", delimiter=",", skiprows=1)
        shaking = Shaking(load, np.random.default_rng([vehicle, 5]), args.hover_hz, tuple(args.only))
        flying = (load[:, 0] > 0)[:, None]
        if vehicle == args.first:
            print("at 15 m/s2: rate", np.round(np.degrees(15 * shaking.rate[20000:].std(0)), 1), "deg/s, antennas",
                  round(1e3 * max(shaking.antenna(k, 15)[1000:].std(0).max() for k in range(4)), 3), "mm", file=sys.stderr)

        def case(what: str, size: float) -> None:
            name = f"{what} {size}".replace(" ", "_")
            mine = imu.copy()
            for k, receiver in enumerate(receivers):
                moved = np.zeros((len(load), 3))
                if what in ("samples", "means"):
                    moved = shaking.antenna(k, size)
                elif what == "arms":
                    moved[:, 2] = 1e-3 * size * swinging(load, k, np.random.default_rng([vehicle, k, 6]))
                receiver.write(folder / f"{name}{k}.obs", -np.einsum("ni,ni->n", moved[receiver.row], receiver.direction))
            if what in ("samples", "means"):
                accel, spin = shaking.feel(imu[:, 2:5], np.radians(imu[:, 5:8]), size, what == "means")
                mine[:, 2:5] += accel
                mine[:, 5:8] += np.degrees(spin)
            elif what == "shift":
                ways = np.random.default_rng([vehicle, 7]).normal(size=(2, 3))
                ways /= np.linalg.norm(ways, axis=1, keepdims=True)
                mine[:, 2:5] += flying * ways[0] * size / 65 * study.flight.G
                mine[:, 5:8] += flying * ways[1] * size
            np.savetxt(folder / f"{name}.imu", mine, fmt="%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", comments="", header=header)
            antennas = [x for k, p in enumerate(flex.PLACES) for x in ("--obs", f"{name}{k}.obs", "--antenna", ",".join(map(str, p)))]
            for run in RUNS:
                out = f"{name} {run}.csv"
                study.run(folder, "multi-antenna", "--nav", "sky.nav", "--out", out, "--quiet", *antennas, *(["--imu", f"{name}.imu", *RUNS[run], *options] if RUNS[run] is not None else []))
                rows = np.atleast_1d(np.genfromtxt(folder / out, delimiter=",", names=True))
                rows = rows[(rows["tow"] >= flex.TOW + 5) & (rows["tow"] < flex.TOW + flex.SECONDS - 0.5)] if rows.size else rows
                angle = study.compare.difference(rows, truth)[0] if rows.size else np.array([])
                results.append({"what": what, "size": size, "run": run, "vehicle": vehicle, "epochs": len(angle), "wrong": int((angle > 10).sum()),
                                "p50": np.median(angle) if len(angle) else math.nan, "p95": np.percentile(angle, 95) if len(angle) else math.nan, "angle": angle})
        list(pool.map(lambda c: case(*c), cases))

    with (contextlib.nullcontext(args.keep) if args.keep else tempfile.TemporaryDirectory()) as tmp, ThreadPoolExecutor(args.jobs) as pool:
        for vehicle in range(args.first, args.first + args.vehicles):
            one(vehicle, Path(tmp) / str(vehicle), pool)
    whole = args.vehicles * int(round((flex.SECONDS - 5.5) * 10))
    print(f"{'':16}" + "".join(f"{run:>30}" for run in RUNS))
    for what, size in cases:
        text = f"{what + (f' {size} {UNITS[what]}' if size else ''):16}"
        for run in RUNS:
            angle = np.concatenate([r["angle"] for r in results if (r["what"], r["size"], r["run"]) == (what, size, run)])
            text += f"{np.percentile(angle, 95) if len(angle) else math.nan:11.2f} deg {100 * len(angle) / whole:4.0f} % {int((angle > 10).sum()):4d}"
        print(text)
    if args.out:
        with args.out.open("w", newline="") as file:
            writer = csv.DictWriter(file, ["what", "size", "run", "vehicle", "epochs", "wrong", "p50", "p95"], extrasaction="ignore")
            writer.writeheader()
            writer.writerows(results)


if __name__ == "__main__":
    main()
