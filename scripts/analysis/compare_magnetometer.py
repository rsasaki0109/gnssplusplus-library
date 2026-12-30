#!/usr/bin/env python3
"""Several GNSS antennas against IMU + magnetometer, the usual sensors of a drone, on the same simulated flights.

    antennas+imu, 2 antennas+imu, 1 antenna+imu    `gnss multi-antenna-live` with the receivers of compare_drone_attitude.py
    mag+imu+gnss    error-state filter of IMU, magnetometer and the velocity of one receiver, with the Earth's field and
                    the offset of the magnetometer among its states, as autopilots do
    mag+imu         the same filter without GNSS: the accelerometer shows where up is

The filter is written here to be a strong opponent: it knows the Earth's field at the start, its GNSS velocity has white
noise only, and its settings (TUNED) are the best of `--tune` on seeds that are not used for the comparison.

    compare_magnetometer.py --bin build/apps --nav nav.rnx --work /dev/shm/mag --seeds 301-320 --out mag.json
"""
from __future__ import annotations

import argparse
import itertools
import json
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

import numpy as np

from compare_drone_attitude import START_S, difference, receive
from study_antenna_loss import interval

HERE = Path(__file__).resolve().parent
G = 9.80665
SECONDS, RATE = 120.0, 10
DARK = (40.0, 100.0)  # s without any satellite, where asked for
FLIGHTS = {"hovering": 0.15, "calm": 1.0, "aggressive": 2.0}  # --agility
# The Earth's field near Tokyo, microtesla east, north, up; rounded from the usual maps: 46.5 in all, 49.5 deg down, 7.8 deg west.
EARTH = 46.5 * np.array([np.cos(np.radians(49.5)) * np.sin(np.radians(-7.8)), np.cos(np.radians(49.5)) * np.cos(np.radians(7.8)),
                         -np.sin(np.radians(49.5))])
# What is left after calibration, sigma of each axis, and noise of a sample (microtesla).
OFFSET, SCALE, NOISE = 0.3, 0.005, 0.3
# motor: field of the motor currents while hovering, share of the Earth's; ArduPilot calls less than 30 % acceptable.
# steel: largest field (microtesla) of a dipole 5 m beside the path, like a large steel structure.
FIELDS = {"clean": (0.0, 0.0), "motors 5 %": (0.05, 0.0), "motors 30 %": (0.30, 0.0), "steel": (0.0, 10.0)}
OURS = {"antennas+imu": (0, 1, 2, 3), "2 antennas+imu": (0, 2), "1 antenna+imu": (0,)}
GRID = {"mag": (0.5, 1.5, 5.0, 15.0, 40.0), "earth": (0.003, 0.03), "offset": (0.03,), "gyro": (3e-4, 1e-3), "gravity": (0.5, 2.0, 5.0)}
# Settings from `--tune` on seeds 1-5: the best for a clean field, and the best over all fields.
TUNED = {
    "mag+imu+gnss, trusting": {"mag_sigma": 0.5, "earth_walk": 0.003, "offset_walk": 0.03, "gyro_noise": 3e-4},
    "mag+imu+gnss, cautious": {"mag_sigma": 40.0, "earth_walk": 0.003, "offset_walk": 0.03, "gyro_noise": 3e-4},
    "mag+imu": {"mag_sigma": 15.0, "earth_walk": 0.003, "offset_walk": 0.03, "gyro_noise": 1e-3, "gravity_sigma": 2.0},
}


def skew(v: np.ndarray) -> np.ndarray:
    o = np.zeros(v.shape[:-1])
    x, y, z = np.moveaxis(v, -1, 0)
    return np.stack([np.stack([o, -z, y], -1), np.stack([z, o, -x], -1), np.stack([-y, x, o], -1)], -2)


def turn(v: np.ndarray) -> np.ndarray:
    """Rotation matrices of rotation vectors."""
    a = np.linalg.norm(v, axis=-1)[..., None, None]
    k = skew(v)
    small = a < 1e-6
    a = np.where(small, 1.0, a)
    return np.eye(3) + np.where(small, 1.0, np.sin(a) / a) * k + np.where(small, 0.5, (1 - np.cos(a)) / a**2) * (k @ k)


def body_axes(t: np.ndarray) -> np.ndarray:
    """Forward, left, up (columns) in east, north, up from the angles of truth.csv."""
    r, p, h = np.radians(t["roll_deg"]), np.radians(t["pitch_deg"]), np.radians(t["heading_deg"])
    ahead = np.stack([np.cos(p) * np.sin(h), np.cos(p) * np.cos(h), np.sin(p)], -1)
    flat = np.stack([-np.cos(h), np.sin(h), 0 * h], -1)  # left before the roll
    top = np.cross(ahead, flat)
    c, s = np.cos(r)[:, None], np.sin(r)[:, None]
    return np.stack([ahead, c * flat + s * top, c * top - s * flat], -1)


def angles(axes: np.ndarray) -> dict:
    f, l, u = axes[..., 0], axes[..., 1], axes[..., 2]
    return {"roll_deg": np.degrees(np.arctan2(l[..., 2], u[..., 2])), "pitch_deg": np.degrees(np.arcsin(np.clip(f[..., 2], -1, 1))),
            "heading_deg": np.degrees(np.arctan2(f[..., 0], f[..., 1])) % 360}


def magnetometer(axes: np.ndarray, place: np.ndarray, force: np.ndarray, field: str, rng: np.random.Generator) -> np.ndarray:
    """What a calibrated magnetometer reads along the flight. The draws are the same for every field."""
    motor, steel = FIELDS[field]
    offset, scale = rng.normal(0, OFFSET, 3), np.eye(3) + rng.normal(0, SCALE, (3, 3))
    way, side, moment = rng.normal(size=3), rng.normal(size=3), rng.normal(size=3)
    noise = rng.normal(0, NOISE, place.shape)
    world = np.broadcast_to(EARTH, place.shape).copy()
    if steel:
        moment /= np.linalg.norm(moment)
        side[2] = -abs(side[2])
        at = place[len(place) // 2] + 5.0 * side / np.linalg.norm(side)
        r = place - at
        far = np.maximum(np.linalg.norm(r, axis=1, keepdims=True), 3.0)
        r /= far
        dipole = (3 * r * (r @ moment)[:, None] - moment) / far**3
        world += steel * dipole / np.linalg.norm(dipole, axis=1).max()
    body = np.einsum("nji,nj->ni", axes, world) @ scale.T + offset + noise
    load = (np.linalg.norm(force, axis=1) / G) ** 1.5  # current of a rotor against its thrust
    return body + motor * np.linalg.norm(EARTH) * load[:, None] * way / np.linalg.norm(way)


def run_filter(imu: np.ndarray, mag: np.ndarray, velocity: np.ndarray | None, start: np.ndarray, known: np.ndarray | None, *,
               mag_sigma: float, earth_walk: float, offset_walk: float, gyro_noise: float, gravity_sigma: float = 0.5,
               use_mag: bool = True) -> np.ndarray:
    """Attitudes at 10 Hz of many flights at once.

    imu [flight, sample, accel + gyro (rad/s)] and mag at 200 Hz (used at 50 Hz), velocity at 10 Hz or none, `start`: body
    axes while standing, `known` [sample at 10 Hz]: whether there is a velocity. Errors: attitude (body), velocity, gyro
    bias, accelerometer bias, offset of the magnetometer, Earth's field.
    """
    many, samples = imu.shape[:2]
    dt, eye = 1 / 200.0, np.eye(3)
    q, v = start.copy(), np.zeros((many, 3))
    bg, ba, offset, earth = imu[:, :400, 3:].mean(1), np.zeros((many, 3)), np.zeros((many, 3)), np.tile(EARTH, (many, 1))
    sigma = np.repeat([0.03, 0.1, 0.002, 0.05, 1.0, 1.0], 3)
    cov = np.tile(np.diag(sigma**2), (many, 1, 1))
    quiet = np.repeat(np.array([gyro_noise, 0.03, 1e-4, 1e-3, offset_walk, earth_walk]) ** 2, 3)
    out = []

    def update(h, residual, noise, gate):
        nonlocal q, v, bg, ba, offset, earth, cov
        ph = cov @ h.transpose(0, 2, 1)
        s = h @ ph + noise
        inverse = np.linalg.inv(s)
        fits = np.einsum("ni,nij,nj->n", residual, inverse, residual) < gate
        k = ph @ inverse * fits[:, None, None]
        dx = np.einsum("nij,nj->ni", k, residual)
        a = np.eye(18) - k @ h
        cov = a @ cov @ a.transpose(0, 2, 1) + k @ noise @ k.transpose(0, 2, 1)
        q = q @ turn(dx[:, :3])
        v, bg, ba, offset, earth = (x + dx[:, i:i + 3] for x, i in ((v, 3), (bg, 6), (ba, 9), (offset, 12), (earth, 15)))

    for n in range(samples - 1):
        if n % 20 == 0:
            out.append(q.copy())
        accel, gyro = 0.5 * (imu[:, n, :3] + imu[:, n + 1, :3]) - ba, 0.5 * (imu[:, n, 3:] + imu[:, n + 1, 3:]) - bg
        middle = q @ turn(0.5 * dt * gyro)
        v = v + dt * (np.einsum("nij,nj->ni", middle, accel) - [0, 0, G])
        q = q @ turn(dt * gyro)
        if n % 4 == 3:  # the covariance at 50 Hz
            step = 4 * dt
            f = np.tile(np.eye(18), (many, 1, 1))
            f[:, :3, :3] = turn(-step * gyro)
            f[:, :3, 6:9] = -step * eye
            f[:, 3:6, :3] = -step * middle @ skew(accel)
            f[:, 3:6, 9:12] = -step * middle
            cov = f @ cov @ f.transpose(0, 2, 1) + np.diag(step * quiet)
            if n % 160 == 159:
                q = np.linalg.qr(q)[0] * np.sign(np.einsum("nii->ni", np.linalg.qr(q)[1]))[:, None, :]
            if use_mag:
                seen = np.einsum("nji,nj->ni", q, earth)
                h = np.zeros((many, 3, 18))
                h[:, :, :3], h[:, :, 12:15], h[:, :, 15:] = skew(seen), eye, q.transpose(0, 2, 1)
                update(h, mag[:, n + 1] - seen - offset, np.tile(mag_sigma**2 * eye, (many, 1, 1)), 3 * 9.0)
            if velocity is None:
                up = q[:, 2, :]
                h = np.zeros((many, 3, 18))
                h[:, :, :3], h[:, :, 9:12] = G * skew(up), eye
                rough = gravity_sigma * (1 + 10 * np.abs(np.linalg.norm(accel, axis=1) / G - 1))
                update(h, accel - G * up, rough[:, None, None] ** 2 * 25 * eye, np.inf)
        if velocity is not None and n % 20 == 19 and known[(n + 1) // 20]:
            h = np.zeros((many, 3, 18))
            h[:, :, 3:6] = eye
            update(h, velocity[:, (n + 1) // 20] - v, np.tile(np.diag([0.05, 0.05, 0.08]) ** 2, (many, 1, 1)), 30.0)
    out.append(q.copy())
    return np.stack(out, 1)


def fly(job) -> dict:
    """One flight, its receivers and the three runs of `gnss multi-antenna-live`, with satellites all the time or not."""
    kind, seed, args = job
    out = args.work / f"{kind}_{seed}"
    run = lambda *cmd, **more: subprocess.run([str(c) for c in cmd], check=True, stdout=subprocess.DEVNULL, **more)
    if not (out / "done.json").exists():
        run(sys.executable, HERE / "simulate_drone_flight.py", "--out", out, "--seconds", SECONDS, "--agility", FLIGHTS[kind],
            "--seed", seed, "--gyro-bias-walk", 0.01, "--accel-bias-walk", 0.002)
        info = json.loads((out / "flight.json").read_text())
        truth = np.genfromtxt(out / "truth.csv", delimiter=",", names=True)
        result = {}
        for k in range(4) if not args.tune else ():
            obs = receive(args, out, info, k, seed, 16, 10)
            header, *epochs = obs.read_text().split("\n>")
            hours = lambda e: [float(x) for x in e.split()[3:6]]
            since = lambda e: (hours(e)[0] * 3600 + hours(e)[1] * 60 + hours(e)[2] - info["tow"]) % 86400
            (out / f"dark{k}.obs").write_text("\n>".join([header, *(e for e in epochs if not DARK[0] <= since(e) < DARK[1])]) + "\n")
            for name in (f"{k}", f"dark{k}"):
                run(args.bin / "gnss_rtcm_encode", "--obs", out / f"{name}.obs", "--nav", args.nav, "--out", out / f"{name}.rtcm")
        for dark in ("", "dark") if not args.tune else ():
            for method, antennas in OURS.items():
                command = [args.bin / "gnss_multi_antenna_live", "--nav", args.nav, "--quiet", "--out", "a.csv", "--imu", "imu.csv", "--rate", RATE]
                if len(antennas) == 1:
                    command += ["--initial-heading", truth["heading_deg"][0]]
                for k in antennas:
                    command += ["--obs", f"{dark}{k}.rtcm", "--antenna", ",".join(map(str, info["antennas_m"][k]))]
                run(*command, cwd=out)
                rows = np.atleast_1d(np.genfromtxt(out / "a.csv", delimiter=",", names=True))
                result[f"{method}|{dark}"] = score(rows, truth)
        (out / "done.json").write_text(json.dumps(result))
        np.save(out / "truth.npy", truth)
        np.save(out / "imu.npy", np.loadtxt(out / "imu.csv", delimiter=",", skiprows=1))
        for old in [*out.glob("*.csv"), *out.glob("*.obs"), *out.glob("*.rtcm")]:
            old.unlink()
    return {"flight": kind, "seed": seed, "ours": json.loads((out / "done.json").read_text()),
            "truth": np.load(out / "truth.npy"), "imu": np.load(out / "imu.npy")}


def score(rows: np.ndarray, truth: np.ndarray) -> dict:
    since = rows["tow"] - truth["tow"][0]
    rows = rows[(since >= START_S) & (since < SECONDS - 0.5)]
    angle, tilt, heading = difference(rows, truth)
    return {"since": np.round(rows["tow"] - truth["tow"][0], 2).tolist(), "angle": np.round(angle, 3).tolist(),
            "tilt": np.round(tilt, 3).tolist(), "heading": np.round(heading, 3).tolist()}


def opponents(flights: list[dict], fields, settings: dict, dark_too: bool = True) -> list[dict]:
    """Rows for the two filters with a magnetometer, all flights and fields at once."""
    columns = {"imu": [], "mag": [], "velocity": [], "start": []}
    owners = []
    for f in flights:
        t = f["truth"]
        axes, place = body_axes(t), np.stack([t["east_m"], t["north_m"], t["up_m"]], -1)
        imu = np.hstack([f["imu"][:, 2:5], np.radians(f["imu"][:, 5:8])])
        velocity = np.gradient(place, 0.005, axis=0)
        velocity = np.stack([np.convolve(x, np.ones(5) / 5, "same") for x in velocity.T], 1)[::20]
        velocity += np.random.default_rng(5000 + f["seed"]).normal(0, [0.05, 0.05, 0.08], velocity.shape)
        for field in fields:
            mag = magnetometer(axes, place, imu[:, :3], field, np.random.default_rng(9000 + f["seed"]))
            up = imu[:400, :3].mean(0)
            up /= np.linalg.norm(up)
            # level from the accelerometer, heading from the magnetometer
            flat = lambda x, z: (x - z * (x @ z)) / np.linalg.norm(x - z * (x @ z))
            here, there = flat(mag[:400].mean(0), up), flat(EARTH, np.array([0, 0, 1.0]))
            start = np.stack([there, np.cross([0, 0, 1.0], there), [0, 0, 1.0]], 1) @ np.stack([here, np.cross(up, here), up], 1).T
            for name, x in (("imu", imu), ("mag", mag), ("velocity", velocity), ("start", start)):
                columns[name].append(x)
            owners.append((f, field))
    c = {name: np.stack(x) for name, x in columns.items()}
    times = np.arange(c["velocity"].shape[1]) / 10.0
    rows = []
    for method in settings:
        with_velocity = "gnss" in method
        for dark in ("", "dark") if with_velocity and dark_too else ("",):
            known = ~((times >= DARK[0]) & (times < DARK[1])) if dark else np.ones(len(times), bool)
            axes = run_filter(c["imu"], c["mag"], c["velocity"] if with_velocity else None, c["start"], known, **settings[method])
            for (f, field), a in zip(owners, axes):
                table = np.zeros(len(a), [(x, float) for x in ("tow", "roll_deg", "pitch_deg", "heading_deg")])
                table["tow"] = f["truth"]["tow"][0] + times[:len(a)]
                for x, y in angles(a).items():
                    table[x] = y
                rows.append({"flight": f["flight"], "seed": f["seed"], "field": field, "method": method, "dark": dark, **score(table, f["truth"])})
    return rows


def try_setting(job) -> tuple[float, list, dict]:
    method, s, folder, seeds = job
    flights = [{"flight": kind, "seed": seed, **{x: np.load(folder / f"{kind}_{seed}" / f"{x}.npy") for x in ("truth", "imu")}}
               for kind in FLIGHTS for seed in seeds]
    setting = {"mag_sigma": s["mag"], "earth_walk": s["earth"], "offset_walk": s["offset"], "gyro_noise": s["gyro"],
               **({"gravity_sigma": s["gravity"]} if "gravity" in s else {})}
    rows = opponents(flights, FIELDS, {method: setting}, dark_too=False)
    p95 = [np.percentile(np.concatenate([r["angle"] for r in rows if (r["flight"], r["field"]) == key]), 95)
           for key in itertools.product(FLIGHTS, FIELDS)]
    return float(np.mean(p95)), np.round(p95, 2).tolist(), setting


def tune(folder: Path, seeds: range, jobs: int) -> None:
    """The settings with the lowest mean p95 over the kinds of flight, for a clean field and for all fields."""
    with ProcessPoolExecutor(jobs) as pool:
        for method in ("mag+imu+gnss", "mag+imu"):
            names = ["mag", "earth", "offset", "gyro"] + (["gravity"] if method == "mag+imu" else [])
            work = [(method, dict(zip(names, v)), folder, seeds) for v in itertools.product(*(GRID[n] for n in names))]
            tried = list(pool.map(try_setting, work))
            for goal, columns in (("clean field", slice(0, None, len(FIELDS))), ("all fields", slice(None))):
                for _, p95, setting in sorted(tried, key=lambda x: np.mean(x[1][columns]))[:3]:
                    print(method, goal, f"{np.mean(p95[columns]):.3f}", setting, p95, flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", type=Path, required=True)
    ap.add_argument("--nav", type=Path, required=True)
    ap.add_argument("--work", type=Path, required=True, help="keeps the flights: a second run is quicker")
    ap.add_argument("--seeds", default="301-320", help="first-last")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--tune", action="store_true", help="choose the settings of the filters with a magnetometer instead")
    args = ap.parse_args()
    args.bin, args.nav, args.work = args.bin.resolve(), args.nav.resolve(), args.work.resolve()
    first, last = map(int, args.seeds.split("-"))
    args.work.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        flights = list(pool.map(fly, [(kind, seed, args) for kind in FLIGHTS for seed in range(first, last + 1)]))
    if args.tune:
        tune(args.work, range(first, last + 1), args.jobs)
        return 0
    rows = [{"flight": f["flight"], "seed": f["seed"], "field": "", "method": key.split("|")[0], "dark": key.split("|")[1], **r}
            for f in flights for key, r in f["ours"].items()] + opponents(flights, FIELDS, TUNED)
    if args.out:
        args.out.write_text(json.dumps(rows, separators=(",", ":")))
    print(report(rows))
    return 0


def report(rows: list[dict]) -> str:
    """p95 of the angle error over all epochs, and in how many flights each is better than all antennas with the IMU."""
    lines = []
    for title, dark, inside in (("Satellites all the time", "", lambda t: t >= 0), ("Satellites gone for 60 s", "dark", lambda t: (t >= DARK[0]) & (t < DARK[1]))):
        lines += [f"### {title}", "", "| Flight | Method | Magnetic field | Angle p95 (95 % interval) | Tilt p95 | Heading p95 | Largest | Epochs | Flights better than antennas+imu |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for kind in FLIGHTS:
            table = {}
            for r in rows:
                if r["flight"] == kind and r["dark"] == dark:
                    keep = inside(np.array(r["since"]))
                    table.setdefault((r["method"], r["field"]), {})[r["seed"]] = {k: np.array(r[k])[keep] for k in ("angle", "tilt", "heading")}
            p95 = lambda x: np.percentile(x["angle"], 95) if len(x["angle"]) else np.inf
            ours = table["antennas+imu", ""]
            expected = max(len(x["angle"]) for flights in table.values() for x in flights.values())
            for (method, field), flights in table.items():
                every = {k: np.concatenate([x[k] for x in flights.values()]) for k in ("angle", "tilt", "heading")}
                low, high = interval([x["angle"] for x in flights.values()])
                better = sum(p95(x) < p95(ours[seed]) for seed, x in flights.items())
                lines.append(f"| {kind} | {method} | {field or '–'} | {np.percentile(every['angle'], 95):.2f}° ({low:.2f}–{high:.2f}) | {np.percentile(every['tilt'], 95):.2f}° | "
                             f"{np.percentile(every['heading'], 95):.2f}° | {every['angle'].max():.1f}° | {100 * len(every['angle']) / expected / len(flights):.1f} % | "
                             f"{'–' if method == 'antennas+imu' else f'{better} of {len(flights)}'} |")
        lines.append("")
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
