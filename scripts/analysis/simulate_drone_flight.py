#!/usr/bin/env python3
"""A made-up multirotor flight with several GNSS antennas and an IMU.

Writes, for `gnss signal-sim --motion` and `gnss multi-antenna`
(docs/multi_antenna_attitude.md):

    ant0.csv ...  seconds, ECEF position and boresight of each antenna
    imu.csv       GPS time, specific force and rate (x forward, y left, z up)
    truth.csv     tow, roll, pitch, heading (forward-right-down in NED), east, north, up
    flight.json   what was simulated

The vehicle stands for --rest seconds, climbs, flies a random smooth path and
tilts as a multirotor has to for the accelerations of that path.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

G = 9.80665
SHAPES = {  # metres, x forward, y left, z up
    "quad": [[0.2, 0.2, 0.0], [0.2, -0.2, 0.0], [-0.2, -0.2, 0.0], [-0.2, 0.2, 0.0]],
    "hexa": [[round(0.3 * math.cos(math.radians(60 * k + 30)), 4), round(0.3 * math.sin(math.radians(60 * k + 30)), 4), 0.0]
             for k in range(6)],
    "mini": [[0.1, 0.1, 0.0], [0.1, -0.1, 0.0], [-0.1, -0.1, 0.0], [-0.1, 0.1, 0.0]],
}


def ecef(lat: float, lon: float, h: float) -> np.ndarray:
    a, e2 = 6378137.0, 6.69437999014e-3
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon), (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + h) * math.sin(lat)])


def enu_axes(lat: float, lon: float) -> np.ndarray:
    """Columns: east, north, up in ECEF."""
    sa, ca, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return np.array([[-so, -sa * co, ca * co], [co, -sa * so, ca * so], [0.0, ca, sa]])


def fly(seconds: float, rest: float, agility: float, rng: np.random.Generator, dt: float):
    """Position (ENU), body axes (columns forward, left, up) every dt."""
    t = np.arange(0.0, seconds + 20.5 * dt, dt)
    # The path starts slowly: its own clock runs from rest to full speed in 8 s.
    s = np.clip(t - rest, 0.0, None)
    x = np.clip(s / 8.0, 0.0, 1.0)
    ramp = x**3 * (10 - 15 * x + 6 * x**2)

    def wave(periods, size):
        out = np.zeros_like(t)
        for period in periods:
            w = 2 * math.pi / (period * rng.uniform(0.85, 1.15))
            phase = rng.uniform(0, 2 * math.pi)
            # The amplitude for a horizontal acceleration of `size` m/s^2.
            out += size / w**2 * (np.sin(w * s + phase) - math.sin(phase))
        return out * ramp

    p = np.stack([wave((11.0, 5.0), 2.2 * agility), wave((13.0, 4.5), 2.2 * agility), wave((9.0,), 0.8 * agility)], 1)
    p[:, 2] += 15.0 * ramp
    yaw = rng.uniform(0, 2 * math.pi) + ramp * (0.35 * agility * s * rng.choice([-1, 1]) + 0.6 * agility * np.sin(2 * math.pi * s / 7.0))
    v = np.gradient(p, dt, axis=0)
    a = np.gradient(v, dt, axis=0)
    thrust = a + np.array([0, 0, G]) + 0.15 * v  # linear drag
    up = thrust / np.linalg.norm(thrust, axis=1, keepdims=True)
    ahead = np.stack([np.cos(yaw), np.sin(yaw), 0 * yaw], 1)
    left = np.cross(up, ahead)
    left /= np.linalg.norm(left, axis=1, keepdims=True)
    axes = np.stack([np.cross(left, up), left, up], 2)
    return tuple(x[:-20] for x in (t, p, a, axes))  # the differences are poor at the end


def rates(axes: np.ndarray, dt: float) -> np.ndarray:
    """Body rate at each sample, from the attitudes before and after."""
    turn = np.einsum("nji,njk->nik", axes[:-2], axes[2:])
    angle = np.arccos(np.clip((np.trace(turn, axis1=1, axis2=2) - 1) / 2, -1, 1))
    vee = np.stack([turn[:, 2, 1] - turn[:, 1, 2], turn[:, 0, 2] - turn[:, 2, 0], turn[:, 1, 0] - turn[:, 0, 1]], 1)
    scale = np.where(angle > 1e-6, angle / np.maximum(2 * np.sin(angle), 1e-12), 0.5)
    w = vee * scale[:, None] / (2 * dt)
    return np.vstack([w[:1], w, w[-1:]])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--shape", choices=sorted(SHAPES), default="quad")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--rest", type=float, default=3.0)
    ap.add_argument("--agility", type=float, default=1.0, help="1: tilts to about 30 deg, 2: to about 55")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--llh", type=float, nargs=3, default=[35.6812, 139.7671, 60.0])
    ap.add_argument("--week", type=int, default=2324)
    ap.add_argument("--tow", type=float, default=187199.5)
    ap.add_argument("--gyro-bias", type=float, default=0.5, help="deg/s, sigma of the turn-on bias")
    ap.add_argument("--accel-bias", type=float, default=0.05, help="m/s^2, sigma")
    ap.add_argument("--gyro-noise", type=float, default=0.2, help="deg/s per sample with the rotors running")
    ap.add_argument("--accel-noise", type=float, default=0.4, help="m/s^2 per sample with the rotors running")
    ap.add_argument("--gyro-bias-walk", type=float, default=0.0,
                    help="deg/s after one second, growing with the square root of time (default: constant bias)")
    ap.add_argument("--accel-bias-walk", type=float, default=0.0, help="m/s^2, the same")
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    rate, fine = 200, 5  # IMU rate; steps of the path in between
    dt = 1.0 / (rate * fine)
    t, p, a, axes = fly(args.seconds, args.rest, args.agility, rng, dt)
    w = rates(axes, dt)
    force = np.einsum("nji,nj->ni", axes, a + np.array([0, 0, G]))
    t, p, axes, w, force = (x[::fine] for x in (t, p, axes, w, force))

    args.out.mkdir(parents=True, exist_ok=True)
    lat, lon = math.radians(args.llh[0]), math.radians(args.llh[1])
    origin, world = ecef(lat, lon, args.llh[2]), enu_axes(lat, lon)
    for k, place in enumerate(SHAPES[args.shape]):
        rows = np.hstack([t[:, None], origin + (p + axes @ np.array(place)) @ world.T, axes[:, :, 2] @ world.T])
        np.savetxt(args.out / f"ant{k}.csv", rows, fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f", header="seconds,x,y,z,ux,uy,uz")
    quiet = np.where(t < args.rest, 0.2, 1.0)[:, None]
    gyro = np.degrees(w) + rng.normal(0, args.gyro_bias, 3) + quiet * rng.normal(0, args.gyro_noise, w.shape)
    accel = force + rng.normal(0, args.accel_bias, 3) + quiet * rng.normal(0, args.accel_noise, w.shape)
    for signal, walk in ((gyro, args.gyro_bias_walk), (accel, args.accel_bias_walk)):
        if walk > 0.0:
            signal += np.cumsum(rng.normal(0, walk / math.sqrt(rate), signal.shape), axis=0)
    np.savetxt(args.out / "imu.csv", np.hstack([args.tow + t[:, None], np.full((len(t), 1), args.week), accel, gyro]),
               fmt="%.4f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", comments="",
               header="GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)")
    f, l, u = axes[:, :, 0], axes[:, :, 1], axes[:, :, 2]
    roll = np.degrees(np.arctan2(l[:, 2], u[:, 2]))
    pitch = np.degrees(np.arcsin(np.clip(f[:, 2], -1, 1)))
    heading = np.degrees(np.arctan2(f[:, 0], f[:, 1])) % 360
    np.savetxt(args.out / "truth.csv", np.column_stack([args.tow + t, roll, pitch, heading, p]),
               fmt="%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f", comments="", header="tow,roll_deg,pitch_deg,heading_deg,east_m,north_m,up_m")
    tilt = np.degrees(np.arccos(np.clip(u[:, 2], -1, 1)))
    info = {"shape": args.shape, "antennas_m": SHAPES[args.shape], "seconds": args.seconds, "seed": args.seed,
            "agility": args.agility, "week": args.week, "tow": args.tow, "max_tilt_deg": round(float(tilt.max()), 1),
            "median_tilt_deg": round(float(np.median(tilt)), 1), "max_rate_dps": round(float(np.degrees(np.linalg.norm(w, axis=1)).max()), 1)}
    (args.out / "flight.json").write_text(json.dumps(info, indent=1) + "\n")
    print(json.dumps(info))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
