#!/usr/bin/env python3
"""A made-up session for `gnss antenna-field-test`: what the receivers on the board would have recorded.

The board lies in four directions, a quarter turn apart, is tilted and turned by hand, and lies in the four directions again
(docs/antenna_field_test.md).  The ground slopes, and nobody puts a board down exactly.  Writes antK.obs, or antK.ubx with --ubx,
sky.nav, truth.csv and session.json.

    python3 scripts/analysis/simulate_field_test.py --out session --seed 1 --ubx

With --trouble things go wrong as they do outdoors:

    wall     a wall 3 m away and 4 m high: hides the satellites behind it, reflects the others (9 dB weaker)
    cable    antenna 2 drops out for a few seconds again and again from the hands on, and is gone in the last two directions
    marks    laid down some 3 degrees off the marks
    uneven   the ground slopes differently in every direction, by some 0.7 degrees
    person   somebody stands beside the board all the time and shades a part of the sky
    loose    antenna 2 is knocked in the hands and sits 14 mm away from then on
"""

from __future__ import annotations

import argparse
import json
import math
import random
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import gnss_antenna_layout as layout  # noqa: E402
import simulate_drone_flight as flight  # noqa: E402

GNSS = [sys.executable, str(ROOT / "apps" / "gnss.py")]
WEEK, TOW, RATE_HZ = 2324, 187199.5, 20
TROUBLES = ("wall", "cable", "marks", "uneven", "person", "loose")
WAVE = 299792458.0 / 1575.42e6
CORNERS = [(0.2, 0.2, 0.0), (0.2, -0.2, 0.0), (-0.2, -0.2, 0.0), (-0.2, 0.2, 0.0)]


def about(axis: int, deg) -> np.ndarray:
    """Turns about x, y or z."""
    a = np.radians(np.atleast_1d(np.asarray(deg, float)))
    out = np.zeros((len(a), 3, 3))
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    out[:, axis, axis] = 1.0
    out[:, i, i] = out[:, j, j] = np.cos(a)
    out[:, j, i], out[:, i, j] = np.sin(a), -np.sin(a)
    return out


def smooth(t: np.ndarray) -> np.ndarray:
    x = np.clip(t, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def session(rng: np.random.Generator, pose_s: float, hand_s: float, turn_s: float = 6.0, handled: bool = True,
            troubles: tuple[str, ...] = ()) -> tuple[np.ndarray, ...]:
    """Times, axes of the board (forward, left, up in east, north, up) and position."""
    ground = (about(0, rng.normal(0, 1.2)) @ about(1, rng.normal(0, 1.2)))[0]
    start = rng.uniform(0, 360)
    laid = rng.normal(0, 3.0 if "marks" in troubles else 0.3, 8)
    slopes = rng.normal(0, 0.7 if "uneven" in troubles else 0.0, (8, 2))
    total = 8 * pose_s + 7 * turn_s + hand_s
    t = np.arange(0.0, total + 1.0, 1.0 / RATE_HZ)
    yaw = np.full(len(t), start + laid[0])  # counterclockwise; a quarter turn to the right takes 90 off
    lift = np.zeros(len(t))
    bumps = np.tile(slopes[0], (len(t), 1))
    begin = pose_s
    hand = (0.0, 0.0)
    for k in range(1, 8):
        length = turn_s
        if k == 4:
            hand, length = (begin, begin + hand_s + turn_s), hand_s + turn_s
        else:
            lift += 0.15 * smooth((t - begin) / (0.3 * length)) * (1 - smooth((t - begin - 0.7 * length) / (0.3 * length)))
        yaw += (-90.0 + laid[k] - laid[k - 1]) * smooth((t - begin) / length)
        bumps += (slopes[k] - slopes[k - 1]) * smooth((t - begin) / length)[:, None]
        begin += length + pose_s
    # By hand: whole turns about the vertical while the board leans to every side.
    s = t - hand[0]
    held = smooth(s / 4.0) * smooth((hand[1] - t) / 4.0) * float(handled)
    laps = max(1, round(hand_s / 40.0))
    yaw += 360.0 * laps * smooth(s / (hand[1] - hand[0])) * float(handled)
    lean = held * (18.0 + 10.0 * np.sin(2 * math.pi * s / 23.0 + rng.uniform(0, 6)))
    side = 2 * math.pi * s / 9.0 + 1.5 * np.sin(2 * math.pi * s / 31.0)
    tilt = about(0, lean * np.cos(side)) @ about(1, lean * np.sin(side))
    axes = ground @ about(0, bumps[:, 0]) @ about(1, bumps[:, 1]) @ tilt @ about(2, yaw)
    place = np.stack([0.15 * held * np.sin(2 * math.pi * s / 7.0), 0.15 * held * np.cos(2 * math.pi * s / 8.0) - 0.15 * held,
                      lift + held * (1.0 + 0.1 * np.sin(2 * math.pi * s / 5.0))], 1)
    return t, axes, place


def tow_of(line: str) -> float:
    hour, minute, second = line.split()[4:7]
    return TOW + ((int(hour) * 3600 + int(minute) * 60 + float(second) - TOW + 43200) % 86400) - 43200


def spoil(obs: Path, sky: Path, k: int, troubles: tuple[str, ...], rng: np.random.Generator, noise: np.random.Generator, t: np.ndarray, axes: np.ndarray,
          place: np.ndarray, pose_s: float, hand_s: float, turn_s: float = 6.0) -> None:
    """Changes the measurements of antenna k; rng is the same for all antennas."""
    seen: dict[str, list] = {}
    for line in sky.read_text().splitlines()[1:]:
        row = line.split(",")
        seen.setdefault(row[SKY["satellite"]], []).append([float(row[SKY[name]]) for name in ("tow", "azimuth_deg", "elevation_deg")])
    tracks = {name: np.array(rows) for name, rows in seen.items()}
    facing, person, beside = rng.uniform(0, 2 * math.pi, 3)
    away = np.array([math.cos(facing), math.sin(facing), 0.0])  # from the wall to the board
    knocked = 4 * pose_s + 3 * turn_s + 0.5 * hand_s
    outages = np.cumsum(rng.uniform(8, 40, 200)) + knocked
    gone = 7 * pose_s + 6 * turn_s + hand_s - 0.5 * pose_s
    out, now, kept = [], 0.0, []

    def close() -> None:
        if out and out[-1].startswith(">"):
            if kept:
                out[-1] = f"{out[-1][:32]}{len(kept):3d}{out[-1][35:]}"
                out.extend(kept)
            else:
                out.pop()

    header = True
    for line in obs.read_text().splitlines():
        if header:
            out.append(line)
            header = "END OF HEADER" not in line
            continue
        if line.startswith(">"):
            close()
            kept, now = [], tow_of(line) - TOW
            i = min(int(round(now * RATE_HZ)), len(t) - 1)
            out.append(line)
            continue
        if "cable" in troubles and k == 1 and (now > gone or any(a < now < a + 3.0 for a in outages)):
            continue
        values = [float(line[3 + 16 * n:17 + 16 * n]) for n in range(4)]
        track = tracks.get(line[:3])
        if track is not None:
            a, e = (math.radians(np.interp(now + TOW, track[:, 0], track[:, n])) for n in (1, 2))
            to = np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), math.sin(e)])
            spot = place[i] + axes[i] @ np.array(CORNERS[k])
            if "wall" in troubles:
                gap, across = 3.0 + spot @ away, to @ away  # to the wall; across < 0: the satellite is behind it
                if across < 0 and spot[2] + gap / -across * to[2] < 4.0:
                    continue
                if across > 0 and spot[2] + gap / across * to[2] < 4.0:
                    echo = 10 ** (-9.0 / 20) * np.exp(-2j * math.pi * 2 * gap * across / WAVE)
                    values[1] -= np.angle(1 + echo) / (2 * math.pi)
                    values[0] += 0.3 * echo.real
                    values[3] += 20 * math.log10(abs(1 + echo))
            if "person" in troubles:
                far = (math.degrees(a - person) + 180 + 15 * math.sin(now / 11.0 + beside)) % 360 - 180
                if abs(far) < 30 and e < math.radians(50):
                    values[3] -= 9.0
                    values[1] += noise.normal(0, 0.01) + 0.05 * math.sin(now / 1.7 + 9.0 * a + k)
            if "loose" in troubles and k == 1 and now > knocked:
                nearer = (axes[i] @ np.array([0.012, -0.004, 0.006])) @ to
                values[0] -= nearer
                values[1] -= nearer / WAVE
        if values[3] < 20:
            continue
        kept.append(line[:3] + "".join(f"{v:14.3f}  " for v in values))
    close()
    obs.write_text("\n".join(out) + "\n")


SKY: dict[str, int] = {}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--pose-seconds", type=float, default=60.0)
    parser.add_argument("--hand-seconds", type=float, default=180.0)
    parser.add_argument("--interval", type=float, default=0.2, help="between measurements (s)")
    parser.add_argument("--antennas", type=int, choices=(3, 4), default=4)
    parser.add_argument("--clean", action="store_true", help="nothing on the board reflects")
    parser.add_argument("--not-handled", action="store_true", help="the board is never tilted")
    parser.add_argument("--ubx", action="store_true", help="u-blox data, with clocks some milliseconds apart")
    parser.add_argument("--trouble", choices=TROUBLES, action="append", default=[])
    parser.add_argument("--board", type=int, help="seed of the board and what reflects on it (default: that of the session)")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    t, axes, place = session(rng, args.pose_seconds, args.hand_seconds, handled=not args.not_handled, troubles=tuple(args.trouble))
    of_board = args.seed if args.board is None else args.board
    layout.write_navigation(args.out / "sky.nav", "gps+galileo")
    lat, lon = math.radians(35.6812), math.radians(139.7671)
    origin, world = flight.ecef(lat, lon, 60.0), flight.enu_axes(lat, lon)

    def receive(k: int) -> None:
        spot = random.Random(100 * of_board + k)
        way, leans = spot.uniform(0, 2 * math.pi), math.radians(25.0)
        normal = np.array([math.sin(leans) * math.cos(way), math.sin(leans) * math.sin(way), math.cos(leans)])  # of what reflects
        antenna = origin + (place + axes @ np.array(CORNERS[k])) @ world.T
        np.savetxt(args.out / f"motion{k + 1}.csv", np.hstack([t[:, None], antenna, (axes @ normal) @ world.T]), fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f")
        obs = args.out / f"ant{k + 1}.obs"
        reflector = [] if args.clean else ["--body-reflector", f"{spot.uniform(0.03, 0.10):.4f},{16 + spot.uniform(-2, 2):.1f}"]
        subprocess.run([*GNSS, "signal-sim", "--nav", str(args.out / "sky.nav"), "--motion", str(args.out / f"motion{k + 1}.csv"), "--gps-week", str(WEEK),
                        "--tow", str(TOW), "--duration", f"{t[-1] - 1:.1f}", "--elevation-mask-deg", "10", "--antenna-edge-loss", "6", *reflector,
                        "--seed", str(100 * args.seed + k), "--obs-interval", str(args.interval), "--obs-out", str(obs), "--quiet"], check=True)
        (args.out / f"motion{k + 1}.csv").unlink()
        if args.trouble:
            sky = args.out / f"sky{k + 1}.csv"
            subprocess.run([*GNSS, "visibility", "--obs", str(obs), "--nav", str(args.out / "sky.nav"), "--csv", str(sky), "--quiet"], check=True)
            SKY.update({name: i for i, name in enumerate(sky.open().readline().strip().split(","))})
            spoil(obs, sky, k, tuple(args.trouble), np.random.default_rng([args.seed, 5]), np.random.default_rng([args.seed, 6, k]), t, axes, place, args.pose_seconds, args.hand_seconds)
            sky.unlink()
        if args.ubx:
            subprocess.run([sys.executable, str(ROOT / "scripts" / "analysis" / "rinex_to_ubx.py"), "--obs", str(obs), "--nav", str(args.out / "sky.nav"),
                            "--out", str(obs.with_suffix(".ubx")), "--clock-ms", str((0, 3, -2, 6)[k])], check=True, stdout=subprocess.DEVNULL)
            obs.unlink()

    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(receive, range(args.antennas)))
    f, u, left = axes[:, :, 0], axes[:, :, 2], axes[:, :, 1]
    np.savetxt(args.out / "truth.csv", np.column_stack([TOW + t, np.degrees(np.arctan2(left[:, 2], u[:, 2])), np.degrees(np.arcsin(np.clip(f[:, 2], -1, 1))),
                                                        np.degrees(np.arctan2(f[:, 0], f[:, 1])) % 360]),
               fmt="%.4f,%.5f,%.5f,%.5f", comments="", header="tow,roll_deg,pitch_deg,heading_deg")
    (args.out / "session.json").write_text(json.dumps({"seed": args.seed, "clean": args.clean, "trouble": args.trouble, "places": CORNERS[:args.antennas], "seconds": float(t[-1] - 1)}) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
