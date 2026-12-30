#!/usr/bin/env python3
"""How the attitude of `gnss multi-antenna-live` gets worse as antennas and the IMU go silent in flight.

Many simulated flights (simulate_drone_flight.py) with four antennas on a 0.4 m frame, one receiver per antenna
(`gnss signal-sim --obs-out`), sent as RTCM. Every flight is flown alike until LOSS_S, then

    4, 3, 2, 1 antennas  that many go on, with the IMU, to the end (2: across the frame)
    antennas only        four antennas, no IMU at all
    IMU alone            no antenna for DARK_S, then all again
    IMU gap              2 antennas or 1 go on, the IMU is silent for BLIND_S
    nothing              neither antennas nor IMU for BLIND_S; the antennas come back first, the IMU a second later

    study_antenna_loss.py --bin build/apps --nav nav.rnx --work /dev/shm/loss --seeds 201-240 --out loss.json
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from compare_drone_attitude import difference, receive
from replay_rtcm_streams import read_epochs

HERE = Path(__file__).resolve().parent
SECONDS, LOSS_S, DARK_S, BLIND_S = 120.0, 30.0, 60.0, 3.0
RATE = 10  # rows a second
FLIGHTS = {"calm": 1.0, "aggressive": 2.0}  # --agility: tilts to about 30 and 55 deg
# deg/s and m/s^2 after one second, growing with the square root of time
IMUS = {"constant bias": (0.0, 0.0), "drifting bias": (0.01, 0.002)}
FOREVER = (LOSS_S, 1e9)
# spans (s after the start) without data for each antenna, then for the IMU
CASES = {
    "4 antennas": [None, None, None, None, None],
    "3 antennas": [None, None, None, FOREVER, None],
    "2 antennas": [None, FOREVER, None, FOREVER, None],
    "1 antenna": [None, FOREVER, FOREVER, FOREVER, None],
    "antennas only": [None, None, None, None, (-1e9, 1e9)],
    "IMU alone": [(LOSS_S, LOSS_S + DARK_S)] * 4 + [None],
    "IMU gap, 2 antennas": [None, FOREVER, None, FOREVER, (LOSS_S, LOSS_S + BLIND_S)],
    "IMU gap, 1 antenna": [None, FOREVER, FOREVER, FOREVER, (LOSS_S, LOSS_S + BLIND_S)],
    "nothing": [(LOSS_S, LOSS_S + BLIND_S)] * 4 + [(LOSS_S, LOSS_S + BLIND_S + 1.0)],
}
MOMENTS = (1, 5, 10, 20, 30, 60)  # s on the IMU alone


def silent(span, since: float) -> bool:
    return span is not None and span[0] <= since < span[1]


def fly(job) -> dict:
    kind, bias, seed, args = job
    gyro, accel = IMUS[bias]
    out = args.work / f"{kind}_{bias.split()[0]}_{seed}"
    run = lambda *cmd, **more: subprocess.run([str(c) for c in cmd], check=True, stdout=subprocess.DEVNULL, **more)
    run(sys.executable, HERE / "simulate_drone_flight.py", "--out", out, "--seconds", SECONDS, "--agility", FLIGHTS[kind],
        "--seed", seed, "--gyro-bias-walk", gyro, "--accel-bias-walk", accel)
    info = json.loads((out / "flight.json").read_text())
    truth = np.genfromtxt(out / "truth.csv", delimiter=",", names=True)
    first = truth["tow"][0]
    epochs = []
    for k in range(4):
        obs = receive(args, out, info, k, seed, 16, 10)
        run(args.bin / "gnss_rtcm_encode", "--obs", obs, "--nav", args.nav, "--out", out / f"{k}.rtcm", "--index", out / f"{k}.idx")
        epochs.append([(t % 604800.0 - first, data) for t, data in read_epochs(out / f"{k}.rtcm")])
    names, *lines = (out / "imu.csv").read_text().splitlines(keepends=True)
    imu = [(float(line.split(",", 1)[0]) - first, line) for line in lines]
    row = {"flight": kind, "imu": bias, "seed": seed, "max_tilt_deg": info["max_tilt_deg"]}
    for case, spans in CASES.items():
        if case == "antennas only" and bias != "constant bias":
            continue
        command = [args.bin / "gnss_multi_antenna_live", "--nav", args.nav, "--quiet", "--out", "a.csv"]
        for k, place in enumerate(info["antennas_m"]):
            (out / f"{k}.cut").write_bytes(b"".join(data for since, data in epochs[k] if not silent(spans[k], since)))
            command += ["--obs", f"{k}.cut", "--antenna", ",".join(map(str, place))]
        if case != "antennas only":
            (out / "cut.csv").write_text(names + "".join(line for since, line in imu if not silent(spans[4], since)))
            command += ["--imu", "cut.csv", "--rate", RATE]
        run(*command, cwd=out)  # names without a path: under /dev, where --work may be, they would be serial ports
        rows = np.atleast_1d(np.genfromtxt(out / "a.csv", delimiter=",", names=True))
        angle, tilt, heading = difference(rows, truth)
        row[case] = {"since": np.round(rows["tow"] - first, 3).tolist(), "angle": np.round(angle, 3).tolist(),
                     "tilt": np.round(tilt, 3).tolist(), "heading": np.round(heading, 3).tolist()}
    if not args.keep:
        shutil.rmtree(out)
    return row


def pick(row: dict, case: str, begin: float, end: float, what: str = "angle") -> np.ndarray:
    since, value = np.asarray(row[case]["since"]), np.asarray(row[case][what])
    return value[(since >= begin - 1e-6) & (since < end - 1e-6)]


def interval(flights: list[np.ndarray], seed: int = 0) -> tuple[float, float]:
    """95 % interval of the pooled 95th percentile, drawing whole flights: epochs of one flight are not independent."""
    rng = np.random.default_rng(seed)
    draws = [np.percentile(np.concatenate([flights[i] for i in rng.integers(0, len(flights), len(flights))]), 95) for _ in range(500)]
    return float(np.percentile(draws, 2.5)), float(np.percentile(draws, 97.5))


def report(rows: list[dict]) -> str:
    text = []
    groups = [(kind, bias) for kind in FLIGHTS for bias in IMUS]
    begin, end = LOSS_S + 5.0, SECONDS - 0.5
    text += [f"From {begin:g} s to {end:g} s after the start, antennas lost at {LOSS_S:g} s:", "",
             "| Flights | IMU | Goes on with | Rows | Angle p50 | Angle p95 (95 % interval) | Tilt p95 | Heading p95 | Worst flight's p95 | Off by > 10° |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for kind, bias in groups:
        mine = [r for r in rows if (r["flight"], r["imu"]) == (kind, bias)]
        for case in ("4 antennas", "3 antennas", "2 antennas", "1 antenna", "antennas only"):
            if not mine or case not in mine[0]:
                continue
            flights = [pick(r, case, begin, end) for r in mine]
            every = np.concatenate(flights)
            low, high = interval([f for f in flights if len(f)])
            text.append(f"| {kind} ({len(mine)}) | {'–' if case == 'antennas only' else bias} | {case} | {100 * len(every) / (len(mine) * (end - begin) * RATE):.1f} % | {np.median(every):.2f}° | "
                        f"{np.percentile(every, 95):.2f}° ({low:.2f}–{high:.2f}) | "
                        + " | ".join(f"{np.percentile(np.concatenate([pick(r, case, begin, end, w) for r in mine]), 95):.2f}°" for w in ("tilt", "heading"))
                        + f" | {max(np.percentile(f, 95) for f in flights if len(f)):.2f}° | {int((every > 10).sum())} |")
    text += ["", "On the IMU alone, error at that moment over the flights, p50 / p95 / largest:", "",
             "| Flights | IMU | " + " | ".join(f"{m} s" for m in MOMENTS) + " | 5 s after the return |", "|---" * (len(MOMENTS) + 3) + "|"]
    for kind, bias in groups:
        mine = [r for r in rows if (r["flight"], r["imu"]) == (kind, bias)]
        if not mine:
            continue
        cells = []
        for moment in (*MOMENTS, DARK_S + 5.0):
            at = LOSS_S + moment - (0.1 if moment == DARK_S else 0.0)
            v = np.concatenate([pick(r, "IMU alone", at - 0.05, at + 0.05)[:1] for r in mine])
            cells.append(f"{np.median(v):.2f} / {np.percentile(v, 95):.2f} / {v.max():.2f}°" + ("" if len(v) == len(mine) else f" ({len(v)} flights)"))
        text.append(f"| {kind} ({len(mine)}) | {bias} | " + " | ".join(cells) + " |")
    text += ["", f"After a gap in the IMU of {BLIND_S:g} s:", "",
             "| Flights | IMU | Antennas | Attitude back after, p50 / largest | Rows in the 10 s after | Angle p95 / largest in the 10 s after | Flights off by > 10° then | p95 from 10 s after |",
             "|---" * 8 + "|"]
    back = LOSS_S + BLIND_S
    names = {"nothing": "4, silent as well", "IMU gap, 2 antennas": "2", "IMU gap, 1 antenna": "1"}
    for kind, bias in groups:
        mine = [r for r in rows if (r["flight"], r["imu"]) == (kind, bias)]
        for case, name in names.items() if mine else ():
            waits = [min((s for s in r[case]["since"] if s >= back - 1e-6), default=np.inf) - back for r in mine]
            after = [pick(r, case, back, back + 10) for r in mine]
            early, late = np.concatenate(after), np.concatenate([pick(r, case, back + 10, end) for r in mine])
            text.append(f"| {kind} ({len(mine)}) | {bias} | {name} | {np.median(waits):.1f} / {max(waits):.1f} s | {len(early) / (RATE * 10 * len(mine)):.0%} | "
                        + (f"{np.percentile(early, 95):.2f} / {early.max():.2f}°" if len(early) else "–")
                        + f" | {sum(bool((a > 10).any()) for a in after)} | " + (f"{np.percentile(late, 95):.2f}° |" if len(late) else "– |"))
    return "\n".join(text)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", type=Path, required=True, help="directory of the native programs")
    ap.add_argument("--nav", type=Path, required=True)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--seeds", default="201-240", help="first-last")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", type=Path, help="JSON with the error of every row")
    ap.add_argument("--keep", action="store_true", help="keep the flights (20 MB each)")
    args = ap.parse_args()
    args.bin, args.nav, args.work = args.bin.resolve(), args.nav.resolve(), args.work.resolve()
    first, last = map(int, args.seeds.split("-"))
    args.work.mkdir(parents=True, exist_ok=True)
    jobs = [(kind, bias, seed, args) for seed in range(first, last + 1) for kind in FLIGHTS for bias in IMUS]
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(fly, jobs))
    if args.out:
        args.out.write_text(json.dumps(rows, separators=(",", ":")))
    print(report(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
