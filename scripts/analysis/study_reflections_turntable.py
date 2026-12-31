#!/usr/bin/env python3
"""Does `gnss multi-antenna --reflections drop` harm on a real recording without buildings?

The recording is that of Kapralov and Kozlov (docs/multi_antenna_attitude.md), cut to 1 Hz with
  cut_turntable_sample.py --obs A1.obs ... A5.obs --nav brdc.rnx --start 328870 --end 337560 --step 1 --output DIR
It has no IMU, so one is SIMULATED here from the attitude that the five antennas give: at rest during each standstill, turning as computed in between.
"follow" tilts as the antennas say, "level" keeps the same tilt throughout, which contradicts what the reflections do to each standstill.
Prints the whole recording and 86 starts of 90 s for several groups of antennas.  The errors are against the same recording: no truth is known.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import tempfile
from multiprocessing import Pool
from pathlib import Path

import numpy as np

PLACES = [(0, 0, 0), (0.8754, 0, 0.004), (0.8777, -0.315, 0.0023), (0.0007, -0.315, 0.0063), (0.2892, -0.157, 0.0985)]
GROUPS = {"all five": (1, 2, 3, 4, 5), "A1 A2 A3 A4": (1, 2, 3, 4), "A1 A2 A5": (1, 2, 5), "A1 A2": (1, 2)}
GNSS = [sys.executable, str(Path(__file__).resolve().parents[2] / "apps" / "gnss.py")]
WEEK, FIRST, LAST, STEP = 2273, 328870, 337560, 0.02
STARTS = range(FIRST + 2, 337460, 100)


def solve(folder: Path, nav: Path, group: str, imu: Path | None, drop: bool, out: Path) -> tuple[np.ndarray, int]:
    given = [x for i in GROUPS[group] for x in ("--obs", str(folder / f"ant{i}.obs"), "--antenna", ",".join(map(str, PLACES[i - 1])))]
    more = (["--imu", str(imu)] if imu else []) + (["--reflections", "drop", "--reflections-out", f"{out}.left"] if drop else [])
    subprocess.run([*GNSS, "multi-antenna", "--nav", str(nav), *given, *more, "--out", str(out), "--quiet"], check=True)
    left = len(Path(f"{out}.left").read_text().splitlines()) - 1 if drop else 0
    return np.atleast_1d(np.genfromtxt(out, delimiter=",", names=True)), left


def median(v: np.ndarray, n: int) -> np.ndarray:
    return np.median(np.lib.stride_tricks.sliding_window_view(np.pad(v, n // 2, mode="edge"), n), axis=1)


def smooth(v: np.ndarray, seconds: float) -> np.ndarray:
    n = int(4 * seconds / STEP)
    kernel = np.exp(-0.5 * (np.arange(-n, n + 1) * STEP / seconds) ** 2)
    return np.convolve(np.pad(v, n, mode="edge"), kernel / kernel.sum(), "valid")


def standstills(r: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """First and last second, roll, pitch and heading of each; and the heading of every second."""
    t = np.arange(FIRST, LAST + 1.0)
    h = np.interp(t, r["tow"], np.degrees(np.unwrap(np.radians(r["heading_deg"]))))
    m = np.pad(median(h, 9), 5, mode="edge")
    rest = np.abs(m[10:] - m[:-10]) <= 2.0
    edges = np.flatnonzero(np.diff(np.concatenate([[0], rest.astype(int), [0]])))
    out = []
    for a, b in edges.reshape(-1, 2):
        if b - a > 41:
            a, b = a + 4, b - 5
            k = (r["tow"] >= t[a]) & (r["tow"] <= t[b])
            out.append([t[a], t[b], np.median(r["roll_deg"][k]), np.median(r["pitch_deg"][k]), np.median(h[a:b + 1])])
    return np.array(out), t, h


def write_imu(path: Path, t: np.ndarray, roll: np.ndarray, pitch: np.ndarray, heading: np.ndarray) -> None:
    r, p, y = map(np.radians, (roll, pitch, heading))
    f = np.stack([np.sin(y) * np.cos(p), np.cos(y) * np.cos(p), np.sin(p)], 1)
    level = np.stack([-np.cos(y), np.sin(y), 0 * y], 1)
    left = level * np.cos(r)[:, None] + np.cross(f, level) * np.sin(r)[:, None]
    axes = np.stack([f, left, np.cross(f, left)], 2)
    d = np.einsum("nji,njk->nik", axes[:-1], axes[1:]) / STEP
    w = np.zeros((len(t), 3))
    w[:-1] = np.stack([d[:, 2, 1] - d[:, 1, 2], d[:, 0, 2] - d[:, 2, 0], d[:, 1, 0] - d[:, 0, 1]], 1) / 2
    place = -np.einsum("nij,j->ni", axes, np.array([0.44, -0.157, 0.0]))  # turns about the middle of the board
    force = np.gradient(np.gradient(place, STEP, axis=0), STEP, axis=0) + np.array([0, 0, 9.80665])
    rng = np.random.default_rng(5)
    gyro = np.degrees(w) + rng.normal(0, 0.5, 3) + rng.normal(0, 0.2, w.shape)
    accel = np.einsum("nji,nj->ni", axes, force) + rng.normal(0, 0.05, 3) + rng.normal(0, 0.2, w.shape)
    np.savetxt(path, np.column_stack([t, np.full(len(t), WEEK), accel, gyro]), fmt="%.4f,%d" + ",%.6f" * 6, comments="",
               header="GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)")


def cut(data: Path, work: Path) -> None:
    for i in range(1, 6):
        head, mark, body = (data / f"ant{i}.obs").read_text().partition("END OF HEADER")
        epochs = [">" + x for x in body.lstrip().split(">")[1:]]
        tow = [3 * 86400 + 3600 * int(f[4]) + 60 * int(f[5]) + float(f[6]) for f in (e.split("\n")[0].split() for e in epochs)]
        for a in STARTS:
            (work / str(a)).mkdir(exist_ok=True)
            (work / str(a) / f"ant{i}.obs").write_text(head + mark + "\n" + "".join(e for e, x in zip(epochs, tow) if a <= x < a + 90))
    for name in ("follow", "level"):
        lines = (work / f"{name}.csv").read_text().splitlines()
        for a in STARTS:
            k = 1 + round((a - FIRST) / STEP)
            (work / str(a) / f"{name}.csv").write_text("\n".join(lines[:1] + lines[k:k + round(90 / STEP)]) + "\n")


def judge(job: tuple) -> dict | None:
    folder, nav, group, imu, drop, out, stand, t, h = job
    r, left = solve(folder, nav, group, imu, drop, out)
    if r.dtype.names is None or not r.size:
        return None
    at = r["tow"]
    knots = stand[:, :2].ravel()
    e = np.stack([r["roll_deg"] - np.interp(at, knots, np.repeat(stand[:, 2], 2)), r["pitch_deg"] - np.interp(at, knots, np.repeat(stand[:, 3], 2)),
                  (r["heading_deg"] - np.interp(at, t, h) + 180) % 360 - 180])
    rest = np.any((at[:, None] >= stand[:, 0]) & (at[:, None] <= stand[:, 1]), 1)
    off = np.linalg.norm(e, axis=0)
    return {"n": len(r), "first": at[0], "p95": [np.percentile(abs(x[rest]), 95) if rest.any() else math.nan for x in e], "over": int(np.sum(off[rest] > 10)),
            "heading": np.abs(e[2]).max(), "wrong": bool(np.any(off[rest] > 10) or np.abs(e[2]).max() > 10), "left": left, "satellites": r["satellites"].mean()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--data", type=Path, required=True, help="output of cut_turntable_sample.py")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    nav = args.data / "igs.nav"
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        r, _ = solve(args.data, nav, "all five", None, False, work / "all.csv")
        stand, seconds, h = standstills(r)
        t = np.arange(FIRST, LAST, STEP)
        still = h.copy()
        for a, b, _, _, y in stand:
            still[(seconds >= a - 2) & (seconds <= b + 2)] = y
        heading = smooth(np.interp(t, seconds, still), 0.8)
        knots = stand[:, :2].ravel()
        write_imu(work / "follow.csv", t, *(smooth(np.interp(t, knots, np.repeat(stand[:, k], 2)), 1.0) for k in (2, 3)), heading)
        write_imu(work / "level.csv", t, *(np.full(len(t), np.median(stand[:, k])) for k in (2, 3)), heading)
        cut(args.data, work)
        cases = [(g, i, d) for g in GROUPS for i in ("follow", "level") for d in (False, True)]
        jobs = [(args.data, nav, g, work / f"{i}.csv", d, work / f"{g}_{i}_{d}.csv", stand, t, heading) for g, i, d in cases]
        jobs += [(work / str(a), nav, g, work / str(a) / f"{i}.csv", d, work / str(a) / f"{g}_{i}_{d}.csv", stand, t, heading) for g, i, d in cases for a in STARTS]
        with Pool(args.jobs) as pool:
            done = pool.map(judge, jobs, chunksize=1)
    for k, (g, i, d) in enumerate(cases):
        x = done[k]
        starts = done[len(cases) + k * len(STARTS):len(cases) + (k + 1) * len(STARTS)]
        first = [s["first"] - a for s, a in zip(starts, STARTS) if s]
        print(f"{g:12} {i:7}{'drop' if d else 'keep'}  given {100 * x['n'] / (LAST - FIRST + 1):5.1f} %, 95 % {x['p95'][0]:.1f}/{x['p95'][1]:.1f}/{x['p95'][2]:.1f} deg, over 10 deg {x['over']}, "
              f"heading at most {x['heading']:.1f} deg off, left out {x['left'] / x['n']:.2f} of {x['satellites']:.1f}; "
              f"starts: {len(first)} of {len(STARTS)}, after {np.median(first):.0f} s (median), {max(first):.0f} s at most, wrong {sum(s['wrong'] for s in starts if s)}")


if __name__ == "__main__":
    main()
