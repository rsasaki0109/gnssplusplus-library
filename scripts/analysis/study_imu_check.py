#!/usr/bin/env python3
"""Does `gnss imu-check --tied` judge an IMU right? Simulated drones, tied down, whose motors run up slowly.

    python3 scripts/analysis/study_imu_check.py --vehicles 12
    python3 scripts/analysis/study_imu_check.py --first 6 --write tests/fixtures/imu_check    # the recordings of web/imu.html

10 s without motors, 40 s in which the rotors go from 25 to 120 turns a second, 10 s without. The vibration is that of study_vibration.py,
which moves like a drone in the air and not like one on a rope, and has the given strength at 85 turns a second; what shifts the gyro comes on top.
Prints how often each verdict was given on "vibration as slow turns" and "gyro with motors", and the median of the false pushes and turns.
"""

import argparse
import sys
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).resolve().parent), str(ROOT / "apps" / "commands" / "diagnostics")]
import gnss_imu_check as check  # noqa: E402
import study_vibration as vibration  # noqa: E402

RATE, SECONDS, ON = 200, 60, (10, 50)
HEADER = "GPS TOW (s),GPS Week,Acc X (m/s^2),Acc Y (m/s^2),Acc Z (m/s^2),Ang Rate X (deg/s),Ang Rate Y (deg/s),Ang Rate Z (deg/s)"
CASES = [(what, level, 0.0) for what in ("moments", "means", "99 Hz", "64 Hz", "47 Hz", "23 Hz") for level in (5, 15, 30, 60)]
CASES += [("means", 15, shift) for shift in (0.3, 1.0, 3.0)]


def fly(vehicle: int, top: float, keep: Path | None = None) -> list[tuple]:
    """With keep, write the 15 m/s^2 flights with moments and means there, shorter, instead of judging all."""
    rng = np.random.default_rng([vehicle, 31])
    seconds, on = (48, (4, 44)) if keep else (SECONDS, ON)
    n = RATE * seconds
    when = np.arange(n) / RATE
    spin = np.where((when >= on[0]) & (when < on[1]), np.interp(when, on, (25.0, top)), 0.0)
    shaking = vibration.Shaking(np.outer((spin / vibration.HOVER_HZ) ** 2, np.ones(4)), rng, vibration.HOVER_HZ)
    near = min(vibration.HOVER_HZ, top - 5)
    one = (near / vibration.HOVER_HZ) ** 2 / shaking.accel[np.repeat(np.abs(spin - near) < 5, vibration.FINE)].std(0).max()
    for x in (shaking.accel, shaking.turn, shaking.rate, shaking.shift):
        x *= one
    accel = rng.normal(0, 0.03 * RATE**0.5, (n, 3)) + rng.normal(0, 0.05, 3) + [0, 0, 9.80665]
    gyro = rng.normal(0, 0.003 * RATE**0.5, (n, 3)) + np.radians(rng.normal(0, 0.3, 3))
    way = rng.normal(size=3)
    way /= np.linalg.norm(way)
    out = []
    with tempfile.TemporaryDirectory() as tmp:
        for what, level, shift in [("moments", 15, 0.0), ("means", 15, 0.0)] if keep else CASES:
            more = shaking.feel(accel, gyro, level, what == "means") if what in ("moments", "means") else shaking.filtered(accel, gyro, level, float(what.split()[0]))
            rate = np.degrees(gyro + more[1]) + np.outer(spin > 0, shift * way)
            path = keep / f"{what}.csv" if keep else Path(tmp) / "imu.csv"
            np.savetxt(path, np.column_stack([100000 + when, np.full(n, 2400), accel + more[0], rate]), fmt="%.3f,%d" + ",%.3f" * 6 if keep else "%.4f,%d" + ",%.6f" * 6, header=HEADER, comments="")
            items = {x["name"]: x for x in check.check(path, True, None)}
            out.append(((what, level, shift), items["vibration as slow turns"], items["gyro with motors"], items["vibration"]))
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--vehicles", type=int, default=12)
    parser.add_argument("--first", type=int, default=1)
    parser.add_argument("--top", type=float, default=120.0, help="turns of the rotors per second at the end")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--write", type=Path, metavar="FOLDER", help="only write moments.csv and means.csv of vehicle --first")
    args = parser.parse_args()
    if args.write:
        args.write.mkdir(parents=True, exist_ok=True)
        fly(args.first, args.top, args.write)
        return
    with ProcessPoolExecutor(args.jobs) as pool:
        flights = list(pool.map(fly, range(args.first, args.first + args.vehicles), [args.top] * args.vehicles))

    def count(items: list[dict]) -> str:
        votes = Counter(x["verdict"] for x in items)
        return " ".join(f"{votes[v]:3d}" for v in ("good", "care", "bad", "unknown"))

    print(f"{'':28}slow: good care bad unknown   m/s^2  deg/s   gyro: good care bad unknown   in the data")
    for k, (what, level, shift) in enumerate(CASES):
        slow, gyro, all_ = ([flight[k][j] for flight in flights] for j in (1, 2, 3))
        middle = [np.median([x["values"].get(v, np.nan) for x in slow]) for v in ("push_ms2", "turn_dps")]
        print(f"{what:8} {level:3} m/s^2 {shift or '':4}      {count(slow)}   {middle[0]:10.2f} {middle[1]:6.2f}   {count(gyro)}   {np.median([x['values']['level_ms2'] for x in all_]):8.1f}")


if __name__ == "__main__":
    main()
