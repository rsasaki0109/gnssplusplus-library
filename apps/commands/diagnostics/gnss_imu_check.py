#!/usr/bin/env python3
"""Does this IMU recording suit an attitude filter? Vibration, time stamps, units, and what running motors do to it.

    gnss imu-check --imu imu.csv                 # any recording that begins at rest, a flight for example
    gnss imu-check --imu tied.csv --tied         # the vehicle fixed to the ground while the motors ran up slowly

The CSV is that of `gnss multi-antenna --imu`: x forward, y left, z up, m/s^2 and deg/s.  Every point is judged good, care, bad or
unknown.  Unknown is an answer: a recording of a flight cannot tell real turns from those that vibration makes up, for example.
With --tied the vehicle did not move, so every slow turn in the data is an error.
The vibration is what is left in the recording: a filter in the IMU may have taken out the most of it.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

# web/js/imu_check.js is the browser twin: change both.
G = 9.80665
WINDOW_S = 0.5
HIGHPASS_HZ = 5.0  # as the vibration level of ArduPilot
CARE_MS2, BAD_MS2 = 30.0, 60.0  # its rule of thumb
LONGEST_GAP_S = 0.1  # gnss multi-antenna counts the attitude as lost after this
JITTER_CARE = 0.2  # of the time between samples
SHIFT_CARE, SHIFT_BAD = 0.5, 2.0  # deg/s
SLOW_ACCEL, SLOW_GYRO = (0.5, 2.0), (1.0, 4.0)  # m/s^2 and deg/s, care and bad; of means over WINDOW_S
SHAKES_MS2 = 5.0  # with less, no false turns say little
REST_S = 2.0
COLUMNS = {
    "time": ("gpstows", "gpstow", "gpssecondsofweek", "gpssecondsweek", "tow", "tows", "time", "times", "timestamp"),
    **{f"a{x}": (f"acc{x}ms2", f"acc{x}", f"accel{x}", f"acceleration{x}", f"a{x}") for x in "xyz"},
    **{f"w{x}": (f"angrate{x}degs", f"angrate{x}", f"angularrate{x}degs", f"angularrate{x}", f"gyro{x}degs", f"gyro{x}", f"gyr{x}", f"w{x}") for x in "xyz"},
}


def read_imu(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Times (s), specific force (m/s^2), rate (deg/s) as written."""
    with path.open(encoding="utf-8-sig") as file:
        names = [re.sub("[^a-z0-9]", "", name.lower()) for name in file.readline().split(",")]
        picked = []
        for what, candidates in COLUMNS.items():
            found = [names.index(c) for c in candidates if c in names]
            if not found:
                raise ValueError(f"no column for {what} (tried {', '.join(candidates)})")
            picked.append(found[0])
        try:
            data = np.loadtxt(file, delimiter=",", usecols=picked, ndmin=2)
        except ValueError as error:
            raise ValueError(f"cannot read the numbers: {error}") from error
    if len(data) < 100:
        raise ValueError("fewer than 100 samples")
    if not np.isfinite(data).all():
        raise ValueError("values that are not numbers")
    return data[:, 0], data[:, 1:4], data[:, 4:7]


def item(name: str, verdict: str, text: str, **values: float) -> dict:
    return {"name": name, "verdict": verdict, "text": text, "values": {k: round(float(v), 4) for k, v in values.items()}}


def worst(value: float, care: float, bad: float) -> str:
    return "bad" if value >= bad else "care" if value >= care else "good"


def check_times(time: np.ndarray) -> dict:
    steps = np.diff(time)
    step = float(np.median(steps[steps > 0])) if (steps > 0).any() else 0.0
    if step <= 0:
        return item("times", "bad", "the times do not increase")
    back, same, gaps = int((steps < 0).sum()), int((steps == 0).sum()), steps[steps > 1.5 * step]
    regular = steps[(steps > 0) & (steps <= 1.5 * step)]
    jitter = float(np.percentile(np.abs(regular - step), 95) / step) if len(regular) else 0.0
    longest = float(gaps.max()) if len(gaps) else step
    missing = int(np.round(gaps / step - 1).sum())
    text = [f"{1 / step:.0f} samples a second"]
    verdict = "good"
    if missing:
        text.append(f"{missing} missing in {len(gaps)} gaps, the longest {longest * 1e3:.0f} ms")
        verdict = "care"
    if same:
        text.append(f"{same} times twice")
        verdict = "care"
    if jitter > JITTER_CARE:
        text.append(f"the steps differ by up to {100 * jitter:.0f} %: are these the times of arrival, not of measuring?")
        verdict = "care"
    if back:
        text.append(f"{back} steps back in time")
    if longest >= LONGEST_GAP_S:
        text.append("after such a gap the attitude has to be found again")
    if back or longest >= LONGEST_GAP_S:
        verdict = "bad"
    return item("times", verdict, "; ".join(text), rate_hz=1 / step, missing=missing, gaps=len(gaps), longest_gap_s=longest, same=same, back=back, jitter=jitter)


def windows(time: np.ndarray, values: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Starts of windows of WINDOW_S (s since the first sample), their means, and what is faster than HIGHPASS_HZ (RMS per axis)."""
    n = max(2, round(WINDOW_S / step))
    smooth = max(1, round(1 / HIGHPASS_HZ / step))
    kernel = np.ones(smooth) / smooth
    slow = np.column_stack([np.convolve(np.pad(x, (smooth // 2, smooth - 1 - smooth // 2), "edge"), kernel, "valid") for x in values.T])
    count = len(values) // n
    fast = (values - slow)[: count * n].reshape(count, n, 3)
    return time[: count * n : n] - time[0], values[: count * n].reshape(count, n, 3).mean(1), np.sqrt((fast**2).mean(1))


def runs(flags: np.ndarray) -> list[tuple[int, int]]:
    edges = np.flatnonzero(np.diff(np.concatenate([[0], flags.astype(int), [0]])))
    return [(int(a), int(b)) for a, b in zip(edges[::2], edges[1::2])]


def find_motors(shake: np.ndarray, start: np.ndarray, motors: tuple[float, float] | None) -> tuple[slice, slice, slice] | None:
    """Windows at rest before, with motors, and at rest after (maybe empty)."""
    if motors:
        a, b = np.searchsorted(start, motors)
        before, after = slice(0, max(a - 1, 0)), slice(b + 1, len(start))
    else:
        floor = np.median(shake[: round(REST_S / WINDOW_S)])
        on = runs(shake > max(4 * floor, floor + 0.3))
        on = [r for r in on if r[1] - r[0] >= round(2 / WINDOW_S)]
        if not on:
            return None
        a, b = on[0][0], on[-1][1]
        before, after = slice(0, max(a - 1, 0)), slice(b + 1, len(start))
    return (before, slice(int(a), int(b)), after) if before.stop * WINDOW_S >= REST_S and b - a > 3 else None


def check_units(force: np.ndarray, rate: np.ndarray) -> dict:
    """Of the means of the windows at rest."""
    up = force.mean(0)
    size = float(np.linalg.norm(up))
    lean = float(np.degrees(np.arccos(np.clip(up[2] / max(size, 1e-9), -1, 1))))
    values = {"gravity_ms2": size, "lean_deg": lean, "gyro_dps": float(np.linalg.norm(rate.mean(0)))}
    if 0.9 < size < 1.1:
        return item("units and axes", "bad", "gravity reads 1: this is in g, m/s^2 are needed", **values)
    if abs(size - G) > 0.5:
        return item("units and axes", "bad", f"at rest the accelerometer reads {size:.2f} m/s^2, not 9.81: wrong units, or it was not at rest", **values)
    if lean > 150:
        return item("units and axes", "bad", "z points down, it has to point up", **values)
    if lean > 30:
        return item("units and axes", "bad", f"z leans by {lean:.0f} deg at the start: axes mixed up, or the vehicle was not level", **values)
    if values["gyro_dps"] > 5:
        return item("units and axes", "care", f"at rest the gyro reads {values['gyro_dps']:.1f} deg/s", **values)
    return item("units and axes", "good", f"gravity {size:.2f} m/s^2 upwards; rates have to be in deg/s, which rest cannot tell", **values)


def check_vibration(shake: np.ndarray, force: np.ndarray) -> dict:
    largest = shake.max(1)
    level, top = float(np.percentile(largest, 95)), float(largest.max())
    edge = np.abs(force).max(0)
    clipped = int(max((np.abs(force[:, k]) >= edge[k] * (1 - 1e-6)).sum() for k in range(3) if edge[k] > 15) if (edge > 15).any() else 0)
    verdict = worst(level, CARE_MS2, BAD_MS2)
    text = f"{level:.1f} m/s^2 in the strongest axis (95 % of the time below), {top:.1f} at most"
    if clipped >= 5:
        verdict, text = "bad", text + f"; {clipped} samples at the same largest value: beyond the range of the accelerometer"
    return item("vibration", verdict, text, level_ms2=level, largest_ms2=top, clipped=clipped)


def check_shift(rate: np.ndarray, force: np.ndarray, before: slice, on: slice, after: slice, tied: bool) -> dict:
    """How far the gyro moves from its rest."""
    zero = rate[before].mean(0)
    if not tied:
        return item("gyro with motors", "unknown", "a moving vehicle turns itself; record it tied down and add --tied")
    later = np.linalg.norm(rate[after].mean(0) - zero) if after.stop - after.start >= round(REST_S / WINDOW_S) else None
    rest = {} if later is None else {"after_dps": later}
    said = "" if later is None else f"; {later:.2f} deg/s off after the motors stopped"
    off = rate[on].mean(0) - zero
    size, seconds = float(np.linalg.norm(off)), (on.stop - on.start) * WINDOW_S
    a, b = force[before].mean(0), force[on].mean(0)
    leaned = float(np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1))))
    values = {"shift_dps": size, "leaned_deg": leaned, **rest}
    if seconds < 5:
        return item("gyro with motors", "unknown", f"the motors ran only {seconds:.0f} s" + said, **values)
    if leaned > 3 and leaned > 0.25 * float(np.hypot(off[0], off[1])) * seconds:
        return item("gyro with motors", "unknown", f"gravity moved by {leaned:.0f} deg: the vehicle was not tied down" + said, **values)
    return item("gyro with motors", worst(max(size, later or 0.0), SHIFT_CARE, SHIFT_BAD), f"{size:.2f} deg/s off while they run" + said, **values)


def check_slow(rate: np.ndarray, force: np.ndarray, shake: np.ndarray, before: slice, on: slice, tied: bool) -> dict:
    """Turns and pushes that a vehicle at rest cannot have: vibration the samples are too few for."""
    name = "vibration as slow turns"
    if not tied:
        return item(name, "unknown", "a flight cannot tell; tie the vehicle down, run the motors up slowly and add --tied")
    inner = slice(on.start + 1, on.stop - 1)  # a gyro that jumps when the motors start is the other point
    push, turn = (float(np.abs(x[inner] - np.median(x[inner], 0)).max()) for x in (force, rate))
    noise = [1.5 * float(np.abs(x[before] - np.median(x[before], 0)).max()) for x in (force, rate)]
    level = float(shake[on].max())
    values = {"push_ms2": push, "turn_dps": turn, "level_ms2": level}
    ranks = ["good", "care", "bad"]
    verdict = max(worst(push, *(max(x, noise[0]) for x in SLOW_ACCEL)), worst(turn, *(max(x, noise[1]) for x in SLOW_GYRO)), key=ranks.index)
    text = f"up to {push:.2f} m/s^2 and {turn:.2f} deg/s over half a second, though it stood still"
    if verdict == "good" and level < SHAKES_MS2:
        return item(name, "unknown", f"only {level:.1f} m/s^2 of vibration in the data: a good filter, or it hardly shook", **values)
    if verdict == "good":
        text += "; at the rotor speeds of this recording"
    else:
        text += ": set the IMU to give means, or a stronger filter"
    return item(name, verdict, text, **values)


def check(path: Path, tied: bool, motors: tuple[float, float] | None) -> list[dict]:
    time, force, rate = read_imu(path)
    found = [check_times(time)]
    step = 1 / found[0]["values"]["rate_hz"] if found[0]["values"] else 0.0
    if not step or step > 0.05:
        return found + [item("vibration", "unknown", "fewer than 20 samples a second with times")]
    order = np.argsort(time, kind="stable")
    time, force, rate = time[order], force[order], rate[order]
    start, mean_force, fast = windows(time, force, step)
    _, mean_rate, _ = windows(time, rate, step)
    first = slice(0, round(REST_S / WINDOW_S))
    if len(start) < 2 * first.stop:
        return found + [item("vibration", "unknown", "shorter than 4 s")]
    parts = find_motors(fast.max(1), start, motors)
    found.append(check_units(mean_force[first], mean_rate[first]))
    if found[-1]["values"]["gravity_ms2"] < 2:
        return found  # in g: no other number would mean anything
    found.append(check_vibration(fast[parts[1]] if parts else fast, force))
    if parts is None:
        why = "no rest of 2 s and then shaking found; if motors did run, --motors <from>,<to> gives the seconds"
        return found + [item("gyro with motors", "unknown", why), item("vibration as slow turns", "unknown", why)]
    before, on, after = parts
    return found + [check_shift(mean_rate, mean_force, before, on, after, tied), check_slow(mean_rate, mean_force, fast, before, on, tied)]


def main() -> int:
    parser = argparse.ArgumentParser(prog="gnss imu-check", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--imu", type=Path, required=True, help="CSV as for gnss multi-antenna")
    parser.add_argument("--tied", action="store_true", help="the vehicle was fixed to the ground all the time")
    parser.add_argument("--motors", help="<from>,<to>: when they ran, in seconds since the first sample (default: found by the vibration)")
    parser.add_argument("--json", type=Path, help="also write the result here")
    args = parser.parse_args()
    motors = None
    if args.motors:
        try:
            a, b = (float(x) for x in args.motors.split(","))
        except ValueError:
            parser.error("--motors is <from>,<to> in seconds")
        if not 0 <= a < b:
            parser.error("--motors: from has to come before to")
        motors = (a, b)
    try:
        found = check(args.imu, args.tied, motors)
    except (OSError, ValueError) as error:
        print(f"Error: {args.imu}: {error}", file=sys.stderr)
        return 2
    for x in found:
        print(f"{x['verdict']:8}{x['name'] + ':':26}{x['text']}")
    if args.json:
        args.json.write_text(json.dumps({"imu": str(args.imu), "tied": args.tied, "items": found}, indent=2) + "\n")
    return 1 if any(x["verdict"] == "bad" for x in found) else 0


if __name__ == "__main__":
    raise SystemExit(main())
