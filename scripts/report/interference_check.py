#!/usr/bin/env python3
"""Look for signs of jamming or false signals in a receiver log.

Works on the raw observations alone: RINEX 3 or 4 with Doppler and C/N0, or the
text log of Google's GnssLogger app. No SDR and no reference are needed. Every
second is tested for

  ranges   the pseudoranges of many satellites stop agreeing with their own
           Doppler. Buildings bend single ranges by metres; a disturbed
           receiver loses many at once by tens of metres and more.
  noise    C/N0 falls by a similar amount on every satellite, the strong ones
           included. Buildings and tunnels take satellites away unevenly.
  copies   a tracked satellite's pseudorange steps by kilometres to another
           place in the code: the receiver changed to another copy of that
           signal. Steps near a whole number of milliseconds do not count, a
           weak genuine signal causes those too.
  clock    all pseudoranges step together by 10 ms or more.
  motion   the solved position moves further than the wheels turned
           (needs --pos and --imu).

Phones measure too coarsely for `ranges`, `copies` and `clock`. For them (a
GnssLogger file, or RINEX written by it) one sign replaces the three:

  takeover the ranges of five or more satellites jump by over 200 m within
           15 s, and the signals are 8 dB or more stronger afterwards.

Suspicious seconds close together make an episode:

  false_signals  `copies`, `clock`, `motion` or `takeover` in it
  interference   otherwise, with `ranges` in it
  weak_signals   `noise` alone. Weak jamming looks like this, but so does a
                 stop below a deck or between high buildings.

These are suspicions, not findings: a log cannot say who sent what. A quiet
result does not prove that nothing happened either.

    interference_check.py --rover-obs gnss_log.txt
    interference_check.py --rover-obs rover.obs [--pos track.pos --imu imu.csv] \\
        --out interference.json
"""

import argparse
import bisect
import csv
import json
import math
import re
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import numpy as np

C = 299792458.0
MS = C * 1e-3
WAVELENGTH = {"G": C / 1575.42e6, "J": C / 1575.42e6, "E": C / 1575.42e6, "C": C / 1561.098e6}
BAND1, BAND2 = {"G": "1", "J": "1", "E": "1", "C": "2", "R": "1"}, "2"

MIN_SATS = 5
RANGE_M, RANGE_SHARE = 10.0, 0.3     # this share of the satellites is off by more
COPY_M = 3000.0                      # away from every whole millisecond
CLOCK_MS = 10                        # receivers steer their clock in 1 ms steps
DROP_DB, DROP_SPREAD_DB = 6.0, 4.0   # 20th percentile of the drops; interquartile range
REFERENCE_S, REFERENCE_PCT = 900, 80
WINDOW_S, MIN_RANGE_S = 10, 3
NOISE_WINDOW_S, MIN_NOISE_S = 30, 20  # longer than passing under a bridge
MERGE_S = 30
COPY_SATS, COPY_S = 3, 5             # satellites and seconds with `copies` in an episode
PHONE_GAP_S, PHONE_JUMP_M, PHONE_WINDOW_S, PHONE_SATS = 10, 200.0, 15, 5
PHONE_RISE_DB, PHONE_BEFORE_S, PHONE_AFTER_S, PHONE_LEVEL_S = 8.0, 30, 60, 5
WEEK_NS = 604800 * 10**9
ANDROID_SYSTEM = {"1": "G", "3": "R", "4": "J", "5": "C", "6": "E"}
ANDROID_BAND_HZ = {"G": 1575.42e6, "J": 1575.42e6, "E": 1575.42e6, "C": 1561.098e6, "R": 1602e6}
MOTION_WINDOWS_S, MOTION_MARGIN_M, MOTION_MIN_S = (10, 60), 50.0, 5


def read_rinex(path):
    """{GPS TOW: {satellite: (code, Doppler, C/N0, second band's C/N0)}}"""
    types, columns, out, now, system = defaultdict(list), None, {}, None, None
    with open(path, errors="replace") as handle:
        for line in handle:
            if columns is None:
                if "SYS / # / OBS TYPES" in line:
                    system = line[0] if line[0] != " " else system
                    types[system] += line[7:60].split()
                elif "END OF HEADER" in line:
                    columns = {s: pick_columns(s, t) for s, t in types.items() if s in BAND1}
            elif line[0] == ">":
                f = line[1:].split()
                d = datetime(*map(int, f[:5]))
                now = None
                if int(f[6]) <= 1:  # an observation epoch, not an event record
                    tow = (d.weekday() + 1) % 7 * 86400 + d.hour * 3600 + d.minute * 60 + float(f[5])
                    now = out.setdefault(round(tow, 3), {})
            elif now is not None and line[0] in columns:
                now[line[:3].replace(" ", "0")] = tuple(field(line, i) for i in columns[line[0]])
    return out


def read_gnss_logger(path):
    """The same table from the Raw rows of an Android GnssLogger text log.

    The clock is counted from the first full bias, so that it runs on when the
    phone corrects its time; a clock discontinuity starts a new count."""
    names, out, bias, count = None, {}, None, None
    with open(path, errors="replace") as handle:
        for line in handle:
            if names is None and line.startswith("#") and "Raw,utcTimeMillis" in line.replace(" ", ""):
                names = line[line.index("Raw"):].replace(" ", "").strip().split(",")
            if names is None or not line.startswith("Raw,"):
                continue
            r = dict(zip(names, line.rstrip("\n").split(",")))
            try:
                system, state = ANDROID_SYSTEM.get(r["ConstellationType"]), int(r["State"])
                if system is None or not r["FullBiasNanos"]:
                    continue
                if abs(float(r["CarrierFrequencyHz"] or ANDROID_BAND_HZ[system]) - ANDROID_BAND_HZ[system]) > 5e6:
                    continue
                if bias is None or r["HardwareClockDiscontinuityCount"] != count:
                    bias, count = int(r["FullBiasNanos"]), r["HardwareClockDiscontinuityCount"]
                now = int(r["TimeNanos"]) - bias
                code = math.nan
                if system != "R" and state & 1 and state & (8 | 16384):  # code lock; time of week known
                    ns = (now - int(r["ReceivedSvTimeNanos"]) + WEEK_NS // 2) % WEEK_NS - WEEK_NS // 2
                    code = (ns + float(r["TimeOffsetNanos"] or 0)) * 1e-9 * C
                doppler = -float(r["PseudorangeRateMetersPerSecond"]) / WAVELENGTH[system] if system != "R" else math.nan
                epoch = out.setdefault(now // 10**6 % (604800 * 1000) / 1000, {})
                epoch[f"{system}{int(r['Svid']):02d}"] = (code, doppler, float(r["Cn0DbHz"]), math.nan)
            except (KeyError, ValueError):
                continue  # a cut-off or damaged row
    return out


def read_log(path):
    """(epochs, whether a phone recorded them)"""
    with open(path, errors="replace") as handle:
        head = handle.read(4096)
    if "OBSERVATION DATA" in head or "OBS TYPES" in head:
        return read_rinex(path), "GnssLogger" in head
    return read_gnss_logger(path), True


def pick_columns(system, types):
    """Columns of code, Doppler and C/N0 of one signal, and of a second band's C/N0."""
    band = BAND1[system]
    if system == "C" and not any(t.startswith("C2") for t in types):
        band = "1"  # B1I is written as band 1 in RINEX 3.02
    signal = next((t[1:] for t in types if t[:2] == "C" + band and "D" + t[1:] in types and "S" + t[1:] in types), None)
    first = [types.index(k + signal) if signal else None for k in "CDS"]
    return first + [next((i for i, t in enumerate(types) if re.match(r"S[257]", t) and t[1] != band), None)]


def field(line, i):
    if i is None:
        return math.nan
    text = line[3 + 16 * i:17 + 16 * i].strip()
    try:
        return float(text) if text else math.nan
    except ValueError:
        return math.nan


def off_code(step):
    """Distance of a pseudorange step from the nearest whole number of milliseconds."""
    return abs(step - MS * round(step / MS))


def range_steps(before, after, dt):
    """Change of each pseudorange that its Doppler does not explain."""
    out = {}
    for sat, v in after.items():
        if sat in before and sat[0] in WAVELENGTH:
            x = v[0] - before[sat][0] + WAVELENGTH[sat[0]] * 0.5 * (v[1] + before[sat][1]) * dt
            if math.isfinite(x):
                out[sat] = x
    return out


def common_drop(series, seconds):
    """{second: (20th percentile, spread)} of the C/N0 drops below each satellite's usual level."""
    per_sat = defaultdict(list)
    for s in seconds:
        for sat, v in series[s].items():
            per_sat[sat].append((s, float(np.median(v))))
    drops = defaultdict(list)
    for rows in per_sat.values():
        a = np.array(rows)
        for minute in np.unique(a[:, 0] // 60):
            lo, hi = np.searchsorted(a[:, 0], [minute * 60 - REFERENCE_S, minute * 60 + 60 + REFERENCE_S])
            if hi - lo > 30:
                usual = np.percentile(a[lo:hi, 1], REFERENCE_PCT)
                for s, v in a[a[:, 0] // 60 == minute]:
                    drops[int(s)].append(usual - v)
    out = {}
    for s, d in drops.items():
        if len(d) >= MIN_SATS:
            q = np.percentile(d, [20, 25, 75])
            out[s] = (q[0], q[2] - q[1])
    return out


def seconds_table(epochs):
    """One row per second since the first epoch: which signs it shows."""
    times = sorted(epochs)
    t0, rows, previous = times[0], {}, None
    cn = [defaultdict(lambda: defaultdict(list)) for _ in range(2)]
    for t in times:
        epoch, s = epochs[t], int(t - t0 + 1e-6)
        row = rows.setdefault(s, {"off_share": 0.0, "copies": set(), "clock_ms": 0})
        for sat, v in epoch.items():
            for band in range(2):
                if 5 < v[2 + band] < 65:
                    cn[band][s][sat].append(v[2 + band])
        if previous and t - previous[0] <= 1.5:
            steps = range_steps(previous[1], epoch, t - previous[0])
            if len(steps) >= MIN_SATS:
                x = np.array(list(steps.values()))
                common = float(np.sort(x)[len(x) // 2])  # one of the steps, not a mean of two
                row["off_share"] = max(row["off_share"], float(np.mean(abs(x - common) > RANGE_M)))
                row["copies"] |= {sat for sat, v in steps.items() if off_code(v - common) > COPY_M}
                row["clock_ms"] = max(row["clock_ms"], abs(round(common / MS)))
        previous = (t, epoch)
    for band in range(2):
        for s, (drop, spread) in common_drop(cn[band], sorted(rows)).items():
            if spread <= DROP_SPREAD_DB and drop > rows[s].get("drop_db", 0):
                rows[s]["drop_db"] = float(drop)
    return t0, rows


def takeovers(epochs):
    """[(first second, last second, satellites, rise in dB)] where a phone changed to stronger signals.

    The last second is when the signals fall back again, or the end of the log."""
    times = sorted(epochs)
    t0, last, jumps, cn0 = times[0], {}, [], defaultdict(list)
    for t in times:
        steps, s = {}, int(t - t0 + 1e-6)
        for sat, v in epochs[t].items():
            if 5 < v[2] < 65:
                cn0[s].append(v[2])
            if sat[0] not in WAVELENGTH or not (math.isfinite(v[0]) and math.isfinite(v[1])):
                continue
            if sat in last and t - last[sat][0] <= PHONE_GAP_S:
                steps.update(range_steps({sat: last[sat][1]}, {sat: v}, t - last[sat][0]))
            last[sat] = (t, v)
        if len(steps) >= MIN_SATS - 1:
            common = sorted(steps.values())[len(steps) // 2]
            jumps += [(s, sat) for sat, x in steps.items() if abs(x - common) > PHONE_JUMP_M]
    groups = []
    for s, _ in jumps:
        inside = [j for j in jumps if s <= j[0] < s + PHONE_WINDOW_S]
        sats = {sat for _, sat in inside}
        if len(sats) >= PHONE_SATS:
            if groups and s <= groups[-1][1]:
                groups[-1][1] = max(groups[-1][1], inside[-1][0])
                groups[-1][2] |= sats
            else:
                groups.append([s, inside[-1][0], sats])
    level = {s: float(np.median(v)) for s, v in cn0.items()}
    out = []
    for a, b, sats in groups:
        before = [v for s, v in level.items() if a - PHONE_BEFORE_S <= s < a]
        after = [v for s, v in level.items() if b < s <= b + PHONE_AFTER_S]
        if min(len(before), len(after)) >= PHONE_LEVEL_S:
            rise = float(np.median(after) - np.median(before))
            if rise >= PHONE_RISE_DB:
                weak, seen = 0, b
                for s in sorted(s for s in level if s > b):
                    weak = 0 if level[s] >= np.median(before) + rise / 2 else weak + 1
                    if weak > PHONE_WINDOW_S or s - seen > PHONE_AFTER_S:
                        break
                    seen = s
                    b = b if weak else s
                out.append((a, b, sats, rise))
    return out


def motion_mismatch(track, wheel):
    """Times (GPS TOW) at which the track went further than the wheels did.

    track: [(tow, lat, lon)], wheel: [(tow, speed)]. Returns {tow: excess in metres}."""
    wt = np.array([w[0] for w in wheel])
    dt = np.minimum(np.diff(wt, prepend=wt[0]), 0.5)
    travelled = np.cumsum(np.abs([w[1] for w in wheel]) * dt)
    times, out = [p[0] for p in track], {}
    for t, lat, lon in track:
        for window in MOTION_WINDOWS_S:
            i = bisect.bisect_left(times, t - window - 1e-6)
            if abs(times[i] - (t - window)) > 1 or t - window < wt[0] or t > wt[-1]:
                continue
            gaps = np.diff(wt[np.searchsorted(wt, t - window):np.searchsorted(wt, t)])
            if len(gaps) == 0 or gaps.max() > 1:
                continue
            m = math.radians(1) * 6378137
            moved = math.hypot((lat - track[i][1]) * m, (lon - track[i][2]) * m * math.cos(math.radians(lat)))
            excess = moved - (np.interp(t, wt, travelled) - np.interp(t - window, wt, travelled))
            if excess > MOTION_MARGIN_M:
                out[t] = max(out.get(t, 0.0), float(excess))
    return out


def check(epochs, track=None, wheel=None, phone=False):
    t0, rows = seconds_table(epochs)
    taken = takeovers(epochs) if phone else []
    if phone:
        for row in rows.values():
            row.update(off_share=0.0, copies=set(), clock_ms=0)
    last = max(rows)
    ranges = {s for s, r in rows.items() if r["off_share"] > RANGE_SHARE}
    # After a takeover the usual level is the false signals'; the genuine ones only look weak beside it.
    noise = set() if taken else {s for s, r in rows.items() if r.get("drop_db", 0) >= DROP_DB}
    clock = {s for s, r in rows.items() if r["clock_ms"] >= CLOCK_MS}
    excess = motion_mismatch(track, wheel) if track and wheel else {}
    motion = defaultdict(float)
    for t, v in excess.items():
        motion[int(t - t0)] = max(motion[int(t - t0)], v)

    def dense(marked, needed, window=WINDOW_S):
        return {s for s in marked if any(sum(k in marked for k in range(a, a + window)) >= needed
                                         for a in range(s - window + 1, s + 1))}

    kept_motion = dense(set(motion), MOTION_MIN_S)
    kept_ranges = dense(ranges, MIN_RANGE_S)
    suspicious = sorted(kept_ranges | dense(noise, MIN_NOISE_S, NOISE_WINDOW_S) | clock | kept_motion
                        | {s for a, b, _, _ in taken for s in range(a, b + 1)})
    episodes = []
    for s in suspicious:
        if episodes and s - episodes[-1][1] <= MERGE_S:
            episodes[-1][1] = s
        else:
            episodes.append([s, s])
    out = []
    for a, b in episodes:
        inside = [s for s in range(a, b + 1) if s in rows]
        copy_sats = set().union(*(rows[s]["copies"] for s in inside))
        copy_s = sum(bool(rows[s]["copies"]) for s in inside)
        signs = {"ranges_s": len(ranges & set(inside)), "noise_s": len(noise & set(inside)),
                 "copies_s": copy_s, "copies_satellites": sorted(copy_sats),
                 "clock_step_ms": max((rows[s]["clock_ms"] for s in inside if s in clock), default=0),
                 "motion_excess_m": round(max((motion[s] for s in kept_motion if a <= s <= b), default=0.0), 1),
                 "takeover_satellites": sorted(set().union(*(sats for x, _, sats, _ in taken if a <= x <= b))),
                 "takeover_rise_db": round(max((rise for x, _, _, rise in taken if a <= x <= b), default=0.0), 1),
                 "largest_common_drop_db": round(max((rows[s].get("drop_db", 0.0) for s in inside), default=0.0), 1)}
        false = (len(copy_sats) >= COPY_SATS and copy_s >= COPY_S) or signs["clock_step_ms"] or signs["motion_excess_m"] \
            or signs["takeover_satellites"]
        kind = "false_signals" if false else "interference" if kept_ranges & set(inside) else "weak_signals"
        out.append({"suspicion": kind, "start_s": a, "end_s": b + 1,
                    "duration_s": b + 1 - a, "start_tow": round(t0 + a, 1), "signs": signs})
    return {"schema": "interference_check.v1", "start_tow": t0, "duration_s": last + 1, "seconds_with_data": len(rows),
            "phone": phone,
            "checked": (["takeover", "noise"] if phone else ["ranges", "noise", "copies", "clock"]) + (["motion"] if track and wheel else []),
            "episodes": out}


def read_track(path):
    rows = (line.split() for line in open(path) if line[0] != "%")
    return [(float(f[1]), float(f[5]), float(f[6])) for f in rows]


def read_wheel(path):
    return [(float(r[0]), float(r[8])) for r in list(csv.reader(open(path)))[1:]]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rover-obs", type=Path, required=True, help="RINEX 3/4 observations or a GnssLogger .txt")
    ap.add_argument("--pos", type=Path, help="solved track (gnss_solve .pos), for the motion check")
    ap.add_argument("--imu", type=Path, help="IMU CSV with the wheel speed in column 9, for the motion check")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    if bool(a.pos) != bool(a.imu):
        ap.error("the motion check needs both --pos and --imu")
    epochs, phone = read_log(a.rover_obs)
    if not epochs:
        ap.error(f"no observation epochs in {a.rover_obs}")
    result = check(epochs, read_track(a.pos) if a.pos else None, read_wheel(a.imu) if a.imu else None, phone)
    if a.out:
        a.out.write_text(json.dumps(result, indent=1))
    print(f"{result['duration_s']} s checked, {len(result['episodes'])} suspicious episodes")
    for e in result["episodes"]:
        print(f"  {e['start_s']:6d} - {e['end_s']:6d} s  {e['suspicion']:13s} {e['signs']}")


if __name__ == "__main__":
    main()
