#!/usr/bin/env python3
"""Diagnose a driving log: which stretches of the solved track can be used.

Grades every rover epoch from the solution alone, without a reference:

  A usable     FIX in a run of FIX at least 2 s old          (expect <= 0.5 m)
  B caution    other solution, not SPP, with an A epoch at
               most 10 s before and at most 10 s after       (expect <= 2 m)
  C do not use everything else, epochs without a solution included

An optional reference trajectory only scores the grades afterwards. The rule
was fixed before it was first scored on UrbanNav Odaiba.

    gnss_solve ... --preset urban --max-fixed-carrier-track 0.3 \\
        --pos-uncertainty --out track.pos
    gnss_city_nlos --pos track.pos ... --out nlos.csv          # optional
    log_diagnosis.py --pos track.pos --rover-obs rover.obs \\
        [--nlos nlos.csv] [--interference interference.json] \\
        [--reference reference.csv] --out-dir report

With --interference (from interference_check.py) the episodes are listed as
suspected causes, and no epoch inside a "false_signals" episode is graded A or
B: a receiver on false signals can report a clean FIX.

Writes diagnosis.json (summary, stretches) and track_graded.csv.
"""

import argparse
import bisect
import csv
import json
import math
from collections import defaultdict
from datetime import datetime
from pathlib import Path

FIX, SPP = 4, 1
CONFIRM_S, BRIDGE_S = 2.0, 10.0
LIMIT_M = {"A": 0.5, "B": 2.0}
MIN_BAD_S = 3.0        # C stretches shorter than this are only counted
MERGE_S = 5.0          # C stretches closer than this are listed as one
BLOCKED_SHARE = 0.4    # share of satellites the map calls blocked


def read_obs_epochs(path):
    """Rover epochs (GPS TOW) and tracked satellite count from RINEX 3."""
    out = {}
    with open(path) as handle:
        for line in handle:
            if line[0] == ">":
                f = line[1:].split()
                d = datetime(*map(int, f[:5]))
                dow = (d.weekday() + 1) % 7
                out[round(dow * 86400 + d.hour * 3600 + d.minute * 60 + float(f[5]), 1)] = int(f[7])
    return out


def read_pos(path):
    out = {}
    for line in open(path):
        if line[0] != "%":
            f = line.split()
            out[round(float(f[1]), 1)] = dict(lat=float(f[5]), lon=float(f[6]), h=float(f[7]),
                                              status=int(f[8]), sats=int(f[9]))
    return out


def grade(times, pos, step):
    grades, start, last = {}, None, None
    for t in times:
        p = pos.get(t)
        if p and p["status"] == FIX:
            if start is None or t - last > step * 1.5:
                start = t
            last = t
            if t - start >= CONFIRM_S - 1e-6:
                grades[t] = "A"
        else:
            start = None
    good = sorted(grades)
    for t in times:
        if t in grades:
            continue
        p, i = pos.get(t), bisect.bisect(good, t)
        near = 0 < i < len(good) and t - good[i - 1] <= BRIDGE_S and good[i] - t <= BRIDGE_S
        grades[t] = "B" if p and p["status"] != SPP and near else "C"
    return grades


def distrust(grades, episodes):
    """No epoch inside a false_signals episode can be used."""
    bad = [(t0, t1) for t0, t1, kind in episodes if kind == "false_signals"]
    return {t: "C" if any(t0 <= t < t1 for t0, t1 in bad) else g for t, g in grades.items()}


def percentile(v, q):
    v = sorted(v)
    k = (len(v) - 1) * q / 100
    i = int(k)
    return v[i] + (v[min(i + 1, len(v) - 1)] - v[i]) * (k - i)


def horizontal(p, r):
    m = math.radians(1) * 6378137
    return math.hypot((p["lat"] - r[0]) * m * 0.9975, (p["lon"] - r[1]) * m * math.cos(math.radians(r[0])) * 1.0011)


def stats(errors, limit=None):
    if not errors:
        return None
    s = {"epochs": len(errors), "median_m": percentile(errors, 50), "p95_m": percentile(errors, 95), "max_m": max(errors)}
    if limit:
        s |= {"limit_m": limit, "within_pct": 100 * sum(e <= limit for e in errors) / len(errors)}
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pos", type=Path, required=True)
    ap.add_argument("--rover-obs", type=Path, required=True)
    ap.add_argument("--nlos", type=Path)
    ap.add_argument("--interference", type=Path)
    ap.add_argument("--reference", type=Path)
    ap.add_argument("--out-dir", type=Path, required=True)
    a = ap.parse_args()
    a.out_dir.mkdir(parents=True, exist_ok=True)

    obs, pos = read_obs_epochs(a.rover_obs), read_pos(a.pos)
    times = sorted(obs)
    diffs = sorted(y - x for x, y in zip(times, times[1:]))
    step = round(diffs[len(diffs) // 2], 3)
    grades = grade(times, pos, step)
    episodes = []
    if a.interference:
        episodes = [(e["start_tow"], e["start_tow"] + e["duration_s"], e["suspicion"])
                    for e in json.loads(a.interference.read_text())["episodes"]]
        grades = distrust(grades, episodes)

    blocked = {}
    if a.nlos:
        n, b = defaultdict(int), defaultdict(int)
        for r in csv.DictReader(open(a.nlos)):
            t = round(float(r["tow"]), 1)
            n[t] += 1
            b[t] += float(r["los_prob"]) < 0.5
        blocked = {t: b[t] / n[t] for t in n}

    # The nearest solved position locates epochs without one.
    solved = sorted(pos)

    def where(t):
        i = bisect.bisect(solved, t)
        u = min(solved[max(0, i - 1):i + 1], key=lambda x: abs(x - t))
        return pos[u]["lat"], pos[u]["lon"]

    runs = []
    for t in times:
        if grades[t] == "C":
            if runs and t - runs[-1][1] <= step * 1.5:
                runs[-1][1] = t
            else:
                runs.append([t, t])
    merged = []
    for r in runs:
        if merged and r[0] - merged[-1][1] <= MERGE_S:
            merged[-1][1] = r[1]
        else:
            merged.append(list(r))
    typical = percentile(list(obs.values()), 50)
    bad = []
    for t0, t1 in merged:
        if t1 - t0 + step < MIN_BAD_S:
            continue
        ts = [t for t in times if t0 <= t <= t1]
        share = [blocked[t] for t in ts if t in blocked]
        tracked = sum(obs[t] for t in ts) / len(ts)
        s = {"start_s": round(t0 - times[0], 1), "end_s": round(t1 - times[0] + step, 1),
             "duration_s": round(t1 - t0 + step, 1),
             "no_solution_pct": 100 * sum(t not in pos for t in ts) / len(ts),
             "tracked_satellites": tracked, "typical_satellites": typical,
             "blocked_share": sum(share) / len(share) if share else None,
             "path": [where(t) for t in ts[::max(1, int(1 / step))]]}
        causes = []
        if s["blocked_share"] is not None and s["blocked_share"] >= BLOCKED_SHARE:
            causes.append("blocked")
        if tracked < 0.6 * typical:
            causes.append("few_satellites")
        causes += sorted({f"{kind}_suspected" for e0, e1, kind in episodes
                          if kind != "weak_signals" and e0 <= t1 and t0 < e1})
        s["causes"] = causes or ["unknown"]
        bad.append(s)

    ref = {}
    if a.reference:
        for r in list(csv.reader(open(a.reference)))[1:]:
            ref[round(float(r[0]), 1)] = (float(r[2]), float(r[3]))
    err = {t: horizontal(pos[t], ref[t]) for t in times if t in pos and t in ref}
    count = {g: sum(x == g for x in grades.values()) for g in "ABC"}
    out = {"schema": "log_diagnosis.v1", "epochs": len(times), "interval_s": step,
           "duration_s": round(times[-1] - times[0] + step, 1), "start_tow": times[0],
           "grade_pct": {g: 100 * n / len(times) for g, n in count.items()},
           "no_solution_epochs": sum(t not in pos for t in times), "bad_stretches": bad,
           "short_bad_stretches": len(merged) - len(bad)}
    if a.interference:
        out["interference_episodes"] = [{"start_s": round(t0 - times[0], 1), "end_s": round(t1 - times[0], 1),
                                         "suspicion": kind} for t0, t1, kind in episodes]
    if err:
        out["check"] = {g: stats([e for t, e in err.items() if grades[t] == g], LIMIT_M.get(g)) for g in "ABC"}
        out["check"]["all"] = stats(list(err.values()))
        for s in bad:
            e = [err[t] for t in err if s["start_s"] - 1e-6 <= t - times[0] < s["end_s"] - 1e-6]
            s["max_error_m"] = max(e) if e else None
    (a.out_dir / "diagnosis.json").write_text(json.dumps(out, indent=1))
    with open(a.out_dir / "track_graded.csv", "w", newline="") as handle:
        w = csv.writer(handle)
        w.writerow(["gps_tow", "elapsed_s", "lat_deg", "lon_deg", "ellipsoidal_height_m", "grade", "status",
                    "satellites", "blocked_share"] + (["reference_error_m"] if err else []))
        for t in times:
            p = pos.get(t)
            w.writerow([f"{t:.1f}", f"{t - times[0]:.1f}"]
                       + ([f"{p['lat']:.9f}", f"{p['lon']:.9f}", f"{p['h']:.3f}"] if p else ["", "", ""])
                       + [grades[t], p["status"] if p else 0, obs[t], f"{blocked[t]:.2f}" if t in blocked else ""]
                       + ([f"{err[t]:.3f}" if t in err else ""] if err else []))
    print(json.dumps({k: v for k, v in out.items() if k != "bad_stretches"}, indent=1))
    for s in bad:
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in s.items() if k != "path"})


if __name__ == "__main__":
    main()
