#!/usr/bin/env python3
"""Find where a vehicle's own localizer is off, and whether its GNSS input is to blame.

Compares the localizer with the track of log_diagnosis.py at epochs graded A
(usable) and, after bridge_track.py, D (bridged, with a 95 % radius r; r = 0
for A). Everything else is reported as "cannot judge".

  deviation    > 1 m + r from the track; at least 1 s long, gaps up to 3 s joined
  cause gnss      GNSS input off by > 1 m + r or missing on at least half of it
  cause software  GNSS input within 0.5 m + r on at least half of it
  cause unclear   neither

An optional reference only checks these verdicts afterwards.

    score_localizer.py --graded track_graded.csv --localizer localizer.csv \\
        --gnss-input receiver.pos [--reference reference.csv] --out score.json
"""

import argparse
import bisect
import csv
import json
import math
from pathlib import Path

LIMIT_M, GOOD_INPUT_M = 1.0, 0.5
MIN_S, JOIN_S = 1.0, 3.0


class Track:
    def __init__(self, rows, max_gap):
        self.rows, self.t, self.gap = rows, [r[0] for r in rows], max_gap

    def at(self, t):
        # Receiver time tags are a few ms off the round epoch; an isolated
        # position must not get lost for that.
        i = bisect.bisect_left(self.t, t - 0.02)
        if i < len(self.t) and self.t[i] <= t + 0.02:
            return self.rows[i][1:3]
        i = bisect.bisect_left(self.t, t)
        if i == 0 or i == len(self.t) or self.t[i] - self.t[i - 1] > self.gap:
            return None
        a, b = self.rows[i - 1], self.rows[i]
        k = (t - a[0]) / (b[0] - a[0])
        return a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k


def offset(p, q):
    """East, north metres from q to p."""
    m = math.radians(1) * 6378137
    return (p[1] - q[1]) * m * math.cos(math.radians(q[0])) * 1.0011, (p[0] - q[0]) * m * 0.9975


def dist(p, q):
    return math.hypot(*offset(p, q)) if p and q else None


def verdict(inputs):
    n = len(inputs)
    if sum(e is None or e > LIMIT_M + r for e, r in inputs) >= n / 2:
        return "gnss"
    if sum(e is not None and e <= GOOD_INPUT_M + r for e, r in inputs) >= n / 2:
        return "software"
    return "unclear"


def stretches(points, step):
    """points: (t, error, input error, radius) at judged epochs -> deviations."""
    out = []
    for p in points:
        if p[1] > LIMIT_M + p[3]:
            if out and p[0] - out[-1][-1][0] <= JOIN_S:
                out[-1].append(p)
            else:
                out.append([p])
    return [s for s in out if s[-1][0] - s[0][0] + step >= MIN_S]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--graded", type=Path, required=True)
    ap.add_argument("--localizer", type=Path, required=True)
    ap.add_argument("--gnss-input", type=Path, required=True)
    ap.add_argument("--imu", type=Path, required=True, help="CSV with wheel speed, to tell driving from standing")
    ap.add_argument("--reference", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    graded = list(csv.DictReader(open(a.graded)))
    loc = Track([(float(r["gps_tow"]), float(r["lat_deg"]), float(r["lon_deg"])) for r in csv.DictReader(open(a.localizer))], 0.5)
    gin = Track([(float(f[1]), float(f[5]), float(f[6])) for f in (x.split() for x in open(a.gnss_input) if x[0] != "%")], 0.5)
    ref = Track([(float(r[0]), float(r[2]), float(r[3])) for r in list(csv.reader(open(a.reference)))[1:]], 0.5) if a.reference else None
    t0 = float(graded[0]["gps_tow"])
    step = round(sorted(float(q["gps_tow"]) - float(p["gps_tow"]) for p, q in zip(graded, graded[1:]))[len(graded) // 2], 3)
    wheel = [(float(r[0]) - t0, float(r[8])) for r in list(csv.reader(open(a.imu)))[1:]]
    wheel_t = [w[0] for w in wheel]
    counts = dict(epochs=len(graded), no_localizer=0, judged=0, judged_bridged=0, cannot_judge=0, within=0, borderline=0, off=0)
    judged, series = [], []
    for r in graded:
        t = float(r["gps_tow"])
        p = loc.at(t)
        if p is None:
            counts["no_localizer"] += 1
            continue
        truth = ref.at(t) if ref else None
        row = dict(t=round(t - t0, 1), lat=p[0], lon=p[1], grade=r["grade"], err=None, input_err=None,
                   true_err=dist(p, truth), true_input_err=dist(gin.at(t), truth) if truth else None)
        if r["grade"] in "AD":
            radius = float(r.get("radius_m") or 0)
            q = (float(r["lat_deg"]), float(r["lon_deg"]))
            row["err"], row["input_err"] = dist(p, q), dist(gin.at(t), q)
            counts["judged"] += 1
            counts["judged_bridged"] += r["grade"] == "D"
            row["verdict"] = "within" if row["err"] <= LIMIT_M else "off" if row["err"] > LIMIT_M + radius else "borderline"
            counts[row["verdict"]] += 1
            row["true_track_err"], row["radius"] = dist(q, truth), radius
            judged.append((row["t"], row["err"], row["input_err"], radius))
        else:
            counts["cannot_judge"] += 1
        series.append(row)
    at = {r["t"]: r for r in series}
    found = []
    for s in stretches(judged, step):
        b, e = s[0][0], s[-1][0]
        inputs = [p[2] for p in s]
        known = sorted(x for x in inputs if x is not None)
        rows = [at[p[0]] for p in s]
        lo, hi = bisect.bisect_left(wheel_t, b), bisect.bisect_right(wheel_t, e + step)
        drive = [(wheel[k + 1][0] - wheel[k][0], wheel[k][1]) for k in range(lo, min(hi, len(wheel) - 1))]
        item = dict(start_s=b, end_s=round(e + step, 1), duration_s=round(e - b + step, 1),
                    moving_s=sum(dt for dt, v in drive if v > 0), distance_m=sum(dt * v for dt, v in drive), max_m=max(p[1] for p in s),
                    median_m=sorted(p[1] for p in s)[len(s) // 2],
                    input_median_m=known[len(known) // 2] if known else None,
                    input_good_pct=100 * sum(p[2] is not None and p[2] <= GOOD_INPUT_M + p[3] for p in s) / len(s),
                    input_missing_pct=100 * sum(x is None for x in inputs) / len(s),
                    bridged_pct=100 * sum(at[p[0]]["grade"] == "D" for p in s) / len(s), cause=verdict([p[2:] for p in s]), lat=rows[len(rows) // 2]["lat"], lon=rows[len(rows) // 2]["lon"])
        if ref:
            item["check"] = dict(max_m=max(r["true_err"] for r in rows if r["true_err"] is not None),
                                 confirmed_pct=100 * sum((r["true_err"] or 0) > LIMIT_M for r in rows) / len(rows),
                                 cause=verdict([(r["true_input_err"], 0) for r in rows]))
        found.append(item)
    out = dict(schema="localizer_score.v1", interval_s=step, limit_m=LIMIT_M, counts=counts, deviations=found)
    if ref:
        j = [r for r in series if r.get("verdict") and r["true_err"] is not None]
        off, ok = ([r for r in j if r["verdict"] == v] for v in ("off", "within"))
        d = [r for r in j if r["grade"] == "D"]
        u = [r for r in series if not r.get("verdict") and r["true_err"] is not None]
        out["check"] = dict(
            off=len(off), off_true=sum(r["true_err"] > LIMIT_M for r in off),
            within=len(ok), within_true=sum(r["true_err"] <= LIMIT_M for r in ok),
            all_true_off=sum(r["true_err"] is not None and r["true_err"] > LIMIT_M for r in series),
            unjudged=len(u), unjudged_true_off=sum(r["true_err"] > LIMIT_M for r in u))
        if d:
            e = sorted(r["true_track_err"] for r in d)
            out["check"]["bridge"] = dict(epochs=len(d), inside_radius_pct=100 * sum(r["true_track_err"] <= r["radius"] for r in d) / len(d),
                                          median_m=e[len(e) // 2], p95_m=e[int(.95 * len(e))], max_m=e[-1])
    a.out.write_text(json.dumps(out | {"series": series}))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
