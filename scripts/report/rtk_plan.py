#!/usr/bin/env python3
"""Will RTK fix on this route? Four answers before going there, from a simulated drive.

The planned track is driven through a 3D city model with the broadcast orbits
(gnss_city_rtk_sim: every satellite clear, reflected or blocked), the simulated
receiver data goes through the real solver (gnss_solve) and every epoch is graded
as a recorded log is (log_diagnosis.py). From that:

  predict    chance of a usable FIX for every --segment metres of the route
  diagnose   for each stretch without FIX, the drive again without echoes, without
             lock breaks, and without buildings: what brings the FIX back?
  trust      how many FIX epochs are off by more than --wrong metres, and how many
             of those the grading throws out (the simulation knows the true track)
  recover    the drive again at other start times, shifted to the side, and with a
             stop before the longest stretch without FIX, best first

  rtk_plan.py --nav brdc.nav --city-model area.gml --track plan.csv \\
      --start 2324 187200 --out-dir output/plan

plan.csv has "seconds,lat,lon" lines: when the robot is where, stops included.
Orbits: a broadcast file of the day, or of a day just before for a drive in the
near future. The city model is flat walls without trees, vehicles or people, so
read the chances as better or worse, not as exact shares; see README.md for how
they compared with recorded drives.
"""
import argparse
import csv
import json
import math
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOLVER = ["--no-kml", "--preset", "urban", "--max-fixed-carrier-track", "0.3", "--fixed-covariance",
          "--rtk-reported-covariance", "spp-consistency", "--pos-uncertainty"]
CAUSES = {"nlos": "reflections", "lock-breaks": "lock breaks", "buildings": "blocked sky"}
M_LAT = 111320.0


def read_track(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        cells = line.split(",")
        try:
            rows.append(tuple(float(c) for c in cells[:3]))
        except ValueError:
            if rows:
                raise SystemExit(f"{path}: expected seconds,lat,lon: {line}")
    if len(rows) < 2 or any(len(r) != 3 for r in rows) or any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
        raise SystemExit(f"{path}: needs seconds,lat,lon lines with increasing seconds")
    return [(t - rows[0][0], lat, lon) for t, lat, lon in rows]


def distances(track):
    k = M_LAT * math.cos(math.radians(track[0][1]))
    out = [0.0]
    for (_, a, b), (_, c, d) in zip(track, track[1:]):
        out.append(out[-1] + math.hypot((c - a) * M_LAT, (d - b) * k))
    return out


def interpolate(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / ((xs[i] - xs[i - 1]) or 1.0)
    return ys[-1]


def shifted(track, metres):
    """The track moved to the right of its direction (left if negative)."""
    k = M_LAT * math.cos(math.radians(track[0][1]))
    along, out = distances(track), []
    for i, (t, lat, lon) in enumerate(track):
        a = b = i
        while a > 0 and along[i] - along[a] < 3.0:
            a -= 1
        while b < len(track) - 1 and along[b] - along[i] < 3.0:
            b += 1
        east, north = (track[b][2] - track[a][2]) * k, (track[b][1] - track[a][1]) * M_LAT
        length = math.hypot(east, north) or 1.0
        out.append((t, lat - metres * east / length / M_LAT, lon + metres * north / length / k))
    return out


def with_stop(track, at, seconds):
    """The track with a stop of `seconds` at the time `at`."""
    lat, lon = (interpolate(at, [r[0] for r in track], [r[i] for r in track]) for i in (1, 2))
    return ([r for r in track if r[0] < at] + [(at, lat, lon), (at + seconds, lat, lon)]
            + [(t + seconds, a, b) for t, a, b in track if t > at])


def stretches(segments, limit):
    """Runs of segments whose chance is below the limit, longest first: (first, last)."""
    runs = []
    for i, s in enumerate(segments):
        if s["fix"] >= limit:
            continue
        if runs and runs[-1][1] == i - 1:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    return sorted(runs, key=lambda r: r[0] - r[1])


class Planner:
    def __init__(self, args):
        self.a = args
        self.pool = ThreadPoolExecutor(args.jobs)

    def tool(self, *cmd):
        done = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
        if done.returncode:
            raise SystemExit(f"{Path(str(cmd[0])).name} failed: {done.stderr.strip()[-500:]}")

    def drive(self, name, track, tow, without, seed):
        """One simulated drive: [(seconds, usable, FIX, error m, clear, reflected)] per epoch."""
        a, out = self.a, self.a.out_dir / "runs" / f"{name}_{seed}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "track.csv").write_text("".join(f"{t:.2f},{lat:.9f},{lon:.9f}\n" for t, lat, lon in track))
        centre = [(min(r[i] for r in track) + max(r[i] for r in track)) / 2 for i in (1, 2)]
        self.tool(a.apps / "gnss_city_rtk_sim", "--nav", a.nav, "--city-model", a.city_model, "--center", *centre,
                  "--trajectory", out / "track.csv", "--start", a.start[0], tow, "--seed", seed,
                  "--geoid-height", a.geoid_height, "--antenna-height", a.antenna_height, "--systems", a.systems,
                  "--rays-csv", out / "rays.csv", "--out-dir", out, "--quiet",
                  *(x for w in without for x in ("--without", w)))
        self.tool(a.apps / "gnss_solve", "--rover", out / "rover.obs", "--base", out / "base.obs", "--nav", a.nav,
                  *SOLVER, "--out", out / "track.pos")
        self.tool(sys.executable, ROOT / "scripts/report/log_diagnosis.py", "--pos", out / "track.pos",
                  "--rover-obs", out / "rover.obs", "--out-dir", out)
        for big in ("rover.obs", "base.obs"):
            (out / big).unlink()
        seen = {}
        with open(out / "nlos_truth.csv", newline="") as f:
            for r in csv.DictReader(f):
                n = seen.setdefault(round(float(r["tow"]), 1), [0, 0])
                n[float(r["los_prob"]) < 0.5] += 1
        with open(out / "reference.csv", newline="") as f:
            truth = {round(float(r["GPS TOW (s)"]), 1): (float(r["Latitude (deg)"]), float(r["Longitude (deg)"]))
                     for r in csv.DictReader(f)}
        with open(out / "track_graded.csv", newline="") as f:
            graded = {round(float(r["gps_tow"]), 1): r for r in csv.DictReader(f)}
        rows = []
        for t, (lat, lon) in sorted(truth.items()):
            r = graded.get(t)
            error = None
            if r and r["lat_deg"]:
                error = math.hypot((float(r["lat_deg"]) - lat) * M_LAT,
                                   (float(r["lon_deg"]) - lon) * M_LAT * math.cos(math.radians(lat)))
            rows.append((t - tow, bool(r) and r["grade"] == "A", bool(r) and r["status"] == "4", error,
                         *seen.get(t, (0, 0))))
        return rows

    def start_runs(self, name, track, tow=None, without=()):
        tow = self.a.start[1] if tow is None else tow
        return [self.pool.submit(self.drive, name, track, tow, without, s + 1) for s in range(self.a.seeds)]


def share(runs, t0=-math.inf, t1=math.inf):
    """Share of the epochs from t0 to t1 with a usable FIX, over all the runs."""
    hits = [r[1] for run in runs for r in run if t0 <= r[0] <= t1]
    return sum(hits) / len(hits) if hits else 0.0


def route_share(runs, track, metres):
    """Mean over the route's segments, so that a stop does not count for more than its place."""
    parts = segment_rows(runs, track, metres)
    return sum(p["fix"] for p in parts) / len(parts)


def segment_rows(runs, track, metres):
    along, times = distances(track), [r[0] for r in track]
    # A last piece shorter than half a segment belongs to the one before.
    last = max(0, int(along[-1] / metres + 0.5) - 1)
    cells = {}
    for run in runs:
        i = 1
        for r in run:
            while i < len(times) - 1 and times[i] < r[0]:
                i += 1
            f = min(1.0, max(0.0, (r[0] - times[i - 1]) / (times[i] - times[i - 1])))
            d = along[i - 1] + f * (along[i] - along[i - 1])
            cells.setdefault(min(last, int(d / metres)), []).append(r)
    out = []
    for k in sorted(cells):
        c = cells[k]
        out.append({"from_m": k * metres, "to_m": along[-1] if k == last else (k + 1) * metres,
                    "from_s": min(r[0] for r in c), "to_s": max(r[0] for r in c),
                    "fix": sum(r[1] for r in c) / len(c),
                    "clear": sum(r[4] for r in c) / len(c), "reflected": sum(r[5] for r in c) / len(c)})
    return out


def plan(a):
    p, track = Planner(a), read_track(a.track)
    tow = a.start[1]
    get = lambda jobs: [j.result() for j in jobs]  # noqa: E731
    jobs = {None: p.start_runs("plan", track)}
    jobs.update({w: p.start_runs(f"without_{w}", track, without=(w,)) for w in CAUSES})
    base = get(jobs[None])
    without = {w: get(jobs[w]) for w in CAUSES}
    segments = segment_rows(base, track, a.segment)

    bad = []
    for first, last in stretches(segments, a.limit):
        t0, t1 = segments[first]["from_s"], segments[last]["to_s"]
        now, back = share(base, t0, t1), {w: share(without[w], t0, t1) for w in CAUSES}
        # A cause is named only if taking it away brings back a FIX for most of the stretch; open sky is
        # the last resort, because without buildings there are no echoes and no lock breaks either.
        gain = max(("nlos", "lock-breaks"), key=back.get)
        cause = gain if back[gain] >= a.limit else "buildings" if back["buildings"] >= a.limit else None
        bad.append({"from_m": segments[first]["from_m"], "to_m": segments[last]["to_m"], "from_s": t0, "to_s": t1,
                    "fix": now, "fix_without": back, "cause": CAUSES.get(cause, "unclear")})

    epochs = [r for run in base for r in run if r[2] and r[3] is not None]
    wrong = [r for r in epochs if r[3] > a.wrong]
    trust = {"limit_m": a.wrong, "fix_epochs": len(epochs), "wrong": len(wrong),
             "wrong_caught": sum(not r[1] for r in wrong), "wrong_left": sum(r[1] for r in wrong),
             "largest_m": max((r[3] for r in epochs), default=0.0),
             "largest_usable_m": max((r[3] for r in epochs if r[1]), default=0.0)}

    options = []
    for hours in a.try_starts:
        options.append(("start", hours, track, tow + 3600.0 * hours))
    for metres in a.try_shifts:
        options.append(("shift", metres, shifted(track, metres), tow))
    if bad:
        for seconds in a.try_stops:
            at = max(track[0][0] + 0.1, bad[0]["from_s"])
            options.append(("stop", seconds, with_stop(track, at, seconds), tow))
    # Each in its own simulation; a shift can run into a wall, where nothing is received.
    running = [(kind, value, moved, p.start_runs(f"{kind}_{value:g}", moved, at)) for kind, value, moved, at in options]
    recover = [{"kind": kind, "value": value, "fix": route_share(get(jobs), moved, a.segment)}
               for kind, value, moved, jobs in running]
    recover.sort(key=lambda r: -r["fix"])
    return {"schema": "rtk_plan.v1", "start": {"week": a.start[0], "tow": tow}, "seeds": a.seeds,
            "length_m": distances(track)[-1], "duration_s": track[-1][0],
            "fix": route_share(base, track, a.segment), "segments": segments, "no_fix": bad, "trust": trust,
            "recover": recover}


def describe(r):
    say = {"start": lambda v: f"start {abs(v):g} h {'later' if v > 0 else 'earlier'}",
           "shift": lambda v: f"drive {abs(v):g} m further {'right' if v > 0 else 'left'}",
           "stop": lambda v: f"stop {v:g} s before the longest stretch without FIX"}
    lines = [f"Predict: usable FIX on {100 * r['fix']:.0f} % of {r['length_m']:.0f} m"]
    for b in r["no_fix"]:
        back = ", ".join(f"without {CAUSES[w]} {100 * v:.0f} %" for w, v in b["fix_without"].items())
        lines.append(f"Diagnose: {b['from_m']:.0f}-{b['to_m']:.0f} m has {100 * b['fix']:.0f} %; {back} -> {b['cause']}")
    t = r["trust"]
    lines.append(f"Trust: {t['wrong']} of {t['fix_epochs']} FIX epochs are off by more than {t['limit_m']:g} m, "
                 f"{t['wrong_caught']} of them thrown out, {t['wrong_left']} left")
    better = [o for o in r["recover"] if o["fix"] > r["fix"]]
    lines += [f"Recover: {say[o['kind']](o['value'])}: {100 * o['fix']:.0f} %" for o in better[:3]]
    if r["recover"] and not better:
        lines.append("Recover: none of the tried changes is better")
    return "\n".join(lines)


def main(argv=None):
    q = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    q.add_argument("--nav", type=Path, required=True, help="RINEX broadcast orbits")
    q.add_argument("--city-model", type=Path, required=True, help="CityGML, see scripts/signal/fetch_*_area.py")
    q.add_argument("--track", type=Path, required=True, help='planned track, "seconds,lat,lon" lines')
    q.add_argument("--start", type=float, nargs=2, required=True, metavar=("WEEK", "TOW"), help="GPS time")
    q.add_argument("--out-dir", type=Path, required=True)
    q.add_argument("--apps", type=Path, default=ROOT / "build/apps", help="directory of the gnss_* programs")
    q.add_argument("--seeds", type=int, default=3, help="simulated drives per case (default 3)")
    q.add_argument("--jobs", type=int, default=3, help="drives at the same time (default 3)")
    q.add_argument("--segment", type=float, default=50.0, help="metres (default 50)")
    q.add_argument("--limit", type=float, default=0.5, help="chance below which a segment has no FIX (default 0.5)")
    q.add_argument("--wrong", type=float, default=0.5, help="a FIX further off is wrong, metres (default 0.5)")
    q.add_argument("--try-starts", type=float, nargs="*", default=[], metavar="H", help="hours from --start")
    q.add_argument("--try-shifts", type=float, nargs="*", default=[], metavar="M", help="metres to the right")
    q.add_argument("--try-stops", type=float, nargs="*", default=[], metavar="S", help="seconds")
    q.add_argument("--systems", default="GEJ")
    q.add_argument("--antenna-height", type=float, default=1.0, help="metres above the ground (default 1)")
    q.add_argument("--geoid-height", type=float, default=36.7, help="metres (default 36.7, Tokyo; 0 for OSM models)")
    a = q.parse_args(argv)
    a.start = (int(a.start[0]), a.start[1])
    a.out_dir.mkdir(parents=True, exist_ok=True)
    result = plan(a)
    (a.out_dir / "plan.json").write_text(json.dumps(result, indent=1) + "\n")
    print(describe(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
