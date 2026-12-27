#!/usr/bin/env python3
"""Score what rtk_plan.py predicts against recorded drives.

For each drive (a directory with rover.obs, base.obs, base.nav and
reference.csv, as in PPC-Dataset) the recorded log is solved and graded, the
same track at the same time is simulated --seeds times with the 3D city model,
solved and graded alike, and both are compared on every 50 m of the route:

  score_rtk_plan.py --out-dir output/score --drive nagoya.gml PPC/nagoya/run1 \\
      --drive nagoya.gml PPC/nagoya/run2

"FIX" is a segment with a usable FIX (grade A) on at least half of its epochs.
AUC: how often a segment with FIX was given the higher chance of two segments, one
with and one without (0.5 is guessing); "within speed bands" compares only
segments driven at a similar speed (below 3, 3 to 6, above 6 m/s), because a
stop alone already helps. The antenna height of the reference is used, so that a
drive over a bridge is simulated on it.
"""
import argparse
import csv
import json
import subprocess
import sys
from bisect import bisect
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import rtk_plan

HALF = 0.5


def auc(pairs):
    """pairs: groups of (really FIX, predicted share); only pairs within a group are compared."""
    hit = total = 0.0
    for group in pairs:
        yes, no = [x for y, x in group if y], [x for y, x in group if not y]
        hit += sum((a > b) + 0.5 * (a == b) for a in yes for b in no)
        total += len(yes) * len(no)
    return hit / total if total else None


def summary(rows):
    """rows: (real share of usable FIX, predicted share, speed m/s) per segment."""
    said = [r for r in rows if r[1] >= HALF]
    other = [r for r in rows if r[1] < HALF]
    groups = [[(r[0] >= HALF, r[1]) for r in rows if lo <= r[2] < hi] for lo, hi in ((0, 3), (3, 6), (6, 1e9))]
    right = lambda part, yes: sum((r[0] >= HALF) == yes for r in part) / len(part) if part else None  # noqa: E731
    return {"segments": len(rows), "really_fix": sum(r[0] >= HALF for r in rows),
            "auc": auc([[(r[0] >= HALF, r[1]) for r in rows]]), "auc_within_speed_bands": auc(groups),
            "auc_speed_alone": auc([[(r[0] >= HALF, -r[2]) for r in rows]]),
            "said_fix": len(said), "said_fix_right": right(said, True),
            "said_no_fix": len(other), "said_no_fix_right": right(other, False)}


def usable(path):
    with open(path, newline="") as f:
        return {round(float(r["gps_tow"]), 1): r["grade"] == "A" for r in csv.DictReader(f)}


def run(*cmd):
    done = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if done.returncode:
        raise SystemExit(f"{Path(str(cmd[0])).name} failed: {done.stderr.strip()[-500:]}")


def solve(a, rover, base, nav, out, *options):
    out.mkdir(parents=True, exist_ok=True)
    run(a.apps / "gnss_solve", "--rover", rover, "--base", base, "--nav", nav, *rtk_plan.SOLVER, *options,
        "--out", out / "track.pos")
    run(sys.executable, rtk_plan.ROOT / "scripts/report/log_diagnosis.py", "--pos", out / "track.pos",
        "--rover-obs", rover, "--out-dir", out)
    return usable(out / "track_graded.csv")


def recorded(a, drive, out):
    with open(drive / "base.obs", errors="replace") as f:
        base = next(line[:60].split() for line in f if "APPROX POSITION XYZ" in line)
    return solve(a, drive / "rover.obs", drive / "base.obs", drive / "base.nav", out, "--base-ecef", *base)


def simulated(a, city, drive, rows, out, seed):
    out.mkdir(parents=True, exist_ok=True)
    t0 = float(rows[0][0])
    (out / "track.csv").write_text("".join(f"{float(r[0]) - t0:.2f},{r[2]},{r[3]},{r[4]}\n" for r in rows))
    centre = [(min(v) + max(v)) / 2 for v in ([float(r[i]) for r in rows] for i in (2, 3))]
    run(a.apps / "gnss_city_rtk_sim", "--nav", drive / "base.nav", "--city-model", city, "--center", *centre,
        "--trajectory", out / "track.csv", "--start", int(rows[0][1]), t0, "--seed", seed, "--out-dir", out, "--quiet")
    grades = solve(a, out / "rover.obs", out / "base.obs", drive / "base.nav", out)
    for big in ("rover.obs", "base.obs"):
        (out / big).unlink()
    return grades


def compare(rows, real, runs, metres):
    track = [(float(r[0]), float(r[2]), float(r[3])) for r in rows]
    along, times = rtk_plan.distances(track), [r[0] for r in track]
    cells = {}
    for t, good in real.items():
        if times[0] <= t <= times[-1]:
            i = min(len(times) - 1, bisect(times, t))
            share = sum(r.get(t, False) for r in runs) / len(runs)
            cells.setdefault(int(along[i] / metres), []).append((t, along[i], good, share))
    out = []
    for c in (cells[k] for k in sorted(cells)):
        speed = (c[-1][1] - c[0][1]) / max(0.2, c[-1][0] - c[0][0])
        out.append((sum(x[2] for x in c) / len(c), sum(x[3] for x in c) / len(c), speed))
    return out


def main(argv=None):
    q = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    q.add_argument("--drive", nargs=2, action="append", required=True, type=Path, metavar=("CITY_MODEL", "DIR"))
    q.add_argument("--out-dir", type=Path, required=True)
    q.add_argument("--apps", type=Path, default=rtk_plan.ROOT / "build/apps")
    q.add_argument("--seeds", type=int, default=3)
    q.add_argument("--jobs", type=int, default=3)
    q.add_argument("--segment", type=float, default=50.0)
    a = q.parse_args(argv)
    result, every, km = {}, [], 0.0
    with ThreadPoolExecutor(a.jobs) as pool:
        waiting = []
        for city, drive in a.drive:
            with open(drive / "reference.csv", newline="") as f:
                rows = [[c.strip() for c in r] for r in csv.reader(f)][1:]
            name = f"{drive.parent.name}_{drive.name}"
            waiting.append((name, rows, pool.submit(recorded, a, drive, a.out_dir / name / "real"),
                            [pool.submit(simulated, a, city, drive, rows, a.out_dir / name / f"sim{s + 1}", s + 1)
                             for s in range(a.seeds)]))
        for name, rows, real, runs in waiting:
            part = compare(rows, real.result(), [r.result() for r in runs], a.segment)
            km += rtk_plan.distances([(0, float(r[2]), float(r[3])) for r in rows])[-1] / 1000
            result[name] = summary(part)
            every += part
    result["all"] = summary(every) | {"drives": len(a.drive), "km": km}
    (a.out_dir / "score.json").write_text(json.dumps(result, indent=1) + "\n")
    for name, r in result.items():
        text = lambda v: "-" if v is None else f"{v:.2f}"  # noqa: E731
        print(f"{name}: {r['segments']} segments, {r['really_fix']} with FIX; AUC {text(r['auc'])}, within speed bands "
              f"{text(r['auc_within_speed_bands'])}, speed alone {text(r['auc_speed_alone'])}; said FIX {r['said_fix']}, "
              f"right {text(r['said_fix_right'])}; said no FIX {r['said_no_fix']}, right {text(r['said_no_fix_right'])}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
