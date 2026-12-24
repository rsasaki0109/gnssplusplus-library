#!/usr/bin/env python3
"""Cut the FoMo GNSS archive into runs, and score bridged tracks against its ground truth.

    fomo_eval.py cut --archive gnss_data --runs runs --out out
    fomo_eval.py score --runs runs --out out      (needs pyproj)

`cut` writes rover.obs, base.obs (5 Hz) and nav.rnx per run. The navigation files of
the front rover and the base are joined: from August on the base's has no Galileo or BeiDou.
2024-11-28 is left out, its files do not say which receiver is the front one.

`score` reads out/<run>/track_bridged.csv. The archive has no surveyed base position,
so one shift per day, the median over the epochs graded A, is taken off.
"""

import argparse
import csv
from datetime import datetime, timezone
import glob
from pathlib import Path
import subprocess

import numpy as np

UNIX_TO_GPS = 315964800 - 18
WEEK = 604800
AHEAD_M, RIGHT_M = -0.066, -0.329  # front antenna, emlid_tf.csv of the archive


def day(run):
    return run.name.split("_")[1][:10]


def cut_file(archive, kind, windows, out):
    """Copy the 5 Hz epochs of one receiver file into the runs it covers."""
    names = subprocess.run(["unzip", "-Z1", archive], capture_output=True, text=True, check=True).stdout.split("\n")
    obs = next(n for n in names if n.endswith("O"))
    nav = subprocess.run(["unzip", "-p", archive, next(n for n in names if n.endswith("P"))], capture_output=True, check=True).stdout
    files, minute, base = {}, None, 0
    with subprocess.Popen(["unzip", "-p", archive, obs], stdout=subprocess.PIPE, bufsize=1 << 20) as proc:
        head = []
        for line in proc.stdout:
            head.append(line)
            if b"END OF HEADER" in line:
                break
        current = []
        for line in proc.stdout:
            if line[:1] == b">":
                f, current = line.split(), []
                if line[2:18] != minute:
                    minute = line[2:18]
                    base = datetime(*map(int, f[1:6]), tzinfo=timezone.utc).timestamp()
                tenth = round(float(f[6]) * 10)
                if abs(float(f[6]) * 10 - tenth) < 0.02 and tenth % 2 == 0:
                    for run, first, last in windows:
                        if first <= base + float(f[6]) <= last:
                            if run not in files:
                                (out / run.name).mkdir(parents=True, exist_ok=True)
                                files[run] = open(out / run.name / f"{kind}.obs", "wb")
                                files[run].writelines(head)
                            current.append(files[run])
            for f in current:
                f.write(line)
    for run, f in files.items():
        f.close()
        (out / run.name / f"{kind}.nav").write_bytes(nav)


def cut(a):
    windows = []
    for run in sorted(a.runs.iterdir()):
        lines = (run / "gt.txt").read_text().splitlines()
        if day(run) != "2024-11-28":
            windows.append((run, float(lines[0].split()[0]) + 18 - 60, float(lines[-1].split()[0]) + 18 + 5))
    for kind, pattern in (("rover", "M2_front_2*.zip"), ("base", "Reach_RS3_B*.zip")):
        for archive in sorted(glob.glob(str(a.archive / "*" / pattern))):
            print(archive, flush=True)
            cut_file(archive, kind, windows, a.out)
    for folder in sorted(a.out.iterdir()):
        parts = [(folder / f"{kind}.nav").read_text().splitlines(True) for kind in ("rover", "base")]
        ends = [next(i for i, line in enumerate(p) if "END OF HEADER" in line) + 1 for p in parts]
        (folder / "nav.rnx").write_text("".join(parts[0] + parts[1][ends[1]:]))


def truth(run):
    """Time of week, position (MTM-7), speed and heading of the ground truth."""
    g = np.loadtxt(run / "gt.txt")[:, :3]
    # The truth of this day is in GPS time, 18.0 s off; the wheels say so too.
    t = (g[:, 0] - UNIX_TO_GPS) % WEEK - (18 if day(run) == "2025-03-14" else 0)
    step = np.column_stack([np.interp(t + 0.5, t, c) - np.interp(t - 0.5, t, c) for c in g[:, 1:].T])
    moving = np.hypot(*step.T) > 0.3
    return t, g[:, 1:], np.interp(t, t[moving], np.unwrap(np.arctan2(*step[moving].T))), np.hypot(*step.T)


def score(a):
    import pyproj

    to_map = pyproj.Transformer.from_crs(4326, 2949, always_xy=True)
    runs, shifts = {}, {}
    for folder in sorted(a.out.iterdir()):
        rows = list(csv.DictReader(open(folder / "track_bridged.csv")))
        solved = [r for r in rows if r["lat_deg"]]
        tow, lat, lon, radius = (np.array([float(r[k] or "nan") for r in solved]) for k in ("gps_tow", "lat_deg", "lon_deg", "radius_m"))
        t, at, heading, speed = truth(a.runs / folder.name)
        # Shares count the drive only, not the minute of standing cut before it.
        drive = [r["grade"] for r in rows if t[0] <= float(r["gps_tow"]) <= t[-1]]
        i = np.searchsorted(t, tow).clip(1, len(t) - 1)
        inside = (tow >= t[0]) & (tow <= t[-1]) & (t[i] - t[i - 1] < 1.1)
        h = np.interp(tow, t, heading)
        antenna = np.column_stack([np.interp(tow, t, at[:, 0]) + AHEAD_M * np.sin(h) + RIGHT_M * np.cos(h),
                                   np.interp(tow, t, at[:, 1]) + AHEAD_M * np.cos(h) - RIGHT_M * np.sin(h)])
        d = np.column_stack(to_map.transform(lon, lat)) - antenna
        dt = np.diff(t)
        runs[folder.name] = (d, inside, np.array([r["grade"] for r in solved]), radius, drive,
                             float(np.sum((speed[1:] * dt)[dt < 1.1])), t[-1] - t[0])
    for date in {n.split("_")[1][:10] for n in runs}:
        shifts[date] = np.median(np.concatenate([d[ok & (g == "A")] for n, (d, ok, g, *_) in runs.items() if date in n]), 0)

    def line(name, e):
        e = np.asarray(e)
        q = np.percentile(e, [50, 95, 100])
        return f"{name:30s} {len(e):7d}  median {q[0]:.3f}  p95 {q[1]:.2f}  max {q[2]:.2f} m  within 1 m {100 * np.mean(e <= 1):.1f} %"

    total = {"A": [], "D": []}
    hit, usable, stable, count = [], 0, 0, 0
    for name, (d, ok, grade, radius, drive, *_) in runs.items():
        e = np.hypot(*(d - shifts[name.split("_")[1][:10]]).T)
        for g in total:
            total[g].extend(e[ok & (grade == g)])
        b = ok & (grade == "D")
        hit.extend(e[b] <= radius[b])
        n, a_ = len(drive), drive.count("A")
        u = a_ + drive.count("D")
        stable, usable, count = stable + a_, usable + u, count + n
        print(line(name, e[ok & np.isin(grade, ["A", "D"])]), f"  usable {100 * u / n:.0f} %")
    print(line("all: stable FIX (A)", total["A"]))
    print(line("all: bridged (D)", total["D"]))
    print(line("all: usable (A and D)", total["A"] + total["D"]))
    print(f"{len(runs)} runs, {sum(r[5] for r in runs.values()) / 1000:.1f} km, {sum(r[6] for r in runs.values()) / 3600:.1f} h; "
          f"stable FIX {100 * stable / count:.1f} %, usable {100 * usable / count:.1f} % of {count} epochs; "
          f"bridged epochs inside their 95 % radius {100 * np.mean(hit):.0f} %")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="step", required=True)
    for name in ("cut", "score"):
        p = sub.add_parser(name)
        if name == "cut":
            p.add_argument("--archive", type=Path, required=True)
        p.add_argument("--runs", type=Path, required=True)
        p.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    {"cut": cut, "score": score}[a.step](a)


if __name__ == "__main__":
    main()
