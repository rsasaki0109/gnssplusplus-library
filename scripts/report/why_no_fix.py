#!/usr/bin/env python3
"""Why is there so little RTK FIX in this log? Change one thing at a time and solve it again.

Solves a recorded log as it is, then once without each satellite, without the second frequency
of each system, and with each of a list of solver settings. Prints what gives more FIX and what
FIX depends on:

    why_no_fix.py --rover rover.obs --base base.obs --nav base.nav --out-dir why

With some forty tries one of them looks good by luck. So a change counts as a help only if it
gives at least 10 % more FIX in the first half of the log AND in the second half.

More FIX is not the same as right FIX. With --reference (PPC layout: tow,week,lat,lon,...) FIX
further than 0.5 m from it are counted too; without one, check a change before relying on it.

Rover and base are RINEX 3. Everything after "--" goes to every gnss_solve run, for example
"-- --base-ecef X Y Z". Writes why.json.
"""

import argparse
import csv
import datetime
import json
import math
import subprocess
import sys
import tempfile
from bisect import bisect_left
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import rtk_plan

GAIN = 1.10
SETTINGS = {
    "no Doppler slip check": ("--doppler-slip-threshold", "1000"),
    "no code slip check": ("--code-slip-threshold", "1000"),
    "restart after 60 epochs without FIX": ("--max-consec-nonfix-reset", "60"),
    "elevation mask 5 deg": ("--elevation-mask-deg", "5"),
    "elevation mask 25 deg": ("--elevation-mask-deg", "25"),
    "ratio test 2": ("--ratio", "2"),
    "weak signals count less": ("--rtk-snr-weighting",),
    "looser carrier noise": ("--carrier-phase-sigma", "0.005"),
    "half-cycle flags ignored": ("--no-half-cycle-lli",),
    "no wide-lane step": ("--no-wide-lane-ar",),
}


def read_rover(path):
    """Header lines, epochs as [epoch line, satellite lines], and the observation types per system."""
    lines = path.read_text(errors="replace").splitlines()
    end = next((i for i, line in enumerate(lines) if "END OF HEADER" in line), None)
    if end is None or not lines[0][:9].strip().startswith("3"):
        raise SystemExit(f"{path}: not a RINEX 3 observation file")
    types, system = {}, ""
    for line in lines[:end]:
        if line[60:].startswith("SYS / # / OBS TYPES"):
            system = line[0] if line[0] != " " else system
            types.setdefault(system, []).extend(line[7:60].split())
    epochs = []
    for line in lines[end + 1:]:
        if line.startswith(">"):
            epochs.append([line, []])
        elif epochs and line:
            epochs[-1][1].append(line)
    return lines[:end + 1], epochs, types


def bands(types):
    """Carrier bands of a system in file order: the first one is kept, the others can be left out."""
    return list(dict.fromkeys(t[1] for t in types if t[0] == "L"))


def write_rover(path, log, satellite=None, system=None):
    """The log without one satellite, or without the further carrier bands of one system."""
    header, epochs, types = log
    drop = []
    if system:
        first = bands(types[system])[0]
        drop = [i for i, t in enumerate(types[system]) if t[1] != first]
    with open(path, "w") as f:
        f.write("\n".join(header) + "\n")
        for head, rows in epochs:
            if head[31:32] > "1":  # event records keep their lines
                f.write("\n".join([head, *rows]) + "\n")
                continue
            kept = [r for r in rows if r[:3].replace(" ", "0") != satellite]
            f.write(f"{head[:32]}{len(kept):3d}{head[35:]}\n")
            for r in kept:
                if r[0] == system:
                    r = r.ljust(3 + 16 * len(types[system]))
                    for i in drop:
                        r = r[:3 + 16 * i] + " " * 16 + r[19 + 16 * i:]
                    r = r.rstrip()
                f.write(r + "\n")


def fixes(pos):
    with open(pos) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith("%")]
    return [(float(r[1]), float(r[5]), float(r[6])) for r in rows if int(r[8]) == 4]


def wrong(found, reference):
    times, count = [r[0] for r in reference], 0
    for t, lat, lon in found:
        i = bisect_left(times, t)
        if not 0 < i < len(times):
            continue
        a, b = reference[i - 1], reference[i]
        k = (t - a[0]) / ((b[0] - a[0]) or 1.0)
        north = (lat - a[1] - k * (b[1] - a[1])) * 111_200
        east = (lon - a[2] - k * (b[2] - a[2])) * 111_320 * math.cos(math.radians(lat))
        count += math.hypot(north, east) > 0.5
    return count


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    more = []
    if "--" in argv:
        argv, more = argv[:argv.index("--")], argv[argv.index("--") + 1:]
    q = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("--rover", "--base", "--nav", "--out-dir"):
        q.add_argument(name, type=Path, required=True)
    q.add_argument("--reference", type=Path)
    q.add_argument("--apps", type=Path, default=rtk_plan.ROOT / "build/apps")
    q.add_argument("--jobs", type=int, default=3)
    q.add_argument("--only", choices=("satellites", "settings"), help="try only these")
    a = q.parse_args(argv)
    a.out_dir.mkdir(parents=True, exist_ok=True)
    log = read_rover(a.rover)
    if not log[1]:
        raise SystemExit(f"{a.rover}: no epochs")
    satellites = sorted({r[:3].replace(" ", "0") for _, rows in log[1] for r in rows if r[0] in "GECJ"})
    systems = [s for s in "GECJ" if len(bands(log[2].get(s, []))) > 1 and any(x[0] == s for x in satellites)]
    reference = None
    if a.reference:
        with open(a.reference, newline="") as f:
            reference = [(float(r[0]), float(r[2]), float(r[3])) for r in list(csv.reader(f))[1:]]

    tries = [("as recorded", {}, ())]
    if a.only != "satellites":
        tries += [(name, {}, options) for name, options in SETTINGS.items()]
    if a.only != "settings":
        tries += [(f"without second frequency of {s}", {"system": s}, ()) for s in systems]
        tries += [(f"without {s}", {"satellite": s}, ()) for s in satellites]

    with tempfile.TemporaryDirectory(dir=a.out_dir) as tmp:
        def solve(job):
            i, (name, change, options) = job
            rover, pos = a.rover, Path(tmp) / f"{i}.pos"
            if change:
                rover = Path(tmp) / f"{i}.obs"
                write_rover(rover, log, **change)
            done = subprocess.run([str(x) for x in (a.apps / "gnss_solve", "--rover", rover, "--base", a.base,
                                                    "--nav", a.nav, *rtk_plan.SOLVER, *more, *options, "--out", pos)],
                                  capture_output=True, text=True)
            if change:
                rover.unlink()
            if done.returncode:
                raise SystemExit(f"gnss_solve failed ({name}): {done.stderr.strip()[-400:]}")
            return name, fixes(pos)

        with ThreadPoolExecutor(a.jobs) as pool:
            results = list(pool.map(solve, enumerate(tries)))

    def tow(head):
        # Seconds of the GPS week from a RINEX epoch line
        y, m, d, hh, mm = (int(v) for v in head[1:].split()[:5])
        days = (datetime.date(y, m, d) - datetime.date(1980, 1, 6)).days
        return days % 7 * 86400 + hh * 3600 + mm * 60 + float(head[1:].split()[5])

    middle = (tow(log[1][0][0]) + tow(log[1][-1][0])) / 2
    rows = []
    for name, found in results:
        first = sum(t < middle for t, _, _ in found)
        rows.append({"change": name, "fix": len(found), "fix_first_half": first, "fix_second_half": len(found) - first,
                     "wrong_fix": wrong(found, reference) if reference else None})
    plain, others = rows[0], sorted(rows[1:], key=lambda r: -r["fix"])

    def both(row, holds):
        return all(holds(row[k], plain[k]) for k in ("fix_first_half", "fix_second_half"))

    helps = [r for r in others if both(r, lambda new, old: new > GAIN * old and new - old >= 10)]
    needed = [r for r in reversed(others) if both(r, lambda new, old: new * GAIN < old)]
    epochs = len(log[1])
    (a.out_dir / "why.json").write_text(json.dumps(
        {"schema": "why_no_fix.v1", "epochs": epochs, "as_recorded": plain, "tried": others,
         "helps": [r["change"] for r in helps], "fix_depends_on": [r["change"] for r in needed]}, indent=1) + "\n")

    def text(r):
        bad = "" if r["wrong_fix"] is None else f", {r['wrong_fix']} of them off by more than 0.5 m"
        return (f"{r['change']}: FIX {r['fix']} of {epochs} ({100 * r['fix'] / epochs:.0f} %; "
                f"halves {r['fix_first_half']} + {r['fix_second_half']}){bad}")

    print(text(plain))
    print(f"More FIX in both halves ({len(helps)} of {len(others)} changes):" if helps
          else f"None of {len(others)} changes gives clearly more FIX in both halves.")
    for r in helps:
        print("  " + text(r))
    if needed:
        print("Clearly fewer FIX in both halves, so FIX depends on what was changed:")
        for r in needed[:5]:
            print("  " + text(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
