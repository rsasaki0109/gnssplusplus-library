#!/usr/bin/env python3
"""Whether a map of what the antennas add (gnss multi-antenna --antenna-map) helps on a real recording.

    python3 scripts/analysis/cut_turntable_sample.py --obs A1.obs ... A5.obs --nav brdc.rnx --start 329175 --end 337560 --step 2 --output cut
    python3 scripts/analysis/study_antenna_map_turntable.py cut

The recording is that of Kapralov and Kozlov (docs/multi_antenna_attitude.md): five antennas on a board that stands still seven
times, in four headings.  For every standstill the map comes from the six others.  There is no true attitude, so two groups of antennas
that share only one, A1 A2 A5 and A3 A4 A5, are compared with each other: roll, pitch and heading should be the same.
"""

import argparse
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import numpy as np

GNSS = [sys.executable, str(Path(__file__).resolve().parents[2] / "apps" / "gnss.py")]
WEEK = datetime(2023, 7, 30)
STANDS = [(329176, 330552), (330570, 331594), (331622, 332794), (332828, 334470), (334496, 335538), (335562, 336530), (336550, 337560)]
PLACES = ["0,0,0", "0.8754,0,0.004", "0.8777,-0.315,0.0023", "0.0007,-0.315,0.0063", "0.2892,-0.157,0.0985"]
GROUPS = [(0, 1, 4), (2, 3, 4)]


def part(source: Path, folder: Path, stands, step: int) -> None:
    folder.mkdir()
    for k in range(1, 6):
        out, header, keep = [], True, False
        for line in (source / f"ant{k}.obs").read_text().splitlines(keepends=True):
            if header:
                out.append(line)
                header = "END OF HEADER" not in line
                continue
            if line[0] == ">":
                p = line.split()
                tow = (datetime(*map(int, p[1:6])) - WEEK).total_seconds() + float(p[6])
                keep = round(tow) % step == 0 and any(a <= tow <= b for a, b in stands)
            if keep:
                out.append(line)
        (folder / f"ant{k}.obs").write_text("".join(out))


def solve(nav: Path, folder: Path, antennas, out: Path, *more) -> dict[int, np.ndarray]:
    given = [x for a in antennas for x in ("--obs", str(folder / f"ant{a + 1}.obs"), "--antenna", PLACES[a])]
    subprocess.run([*GNSS, "multi-antenna", "--nav", str(nav), "--out", str(out), "--quiet", *given, *map(str, more)], check=True)
    rows = np.genfromtxt(out, delimiter=",", names=True)
    return {round(r["tow"]): np.array([r["roll_deg"], r["pitch_deg"], r["heading_deg"]]) for r in rows}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path, help="output of cut_turntable_sample.py")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    nav = args.folder / "igs.nav"

    def stand(i: int):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            part(args.folder, work / "others", [s for j, s in enumerate(STANDS) if j != i], 4)
            part(args.folder, work / "this", [STANDS[i]], 16)
            solve(nav, work / "others", range(5), work / "x.csv", "--antenna-map-out", work / "all.map")
            title, size, *lines = (work / "all.map").read_text().splitlines()
            found = []
            for g, group in enumerate(GROUPS):
                rows = [",".join(line.split(",")[a] for a in group) for line in lines]
                (work / f"{g}.map").write_text("\n".join([title, f"{size.split(',')[0]},{len(group)}", *rows]) + "\n")
                found.append([solve(nav, work / "this", group, work / "x.csv", *more) for more in ((), ("--antenna-map", work / f"{g}.map"))])
            # Without and with a map: only epochs that both have, for a fair comparison.
            times = sorted(set.intersection(*(set(f) for pair in found for f in pair)))
            return [(np.array([found[0][m][t] - found[1][m][t] for t in times]) + 180) % 360 - 180 for m in (0, 1)], [len(set(found[0][m]) & set(found[1][m])) for m in (0, 1)]

    with ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(stand, range(len(STANDS))))
    for m, name in enumerate(("without a map", "with the map")):
        stands = [r[0][m] for r in results]
        every = np.concatenate(stands)
        print(f"{name:14} epochs with both groups {sum(r[1][m] for r in results)}; roll, pitch, heading apart (deg): median",
              np.round(np.median(np.abs(every), 0), 2), "95 %", np.round(np.percentile(np.abs(every), 95, 0), 2))
        print("   median of each standstill, roll:", np.round([np.median(s[:, 0]) for s in stands], 1))


if __name__ == "__main__":
    main()
