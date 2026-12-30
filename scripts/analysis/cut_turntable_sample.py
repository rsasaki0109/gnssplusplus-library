#!/usr/bin/env python3
"""Cut the browser sample tests/fixtures/multi_antenna_turntable out of the recording of Kapralov and Kozlov.

    python3 -I scripts/analysis/cut_turntable_sample.py --obs A1.obs A2.obs A3.obs A4.obs A5.obs --nav brdc.rnx \\
        --start 331585 --end 331645 --step 0.2 --output tests/fixtures/multi_antenna_turntable

Keeps GPS and Galileo L1/E1 (C1C L1C D1C S1C) at every --step seconds of the GPS week, digits unchanged, and the
ephemerides of those satellites within two hours.  The recording: docs/multi_antenna_attitude.md.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timedelta
from pathlib import Path

WEEK = datetime(2023, 7, 30)  # GPS week 2273
CODES = ["C1C", "L1C", "D1C", "S1C"]
CREDIT = ["Part of the supplement of F. Kapralov, A. Kozlov,",
          "Sensors 2025, 25(21):6761, doi 10.3390/s25216761, CC BY 4.0.",
          "Changed: shorter, thinned out, GPS and Galileo L1/E1 only."]


def head(text: str, label: str) -> str:
    return f"{text:<60}{label}\n"


def cut_obs(source: Path, target: Path, start: float, end: float, step: float) -> set[str]:
    order: dict[str, list[int]] = {}
    seen: set[str] = set()
    out: list[str] = []
    with source.open() as f:
        for line in f:
            label = line[60:].strip()
            if label == "SYS / # / OBS TYPES" and line[0] in "GE":
                names = line[7:60].split()
                order[line[0]] = [names.index(c) for c in CODES]
            elif label == "END OF HEADER":
                break
        for line in f:
            if line[0] != ">":
                continue
            p = line.split()
            tow = (datetime(*map(int, p[1:6])) - WEEK).total_seconds() + float(p[6])
            rows = [next(f) for _ in range(int(p[8]))]
            if tow < start - 1e-3 or abs(tow / step - round(tow / step)) * step > 1e-3:
                continue
            if tow > end + 1e-3:
                break
            kept = []
            for row in rows:
                if row[0] in order:
                    values = [row[3 + 16 * i:19 + 16 * i].rstrip("\n").ljust(16) for i in order[row[0]]]
                    if values[1].strip():
                        kept.append((row[:3] + "".join(values)).rstrip() + "\n")
                        seen.add(row[:3])
            out.append(f"{line[:32]}{len(kept):3d}{line[35:].rstrip()}\n")
            out += kept
    first = WEEK + timedelta(seconds=start)
    header = [head("     3.04           OBSERVATION DATA    M", "RINEX VERSION / TYPE"),
              head("cut_turntable_sample", "PGM / RUN BY / DATE"),
              *(head(c, "COMMENT") for c in CREDIT),
              head(source.stem, "MARKER NAME"),
              *(head(f"{s}    4 {' '.join(CODES)}", "SYS / # / OBS TYPES") for s in sorted(order, reverse=True)),
              head(f"{step:10.3f}", "INTERVAL"),
              head(f"{first:  %Y    %m    %d    %H    %M}{first.second:5d}.0000000     GPS", "TIME OF FIRST OBS"),
              head("", "END OF HEADER")]
    target.write_text("".join(header + out))
    return seen


def cut_nav(source: Path, target: Path, satellites: set[str], start: float, end: float) -> None:
    out = [head("     3.05           N: GNSS NAV DATA    M: MIXED", "RINEX VERSION / TYPE"),
           head("cut_turntable_sample", "PGM / RUN BY / DATE"),
           head("Part of the IGS broadcast ephemerides of 2023-08-02", "COMMENT"), head("", "END OF HEADER")]
    lines = source.read_text().splitlines(keepends=True)
    i = next(n for n, line in enumerate(lines) if "END OF HEADER" in line) + 1
    while i < len(lines):
        j = i + 1
        while j < len(lines) and lines[j][0] == " ":
            j += 1
        if lines[i][:3] in satellites:
            tow = (datetime(*map(int, lines[i][4:23].split())) - WEEK).total_seconds()
            if start - 7200 <= tow <= end + 7200:
                out += lines[i:j]
        i = j
    target.write_text("".join(out))


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--obs", type=Path, nargs="+", required=True)
    p.add_argument("--nav", type=Path, required=True)
    p.add_argument("--start", type=float, required=True)
    p.add_argument("--end", type=float, required=True)
    p.add_argument("--step", type=float, default=0.2)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    seen: set[str] = set()
    for i, source in enumerate(a.obs, 1):
        seen |= cut_obs(source, a.output / f"ant{i}.obs", a.start, a.end, a.step)
    cut_nav(a.nav, a.output / "igs.nav", seen, a.start, a.end)


if __name__ == "__main__":
    main()
