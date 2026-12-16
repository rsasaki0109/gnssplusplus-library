#!/usr/bin/env python3
"""Thin a RINEX 3 mixed broadcast navigation file to a few records per satellite.

For a whole-day sky / visibility prediction the satellite positions only need
to be good to a few kilometres (0.01 deg seen from the ground), so one
Keplerian record every few hours per satellite is enough. GLONASS broadcasts
a position and velocity that is integrated from its reference time, so its
records are kept more often.

  thin_rinex_nav.py BRDC00IGS_R_20242050000_01D_MN.rnx out.nav \\
      --systems GRECJ --kepler-hours 2 --glonass-hours 1

Keeps the header, and the first record of every satellite in each slot of
--kepler-hours (GPS, Galileo, BeiDou, QZSS, NavIC) or --glonass-hours
(GLONASS). SBAS records are dropped unless S is in --systems.
"""
from __future__ import annotations

import argparse
from pathlib import Path


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--systems", default="GRECJ", help="system letters to keep (default GRECJ)")
    ap.add_argument("--kepler-hours", type=float, default=2.0)
    ap.add_argument("--glonass-hours", type=float, default=1.0)
    args = ap.parse_args()

    lines = args.source.read_text(encoding="ascii", errors="replace").splitlines()
    end = next(i for i, line in enumerate(lines) if "END OF HEADER" in line)
    header = lines[: end + 1]
    records: list[list[str]] = []
    for line in lines[end + 1:]:
        if line[:1].strip():
            records.append([line])
        elif records:
            records[-1].append(line)

    seen = set()
    kept = []
    for record in records:
        first = record[0]
        system = first[0]
        if system not in args.systems:
            continue
        hour = int(first[15:17]) + int(first[18:20]) / 60.0
        step = args.glonass_hours if system == "R" else args.kepler_hours
        key = (first[:3], int(first[4:8]), int(first[9:11]), int(first[12:14]), int(hour // step))
        if key in seen:
            continue
        seen.add(key)
        kept.append(record)

    header = [h for h in header if "IONOSPHERIC CORR" not in h or h[:4] in ("GPSA", "GPSB", "GAL ")]
    out = header + [line for record in kept for line in record]
    args.output.write_text("\n".join(out) + "\n", encoding="ascii")
    counts: dict[str, int] = {}
    for record in kept:
        counts[record[0][0]] = counts.get(record[0][0], 0) + 1
    print(f"{len(kept)} records ({', '.join(f'{k} {v}' for k, v in sorted(counts.items()))}) -> "
          f"{args.output} ({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
