#!/usr/bin/env python3
"""Blank every Doppler observation of a RINEX 3 observation file; nothing else changes.

    python3 scripts/analysis/strip_rinex_doppler.py rover.obs rover_no_doppler.obs
"""

from __future__ import annotations

import sys


def strip(lines: list[str]) -> list[str]:
    columns: dict[str, list[int]] = {}
    out, system, header = [], "", True
    for line in lines:
        if header:
            if line[60:].startswith("RINEX VERSION") and not line[:9].strip().startswith("3"):
                raise ValueError("only RINEX 3 is supported")
            if line[60:].startswith("SYS / # / OBS TYPES"):
                system = line[0].strip() or system
                columns.setdefault(system, []).extend(int(t.startswith("D")) for t in line[7:58].split())
            header = not line[60:].startswith("END OF HEADER")
        elif line[0] not in "> ":
            body = line.rstrip("\r\n")
            for i, is_doppler in enumerate(columns.get(line[0], [])):
                start = 3 + 16 * i
                if is_doppler and len(body) > start:
                    body = body[:start] + " " * len(body[start:start + 16]) + body[start + 16:]
            line = body.rstrip() + "\n"
        out.append(line)
    return out


if __name__ == "__main__":
    with open(sys.argv[1], encoding="ascii", errors="replace", newline="") as source:
        converted = strip(source.readlines())
    with open(sys.argv[2], "w", encoding="ascii", errors="replace", newline="") as target:
        target.writelines(converted)
