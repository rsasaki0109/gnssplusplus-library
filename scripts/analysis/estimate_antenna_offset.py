#!/usr/bin/env python3
"""Antenna offset (forward, left, up) from the point of the truth, for a data set that does not publish it.

Takes the RTK FIXED positions of ``gnss solve`` (no IMU, so no lever arm goes in) minus the truth, turned into the
vehicle frame with the truth's attitude, and prints the median. The rule for accepting it is in
docs/doppler_robust_holdout.md.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from statistics import median

FIXED = "4"
MIN_FIXED = 30
MAX_APART_M = 0.30  # between the medians of any two heading sectors
SECTOR_DEG = 45.0
MIN_FIXED_IN_SECTOR = 10
MAX_TIME_APART_S = 0.03
MIN_HEADING_SPREAD_DEG = 60.0  # between the median headings of the sectors


def to_vehicle(dx: tuple[float, float, float], row: dict[str, float]) -> tuple[float, float, float]:
    """ECEF difference to forward, left, up; roll right side down, pitch nose up, heading from north clockwise."""
    lat, lon = math.radians(row["lat"]), math.radians(row["lon"])
    east = -math.sin(lon) * dx[0] + math.cos(lon) * dx[1]
    radial = math.cos(lon) * dx[0] + math.sin(lon) * dx[1]
    north = -math.sin(lat) * radial + math.cos(lat) * dx[2]
    down = -(math.cos(lat) * radial + math.sin(lat) * dx[2])
    roll, pitch, yaw = (math.radians(row[k]) for k in ("roll", "pitch", "heading"))
    level_f = math.cos(yaw) * north + math.sin(yaw) * east
    right = -math.sin(yaw) * north + math.cos(yaw) * east
    forward = math.cos(pitch) * level_f - math.sin(pitch) * down
    level_d = math.sin(pitch) * level_f + math.cos(pitch) * down
    return (forward, -(math.cos(roll) * right + math.sin(roll) * level_d),
            math.sin(roll) * right - math.cos(roll) * level_d)


def heading_spread_deg(headings: list[float]) -> float:
    """Smallest arc that holds all headings."""
    turned = sorted(h % 360.0 for h in headings)
    gaps = [b - a for a, b in zip(turned, turned[1:])] + [turned[0] + 360.0 - turned[-1]]
    return 360.0 - max(gaps)


def estimate(reference: list[dict[str, float]], fixes: list[tuple[float, tuple[float, float, float]]]) -> dict:
    """``fixes``: (time of week, ECEF). Reference rows need tow, x, y, z, lat, lon, roll, pitch, heading."""
    by_time = {round(r["tow"], 1): r for r in reference}
    offsets, headings = [], []
    for tow, xyz in fixes:
        row = by_time.get(round(tow, 1))
        if row is None or abs(row["tow"] - tow) > MAX_TIME_APART_S:
            continue
        offsets.append(to_vehicle((xyz[0] - row["x"], xyz[1] - row["y"], xyz[2] - row["z"]), row))
        headings.append(row["heading"])
    out: dict = {"epochs": len(offsets), "accepted": False}
    if len(offsets) < 2:
        return out
    # A wrong FIX held through a stop is as steady as a right one, but turns with the car only if it is right.
    sectors: dict[int, list[int]] = {}
    for i, heading in enumerate(headings):
        sectors.setdefault(int(heading % 360.0 // SECTOR_DEG), []).append(i)
    groups = [g for g in sectors.values() if len(g) >= MIN_FIXED_IN_SECTOR]
    middle = [[median(offsets[i][k] for i in g) for k in range(3)] for g in groups]
    out.update(offset_flu_m=[median(o[k] for o in offsets) for k in range(3)], sectors=len(groups))
    if len(groups) < 2:
        return out
    out.update(sectors_apart_m=max(math.dist(a, b) for a in middle for b in middle),
               heading_spread_deg=heading_spread_deg([median(headings[i] % 360.0 for i in g) for g in groups]))
    out["accepted"] = (len(offsets) >= MIN_FIXED and out["sectors_apart_m"] <= MAX_APART_M
                       and out["heading_spread_deg"] >= MIN_HEADING_SPREAD_DEG)
    return out


def read_reference(path: Path) -> list[dict[str, float]]:
    names = {"tow": "GPS TOW (s)", "lat": "Latitude (deg)", "lon": "Longitude (deg)", "x": "ECEF X (m)",
             "y": "ECEF Y (m)", "z": "ECEF Z (m)", "roll": "Roll (deg)", "pitch": "Pitch (deg)",
             "heading": "Heading (deg)"}
    with path.open(encoding="utf-8") as stream:
        rows = csv.DictReader(stream, skipinitialspace=True)
        return [{k: float(row[name]) for k, name in names.items()} for row in rows]


def read_fixed(path: Path) -> list[tuple[float, tuple[float, float, float]]]:
    rows = (line.split() for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip() and not line.startswith("%"))
    return [(float(r[1]), (float(r[2]), float(r[3]), float(r[4]))) for r in rows if r[8] == FIXED]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--reference", type=Path, required=True, help="reference.csv at the point of the truth")
    parser.add_argument("--rtk-pos", type=Path, required=True, help=".pos file of gnss solve")
    args = parser.parse_args()
    out = estimate(read_reference(args.reference), read_fixed(args.rtk_pos))
    print(" ".join(f"{k}={[round(x, 3) for x in v] if isinstance(v, list) else v}" for k, v in out.items()))
    return 0 if out["accepted"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
