#!/usr/bin/env python3
"""Move the positions of a reference.csv (PPC layout) from the point of the truth to the antenna.

The offset is forward, left, up in metres, turned with the truth's roll, pitch and heading. Attitude, velocity and
quality are copied as they are. The lever arm of the IMU has to be given to the fusion separately.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

LAT, LON, HEIGHT = "Latitude (deg)", "Longitude (deg)", "Ellipsoid Height (m)"
XYZ = ("ECEF X (m)", "ECEF Y (m)", "ECEF Z (m)")
A, E2 = 6378137.0, 6.69437999014e-3


def shift_ecef(offset: tuple[float, float, float], lat: float, lon: float, roll: float, pitch: float,
               heading: float) -> tuple[float, float, float]:
    """Forward, left, up to ECEF; degrees, roll right side down, pitch nose up, heading clockwise from north."""
    lat, lon, r, p, h = map(math.radians, (lat, lon, roll, pitch, heading))
    forward, right, down = offset[0], -offset[1], -offset[2]
    right, down = math.cos(r) * right - math.sin(r) * down, math.sin(r) * right + math.cos(r) * down
    forward, down = math.cos(p) * forward + math.sin(p) * down, math.cos(p) * down - math.sin(p) * forward
    north = math.cos(h) * forward - math.sin(h) * right
    east = math.sin(h) * forward + math.cos(h) * right
    radial = -math.sin(lat) * north - math.cos(lat) * down
    return (math.cos(lon) * radial - math.sin(lon) * east, math.sin(lon) * radial + math.cos(lon) * east,
            math.cos(lat) * north - math.sin(lat) * down)


def geodetic(x: float, y: float, z: float) -> tuple[float, float, float]:
    distance = math.hypot(x, y)
    lat = math.atan2(z, distance * (1 - E2))
    for _ in range(6):
        n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
        lat = math.atan2(z + E2 * n * math.sin(lat), distance)
    n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    height = distance * math.cos(lat) + z * math.sin(lat) - A * A / n
    return math.degrees(lat), math.degrees(math.atan2(y, x)), height


def move(row: dict[str, str], offset: tuple[float, float, float]) -> dict[str, str]:
    value = {k: float(row[k]) for k in (LAT, LON, "Roll (deg)", "Pitch (deg)", "Heading (deg)", *XYZ)}
    shift = shift_ecef(offset, value[LAT], value[LON], *(value[k] for k in ("Roll (deg)", "Pitch (deg)", "Heading (deg)")))
    xyz = [value[k] + s for k, s in zip(XYZ, shift)]
    lat, lon, height = geodetic(*xyz)
    return {**row, LAT: f"{lat:.10f}", LON: f"{lon:.10f}", HEIGHT: f"{height:.4f}", **{k: f"{v:.4f}" for k, v in zip(XYZ, xyz)}}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--offset-flu", required=True, metavar="F,L,U", help="antenna from the point of the truth (m)")
    args = parser.parse_args()
    offset = tuple(float(v) for v in args.offset_flu.split(","))
    if len(offset) != 3 or args.out.exists():
        parser.error("--offset-flu needs three numbers, and --out must not exist")
    with args.reference.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        rows = [move(row, offset) for row in reader]
    with args.out.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, reader.fieldnames, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
