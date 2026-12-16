#!/usr/bin/env python3
"""UrbanNav Hong Kong skymask -> NLOS weight CSV for `gnss solve --nlos-weights`.

The UrbanNav Hong Kong releases (IPNL-POLYU/UrbanNavDataset) ship a "Skymask"
CSV per run: a 2 m grid of points, each with the building elevation angle for
the 361 azimuths 0..360 deg derived from a 3D city model:

    Latitude(deg),Longitude(deg),Altitude(m),Skymask(1*361,deg)

For each epoch and satellite of a `gnss visibility --csv` file this script takes
the receiver position at that epoch (a PPC-layout reference.csv, or a
libgnss++ .pos solution for a non-oracle run), finds the nearest skymask point
and writes los_prob = 1 when the satellite elevation is above the mask at its
azimuth (plus --margin-deg), else 0:

    tow,sat,los_prob,azimuth_deg,elevation_deg,mask_deg,grid_distance_m

Epochs without a position within --max-dt and positions farther than
--max-grid-distance from the grid get no row (line-of-sight for the solver).
Needs numpy and scipy. Input files are read as data only.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def ecef_to_lat_lon(x: float, y: float, z: float) -> tuple[float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(6):
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon)


def read_positions(path: Path, fixed_only: bool) -> tuple[list[float], list[tuple[float, float]]]:
    """(tows, (lat, lon)) sorted by tow, from a PPC reference.csv or a .pos file."""
    rows: list[tuple[float, float, float]] = []
    with path.open("r", encoding="utf-8", errors="replace") as stream:
        if path.suffix.lower() == ".csv":
            reader = csv.reader(stream)
            header = [cell.strip() for cell in next(reader)]
            i_tow = header.index("GPS TOW (s)")
            i_lat = header.index("Latitude (deg)")
            i_lon = header.index("Longitude (deg)")
            for cells in reader:
                if len(cells) > max(i_tow, i_lat, i_lon):
                    rows.append((float(cells[i_tow]), float(cells[i_lat]), float(cells[i_lon])))
        else:
            for line in stream:
                if line.startswith("%") or not line.strip():
                    continue
                fields = line.split()
                if len(fields) < 9:
                    continue
                status = int(fields[8])
                if status <= 0 or (fixed_only and status != 4):
                    continue
                lat, lon = ecef_to_lat_lon(float(fields[2]), float(fields[3]), float(fields[4]))
                rows.append((float(fields[1]), lat, lon))
    rows.sort()
    return [r[0] for r in rows], [(r[1], r[2]) for r in rows]


def load_skymask(path: Path) -> tuple[np.ndarray, np.ndarray]:
    data = np.genfromtxt(path, delimiter=",", skip_header=1)
    data = data[np.isfinite(data).all(axis=1)]
    if data.shape[1] != 3 + 361:
        raise ValueError(f"expected 3 + 361 columns in {path}, got {data.shape[1]}")
    return data[:, 0:2], data[:, 3:]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--skymask", type=Path, required=True)
    parser.add_argument("--visibility", type=Path, required=True, help="gnss visibility --csv output")
    parser.add_argument("--positions", type=Path, required=True,
                        help="reference.csv (PPC layout) or a libgnss++ .pos solution")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--fixed-only", action="store_true", help=".pos input: use FIXED epochs only")
    parser.add_argument("--max-dt", type=float, default=0.5, help="position/epoch pairing tolerance (s)")
    parser.add_argument("--max-grid-distance", type=float, default=5.0, help="metres to the nearest grid point")
    parser.add_argument("--margin-deg", type=float, default=0.0,
                        help="satellite must clear the mask by this many degrees to count as LOS")
    args = parser.parse_args()

    latlon, masks = load_skymask(args.skymask)
    lat0 = math.radians(float(latlon[:, 0].mean()))
    scale = np.array([110540.0, 111320.0 * math.cos(lat0)])
    tree = cKDTree(latlon * scale)

    tows, positions = read_positions(args.positions, args.fixed_only)
    if not tows:
        print(f"error: no positions in {args.positions}", file=sys.stderr)
        return 1

    def position_at(tow: float):
        i = bisect_left(tows, tow)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(tows) and abs(tows[j] - tow) <= args.max_dt:
                if best is None or abs(tows[j] - tow) < abs(tows[best] - tow):
                    best = j
        return None if best is None else positions[best]

    cache: dict[float, tuple[int, float] | None] = {}
    rows = nlos = no_position = off_grid = 0
    with args.visibility.open("r", encoding="utf-8") as source, args.out.open("w", encoding="utf-8") as sink:
        sink.write("tow,sat,los_prob,azimuth_deg,elevation_deg,mask_deg,grid_distance_m\n")
        for record in csv.DictReader(source):
            tow = float(record["tow"])
            if tow not in cache:
                pos = position_at(tow)
                if pos is None:
                    cache[tow] = None
                    no_position += 1
                else:
                    distance, index = tree.query(np.array(pos) * scale)
                    if distance > args.max_grid_distance:
                        cache[tow] = None
                        off_grid += 1
                    else:
                        cache[tow] = (int(index), float(distance))
            hit = cache[tow]
            if hit is None:
                continue
            azimuth = float(record["azimuth_deg"]) % 360.0
            elevation = float(record["elevation_deg"])
            mask = float(masks[hit[0], int(round(azimuth)) % 361])
            los = 1.0 if elevation > mask + args.margin_deg else 0.0
            nlos += los == 0.0
            rows += 1
            sink.write(f"{tow:.3f},{record['satellite']},{los:.1f},{azimuth:.2f},{elevation:.2f},"
                       f"{mask:.1f},{hit[1]:.2f}\n")
    epochs = len(cache)
    print(f"epochs {epochs} (no position {no_position}, off grid {off_grid}); "
          f"rows {rows}, NLOS {nlos} ({100.0 * nlos / max(rows, 1):.1f} %)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
