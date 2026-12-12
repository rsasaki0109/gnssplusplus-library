#!/usr/bin/env python3
"""Score libgnss++ and MRTKLIB CLAS runs on PPC under identical rules.

Both solvers are matched to the PPC reference.csv, the first 60 matched epochs
of each run are discarded (MRTKLIB compare_ppc), and FIX is libgnss++ status 6
or NMEA GGA quality 4.  p68 is numpy.percentile(h_fix, 68), MRTKLIB's "1 sigma".

The CLAS solution is in the current epoch of the Japanese datum while the
Nagoya reference is JGD2011 at its original epoch.  With --semidyna (GSI's
SemiDyna2024.par) the Nagoya errors are scored after removing the
current-minus-original shift at the run's median reference position (about
E +0.37 m, N -0.23 m), for both solvers.  Tokyo needs no shift.

Usage:
  score_ppc_clas_vs_mrtklib.py --dataset PPC-Dataset --semidyna SemiDyna2024.par \
      libgnss=lib:output/clas_profile mrtklib=nmea:mrtk/v0.7.19

A lib: directory holds <city>_<run>.pos files; an nmea: directory holds one
NMEA file per run whose name contains <city>_<run>.
"""
from __future__ import annotations

import argparse
import bisect
import math
from pathlib import Path

import numpy as np

RUNS = ("tokyo_run1", "tokyo_run2", "tokyo_run3",
        "nagoya_run1", "nagoya_run2", "nagoya_run3")
SKIP = 60
GPS_UTC_LEAP_S = 18.0
TOL_S = 0.15
A_WGS84 = 6378137.0
E2_WGS84 = 6.69437999014e-3


def blh_to_ecef(lat_deg: float, lon_deg: float, h: float) -> np.ndarray:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = A_WGS84 / math.sqrt(1.0 - E2_WGS84 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon),
                     (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1.0 - E2_WGS84) + h) * math.sin(lat)])


def ecef_to_enu(d: np.ndarray, lat_deg: float, lon_deg: float) -> np.ndarray:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sl, cl, sp, cp = math.sin(lon), math.cos(lon), math.sin(lat), math.cos(lat)
    return np.array([-sl * d[0] + cl * d[1],
                     -sp * cl * d[0] - sp * sl * d[1] + cp * d[2],
                     cp * cl * d[0] + cp * sl * d[1] + sp * d[2]])


def read_reference(path: Path) -> list[tuple[float, float, float, float]]:
    """(gps_tow, lat, lon, h) rows of a PPC reference.csv, sorted by time."""
    rows = []
    for line in path.read_text().splitlines():
        fields = line.split(",")
        try:
            rows.append((float(fields[0]), float(fields[2]), float(fields[3]), float(fields[4])))
        except (ValueError, IndexError):
            continue
    return sorted(rows)


def read_libgnss_pos(path: Path) -> list[tuple[float, np.ndarray, bool]]:
    """(gps_tow, ecef, fixed) rows of a libgnss++ .pos file."""
    rows = []
    for line in path.read_text().splitlines():
        if not line or line.startswith("%"):
            continue
        p = line.split()
        rows.append((float(p[1]), np.array([float(p[2]), float(p[3]), float(p[4])]), int(p[8]) == 6))
    return rows


def read_nmea(path: Path) -> list[tuple[float, np.ndarray, bool]]:
    """(gps_tow mod one day, ecef, fixed) rows of NMEA GGA sentences."""
    rows = []
    for line in path.read_text(errors="replace").splitlines():
        f = line.split("*")[0].split(",")
        if len(f) < 12 or not f[0].endswith("GGA") or not f[2] or not f[4] or not f[6]:
            continue
        quality = int(f[6])
        if quality == 0:
            continue
        sod = int(f[1][0:2]) * 3600 + int(f[1][2:4]) * 60 + float(f[1][4:])
        lat = int(f[2][:2]) + float(f[2][2:]) / 60.0
        lon = int(f[4][:3]) + float(f[4][3:]) / 60.0
        lat = -lat if f[3] == "S" else lat
        lon = -lon if f[5] == "W" else lon
        h = float(f[9]) + float(f[11] or 0.0)
        rows.append(((sod + GPS_UTC_LEAP_S) % 86400.0, blh_to_ecef(lat, lon, h), quality == 4))
    return rows


def match(reference, solution, day_wrap: bool):
    """Pair each solution epoch with the reference epoch within TOL_S."""
    keys = [r[0] % 86400.0 if day_wrap else r[0] for r in reference]
    order = np.argsort(keys)
    keys = [keys[i] for i in order]
    pairs = []
    for t, xyz, fixed in solution:
        i = bisect.bisect_left(keys, t)
        for j in (i - 1, i):
            if 0 <= j < len(keys):
                dt = t - keys[j]
                if day_wrap and abs(dt) > 43200.0:
                    dt -= math.copysign(86400.0, dt)
                if abs(dt) <= TOL_S:
                    pairs.append((reference[order[j]], xyz, fixed))
                    break
    return pairs[SKIP:]


def load_semidyna(path: Path) -> np.ndarray:
    grid = []
    for line in path.read_text().splitlines()[16:]:
        p = line.split()
        if len(p) != 4:
            continue
        k = p[0]
        lat = (int(k[:2]) + (int(k[4]) + int(k[6]) / 10.0) / 8.0) / 1.5
        lon = 100 + int(k[2:4]) + (int(k[5]) + int(k[7]) / 10.0) / 8.0
        grid.append((lat, lon, float(p[1]), float(p[2])))
    return np.array(grid)


def datum_shift_en(grid: np.ndarray, lat: float, lon: float) -> tuple[float, float]:
    """Current-epoch minus original-epoch (east, north) shift in metres."""
    d = np.hypot(grid[:, 0] - lat, (grid[:, 1] - lon) * math.cos(math.radians(lat)))
    idx = np.argsort(d)[:4]
    w = 1.0 / (d[idx] + 1e-9)
    dlat = np.sum(grid[idx, 2] * w) / w.sum()
    dlon = np.sum(grid[idx, 3] * w) / w.sum()
    north = math.radians(dlat / 3600.0) * 6371000.0
    east = math.radians(dlon / 3600.0) * 6371000.0 * math.cos(math.radians(lat))
    return east, north


def score(pairs, shift_en) -> dict:
    h, fixed = [], []
    for (_, lat, lon, hgt), xyz, fx in pairs:
        enu = ecef_to_enu(xyz - blh_to_ecef(lat, lon, hgt), lat, lon)
        h.append(math.hypot(enu[0] - shift_en[0], enu[1] - shift_en[1]))
        fixed.append(fx)
    h, fixed = np.array(h), np.array(fixed)
    hf = h[fixed]
    return dict(n=len(h), fix=int(fixed.sum()), ok=int((hf <= 0.3).sum()),
                over1=int((hf > 1.0).sum()), over3=int((hf > 3.0).sum()),
                rms=float(np.sqrt(np.mean(hf ** 2))) if len(hf) else math.nan,
                p68=float(np.percentile(hf, 68)) if len(hf) else math.nan)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", type=Path, required=True, help="PPC-Dataset root")
    ap.add_argument("--semidyna", type=Path, help="GSI SemiDyna .par for the Nagoya datum shift")
    ap.add_argument("--runs", nargs="*", default=list(RUNS))
    ap.add_argument("solvers", nargs="+", help="label=lib:<dir> or label=nmea:<dir>")
    args = ap.parse_args()
    grid = load_semidyna(args.semidyna) if args.semidyna else None
    solvers = [(s.split("=", 1)[0], *s.split("=", 1)[1].split(":", 1)) for s in args.solvers]

    print(f"{'run':12s} {'solver':10s} {'FIX%':>6s} {'<=0.3m%':>8s} {'>1m':>5s} {'>3m':>5s} {'RMS m':>7s} {'p68 m':>7s}")
    totals = {label: np.zeros(5) for label, _, _ in solvers}
    for key in args.runs:
        city, run = key.split("_", 1)
        reference = read_reference(args.dataset / city / run / "reference.csv")
        shift = (0.0, 0.0)
        if grid is not None and city == "nagoya":
            shift = datum_shift_en(grid, float(np.median([r[1] for r in reference])),
                                   float(np.median([r[2] for r in reference])))
        for label, kind, directory in solvers:
            if kind == "lib":
                pairs = match(reference, read_libgnss_pos(Path(directory) / f"{key}.pos"), False)
            else:
                pairs = match(reference, read_nmea(next(Path(directory).glob(f"*{key}*.nmea"))), True)
            s = score(pairs, shift)
            totals[label] += [s["n"], s["fix"], s["ok"], s["over1"], s["over3"]]
            print(f"{key:12s} {label:10s} {100 * s['fix'] / s['n']:6.2f} {100 * s['ok'] / s['n']:8.2f} "
                  f"{s['over1']:5d} {s['over3']:5d} {s['rms']:7.3f} {s['p68']:7.3f}")
    for label, t in totals.items():
        print(f"{'six runs':12s} {label:10s} {100 * t[1] / t[0]:6.2f} {100 * t[2] / t[0]:8.2f} {int(t[3]):5d} {int(t[4]):5d}")


if __name__ == "__main__":
    main()
