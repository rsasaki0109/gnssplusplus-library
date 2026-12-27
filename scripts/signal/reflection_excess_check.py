#!/usr/bin/env python3
"""Check 3D-map reflection paths against the measured code excess.

Reads the ``--paths-out`` CSVs that ``gnss city-nlos --max-bounces 3 --rover
... --base ...`` writes from a reference trajectory. The ``sd_code_m``
column there is the rover - base single difference of the first-frequency
pseudorange minus that of the geometric ranges, so it still holds the
receivers' clock difference. This script removes it per epoch and system
(the median over map-LOS satellites above 30 deg with C/N0 >= 40 dB-Hz, at
least three of them; QZSS shares GPS's) and groups the tracked signals by
what the map predicts:

* ``LOS``: line of sight;
* ``NLOS 1``: no line of sight, a single-bounce path exists;
* ``NLOS 2`` / ``NLOS 3``: the shortest path needs 2 / 3 walls;
* ``NLOS none``: no path within 3 bounces (diffraction, missing walls,
  trees, vehicles, map errors, or a wrong LOS verdict).

For each group: count, C/N0, the measured excess, and for the NLOS groups the
error of the map's shortest-path excess. Then the NLOS signals by how deep
the ray runs under the building edge (``clear_deg``: the elevation increase
that clears it): a reflection's excess does not depend on that depth, a
diffraction's grows with it. GLONASS (inter-frequency biases) and BeiDou are
left out.

    python3 scripts/signal/reflection_excess_check.py out/*_paths.csv
"""
from __future__ import annotations

import argparse
import csv
import statistics
from collections import defaultdict
from pathlib import Path

GROUPS = ["LOS", "NLOS 1", "NLOS 2", "NLOS 3", "NLOS none"]


def clock_system(sat: str) -> str:
    return "G" if sat[0] in "GJ" else sat[0]


def group_of(row: dict[str, str]) -> tuple[str, float | None]:
    if row["los"] == "1":
        return "LOS", None
    for k in (1, 2, 3):
        value = row.get(f"excess{k}_m", "")
        if value:
            return f"NLOS {k}", float(value)
    return "NLOS none", None


def residuals(path: Path) -> list[tuple[str, float, float, float | None, float | None]]:
    """(group, C/N0, measured excess, predicted excess, clear_deg) per tracked signal."""
    epochs: dict[str, list[dict[str, str]]] = defaultdict(list)
    with path.open() as f:
        for row in csv.DictReader(f):
            if row["sat"][0] in "GEJ" and row.get("sd_code_m"):
                epochs[row["tow"]].append(row)
    out = []
    for rows in epochs.values():
        by_system: dict[str, list[float]] = defaultdict(list)
        for r in rows:
            if r["los"] == "1" and float(r["el_deg"]) >= 30.0 and float(r["cn0"]) >= 40.0:
                by_system[clock_system(r["sat"])].append(float(r["sd_code_m"]))
        for r in rows:
            ref = by_system.get(clock_system(r["sat"]), [])
            if len(ref) < 3:
                continue
            measured = float(r["sd_code_m"]) - statistics.median(ref)
            group, predicted = group_of(r)
            depth = float(r["clear_deg"]) if r.get("clear_deg") else None
            out.append((group, float(r["cn0"]), measured, predicted, depth))
    return out


def quantiles(values: list[float]) -> str:
    if not values:
        return "-"
    q = statistics.quantiles(values, n=4) if len(values) > 1 else [values[0]] * 3
    return f"{q[1]:6.2f} ({q[0]:.2f} .. {q[2]:.2f})"


def report(name: str, rows: list[tuple[str, float, float, float | None]]) -> dict:
    print(f"\n{name}: {len(rows)} tracked signals")
    print(f"  {'group':10s} {'share':>6s} {'C/N0':>5s}  {'measured excess m, median (IQR)':32s} "
          f"{'measured - predicted m':28s} {'|err|<2m':>8s}")
    summary = {}
    # How well the map's LOS / NLOS label separates the biased signals
    # (measured excess beyond 3 m either way).
    biased = [abs(r[2]) > 3.0 for r in rows]
    nlos_label = [r[0] != "LOS" for r in rows]
    n_biased = sum(biased)
    n_nlos = sum(nlos_label)
    caught = sum(b and n for b, n in zip(biased, nlos_label))
    missed = n_biased - caught
    if n_biased and n_nlos:
        print(f"  biased (|excess| > 3 m): {n_biased / len(rows):.1%} of signals; labelled NLOS: "
              f"{caught / n_biased:.1%} of them (recall); NLOS labels that are biased: {caught / n_nlos:.1%} "
              f"(precision); LOS labels that are biased: {missed / max(len(rows) - n_nlos, 1):.1%}")
        summary["label"] = {"biased_share": n_biased / len(rows), "recall": caught / n_biased,
                            "precision": caught / n_nlos, "biased_among_los": missed / max(len(rows) - n_nlos, 1)}
    for g in GROUPS:
        sel = [r for r in rows if r[0] == g]
        if not sel:
            continue
        cn0 = statistics.median(r[1] for r in sel)
        meas = [r[2] for r in sel]
        err = [r[2] - r[3] for r in sel if r[3] is not None]
        close = sum(1 for e in err if abs(e) < 2.0) / len(err) if err else float("nan")
        print(f"  {g:10s} {len(sel) / len(rows):6.1%} {cn0:5.1f}  {quantiles(meas):32s} "
              f"{quantiles(err):28s} {close:8.1%}" if err else
              f"  {g:10s} {len(sel) / len(rows):6.1%} {cn0:5.1f}  {quantiles(meas):32s}")
        summary[g] = {"count": len(sel), "cn0": cn0, "measured_median": statistics.median(meas),
                      "error_median": statistics.median(err) if err else None,
                      "within_2m": close if err else None}
    depth_bins = [(0.0, 1.0), (1.0, 3.0), (3.0, 6.0), (6.0, 10.0), (10.0, 15.0)]
    nlos = [r for r in rows if r[0] != "LOS"]
    if nlos:
        print(f"  NLOS by depth under the edge ({len(nlos)} signals; deeper than 15 deg: "
              f"{sum(1 for r in nlos if r[4] is None)})")
        for lo, hi in depth_bins:
            sel = [r for r in nlos if r[4] is not None and lo < r[4] <= hi]
            if not sel:
                continue
            meas = [r[2] for r in sel]
            big = sum(1 for m in meas if m > 3.0) / len(meas)
            print(f"    {lo:4.1f}-{hi:4.1f} deg  n={len(sel):5d}  C/N0 {statistics.median(r[1] for r in sel):4.1f}"
                  f"  excess {quantiles(meas)}  > 3 m: {big:5.1%}")
            summary[f"depth_{lo:g}_{hi:g}"] = {"count": len(sel), "measured_median": statistics.median(meas),
                                                "over_3m": big}
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", type=Path)
    args = parser.parse_args()
    pooled = []
    for p in args.paths:
        rows = residuals(p)
        report(p.stem.removesuffix("_paths"), rows)
        pooled += rows
    if len(args.paths) > 1:
        report("pooled", pooled)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
