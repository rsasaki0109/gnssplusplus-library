#!/usr/bin/env python3
"""Urban RTK integrity benchmark on simulated PLATEAU city drives.

For each scenario (a route through a PLATEAU LOD1 fixture), simulate base and
rover RINEX with ``gnss_city_rtk_sim`` (ray-traced LOS / NLOS / blocked), then
solve it four ways and score every arm against the simulated truth:

* ``baseline``   ``gnss solve --preset odaiba``
* ``fix_float``  + false-fix detection (``--max-fix-misfit``)
* ``map``        + 3D-map NLOS exclusion: ``gnss_city_nlos`` on the baseline
                 solution, then ``--nlos-weights ... --nlos-weight-mode exclude
                 --nlos-min-los-sats``
* ``map_cov``    map + ``--fixed-covariance`` (each FIX epoch reports its
                 own covariance instead of the constant 0.1 m)
* ``all``        map_cov + fix_float

Metrics per arm: FIX rate, wrong-FIX rate (FIX epochs with 3D error > 0.5 m),
correct-FIX rate, and for the reported uncertainty of FIX epochs the median
horizontal sigma, P(horizontal error > 3 sigma_H) and the number of
"misleading" epochs (error > 5.33 sigma, per axis group) as in
``gnss uncertainty-eval``. The 3D-map NLOS classification is scored against
the simulator's truth (recall / precision of los_prob < 0.5).

The simulator and the detector use the same city model, so the map arms show
what a correct 3D map buys, not the effect of map errors.

    python3 scripts/run_city_rtk_integrity_benchmark.py --build-dir build \\
        --out-dir output/city_rtk_integrity
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
NAV = REPO / "tests/fixtures/sky_forecast/brdc_2024205_thin.nav"

SCENARIOS = {
    "nishishinjuku": {
        "gml": "tests/fixtures/plateau/nishishinjuku_lod1.gml",
        "center": (35.69, 139.694),
        "route": "-30,90;-30,-100;95,-100;95,90",
        "start": (2324, 187200.0),
        "seed": 1,
    },
    "marunouchi": {
        "gml": "tests/fixtures/plateau/marunouchi_lod1.gml",
        "center": (35.6812, 139.7650),
        "route": "-50,92;-50,-30;-40,-30;-40,68;-150,68;-150,82;-40,82;-40,92",
        "start": (2324, 201600.0),
        "seed": 2,
    },
}

FIX_FLOAT = ["--max-fix-misfit", "12"]
MAP_GATE = ["--nlos-weight-mode", "exclude", "--nlos-min-los-sats", "6"]
WRONG_FIX_M = 0.5
MISLEADING_K = 5.33


def run(cmd: list[str]) -> None:
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stdout + result.stderr)
        raise SystemExit(f"command failed: {' '.join(cmd)}")


def read_reference(path: Path) -> dict[float, tuple[float, ...]]:
    ref = {}
    with path.open(newline="") as handle:
        reader = csv.reader(handle)
        next(reader)
        for row in reader:
            ref[round(float(row[0]), 1)] = tuple(float(v) for v in row[2:8])
    return ref


def enu_rotation(lat_deg: float, lon_deg: float) -> list[list[float]]:
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    return [
        [-math.sin(lo), math.cos(lo), 0.0],
        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
        [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)],
    ]


def score(pos: Path, ref: dict[float, tuple[float, ...]]) -> dict[str, float]:
    header: list[str] = []
    rows = []
    for line in pos.read_text().splitlines():
        if line.startswith("%"):
            header = line[1:].split()
            continue
        rows.append(line.split())
    ix = {name: i for i, name in enumerate(header)}
    matched = fixed = wrong = 0
    sigma_h: list[float] = []
    over3 = mis_h = mis_v = 0
    for p in rows:
        t = round(float(p[ix["GPS_TOW"]]), 1)
        if t not in ref:
            continue
        matched += 1
        if p[ix["Status"]] != "4":
            continue
        fixed += 1
        lat, lon, _h, x, y, z = ref[t]
        d = [float(p[ix["X(m)"]]) - x, float(p[ix["Y(m)"]]) - y, float(p[ix["Z(m)"]]) - z]
        r = enu_rotation(lat, lon)
        e, n, u = (sum(r[i][j] * d[j] for j in range(3)) for i in range(3))
        if math.sqrt(e * e + n * n + u * u) > WRONG_FIX_M:
            wrong += 1
        sh = math.hypot(float(p[ix["sdn(m)"]]), float(p[ix["sde(m)"]]))
        sv = float(p[ix["sdu(m)"]])
        sigma_h.append(sh)
        eh = math.hypot(e, n)
        over3 += eh > 3.0 * sh
        mis_h += eh > MISLEADING_K * sh
        mis_v += abs(u) > MISLEADING_K * sv
    n = max(matched, 1)
    sigma_h.sort()
    return {
        "epochs": matched,
        "fix_rate": 100.0 * fixed / n,
        "wrong_fix_rate": 100.0 * wrong / max(fixed, 1),
        "correct_fix_rate": 100.0 * (fixed - wrong) / n,
        "wrong_fix_epochs": wrong,
        "fix_sigma_h_median_m": sigma_h[len(sigma_h) // 2] if sigma_h else float("nan"),
        "fix_p_over_3sigma_h": over3 / max(fixed, 1),
        "fix_misleading_h": mis_h,
        "fix_misleading_v": mis_v,
    }


def nlos_detection(truth: Path, detected: Path) -> dict[str, float]:
    def load(path: Path) -> dict[tuple[float, str], float]:
        with path.open(newline="") as handle:
            return {(round(float(r["tow"]), 1), r["sat"]): float(r["los_prob"]) for r in csv.DictReader(handle)}

    t, m = load(truth), load(detected)
    tp = fp = fn = 0
    for key, value in t.items():
        if key not in m:
            continue
        pred, true = m[key] < 0.5, value < 0.5
        tp += pred and true
        fp += pred and not true
        fn += (not pred) and true
    return {
        "nlos_truth_fraction": sum(v < 0.5 for v in t.values()) / max(len(t), 1),
        "recall": tp / max(tp + fn, 1),
        "precision": tp / max(tp + fp, 1),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/city_rtk_integrity")
    ap.add_argument("--scenario", action="append", choices=sorted(SCENARIOS), help="default: all")
    ap.add_argument("--duration", type=float, default=600.0)
    args = ap.parse_args()
    apps = args.build_dir / "apps"
    summary: dict[str, dict] = {}
    for name in args.scenario or list(SCENARIOS):
        sc = SCENARIOS[name]
        out = args.out_dir / name
        out.mkdir(parents=True, exist_ok=True)
        center = [str(v) for v in sc["center"]]
        city = ["--city-model", str(REPO / sc["gml"]), "--center", *center]
        run([str(apps / "gnss_city_rtk_sim"), "--nav", str(NAV), *city, "--route", sc["route"],
             "--start", str(sc["start"][0]), str(sc["start"][1]), "--duration", str(args.duration),
             "--seed", str(sc["seed"]), "--out-dir", str(out), "--rays-csv", str(out / "rays.csv"), "--quiet"])
        ref = read_reference(out / "reference.csv")

        def solve(arm: str, extra: list[str]) -> Path:
            pos = out / f"{arm}.pos"
            run([str(apps / "gnss_solve"), "--rover", str(out / "rover.obs"), "--base", str(out / "base.obs"),
                 "--nav", str(NAV), "--out", str(pos), "--no-kml", "--pos-uncertainty", "--preset", "odaiba",
                 *extra])
            return pos

        arms: dict[str, dict] = {}
        arms["baseline"] = score(solve("baseline", []), ref)
        arms["fix_float"] = score(solve("fix_float", FIX_FLOAT), ref)
        weights = out / "map_nlos.csv"
        run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(NAV), *city,
             "--out", str(weights), "--quiet"])
        nlos_args = ["--nlos-weights", str(weights), *MAP_GATE]
        arms["map"] = score(solve("map", nlos_args), ref)
        arms["map_cov"] = score(solve("map_cov", nlos_args + ["--fixed-covariance"]), ref)
        arms["all"] = score(solve("all", nlos_args + ["--fixed-covariance"] + FIX_FLOAT), ref)
        summary[name] = {"arms": arms, "nlos_detection": nlos_detection(out / "nlos_truth.csv", weights)}

    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    for name, result in summary.items():
        d = result["nlos_detection"]
        print(f"\n{name}: NLOS {100 * d['nlos_truth_fraction']:.1f}% of tracked satellite-epochs, "
              f"3D-map detection recall {100 * d['recall']:.1f}% precision {100 * d['precision']:.1f}%")
        print(f"  {'arm':10s} {'FIX%':>6s} {'wrong%':>7s} {'correct%':>9s} {'sigH med':>9s} "
              f"{'P(>3sH)':>8s} {'mislead H/V':>12s}")
        for arm, m in result["arms"].items():
            print(f"  {arm:10s} {m['fix_rate']:6.1f} {m['wrong_fix_rate']:7.2f} {m['correct_fix_rate']:9.1f} "
                  f"{m['fix_sigma_h_median_m']:9.3f} {m['fix_p_over_3sigma_h']:8.4f} "
                  f"{m['fix_misleading_h']:5d}/{m['fix_misleading_v']:<5d}")
    print(f"\nwrote {args.out_dir / 'summary.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
