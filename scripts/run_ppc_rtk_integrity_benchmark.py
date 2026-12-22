#!/usr/bin/env python3
"""Real-data check of the urban RTK integrity options on the PPC dataset.

docs/city_rtk_integrity.md measures `gnss city-nlos`, `--max-fix-misfit` and
`--fixed-covariance` on simulated PLATEAU drives. This runs the same arms on
the six PPC runs (tokyo/run1-3, nagoya/run1-3; rover 5 Hz, base 1 Hz, ground
truth in reference.csv):

  baseline    gnss solve --preset odaiba --pos-uncertainty
  fix_float   + --max-fix-misfit 12
  cov02       + --fixed-covariance --fixed-covariance-floor 0.02  (the simulation's floor)
  cov         + --fixed-covariance                                 (5 cm floor, the default)
  k5          + --min-fix-satellites 5
  map         + gnss city-nlos weights, --nlos-weight-mode exclude --nlos-min-los-sats 6
  map_k5      map + --min-fix-satellites 5
  map_k5_cov  map_k5 + --fixed-covariance
  edge3       map with gnss city-nlos --edge-margin-deg 3 (a ray that clears the
              buildings 3 deg higher counts as line of sight)
  edge3_k5    edge3 + --min-fix-satellites 5
  edge1.5, edge5  the margin's neighbours, for sensitivity
  lod2        map, traced against PLATEAU LOD2 walls, roofs and installations
              (--city-models-lod2 <dir>/<city>.gml, gnss city-nlos --lod2)
  lod2_k5     lod2 + --min-fix-satellites 5
  map_cn0, lod2_cn0 (+ _k5)
              the map verdict corrected by the rover C/N0 (gnss city-nlos
              --cn0-obs rover.obs, default thresholds)
  lod2_cn0_k5_nis
              lod2_cn0_k5 + a hold fix ends once the float update NIS per
              observation stays above 5 for 5 epochs
              (--hold-fix-max-update-nis-per-obs 5 --hold-fix-update-nis-min-epochs 5)
  k5_track, lod2_cn0_k5_nis_track
              k5 / lod2_cn0_k5_nis + a FIX more than 0.3 m (+ 0.03 m/s, up to 0.2 m) off the
              time-differenced carrier track from the last FIX becomes FLOAT
              (--max-fixed-carrier-track 0.3)

Where the settings come from: --max-fix-misfit 12 and the exclusion settings
were chosen on the simulated drives. The 5 cm floor was picked after seeing
cov02 on all six runs (in-sample). --min-fix-satellites 5 was picked on the
three Tokyo runs, from 5-8, so the Nagoya runs check it. The 3 deg edge
margin was fixed before these arms ran, from the code excess of map-NLOS
signals against their depth under the edge on all six runs
(scripts/signal/reflection_excess_check.py: < 3 deg, median 0.3-0.5 m).

The map arms run only for cities with a PLATEAU model, <city-models>/<city>.gml
(fetch with scripts/signal/fetch_plateau_area.py --route, see the docs).
Heights: PLATEAU is Tokyo Bay mean sea level. The reference antenna height above
the PLATEAU ground along the routes is 38.0 m (Tokyo) and 39.75 m (Nagoya)
(median over the drives), split into a geoid height and an antenna height.

  python3 scripts/run_ppc_rtk_integrity_benchmark.py --dataset-root PPC-Dataset \\
      --city-models output/ppc_plateau --out-dir output/ppc_rtk_integrity --jobs 6
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
from run_city_rtk_integrity_benchmark import FIX_FLOAT, MAP_GATE, read_reference, run, score  # noqa: E402

RUNS = [f"{city}/run{i}" for city in ("tokyo", "nagoya") for i in (1, 2, 3)]
# (geoid height, antenna height above the ground) in metres; their sum is the measured
# reference-height-above-PLATEAU-ground of the drives (Tokyo 38.0, Nagoya 39.75)
HEIGHTS = {"tokyo": (36.7, 1.3), "nagoya": (37.9, 1.85)}
ARMS = ["baseline", "fix_float", "cov02", "cov", "k5", "map", "map_k5", "map_k5_cov",
        "edge1.5", "edge3", "edge5", "edge3_k5", "map_cn0", "map_cn0_k5",
        "lod2", "lod2_k5", "lod2_cn0", "lod2_cn0_k5",
        "lod2_cn0_k5_nis", "k5_track", "lod2_cn0_k5_nis_track"]
EDGE_MARGINS = ["1.5", "3", "5"]
HOLD_NIS = ["--hold-fix-max-update-nis-per-obs", "5", "--hold-fix-update-nis-min-epochs", "5"]
K5 = ["--min-fix-satellites", "5"]
CARRIER_TRACK = ["--max-fixed-carrier-track", "0.3"]


def route_center(ref: dict[float, tuple[float, ...]]) -> tuple[float, float]:
    lats = [v[0] for v in ref.values()]
    lons = [v[1] for v in ref.values()]
    return (min(lats) + max(lats)) / 2.0, (min(lons) + max(lons)) / 2.0


def evaluate(name: str, args: argparse.Namespace) -> dict:
    apps = args.build_dir / "apps"
    data = args.dataset_root / name
    city = name.split("/")[0]
    out = args.out_dir / name.replace("/", "_")
    out.mkdir(parents=True, exist_ok=True)
    ref = read_reference(data / "reference.csv")
    nav = data / "base.nav"

    def solve(arm: str, extra: list[str]) -> Path:
        pos = out / f"{arm}.pos"
        if not pos.exists() or args.force:
            run([str(apps / "gnss_solve"), "--rover", str(data / "rover.obs"), "--base", str(data / "base.obs"),
                 "--nav", str(nav), "--out", str(pos), "--no-kml", "--pos-uncertainty", "--preset", "odaiba",
                 *extra])
        return pos

    arms: dict[str, dict] = {}
    arms["baseline"] = score(solve("baseline", []), ref)
    arms["fix_float"] = score(solve("fix_float", FIX_FLOAT), ref)
    arms["cov02"] = score(solve("cov02", ["--fixed-covariance", "--fixed-covariance-floor", "0.02"]), ref)
    arms["cov"] = score(solve("cov", ["--fixed-covariance"]), ref)
    arms["k5"] = score(solve("k5", K5), ref)
    arms["k5_track"] = score(solve("k5_track", K5 + CARRIER_TRACK), ref)
    result: dict = {"arms": arms}
    gml = args.city_models / f"{city}.gml" if args.city_models else None
    if gml is not None and gml.exists():
        weights = out / "map_nlos.csv"
        lat, lon = route_center(ref)
        if not weights.exists() or args.force:
            run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(nav),
                 "--city-model", str(gml), "--center", str(lat), str(lon),
                 "--geoid-height", str(HEIGHTS[city][0]), "--antenna-height", str(HEIGHTS[city][1]),
                 "--out", str(weights), "--quiet"])
        nlos = ["--nlos-weights", str(weights), *MAP_GATE]
        arms["map"] = score(solve("map", nlos), ref)
        weights_cn0 = out / "map_nlos_cn0.csv"
        if not weights_cn0.exists() or args.force:
            run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(nav),
                 "--city-model", str(gml), "--center", str(lat), str(lon),
                 "--geoid-height", str(HEIGHTS[city][0]), "--antenna-height", str(HEIGHTS[city][1]),
                 "--cn0-obs", str(data / "rover.obs"), "--out", str(weights_cn0), "--quiet"])
        nlos_cn0 = ["--nlos-weights", str(weights_cn0), *MAP_GATE]
        arms["map_cn0"] = score(solve("map_cn0", nlos_cn0), ref)
        arms["map_cn0_k5"] = score(solve("map_cn0_k5", nlos_cn0 + K5), ref)
        arms["map_k5"] = score(solve("map_k5", nlos + K5), ref)
        arms["map_k5_cov"] = score(solve("map_k5_cov", nlos + K5 + ["--fixed-covariance"]), ref)
        for margin in EDGE_MARGINS:
            edge_weights = out / f"map_nlos_edge{margin}.csv"
            if not edge_weights.exists() or args.force:
                run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(nav),
                     "--city-model", str(gml), "--center", str(lat), str(lon),
                     "--geoid-height", str(HEIGHTS[city][0]), "--antenna-height", str(HEIGHTS[city][1]),
                     "--edge-margin-deg", margin, "--out", str(edge_weights), "--quiet"])
            edge = ["--nlos-weights", str(edge_weights), *MAP_GATE]
            arms[f"edge{margin}"] = score(solve(f"edge{margin}", edge), ref)
            if margin == "3":
                arms["edge3_k5"] = score(solve("edge3_k5", edge + K5), ref)
        # city-nlos labels every satellite above the mask, tracked or not
        probs = [float(line.split(",")[2]) for line in weights.read_text().splitlines()[1:] if line]
        result["map_nlos_fraction_above_mask"] = sum(p < 0.5 for p in probs) / max(len(probs), 1)
    gml2 = args.city_models_lod2 / f"{city}.gml" if args.city_models_lod2 else None
    if gml2 is not None and gml2.exists():
        weights2 = out / "map_nlos_lod2.csv"
        lat, lon = route_center(ref)
        if not weights2.exists() or args.force:
            run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(nav),
                 "--city-model", str(gml2), "--lod2", "--center", str(lat), str(lon),
                 "--geoid-height", str(HEIGHTS[city][0]), "--antenna-height", str(HEIGHTS[city][1]),
                 "--out", str(weights2), "--quiet"])
        nlos2 = ["--nlos-weights", str(weights2), *MAP_GATE]
        arms["lod2"] = score(solve("lod2", nlos2), ref)
        arms["lod2_k5"] = score(solve("lod2_k5", nlos2 + K5), ref)
        weights2_cn0 = out / "map_nlos_lod2_cn0.csv"
        if not weights2_cn0.exists() or args.force:
            run([str(apps / "gnss_city_nlos"), "--pos", str(out / "baseline.pos"), "--nav", str(nav),
                 "--city-model", str(gml2), "--lod2", "--center", str(lat), str(lon),
                 "--geoid-height", str(HEIGHTS[city][0]), "--antenna-height", str(HEIGHTS[city][1]),
                 "--cn0-obs", str(data / "rover.obs"), "--out", str(weights2_cn0), "--quiet"])
        nlos2_cn0 = ["--nlos-weights", str(weights2_cn0), *MAP_GATE]
        arms["lod2_cn0"] = score(solve("lod2_cn0", nlos2_cn0), ref)
        arms["lod2_cn0_k5"] = score(solve("lod2_cn0_k5", nlos2_cn0 + K5), ref)
        arms["lod2_cn0_k5_nis"] = score(solve("lod2_cn0_k5_nis", nlos2_cn0 + K5 + HOLD_NIS), ref)
        arms["lod2_cn0_k5_nis_track"] = score(
            solve("lod2_cn0_k5_nis_track", nlos2_cn0 + K5 + HOLD_NIS + CARRIER_TRACK), ref)
        probs = [float(line.split(",")[2]) for line in weights2.read_text().splitlines()[1:] if line]
        result["lod2_nlos_fraction_above_mask"] = sum(p < 0.5 for p in probs) / max(len(probs), 1)
    return result


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset-root", type=Path, required=True)
    ap.add_argument("--city-models", type=Path, help="directory of <city>.gml PLATEAU cut-outs (tokyo.gml, nagoya.gml)")
    ap.add_argument("--city-models-lod2", type=Path,
                    help="directory of <city>.gml cut-outs with LOD2 surfaces (fetch_plateau_area.py --lod2)")
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/ppc_rtk_integrity")
    ap.add_argument("--run", action="append", choices=RUNS, help="default: all six")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--force", action="store_true", help="rerun arms whose .pos already exists")
    args = ap.parse_args()
    names = args.run or RUNS
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = dict(zip(names, pool.map(lambda n: evaluate(n, args), names)))

    # pooled over the runs: epoch-weighted rates, summed counts
    pooled: dict[str, dict] = {}
    for arm in ARMS:
        rows = [r["arms"][arm] for r in results.values() if arm in r["arms"]]
        if len(rows) != len(results):
            continue
        epochs = sum(m["epochs"] for m in rows)
        fixed = sum(m["fix_rate"] * m["epochs"] / 100.0 for m in rows)
        wrong = sum(m["wrong_fix_epochs"] for m in rows)
        pooled[arm] = {
            "fix_rate": 100.0 * fixed / epochs,
            "wrong_fix_rate": 100.0 * wrong / max(fixed, 1.0),
            "correct_fix_rate": 100.0 * (fixed - wrong) / epochs,
            "fix_misleading_h": sum(m["fix_misleading_h"] for m in rows),
            "fix_misleading_v": sum(m["fix_misleading_v"] for m in rows),
        }
    summary = {"runs": results, "pooled": pooled}
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")

    head = f"  {'arm':10s} {'FIX%':>6s} {'wrong%':>7s} {'correct%':>9s} {'sigH med':>9s} {'P>3sH':>7s} {'mis H/V':>9s}"
    for name, result in results.items():
        extra = (f", 3D map: {100 * result['map_nlos_fraction_above_mask']:.1f}% of satellites above the mask NLOS"
                 if "map_nlos_fraction_above_mask" in result else "")
        print(f"\n{name}{extra}\n{head}")
        for arm, m in result["arms"].items():
            print(f"  {arm:10s} {m['fix_rate']:6.1f} {m['wrong_fix_rate']:7.2f} {m['correct_fix_rate']:9.1f} "
                  f"{m['fix_sigma_h_median_m']:9.3f} {m['fix_p_over_3sigma_h']:7.4f} "
                  f"{m['fix_misleading_h']:4d}/{m['fix_misleading_v']:<4d}")
    print("\npooled")
    for arm, m in pooled.items():
        print(f"  {arm:10s} {m['fix_rate']:6.1f} {m['wrong_fix_rate']:7.2f} {m['correct_fix_rate']:9.1f} "
              f"{'':9s} {'':7s} {m['fix_misleading_h']:4d}/{m['fix_misleading_v']:<4d}")
    if any(math.isnan(m["fix_sigma_h_median_m"]) for r in results.values() for m in r["arms"].values()):
        print("note: an arm with no FIX epochs has no sigma median")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
