#!/usr/bin/env python3
"""Can `gnss antenna-field-test` be believed? Runs it on simulated sessions and compares what it says with the truth.

    python3 scripts/analysis/study_antenna_field_test.py --sessions 12
    python3 scripts/analysis/study_antenna_field_test.py --sessions 12 --clean     # nothing reflects and the places are exact: no map can help
"""

from __future__ import annotations

import argparse
import json
import random
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

import compare_drone_attitude as compare

ROOT = Path(__file__).resolve().parents[2]


def true_error(rows: np.ndarray, truth: np.ndarray, spans=None) -> float:
    """Roll and pitch together, 95 %."""
    if spans is not None:
        rows = rows[np.any([(rows["tow"] >= a) & (rows["tow"] <= b) for a, b in spans], axis=0)]
    if not len(rows):
        return float("nan")
    near = truth[np.clip(np.searchsorted(truth["tow"], rows["tow"] - 0.025), 0, len(truth) - 1)]
    a, b = (compare.rotation(x["roll_deg"], x["pitch_deg"], x["heading_deg"])[:, :, 2] for x in (rows, near))
    return float(np.percentile(np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", a, b), -1, 1))), 95))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sessions", type=int, default=12)
    parser.add_argument("--first", type=int, default=1)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--antennas", type=int, default=4)
    parser.add_argument("--pose-seconds", type=float, default=60.0)
    parser.add_argument("--hand-seconds", type=float, default=180.0)
    parser.add_argument("--interval", type=float, default=0.2)
    parser.add_argument("--trouble", action="append", default=[], help="what goes wrong, see simulate_field_test.py; several joined by +; again for another kind of session")
    parser.add_argument("--say", action="store_true", help="also what the command says when it is not content")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    simulate = [sys.executable, str(ROOT / "scripts/analysis/simulate_field_test.py"), "--jobs", "1", "--antennas", str(args.antennas), "--interval", str(args.interval),
                *(["--clean"] if args.clean else [])]
    gnss = [sys.executable, str(ROOT / "apps/gnss.py")]
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:

        def one(job: tuple[str, int]) -> list:
            trouble, seed = job
            folder, other = Path(tmp) / f"{trouble}{seed}", Path(tmp) / f"{trouble}{seed}next"
            subprocess.run([*simulate, "--out", str(folder), "--seed", str(seed), "--pose-seconds", str(args.pose_seconds), "--hand-seconds", str(args.hand_seconds),
                            *(x for name in trouble.split("+") if name for x in ("--trouble", name))], check=True)
            # The same board again, in a good place and facing another way: is its map any use there?
            subprocess.run([*simulate, "--out", str(other), "--seed", str(seed + 1000), "--board", str(seed), "--pose-seconds", "15", "--hand-seconds", "60"], check=True)
            ruler = random.Random(seed)
            given = [",".join(f"{v + (0 if args.clean else ruler.gauss(0, 2e-3)):.5f}" for v in p) for p in json.loads((folder / "session.json").read_text())["places"]]

            def files(where: Path) -> list[str]:
                return ["--nav", str(where / "sky.nav"), *(x for k, p in enumerate(given, 1) for x in ("--obs", str(where / f"ant{k}.obs"), "--antenna", p))]

            done = subprocess.run([*gnss, "antenna-field-test", "--out", str(folder / "r"), *files(folder)], capture_output=True, text=True)
            if not (folder / "r" / "report.json").is_file():
                raise RuntimeError(done.stderr)
            report = json.loads((folder / "r" / "report.json").read_text())
            truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
            real = float("nan")
            if report["poses"]:
                real = true_error(np.genfromtxt(folder / "r" / "attitude_without_map.csv", delimiter=",", names=True), truth, report["poses"])
            later = [float("nan")] * 2
            if (folder / "r" / "map.csv").is_file():
                truth = np.genfromtxt(other / "truth.csv", delimiter=",", names=True)
                for n, more in enumerate(([], ["--antenna-map", str(folder / "r" / "map.csv")])):
                    subprocess.run([*gnss, "multi-antenna", "--out", str(other / "a.csv"), "--quiet", *files(other), *more], check=True, capture_output=True)
                    later[n] = true_error(np.genfromtxt(other / "a.csv", delimiter=",", names=True), truth)
            for path in (*folder.glob("*.obs"), *other.glob("*.obs")):
                path.unlink()
            return [trouble or "none", seed, len(report["poses"]), report["map"] or {"verdict": "-"}, report.get("p95", float("nan")), real, *later,
                    [f"{c['name']}: {c['found']}" for c in report["checks"] if c["level"] != "ok"]]

        rows = list(pool.map(one, [(t, s) for t in args.trouble or [""] for s in range(args.first, args.first + args.sessions)]))
    print("trouble            session  poses  verdict  ratio  better apart | 95 % of roll and pitch without a map: found, true | another recording: without, with the map (deg)")
    for trouble, seed, poses, judged, p95, a, b, c, notes in rows:
        print(f"{trouble:18} {seed:7}  {poses:5}  {judged['verdict']:8} {judged.get('ratio', float('nan')):4.2f}  {judged.get('better_poses', 0):6} {judged.get('lean_apart_deg', float('nan')):5.2f} | {p95:5.2f} {a:5.2f} | {b:5.2f} {c:5.2f}"
              + (("  " + "; ".join(notes)) if args.say else f"  {len(notes)} remarks"))


if __name__ == "__main__":
    main()
