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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sessions", type=int, default=12)
    parser.add_argument("--first", type=int, default=1)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--antennas", type=int, default=4)
    parser.add_argument("--pose-seconds", type=float, default=60.0)
    parser.add_argument("--hand-seconds", type=float, default=180.0)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:

        def one(seed: int) -> list:
            folder = Path(tmp) / str(seed)
            subprocess.run([sys.executable, str(ROOT / "scripts/analysis/simulate_field_test.py"), "--out", str(folder), "--seed", str(seed), "--jobs", "1", "--antennas",
                            str(args.antennas), "--pose-seconds", str(args.pose_seconds), "--hand-seconds", str(args.hand_seconds), *(["--clean"] if args.clean else [])], check=True)
            ruler = random.Random(seed)
            command = [sys.executable, str(ROOT / "apps/gnss.py"), "antenna-field-test", "--nav", str(folder / "sky.nav"), "--out", str(folder / "r")]
            for k, p in enumerate(json.loads((folder / "session.json").read_text())["places"], 1):
                command += ["--obs", str(folder / f"ant{k}.obs"), "--antenna", ",".join(f"{v + (0 if args.clean else ruler.gauss(0, 2e-3)):.5f}" for v in p)]
            done = subprocess.run(command, capture_output=True, text=True)
            report = json.loads((folder / "r" / "report.json").read_text())
            truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
            real = []
            for name in ("without", "with"):
                path = folder / "r" / f"attitude_{name}_map.csv"
                if not path.is_file():
                    real.append(float("nan"))
                    continue
                rows = np.genfromtxt(path, delimiter=",", names=True)
                rows = rows[np.any([(rows["tow"] >= a) & (rows["tow"] <= b) for a, b in report["poses"]], axis=0)]
                real.append(float(np.percentile(compare.difference(rows, truth)[0], 95)))
            return [seed, done.returncode, len(report["poses"]), report["map"] or {"verdict": "-"}, report.get("p95", float("nan")), *real]

        rows = list(pool.map(one, range(args.first, args.first + args.sessions)))
    print("session  poses  verdict   ratio (lean alone)  better | 95 % error without a map: found, true | with: found, true (deg)")
    for seed, code, poses, judged, p95, a, b in rows:
        print(f"{seed:7}  {poses:5}  {judged['verdict']:8} {judged.get('ratio', float('nan')):5.2f} {judged.get('ratio_lean_alone', float('nan')):12.2f}  {judged.get('better_poses', 0):6} | {p95:5.2f} {a:5.2f} | "
              f"{judged.get('p95_with', float('nan')):5.2f} {b:5.2f}  exit {code}")


if __name__ == "__main__":
    main()
