#!/usr/bin/env python3
"""Frozen holdout of the phase-fit check of --preset low-cost-urban (docs/smartpnt_phase_fit_holdout.md).

--raw-root holds the raw run folders of the Kaggle dataset fengzhusgg/smartpnt-pos. --counting-build-dir is a
build with docs/smartpnt_phase_fit_holdout_count.patch, which prints each hold the check spares; its solution
must equal that of --build-dir. --runs Data16_20211118 repeats a run the check was chosen on.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import convert_smartpnt_pos_to_ppc_layout as conversion
from run_smartpnt_carrier_track_holdout import read_truth

REPO = Path(__file__).resolve().parents[1]
HOLDOUT = {}
for _day, _rovers in (("Data11_20221230", "124"), ("Data12_20230104", "12")):
    for _rover in _rovers:
        HOLDOUT[f"{_day}_r{_rover}"] = dict(conversion.RUNS[_day], rover=f"ROVE_0{_rover}",
                                            truth=f"Rove_0{_rover}_GroundTruth.txt",
                                            truth_note=f"Inertial Explorer solution exported at the ROVE_0{_rover} "
                                                       "antenna; the IMU and the lever arm of this manifest are not "
                                                       "used and not valid for this rover",
                                            contract="docs/smartpnt_phase_fit_holdout.md")
        if _rover == "2":   # the solution is that of the ROVE_01 antenna, exported at the ROVE_02 one
            HOLDOUT[f"{_day}_r{_rover}"]["truth_point_tolerance_m"] = 1.0
conversion.RUNS.update(HOLDOUT)
# IMU to antenna, from the comment in README.xml of both folders.
ROVE_02_LEVER_ARM = [0.488, -0.284, 0.187]
ARMS = {"without": ["--hold-fix-update-nis-max-phase-fit", "0"], "with": []}
WRONG_M, LARGE_M, EVENT_GAP_S = 0.5, 2.0, 10.0


def call(command: list, log: Path) -> str:
    with log.open("w") as out:
        code = subprocess.run([str(c) for c in command], stdout=out, stderr=subprocess.STDOUT).returncode
    text = log.read_text(errors="replace")
    if code:
        raise SystemExit(f"{command[0]} failed, see {log}: {text[-500:]}")
    return text


def score(pos: Path, truth: dict, explained: list) -> dict:
    out = dict(epochs=0, correct=0, wrong=0, unexplained=0, large=0)
    for line in pos.open():
        if line.startswith("%"):
            continue
        f = line.split()
        tow = round(float(f[1]), 1)
        if tow not in truth:
            continue
        out["epochs"] += 1
        if f[8] != "4":
            continue
        error = math.dist([float(v) for v in f[2:5]], truth[tow][3:6])
        if error <= WRONG_M:
            out["correct"] += 1
        else:
            out["wrong"] += 1
            out["unexplained"] += not any(a <= tow <= b for a, b in explained)
            out["large"] += error > LARGE_M
    return out


def gates(rows: dict) -> dict:
    total = {arm: {k: sum(r[arm][k] for r in rows.values()) for k in ("correct", "wrong", "unexplained", "large")}
             for arm in ARMS}
    a, b = total["without"], total["with"]
    events = sum(r["events"] for r in rows.values())
    kept = {n: r["with"]["correct"] / max(r["without"]["correct"], 1) for n, r in rows.items()}
    g = {"G0_at_least_5_events": events >= 5,
         "S1_unexplained_wrong_plus_5_at_most": b["unexplained"] <= a["unexplained"] + 5,
         "S2_no_more_wrong_above_2_m": b["large"] <= a["large"],
         "S3_every_run_keeps_99_percent": all(r["with"]["correct"] >= 0.99 * r["without"]["correct"]
                                              for r in rows.values()),
         "B1_correct_plus_0.1_percent": b["correct"] >= 1.001 * a["correct"]}
    safe = all(v for k, v in g.items() if k[0] == "S")
    verdict = ("not passed" if not safe else "undecided" if not g["G0_at_least_5_events"]
               else "passed" if g["B1_correct_plus_0.1_percent"] else "safe, benefit not shown")
    return dict(total=total, events=events, kept=kept, gates=g, verdict=verdict)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw-root", type=Path, required=True)
    ap.add_argument("--build-dir", type=Path, default=REPO / "build")
    ap.add_argument("--counting-build-dir", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, default=REPO / "output/smartpnt_phase_fit")
    ap.add_argument("--runs", nargs="+", default=sorted(HOLDOUT), choices=sorted(conversion.RUNS))
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    out = args.out_dir
    out.mkdir(parents=True, exist_ok=True)

    def raw(name: str) -> Path:
        return args.raw_root / conversion.RUNS[name]["folder"]

    def data(name: str) -> Path:
        return out / "smartpnt" / conversion.output_name(name)

    def prepare(name: str) -> dict:
        if conversion.RUNS[name]["rover"] == "ROVE_02":
            header, _ = conversion.parse_truth(raw(name) / conversion.RUNS[name]["truth"])
            if header["sensor_lever_arm"] != ROVE_02_LEVER_ARM:
                raise SystemExit(f"{name}: the reference is not at the ROVE_02 antenna: {header['sensor_lever_arm']}")
        if not data(name).with_name(data(name).name + ".manifest.json").exists():
            conversion.convert(name, raw(name), out)
        if not (out / f"{name}_rtcm" / "manifest.json").exists():
            call([sys.executable, REPO / "apps/gnss.py", "realtime-stress", "prepare", "--run-dir", data(name),
                  "--out-dir", out / f"{name}_rtcm", "--systems", "G,R,E,J,C"], out / f"{name}_encode.log")
        truth = read_truth(raw(name) / conversion.RUNS[name]["truth"])
        with (out / f"{name}_reference.csv").open("w") as f:
            f.write("tow,week,lat,lon,h,x,y,z\n")
            f.writelines(f"{t},0," + ",".join(map(repr, v)) + "\n" for t, v in sorted(truth.items()))
        return truth

    def solve(job: tuple[str, str]) -> None:
        name, arm = job
        pos, build = out / f"{name}_{arm}.pos", args.counting_build_dir if arm == "count" else args.build_dir
        if pos.exists():
            return
        partial = pos.with_suffix(".tmp")
        call([build / "apps/gnss_live", "--rover-rtcm", out / f"{name}_rtcm/rover.rtcm", "--base-rtcm",
              out / f"{name}_rtcm/base.rtcm", "--nav-rinex", data(name) / "base.nav", "--quiet", "--pos-uncertainty",
              "--preset", "low-cost-urban", *ARMS.get(arm, []), "--out", partial], out / f"{name}_{arm}.log")
        partial.rename(pos)

    def check(job: tuple[str, str]) -> list:
        name, arm = job
        text = call([args.build_dir / "apps/gnss_phase_check", "--rover", data(name) / "rover.obs", "--base",
                     data(name) / "base.obs", "--nav", data(name) / "base.nav", "--reference",
                     out / f"{name}_reference.csv", "--pos", out / f"{name}_{arm}.pos"], out / f"{name}_{arm}.check")
        return [(int(a) - 0.5, int(b) + 0.5)
                for a, b in re.findall(r"tow=(\d+)-(\d+) .*wrong=reference", text)]

    def events(name: str) -> int:
        if (out / f"{name}_count.pos").read_bytes() != (out / f"{name}_with.pos").read_bytes():
            raise SystemExit(f"{name}: the counting build gives another solution")
        tows = [float(t) for t in re.findall(r"^SPARED (\S+)", (out / f"{name}_count.log").read_text(), re.M)]
        return sum(i == 0 or t - tows[i - 1] > EVENT_GAP_S for i, t in enumerate(tows))

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        truth = dict(zip(args.runs, pool.map(prepare, args.runs)))
        list(pool.map(solve, [(n, arm) for n in args.runs for arm in (*ARMS, "count")]))
        jobs = [(n, arm) for n in args.runs for arm in ARMS]
        explained = dict(zip(jobs, pool.map(check, jobs)))
    rows = {n: dict({arm: score(out / f"{n}_{arm}.pos", truth[n], explained[n, arm]) for arm in ARMS},
                    events=events(n)) for n in args.runs}
    summary = dict(gates(rows), runs=rows)
    for n, r in rows.items():
        print(n, "events", r["events"], *(f"{arm}: {r[arm]}" for arm in ARMS))
    print(json.dumps({k: v for k, v in summary.items() if k != "runs"}, indent=1))
    (out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
