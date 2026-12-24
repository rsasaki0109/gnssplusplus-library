#!/usr/bin/env python3
"""Replay `gnss fuse` from long stand-stills to test --output-latch-tilt-sigma.

Applies step 2 of docs/latch_tilt_limit_holdout.md. Every stand-still of at least 20 s that
ends in a start is cut out of a run with the 90 s after it and replayed alone, as a cold start, without and with the
option. Only the part after the vehicle moves off is scored. Windows up to the first heading latch of the whole run
are left out: those starts were used in the development.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from pathlib import Path
from statistics import geometric_mean
import subprocess
import tempfile

import replay_starts as starts
import score_output_options_holdout as options_rule

base_rule, trust = options_rule.base_rule, options_rule.trust
ARMS = ("base", "limit")
MIN_STAND_S, MAX_STAND_S, TAIL_S = 20.0, 600.0, 90.0
BASE_MARGIN_S = 60.0  # stations record at up to 30 s
KEYS = ("position_p50_m", "position_p95_m", "heading_p95_deg", "tilt_p95_deg")
BANDS = {k: options_rule.BANDS[k] for k in KEYS}
FLOOR = 0.01
RUNAWAY = {"position_p95_m": (5.0, 50.0), "tilt_p95_deg": (5.0, 10.0)}  # factor and difference, both exceeded
MAX_RATIO = 1.01
WORSE_SHARE = 0.02
MIN_CHANGED, MIN_DRIVES = 100, 15


def drive_of(name: str) -> str:
    """Receivers (@...) and IMUs (_100c, _i300) of one drive share their starts."""
    return name.split("@")[0].removesuffix("_100c").removesuffix("_i300")


def first_latch(attitude: Path) -> float:
    with attitude.open(encoding="utf-8") as stream:
        return next((float(r["tow"]) for r in csv.DictReader(stream)
                     if float(r["yaw_sigma_deg"]) < trust.LATCHED_SIGMA_DEG), math.inf)


def windows(truth: list[tuple[float, float, float]], latch: float) -> list[tuple[float, float, float]]:
    """(begin, vehicle moves off, end) of the long stand-stills after the first latch of the run."""
    out = []
    for begin, end in starts.find_starts(truth, lead_s=MAX_STAND_S, tail_s=TAIL_S):
        if end - TAIL_S - begin >= MIN_STAND_S and begin > latch:
            out.append((begin, end - TAIL_S, end))
    return out


def replay(job: tuple) -> dict:
    """One window in all arms, scored from the moment the vehicle moves off."""
    name, binary, limit, lever, own, work, (begin, moves, end) = job
    out: dict = {"input": name, "begin": begin, "moves": moves, "end": end, "same": False}
    if own is not None:
        trust.reference_mounting_deg = lambda _reference: own  # of the whole run, not of 90 s
    reference = options_rule.attitude_eval.read_reference(work / "reference.csv")
    written = []
    for arm in ARMS:
        flags = limit if arm == "limit" else []
        stem = work / arm
        done = subprocess.run([str(binary), "--preset", "vehicle-attitude", *flags, "--data-dir", str(work), "--lever-arm",
                               lever, "--out", f"{stem}.pos", "--attitude-csv", f"{stem}.att.csv"],
                              capture_output=True, text=True)
        try:
            size = [math.hypot(*e) for e in options_rule.position_errors(stem, work / "reference.csv")]
            out[arm] = {"exit": done.returncode, "epochs": len(size), "position_p50_m": trust.percentile(size, 0.5),
                        "position_p95_m": trust.percentile(size, 0.95), **options_rule.attitude_scores(stem, reference)}
            written.append(Path(f"{stem}.pos").read_bytes() + Path(f"{stem}.att.csv").read_bytes())
        except Exception as error:  # noqa: BLE001 - reported per window
            out[arm] = {"exit": done.returncode, "error": f"{type(error).__name__}: {error}"}
    out["same"] = len(written) == len(ARMS) and len(set(written)) == 1
    return out


def scored(window: dict) -> bool:
    return all("error" not in window[a] and window[a]["epochs"] and window[a]["latched"] for a in ARMS)


def runaway(window: dict) -> bool:
    return any(window["limit"][k] > f * window["base"][k] and window["limit"][k] - window["base"][k] > d
               for k, (f, d) in RUNAWAY.items())


def summarize(rows: list[dict]) -> dict:
    good = [w for w in rows if scored(w)]
    usable = [w for w in good if min(w[a]["position_p50_m"] for a in ARMS) <= options_rule.UNUSABLE_P50_M]
    changed = [w for w in usable if not w["same"]]
    out: dict = {
        "windows": len(rows), "scored": len(good), "usable": len(usable), "changed": len(changed),
        "changed_drives": len({drive_of(w["input"]) for w in changed}),
        "runaway": [(w["input"], w["moves"]) for w in good if runaway(w)],
        "lost": [(w["input"], w["moves"]) for w in rows
                 if "error" not in w["base"] and ("error" in w["limit"] or w["limit"]["epochs"] < w["base"]["epochs"]
                                                  or (w["base"]["latched"] and not w["limit"]["latched"]))]}
    for key in KEYS:
        drives: dict[str, list[float]] = {}
        for w in usable:
            drives.setdefault(drive_of(w["input"]), []).append(max(w["limit"][key], FLOOR) / max(w["base"][key], FLOOR))
        what = [base_rule.change(w["base"][key], w["limit"][key], BANDS[key]) for w in usable]
        out[key] = {"ratio": geometric_mean([geometric_mean(v) for v in drives.values()]) if drives else 1.0,
                    "better": what.count("better"), "worse": what.count("worse")}
    return out


def decide(s: dict) -> str:
    if s["runaway"] or s["lost"]:
        return "fail"
    if s["changed"] < MIN_CHANGED or s["changed_drives"] < MIN_DRIVES:
        return "undecided"
    return "pass" if all(s[k]["ratio"] <= MAX_RATIO and s[k]["worse"] <= max(s[k]["better"], WORSE_SHARE * s["usable"])
                         for k in KEYS) else "fail"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--runs-json", type=Path, required=True,
                        help='{name: {"dir": path, "lever": "x,y,z", "attitude": base arm .att.csv of the whole run}}')
    parser.add_argument("--sigma-deg", type=float, default=3.0, help="the limit under test")
    parser.add_argument("--keep-correlations", action="store_true", help="with --output-latch-tilt-keep-correlations")
    parser.add_argument("--option", action="append", help="test this gnss fuse option instead of the limit; repeatable")
    parser.add_argument("--list", action="store_true", help="count the windows, run nothing")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out-json", type=Path)
    args = parser.parse_args()
    if not args.list and (args.binary is None or args.out_json is None):
        parser.error("--binary and --out-json are required unless --list is given")
    limit = ["--output-latch-tilt-sigma", f"{args.sigma_deg:g}"]
    limit += ["--output-latch-tilt-keep-correlations"] * args.keep_correlations
    limit = args.option or limit
    rows: list[dict] = []
    counts: dict[str, int] = {}
    for name, run in json.loads(args.runs_json.read_text(encoding="utf-8")).items():
        directory = Path(run["dir"])
        cuts = windows(starts.read_truth(directory / "reference.csv"), first_latch(Path(run["attitude"])))
        counts[name] = len(cuts)
        if args.list or not cuts:
            continue
        rover, base = starts.RinexObs(directory / "rover.obs"), starts.RinexObs(directory / "base.obs")
        imu = starts.ImuCsv(directory / "imu.csv")
        header, *truth = (directory / "reference.csv").read_text(encoding="utf-8").splitlines(keepends=True)
        own = trust.reference_mounting_deg(options_rule.attitude_eval.read_reference(directory / "reference.csv"))
        with tempfile.TemporaryDirectory(prefix="long_stands_") as temp, ProcessPoolExecutor(args.jobs) as pool:
            jobs = []
            for k, (begin, moves, end) in enumerate(cuts):
                work = Path(temp) / str(k)
                work.mkdir()
                rover.write(work / "rover.obs", begin, end)
                base.write(work / "base.obs", begin - BASE_MARGIN_S, end + BASE_MARGIN_S)
                imu.write(work / "imu.csv", begin, end, False)
                (work / "base.nav").symlink_to((directory / "base.nav").resolve())
                (work / "reference.csv").write_text(
                    header + "".join(r for r in truth if moves <= float(r.split(",", 1)[0]) <= end), encoding="utf-8")
                jobs.append((name, args.binary.resolve(), limit, run["lever"], own, work, (begin, moves, end)))
            rows += pool.map(replay, jobs)
        print(name, len(cuts), "windows", flush=True)
        args.out_json.write_text(json.dumps({"windows": rows}, indent=1) + "\n", encoding="utf-8")
    print("windows", sum(counts.values()), "drives", len({drive_of(n) for n, c in counts.items() if c}))
    if not args.list:
        summary = summarize(rows)
        args.out_json.write_text(json.dumps({"decision": decide(summary), "summary": summary, "windows": rows}, indent=1)
                                 + "\n", encoding="utf-8")
        print(json.dumps(summary, indent=1), "\ndecision:", decide(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
