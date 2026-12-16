#!/usr/bin/env python3
"""Check the published gnss_fgo_tc PPC figures against the code and the docs.

The README and docs/fgo_tc_port.md quote within-50 cm (3D) rates and 3D RMS
for the sequential pass and for `--hybrid --zupt` on PPC Tokyo and Nagoya
run1-3. docs/fgo_tc_release_baseline.json holds those figures. This script
keeps the three in step:

``run``
    Runs `gnss_fgo_tc ... --hybrid --zupt` on every PPC run (one call gives
    both the sequential and the hybrid figures), parses the summaries the
    tool prints and compares them with the baseline at the printed precision
    (0.1 % and 1 mm). Any difference fails, so a change that moves a
    published figure is noticed and the docs are updated with it.
    ``--update-baseline`` writes the measured figures instead.
``logs``
    The same comparison on logs from an earlier ``run`` (``--log-dir``).
``docs``
    Checks that README.md and docs/fgo_tc_port.md quote the baseline. Needs
    no dataset or binary; ctest runs it.

    python3 scripts/release/check_fgo_tc_figures.py run \\
        --binary build/apps/gnss_fgo_tc --dataset-root PPC-Dataset --jobs 3
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
BASELINE = REPO / "docs" / "fgo_tc_release_baseline.json"
SCHEMA = "fgo_tc_release_baseline.v1"
RUNS = [f"{city}/run{i}" for city in ("tokyo", "nagoya") for i in (1, 2, 3)]
OPTIONS = ["--hybrid", "--zupt", "--quiet"]

SEQ_RE = re.compile(r"^\s*3D RMS:\s*([0-9.]+)m, median: [0-9.]+m, <50cm:\s*([0-9.]+)%", re.M)
HYB_RE = re.compile(r"^TC fix\s*: n=\s*\d+ RMS\s+([0-9.]+) m .*?<0\.5 m\s+([0-9.]+)%", re.M)


def parse_log(text: str) -> dict:
    """Sequential and hybrid figures from a `gnss_fgo_tc --hybrid` log."""
    seq = SEQ_RE.search(text)
    hyb = HYB_RE.search(text)
    if not seq or not hyb:
        raise ValueError("log has no sequential or hybrid summary")
    return {
        "sequential": {"within_50cm_pct": round(float(seq.group(2)), 1),
                       "rms_3d_m": round(float(seq.group(1)), 3)},
        "hybrid_zupt": {"within_50cm_pct": round(float(hyb.group(2)), 1),
                        "rms_3d_m": round(float(hyb.group(1)), 3)},
    }


def compare(measured: dict, baseline: dict) -> list[str]:
    """Differences between measured and baseline figures, one line each."""
    problems = []
    for run, want in baseline["runs"].items():
        got = measured.get(run)
        if got is None:
            problems.append(f"{run}: not measured")
            continue
        for pipeline, figures in want.items():
            for key, value in figures.items():
                have = got[pipeline][key]
                if have != value:
                    problems.append(f"{run} {pipeline} {key}: measured {have}, baseline {value}")
    return problems


def load_baseline(path: Path) -> dict:
    data = json.loads(path.read_text())
    if data.get("schema") != SCHEMA:
        raise SystemExit(f"{path}: schema is {data.get('schema')!r}, expected {SCHEMA!r}")
    return data


def pct(values: list[float]) -> str:
    return " / ".join(f"{v:.1f}" for v in values)


def rms(values: list[float]) -> str:
    return " / ".join(f"{v:.3f}" for v in values)


def expected_quotes(baseline: dict) -> dict[Path, list[str]]:
    """Strings README.md and docs/fgo_tc_port.md must contain."""
    runs = baseline["runs"]

    def col(city: str, pipeline: str, key: str) -> list[float]:
        return [runs[f"{city}/run{i}"][pipeline][key] for i in (1, 2, 3)]

    t_seq = col("tokyo", "sequential", "within_50cm_pct")
    t_hyb = col("tokyo", "hybrid_zupt", "within_50cm_pct")
    n_seq = col("nagoya", "sequential", "within_50cm_pct")
    n_hyb = col("nagoya", "hybrid_zupt", "within_50cm_pct")
    t_hyb_rms = col("tokyo", "hybrid_zupt", "rms_3d_m")
    row = lambda v: " | ".join(f"{x:.1f}%" for x in v)  # noqa: E731
    return {
        REPO / "README.md": [
            f"| libgnss++ `gnss_fgo_tc` (C++ port of the sequential pipeline) | {row(t_seq)} |",
            f"| libgnss++ `gnss_fgo_tc --hybrid --zupt` | {row(t_hyb)} |",
            f"<50 cm {pct(n_hyb)}% against {pct(n_seq)}% for the sequential",
        ],
        REPO / "docs" / "fgo_tc_port.md": [
            f"{pct(t_hyb)}% (3D RMS {rms(t_hyb_rms)} m)",
            f"The within-50 cm figures are {pct(t_seq)}% on Tokyo",
            f"run1-3 and {pct(n_seq)}% on Nagoya run1-3.",
        ],
    }


def check_docs(baseline: dict) -> list[str]:
    problems = []
    for path, quotes in expected_quotes(baseline).items():
        text = " ".join(path.read_text().split())
        for quote in quotes:
            if " ".join(quote.split()) not in text:
                problems.append(f"{path.relative_to(REPO)}: missing {quote!r}")
    return problems


def run_one(binary: Path, root: Path, run: str, out_dir: Path) -> str:
    d = root / run
    stem = run.replace("/", "_")
    log = out_dir / f"{stem}.log"
    cmd = [str(binary), *(str(d / f) for f in
                          ("rover.obs", "base.obs", "base.nav", "imu.csv", "reference.csv")),
           *OPTIONS, "--out", str(out_dir / f"{stem}.csv")]
    with log.open("w") as fh:
        subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, check=True)
    return log.read_text()


def report(measured: dict, baseline: dict, args) -> int:
    for run, figs in measured.items():
        s, h = figs["sequential"], figs["hybrid_zupt"]
        print(f"{run}: sequential {s['within_50cm_pct']:.1f}% {s['rms_3d_m']:.3f} m, "
              f"hybrid --zupt {h['within_50cm_pct']:.1f}% {h['rms_3d_m']:.3f} m")
    if args.update_baseline:
        baseline = dict(baseline)
        baseline["runs"] = {run: measured[run] for run in RUNS if run in measured}
        args.baseline.write_text(json.dumps(baseline, indent=2) + "\n")
        print(f"wrote {args.baseline}; update README.md and docs/fgo_tc_port.md to match "
              "(the docs mode lists what they must quote)")
        return 0
    wanted = {run: baseline["runs"][run] for run in measured if run in baseline["runs"]}
    problems = compare(measured, {"runs": wanted})
    for p in problems:
        print(f"FAIL: {p}")
    print("OK" if not problems else f"{len(problems)} figure(s) differ from {args.baseline.name}")
    return 1 if problems else 0


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--baseline", type=Path, default=BASELINE)
    sub = p.add_subparsers(dest="mode", required=True)
    r = sub.add_parser("run", help="run gnss_fgo_tc on PPC and compare")
    r.add_argument("--binary", type=Path, required=True)
    r.add_argument("--dataset-root", type=Path, required=True,
                   help="directory holding tokyo/run1 ... nagoya/run3")
    r.add_argument("--output-dir", type=Path, default=REPO / "output" / "fgo_tc_figures")
    r.add_argument("--runs", default=",".join(RUNS), help="comma-separated subset")
    r.add_argument("--jobs", type=int, default=1)
    r.add_argument("--update-baseline", action="store_true")
    lg = sub.add_parser("logs", help="compare logs from an earlier run")
    lg.add_argument("--log-dir", type=Path, required=True)
    lg.add_argument("--update-baseline", action="store_true")
    sub.add_parser("docs", help="check README.md and docs/fgo_tc_port.md against the baseline")
    args = p.parse_args()

    baseline = load_baseline(args.baseline)
    if args.mode == "docs":
        problems = check_docs(baseline)
        for prob in problems:
            print(f"FAIL: {prob}")
        print("OK" if not problems else f"{len(problems)} quote(s) missing")
        return 1 if problems else 0

    if args.mode == "logs":
        measured = {}
        for run in RUNS:
            log = args.log_dir / f"{run.replace('/', '_')}.log"
            if log.exists():
                measured[run] = parse_log(log.read_text())
        if not measured:
            raise SystemExit(f"no <city>_<run>.log files in {args.log_dir}")
        return report(measured, baseline, args)

    runs = [x for x in args.runs.split(",") if x]
    unknown = sorted(set(runs) - set(RUNS))
    if unknown:
        raise SystemExit(f"unknown runs: {', '.join(unknown)}")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        logs = dict(zip(runs, pool.map(
            lambda run: run_one(args.binary, args.dataset_root, run, args.output_dir), runs)))
    measured = {run: parse_log(logs[run]) for run in runs}
    return report(measured, baseline, args)


if __name__ == "__main__":
    sys.exit(main())
