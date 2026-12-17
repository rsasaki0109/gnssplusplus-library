#!/usr/bin/env python3
"""Tests for scripts/release/check_fgo_tc_figures.py.

The docs check runs against the real README.md and docs/fgo_tc_port.md, so a
change to the published gnss_fgo_tc figures that is not made in
docs/fgo_tc_release_baseline.json (or the other way round) fails here.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "release" / "check_fgo_tc_figures.py"

spec = importlib.util.spec_from_file_location("check_fgo_tc_figures", SCRIPT)
figures = importlib.util.module_from_spec(spec)
assert spec.loader is not None
spec.loader.exec_module(figures)

LOG = """\
Loaded 183001 IMU samples, 9151 reference points

============================================================
IMU/GNSS TC Results: 9151 epochs
restarts: 0, failed epochs: 0
============================================================

All (9151 ep, 7971 fix (87.1%), 1180 flt):
  3D RMS: 0.6579m, median: 0.0308m, <50cm: 95.4%
  E RMS:  0.4060m
  Fix 3D RMS: 0.0732m

GNSS-only : n=  9151 RMS   0.471 m  median  0.032 m  <0.5 m  93.7%  <3 m  99.2%  max    5.60 m
TC float  : n=  9151 RMS   0.376 m  median  0.307 m  <0.5 m  87.4%  <3 m 100.0%  max    1.40 m
TC fix    : n=  9151 RMS   0.157 m  median  0.031 m  <0.5 m  97.2%  <3 m 100.0%  max    1.04 m
  FIX     : n=  5902 RMS   0.112 m  median  0.030 m  <0.5 m  99.1%  <3 m 100.0%  max    0.57 m
"""


class FgoTcReleaseFiguresTest(unittest.TestCase):
    def setUp(self) -> None:
        self.baseline = figures.load_baseline(figures.BASELINE)

    def test_baseline_covers_every_ppc_run(self) -> None:
        self.assertEqual(sorted(self.baseline["runs"]), sorted(figures.RUNS))
        for run in self.baseline["runs"].values():
            self.assertEqual(sorted(run), ["hybrid_zupt", "sequential"])

    def test_docs_quote_the_baseline(self) -> None:
        self.assertEqual(figures.check_docs(self.baseline), [])

    def test_docs_check_notices_a_changed_figure(self) -> None:
        changed = copy.deepcopy(self.baseline)
        changed["runs"]["tokyo/run2"]["hybrid_zupt"]["within_50cm_pct"] += 0.1
        problems = figures.check_docs(changed)
        self.assertTrue(any("README.md" in p for p in problems), problems)
        self.assertTrue(any("fgo_tc_port.md" in p for p in problems), problems)

    def test_parse_log_reads_both_pipelines(self) -> None:
        self.assertEqual(figures.parse_log(LOG), {
            "sequential": {"within_50cm_pct": 95.4, "rms_3d_m": 0.658},
            "hybrid_zupt": {"within_50cm_pct": 97.2, "rms_3d_m": 0.157},
        })

    def test_parse_log_rejects_a_log_without_summaries(self) -> None:
        with self.assertRaises(ValueError):
            figures.parse_log("front end: 9151 epochs\n")

    def test_compare_reports_each_difference(self) -> None:
        base = {"runs": {"tokyo/run2": figures.parse_log(LOG), "tokyo/run1": figures.parse_log(LOG)}}
        measured = copy.deepcopy(base["runs"])
        measured["tokyo/run2"]["hybrid_zupt"]["within_50cm_pct"] = 97.8
        del measured["tokyo/run1"]
        problems = figures.compare(measured, base)
        self.assertIn("tokyo/run2 hybrid_zupt within_50cm_pct: measured 97.8, baseline 97.2",
                      problems)
        self.assertIn("tokyo/run1: not measured", problems)
        self.assertEqual(len(problems), 2)

    def test_logs_mode_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            (tmp_path / "tokyo_run2.log").write_text(LOG)
            baseline = tmp_path / "baseline.json"
            seed = {"schema": figures.SCHEMA, "runs": {}}
            baseline.write_text(json.dumps(seed))
            import subprocess
            import sys
            cmd = [sys.executable, str(SCRIPT), "--baseline", str(baseline), "logs",
                   "--log-dir", str(tmp_path)]
            self.assertEqual(subprocess.run(cmd + ["--update-baseline"],
                                            capture_output=True).returncode, 0)
            written = json.loads(baseline.read_text())
            self.assertEqual(written["runs"]["tokyo/run2"]["hybrid_zupt"]["within_50cm_pct"], 97.2)
            self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            written["runs"]["tokyo/run2"]["sequential"]["rms_3d_m"] = 0.657
            baseline.write_text(json.dumps(written))
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            self.assertIn("measured 0.658, baseline 0.657", result.stdout)


if __name__ == "__main__":
    unittest.main()
