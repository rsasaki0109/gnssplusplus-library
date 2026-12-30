#!/usr/bin/env python3
"""Tests for gnss antenna-layout."""

import argparse
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import gnss_antenna_layout as layout  # noqa: E402


def case(p95, share=1.0):
    return {"p95_deg": p95, "share": share, "wrong": 0, "epochs": 10, "interval_deg": [p95, p95] if p95 is not None else None}


class PartsTest(unittest.TestCase):
    def test_layouts_fill_the_room(self) -> None:
        every = layout.standard_layouts(1.0, 0.6, 6)
        self.assertEqual({len(p) for p in every.values()}, {2, 3, 4, 5, 6})
        for name, places in every.items():
            self.assertEqual(len(set(places)), len(places), name)
            self.assertLessEqual(max(abs(p[0]) for p in places), 0.5)
            self.assertLessEqual(max(abs(p[1]) for p in places), 0.3)
            self.assertEqual(layout.on_a_line(places), len(places) == 2, name)
        self.assertTrue(layout.on_a_line([(0.0, 0.0, 0.0), (0.3, 0.3, 0.0), (0.6, 0.6, 0.0)]))
        self.assertLessEqual(max(len(p) for p in layout.standard_layouts(1.0, 0.6, 3).values()), 3)

    def test_own_layouts_are_checked(self) -> None:
        self.assertEqual(layout.parse_layout("a:0,1,2;3,4,5"), ("a", [(0, 1, 2), (3, 4, 5)]))
        for text in ("0,1,2;3,4,5", "a:0,1,2", "a:0,1;2,3", "a:0,0,nan;1,1,1", "a:0,0,0;0,0,0.01", ":0,0,0;1,0,0", "a:x,0,0;1,0,0"):
            with self.assertRaises(argparse.ArgumentTypeError, msg=text):
                layout.parse_layout(text)
        for text in ("1", "0.01x1", "1x9", "axb"):
            with self.assertRaises(argparse.ArgumentTypeError, msg=text):
                layout.parse_size(text)

    def test_the_fewest_antennas_that_do_in_every_condition(self) -> None:
        def row(name, count, *errors, share=1.0):
            return {"name": name, "antennas_m": [[0, 0, 0]] * count, "imu": {c: case(e, share) for c, e in zip(layout.CONDITIONS, errors)}}

        rows = [row("a", 2, 0.1, 0.1, None), row("b", 3, 0.5, 0.9, 0.5), row("c", 3, 0.6, 0.8, 0.6), row("d", 3, 0.1, 0.1, 0.1, share=0.9),
                row("e", 4, 0.1, 0.1, 0.1)]
        self.assertEqual(layout.choose(rows, "imu", 1.0)["name"], "c")
        self.assertEqual(layout.choose(rows, "imu", 0.7)["name"], "e")
        self.assertIsNone(layout.choose(rows, "imu", 0.05))
        self.assertNotEqual(layout.nearest(rows, "imu")["name"], "a")
        self.assertEqual(layout.worst([case(0.5), case(None, 0.0), case(3.0)])["p95_deg"], None)


    def test_the_sky(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            for systems, wanted in (("gps", {"G"}), ("gps+galileo", {"G", "E"})):
                path = Path(d, "sky.nav")
                layout.write_navigation(path, systems)
                text = path.read_text()
                self.assertTrue(text.startswith(layout.NAV.read_text()))
                records = [line[:3] for line in text.partition("END OF HEADER")[2].splitlines()[1:] if line[:1] != " "]
                self.assertEqual({r[0] for r in records}, wanted)
                self.assertFalse({"E14", "E18"} & set(records))
                # The satellites that the page and the table speak of.
                flight = Path(d, "still.csv")
                flight.write_text("0,-3959310.0,3350320.0,3699550.0\n1,-3959310.0,3350320.0,3699550.0\n")
                for condition, mask in layout.MASKS.items():
                    done = subprocess.run([sys.executable, str(ROOT / "apps" / "gnss.py"), "signal-sim", "--nav", str(path), "--motion", str(flight),
                                           "--gps-week", "2324", "--tow", "187199.5", "--duration", "1", "--elevation-mask-deg", str(mask),
                                           "--obs-out", f"{d}/still.obs", *(["--galileo"] if systems != "gps" else [])], capture_output=True, text=True)
                    self.assertEqual(done.returncode, 0, done.stderr)
                    seen = sum(line.rstrip().endswith("LOS") for line in done.stdout.splitlines())
                    self.assertEqual(seen, layout.SATELLITES[systems][condition], f"{systems} {condition}")


class RunTest(unittest.TestCase):
    def test_a_short_study(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            command = [sys.executable, str(ROOT / "apps" / "gnss.py"), "antenna-layout", "--size", "0.4x0.4", "--max-antennas", "3", "--flights", "2",
                       "--seconds", "15", "--jobs", "2", "--layout", "<b>mine:0.2,0,0;-0.2,0.2,0;-0.2,-0.2,0", "--out", f"{d}/a.html", "--json", f"{d}/a.json"]
            done = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            result = json.loads(Path(d, "a.json").read_text())
            page = Path(d, "a.html").read_text(encoding="utf-8")
        rows = {row["name"]: row for row in result["layouts"]}
        self.assertEqual(len(rows), 5)
        for name, row in rows.items():
            self.assertGreater(row["imu"]["open"]["share"], 0.95, name)
            self.assertLess(row["imu"]["open"]["p95_deg"], 3.0, name)
            self.assertIsNotNone(row["imu"]["lost"]["p95_deg"], name)
            self.assertEqual(row["alone"]["open"]["p95_deg"] is None, name.startswith("2"), name)
            self.assertIsNone(row["alone"]["lost"]["p95_deg"], name)
        self.assertIn("&lt;b&gt;mine", page)
        self.assertNotIn("<b>mine", page)
        self.assertNotIn("http", page)


if __name__ == "__main__":
    unittest.main()
