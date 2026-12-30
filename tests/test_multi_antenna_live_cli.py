#!/usr/bin/env python3
"""gnss_multi_antenna_live: RTCM streams over TCP give what gnss_multi_antenna gives from files."""

import csv
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
APPS = Path(os.environ.get("GNSSPP_BUILD_DIR", ROOT / "build")) / "apps"
LIVE = APPS / "gnss_multi_antenna_live"
REPLAY = ROOT / "scripts" / "analysis" / "replay_rtcm_streams.py"
FLIGHT = ROOT / "tests" / "fixtures" / "multi_antenna_flight"
NAV = ROOT / "tests" / "fixtures" / "signal_sim" / "base.nav"
PLACES = ["0.2,0.2,0", "0.2,-0.2,0", "-0.2,-0.2,0", "-0.2,0.2,0"]


def rows(path):
    with open(path, newline="") as f:
        return {r["tow"]: r for r in csv.DictReader(f)}


@unittest.skipUnless(LIVE.exists(), "gnss_multi_antenna_live is not built")
@unittest.skipIf(sys.platform == "win32", "RTCM over TCP is not implemented on Windows")
class MultiAntennaLiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.dir = Path(tmp.name)
        cls.rtcm = []
        obs = []
        for k in range(1, 5):
            stem = cls.dir / f"ant{k}"
            subprocess.run([APPS / "gnss_rtcm_encode", "--obs", FLIGHT / f"ant{k}.obs", "--nav", NAV,
                            "--out", f"{stem}.rtcm", "--index", f"{stem}.idx", "--rinex-out", f"{stem}.obs",
                            "--duration", "15"], check=True, capture_output=True, timeout=60)
            cls.rtcm.append(f"{stem}.rtcm")
            obs += ["--obs", f"{stem}.obs", "--antenna", PLACES[k - 1]]
        subprocess.run([APPS / "gnss_multi_antenna", "--nav", NAV, "--out", cls.dir / "files.csv", "--quiet", *obs],
                       check=True, timeout=60)
        cls.files = rows(cls.dir / "files.csv")

    def live(self, sources, *options):
        (self.dir / "live.csv").unlink(missing_ok=True)
        args = [str(LIVE), "--out", str(self.dir / "live.csv"), *options]
        for source, place in zip(sources, PLACES):
            args += ["--obs", str(source), "--antenna", place]
        return subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def finish(self, process):
        try:
            _, err = process.communicate(timeout=60)
        except subprocess.TimeoutExpired:
            process.kill()
            process.communicate()
            raise
        self.assertEqual(process.returncode, 0, err)
        return rows(self.dir / "live.csv"), err

    def replay(self, *options):
        server = subprocess.Popen([sys.executable, str(REPLAY), *self.rtcm, "--port", "0", "--speed", "4", *options],
                                  stdout=subprocess.PIPE, text=True)
        self.addCleanup(server.stdout.close)
        self.addCleanup(server.wait)
        self.addCleanup(server.kill)
        return [f"tcp://127.0.0.1:{int(server.stdout.readline())}" for _ in self.rtcm]

    def assert_same_attitude(self, live):
        for tow, row in live.items():
            for angle in ("roll_deg", "pitch_deg", "heading_deg"):
                # RTCM rounds the carrier phase to 0.14 mm.
                error = (float(row[angle]) - float(self.files[tow][angle]) + 180.0) % 360.0 - 180.0
                self.assertLess(abs(error), 0.1, (tow, angle))

    def test_files_and_streams_give_the_same(self):
        # The recording is of 2024: without --nav the week has to be given; ephemerides are in the streams.
        live, _ = self.finish(self.live(self.rtcm, "--gps-week", "2324"))
        self.assertEqual(live.keys(), self.files.keys())
        self.assert_same_attitude(live)
        # Generous limits: this is about completeness, not about the speed of the machine.
        live, err = self.finish(self.live(self.replay("--delay-ms", "0,20,0,5", "--jitter-ms", "10"),
                                          "--nav", str(NAV), "--max-wait-ms", "5000", "--max-lag-ms", "60000"))
        self.assertEqual(live.keys(), self.files.keys(), err)
        self.assert_same_attitude(live)
        self.assertTrue(all(r["antennas"] == "4" and float(r["latency_ms"]) >= 0.0 for r in live.values()))

    def test_goes_on_without_an_antenna_that_drops(self):
        live, err = self.finish(self.live(self.replay("--disconnect", "2:6"), "--nav", str(NAV),
                                          "--max-wait-ms", "5000", "--max-lag-ms", "60000"))
        self.assertIn("antenna 2 ended", err)
        self.assertGreater(len(live), 0.9 * len(self.files))
        antennas = [r["antennas"] for _, r in sorted(live.items(), key=lambda item: float(item[0]))]
        self.assertEqual(antennas[0], "4")
        self.assertEqual(antennas[-1], "3")

    @unittest.skipIf(sys.platform == "win32", "signals")
    def test_interrupt_ends_the_run_with_a_summary(self):
        process = self.live(self.replay(), "--nav", str(NAV))
        out = self.dir / "live.csv"
        end = time.monotonic() + 30.0
        while time.monotonic() < end and (not out.exists() or len(out.read_text().splitlines()) < 5):
            time.sleep(0.05)
        process.send_signal(signal.SIGINT)
        live, err = self.finish(process)
        self.assertGreaterEqual(len(live), 4)
        self.assertIn("latency median", err)

    def test_errors(self):
        for sources, options, message in [
            (self.rtcm[:2], (), "at least three"),
            ([*self.rtcm[:2], self.dir / "none.rtcm"], (), "cannot open"),
            (self.rtcm, ("--gps-week", "1.5"), "whole number"),
        ]:
            process = self.live(sources, *options)
            _, err = process.communicate(timeout=30)
            self.assertEqual(process.returncode, 1)
            self.assertIn(message, err)


if __name__ == "__main__":
    unittest.main()
