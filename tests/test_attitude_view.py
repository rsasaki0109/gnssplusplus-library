#!/usr/bin/env python3
"""gnss attitude-view: rows reach the page as they come, and the demo flies and can lose its antennas."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from urllib import error, request

ROOT = Path(__file__).resolve().parents[1]
APPS = Path(os.environ.get("GNSSPP_BUILD_DIR", ROOT / "build")) / "apps"
HEAD = "tow,roll_deg,pitch_deg,heading_deg,antennas,latency_ms,epoch_age_s\n"
OPENER = request.build_opener(request.ProxyHandler({}))


class View:
    def __init__(self, test, *options, **more):
        self.process = subprocess.Popen(
            [sys.executable, str(ROOT / "apps" / "gnss.py"), "attitude-view", "--port", "0", *options],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, **more)
        test.addCleanup(self.close)
        self.url = self.process.stdout.readline().split()[0]

    def get(self, path, data=None, kind="application/json"):
        headers = {"Content-Type": kind} if data is not None else {}
        with OPENER.open(request.Request(self.url + path, data=data, headers=headers), timeout=20) as answer:
            return answer.read()

    def refused(self, *args, **options):
        try:
            self.get(*args, **options)
        except error.HTTPError as problem:
            with problem:
                return problem.code
        return None

    def events(self):
        with OPENER.open(self.url + "events", timeout=20) as stream:
            for line in stream:
                if line.startswith(b"data: "):
                    yield from json.loads(line[6:])

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        try:
            self.process.communicate(timeout=20)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.communicate()


@unittest.skipIf(sys.platform == "win32", "ends with SIGTERM")
class AttitudeViewTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.csv = Path(folder.name) / "live.csv"

    def test_follows_a_file_and_starts_again_with_it(self):
        self.csv.write_text(HEAD + "10,1,2,3,4,0.5,0\nbroken\n10.1,1,2,nan,4,0.5,0\n10.1,1,2,4,4,0.5")
        view = View(self, str(self.csv), "--antenna", "0,0,0", "--antenna", "1,0,0")
        events = view.events()
        self.assertEqual(next(events), ["columns", HEAD.strip().split(",")])
        self.assertEqual(next(events), ["row", [10, 1, 2, 3, 4, 0.5, 0]])
        with self.csv.open("a") as f:
            f.write(",0\n")  # the end of the line comes later
        self.assertEqual(next(events), ["row", [10.1, 1, 2, 4, 4, 0.5, 0]])
        self.csv.write_text(HEAD + "9,1,2,3,4,0.5,0\n")
        self.assertEqual([next(events)[0], next(events)[1][0]], ["columns", 9])
        events.close()
        setup = json.loads(view.get("setup"))
        self.assertEqual((setup["antennas"], setup["demo"], setup["truth"]), ([[0, 0, 0], [1, 0, 0]], False, False))
        self.assertIn(b"live_page.js", view.get(""))
        self.assertIn(b"LiveFlight", view.get("js/live_data.js"))
        self.assertGreater(len(json.loads(view.get("town.json"))["buildings"]), 10)  # the scenery
        for path in ("truth.csv", "../README.md", "../apps/gnss.py", "js/../../mkdocs.yml", "%2e%2e/README.md"):
            self.assertEqual(view.refused(path), 404, path)
        self.assertEqual(view.refused("switch", b'{"index":0,"off":true}'), 404)

    def test_reads_stdin_and_says_what_is_missing(self):
        view = View(self, "-", "--antenna", "0,0,0", stdin=subprocess.PIPE)
        view.process.stdin.write(HEAD + "10,1,2,3,4,0.5,0\n")
        view.process.stdin.close()
        view.process.stdin = None
        events = view.events()
        self.assertEqual([next(events)[0] for _ in range(3)], ["columns", "row", "end"])
        events.close()
        for options, message in [((), "--demo"), (("a.csv",), "--antenna"), (("--demo", "a.csv"), "--demo"),
                                 (("--ubx", "a", "--antenna", "0,0,0", "--demo"), "instead of"), (("--swapped", "a.csv"), "--swapped"),
                                 (("a.csv", "--save", "b.csv", "--antenna", "0,0,0"), "--save")]:
            done = subprocess.run([sys.executable, str(ROOT / "apps" / "gnss.py"), "attitude-view", *options],
                                  capture_output=True, text=True, timeout=30)
            self.assertEqual(done.returncode, 2)
            self.assertIn(message, done.stderr)

    @unittest.skipUnless((APPS / "gnss_multi_antenna_live").exists(), "gnss_multi_antenna_live is not built")
    def test_runs_the_receivers_itself_and_checks_them(self):
        flight = ROOT / "tests" / "fixtures" / "multi_antenna_flight"
        nav = ROOT / "tests" / "fixtures" / "signal_sim" / "base.nav"
        options = ["--nav", str(nav)]
        for k, place in enumerate(["0.2,0.2,0", "0.2,-0.2,0", "-0.2,-0.2,0"], 1):
            ubx = self.csv.with_name(f"ant{k}.ubx")
            subprocess.run([sys.executable, str(ROOT / "scripts" / "analysis" / "rinex_to_ubx.py"), "--obs",
                            str(flight / f"ant{k}.obs"), "--out", str(ubx)], check=True, timeout=60)
            options += ["--ubx", str(ubx), "--antenna", place]
        view = View(self, "--save", str(self.csv), *options)
        seen = {}
        events = view.events()
        for kind, value in events:
            seen.setdefault(kind, []).append(value)
            if kind == "end" and "status" in seen:
                break
        events.close()
        self.assertGreater(len(seen["row"]), 10)
        self.assertEqual(len(seen["status"][-1]["antennas"]), 3)
        self.assertEqual(json.loads(view.get("setup"))["antennas"], [[0.2, 0.2, 0], [0.2, -0.2, 0], [-0.2, -0.2, 0]])
        self.assertGreater(len(self.csv.read_text().splitlines()), 300)

    @unittest.skipUnless((APPS / "gnss_multi_antenna_live").exists(), "gnss_multi_antenna_live is not built")
    def test_the_demo_goes_on_without_antennas_and_stops_without_the_imu(self):
        view = View(self, "--demo", "--speed", "4")
        truth = {round(float(line.split(",")[0]), 1): float(line.split(",")[1])
                 for line in view.get("truth.csv").decode().splitlines()[1:]}
        first = min(truth)
        for data, kind in [(b'{"index":0,"off":true}', "text/plain"), (b'{"index":5,"off":true}', "application/json"),
                           (b'{"index":0,"off":1}', "application/json"), (b"[]", "application/json")]:
            self.assertEqual(view.refused("switch", data, kind), 400, data)

        def switch(indices, off):
            for index in indices:
                view.get("switch", json.dumps({"index": index, "off": off}).encode())

        ages, scored = [], 0
        events = view.events()
        deadline = time.monotonic() + 40
        dark = False
        for kind, value in events:
            self.assertLess(time.monotonic(), deadline)
            if kind != "row":
                continue
            since = value[0] - first
            if since > 8 and not dark:
                dark = True
                switch(range(4), True)
            if dark:
                ages.append(value[-1])
            tow = round(value[0], 1)
            if since > 5 and abs(value[0] - tow) < 1e-4:
                scored += 1
                self.assertLess(abs((value[1] - truth[tow] + 180) % 360 - 180), 5.0, value)
            if since > 13:
                break
        self.assertGreater(max(ages), 2.0)  # on the IMU alone
        self.assertGreater(scored, 40)
        switch([4], True)
        time.sleep(0.5)
        self.assertEqual(json.loads(view.get("setup"))["off"], [True] * 5)
        rows = []
        reader = threading.Thread(target=lambda: rows.extend(event for event in events if event[0] == "row"), daemon=True)
        reader.start()
        time.sleep(0.5)
        before = len(rows)
        time.sleep(0.7)
        self.assertEqual(len(rows), before)  # nothing to compute from
        switch(range(4), False)
        time.sleep(0.8)
        self.assertGreater(len(rows), before)  # the antennas alone
        view.close()
        self.assertEqual(view.process.returncode, 0)
        reader.join(5)


if __name__ == "__main__":
    unittest.main()
