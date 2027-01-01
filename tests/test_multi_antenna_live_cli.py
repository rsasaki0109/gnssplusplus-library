#!/usr/bin/env python3
"""gnss_multi_antenna_live: RTCM streams over TCP give what gnss_multi_antenna gives from files."""

import csv
import json
import math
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
UBX = ROOT / "scripts" / "analysis" / "rinex_to_ubx.py"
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
        # The IMU of the same time: the recording is longer.
        imu = (FLIGHT / "imu.csv").read_text().splitlines(keepends=True)
        cls.imu = cls.dir / "imu.csv"
        cls.imu.write_text("".join(imu[:1 + 16 * 200]))
        for name, options in [("files", obs), ("files_imu", [*obs[:8], "--imu", cls.imu])]:
            subprocess.run([APPS / "gnss_multi_antenna", "--nav", NAV, "--out", cls.dir / f"{name}.csv", "--quiet",
                            *options], check=True, timeout=60)
        cls.files = rows(cls.dir / "files.csv")
        cls.files_imu = rows(cls.dir / "files_imu.csv")  # two antennas

    def live(self, sources, *options, stdin=None, option="--obs"):
        (self.dir / "live.csv").unlink(missing_ok=True)
        args = [str(LIVE), "--out", str(self.dir / "live.csv"), *options]
        for source, place in zip(sources, PLACES):
            args += [option, str(source), "--antenna", place]
        return subprocess.Popen(args, stdin=stdin, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def finish(self, process):
        try:
            _, err = process.communicate(timeout=60)
        except subprocess.TimeoutExpired:
            process.kill()
            process.communicate()
            raise
        self.assertEqual(process.returncode, 0, err)
        return rows(self.dir / "live.csv"), err

    def replay(self, *options, antennas=4):
        rtcm = self.rtcm[:antennas]
        server = subprocess.Popen([sys.executable, str(REPLAY), *rtcm, "--port", "0", "--speed", "4", *options],
                                  stdout=subprocess.PIPE, text=True)
        self.addCleanup(server.stdout.close)
        self.addCleanup(server.wait)
        self.addCleanup(server.kill)
        return [f"tcp://127.0.0.1:{int(server.stdout.readline())}"
                for _ in range(antennas + ("--imu" in options))]

    def assert_same_attitude(self, live, files=None, limit=0.1):
        files = files or self.files
        for tow, row in live.items():
            for angle in ("roll_deg", "pitch_deg", "heading_deg"):
                # RTCM rounds the carrier phase to 0.14 mm.
                error = (float(row[angle]) - float(files[tow][angle]) + 180.0) % 360.0 - 180.0
                self.assertLess(abs(error), limit, (tow, angle))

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

    def test_an_imu_that_does_not_fit_the_antennas_is_told_of(self):
        # Slow turns that are not there, as vibration makes them where the samples are too few for it.
        head, *lines = self.imu.read_text().splitlines()
        wrong = self.dir / "wrong.csv"
        for k, line in enumerate(lines):
            x = line.split(",")
            x[5] = f"{float(x[5]) + (8 * math.sin(1.5 * (k / 200 - 3)) if k > 600 else 0):.6f}"
            lines[k] = ",".join(x)
        wrong.write_text("\n".join([head, *lines]) + "\n")
        command = [APPS / "gnss_multi_antenna", "--nav", NAV, "--out", self.dir / "wrong_out.csv", "--quiet"]
        for k, place in enumerate(PLACES, 1):
            command += ["--obs", self.dir / f"ant{k}.obs", "--antenna", place]
        for imu, told in ((self.imu, []), (wrong, ["--imu-check on trusts"])):
            files = subprocess.run([str(c) for c in [*command, "--imu", imu]], check=True, capture_output=True, text=True, timeout=60).stderr
            path = self.dir / "imu_status.jsonl"
            _, live = self.finish(self.live(self.rtcm, "--nav", str(NAV), "--imu", str(imu), "--status", str(path)))
            self.assertIs(json.loads(path.read_text().splitlines()[-1])["imu_fits"], not told)
            for err in (files, live):
                self.assertEqual(err.count("the IMU does not fit the antennas, seen at TOW"), len(told), err)
                self.assertTrue(all(text in err for text in told), err)

    def test_shaking_imu_with_samples_between_the_epochs(self):
        # 80 Hz and 20 m/s^2, 1 ms after the epochs; it averages out if the IMU is interpolated to them.
        head, *lines = self.imu.read_text().splitlines()
        shaken = self.dir / "shaken.csv"
        for k, line in enumerate(lines):
            x = line.split(",")
            x[0] = f"{float(x[0]) + 1e-3:.4f}"
            x[2] = f"{float(x[2]) + (20 * math.sin(2 * math.pi * 80 * (k / 200 + 1e-3) + 1) if k > 600 else 0):.6f}"
            lines[k] = ",".join(x)
        shaken.write_text("\n".join([head, *lines]) + "\n")
        command = [APPS / "gnss_multi_antenna", "--nav", NAV, "--out", self.dir / "shaken_out.csv", "--quiet", "--imu", shaken]
        for k in range(2):
            command += ["--obs", self.dir / f"ant{k + 1}.obs", "--antenna", PLACES[k]]
        subprocess.run([str(c) for c in command], check=True, timeout=60)
        files = rows(self.dir / "shaken_out.csv")
        self.assert_same_attitude(files, self.files_imu, 1.0)  # a time stamp 1 ms late alone makes some tenths
        live, _ = self.finish(self.live(self.rtcm[:2], "--nav", str(NAV), "--imu", str(shaken)))
        self.assertEqual(live.keys(), files.keys())
        self.assert_same_attitude(live, files)
        *ports, imu = self.replay("--imu", str(shaken), antennas=2)
        live, err = self.finish(self.live(ports, "--nav", str(NAV), "--imu", imu, "--max-wait-ms", "5000", "--max-lag-ms", "60000"))
        self.assertEqual(live.keys(), files.keys(), err)
        self.assert_same_attitude(live, files)

    def test_receiver_clocks_off_by_whole_milliseconds(self):
        # As in the RXM-RAWX of u-blox receivers: time tag, pseudorange and carrier phase move together.
        for ms in ((0, 3, -2, 6), (6, 0, 1, 0)):
            command = [APPS / "gnss_multi_antenna", "--nav", NAV, "--out", self.dir / "clocks.csv", "--quiet"]
            for k, late in enumerate(ms, 1):
                lines, header = [], True
                for line in (FLIGHT / f"ant{k}.obs").read_text().splitlines():
                    if header:
                        header = "END OF HEADER" not in line
                    elif line[0] == ">":
                        minutes, seconds = int(line[13:15]) * 60 + int(line[16:18]), float(line[18:29]) + late * 1e-3
                        minutes, seconds = minutes + int(seconds // 60), seconds % 60
                        line = f"{line[:13]}{minutes // 60:02d} {minutes % 60:02d}{seconds:11.7f}{line[29:]}"
                    else:  # C1C, L1C
                        code, phase = float(line[3:17]) + late * 299792.458, float(line[19:33]) + late * 1575420.0
                        line = f"{line[:3]}{code:14.3f}{line[17:19]}{phase:14.3f}{line[33:]}"
                    lines.append(line)
                moved = self.dir / f"clock{k}.obs"
                moved.write_text("\n".join(lines) + "\n")
                command += ["--obs", moved, "--antenna", PLACES[k - 1]]
            subprocess.run([str(c) for c in command], check=True)
            # The time comes back to GPS time. Those of the class are of the first 15 s.
            files = {f"{float(t):.2f}": r for t, r in self.files.items()}
            found = {f"{float(t):.2f}": r for t, r in rows(self.dir / "clocks.csv").items()}
            found = {t: r for t, r in found.items() if float(t) <= max(map(float, files))}
            self.assertEqual(found.keys(), files.keys())
            self.assert_same_attitude(found, files)

    def test_antenna_map(self):
        # Found from this flight with its IMU and used on the same one: this is about the files and options.
        command = [APPS / "gnss_multi_antenna", "--nav", NAV, "--quiet"]
        for k, place in enumerate(PLACES, 1):
            command += ["--obs", FLIGHT / f"ant{k}.obs", "--antenna", place]
        found, out = self.dir / "map.csv", self.dir / "mapped.csv"
        subprocess.run([*command, "--imu", FLIGHT / "imu.csv", "--out", self.dir / "map_flight.csv", "--antenna-map-out", found], check=True, timeout=60)
        self.assertTrue(found.read_text().startswith("# antenna phase map"))
        subprocess.run([*command, "--out", out, "--antenna-map", found], check=True, timeout=60)
        self.assertEqual(rows(out).keys() & self.files.keys(), self.files.keys())
        self.assertNotEqual(rows(out)[min(self.files)], self.files[min(self.files)])
        # The live version, with and without the IMU, as from the same files.
        recorded = [APPS / "gnss_multi_antenna", "--nav", NAV, "--quiet", "--antenna-map", found]
        for k, place in enumerate(PLACES, 1):
            recorded += ["--obs", self.dir / f"ant{k}.obs", "--antenna", place]
        for imu in ([], ["--imu", str(self.imu)]):
            subprocess.run([*recorded, *imu, "--out", out], check=True, timeout=60)
            live, err = self.finish(self.live(self.rtcm, "--nav", str(NAV), "--antenna-map", str(found), *imu))
            self.assertEqual(live.keys(), rows(out).keys(), err)
            self.assert_same_attitude(live, rows(out))
        # It finds a map itself, the one the same files give, and says from where signals have come.
        own, status = self.dir / "own.csv", self.dir / "map_status.jsonl"
        self.finish(self.live(self.rtcm, "--nav", str(NAV), "--imu", str(self.imu), "--antenna-map-out", str(own), "--status", str(status)))
        subprocess.run([*recorded[:4], *recorded[6:], "--imu", self.imu, "--out", out, "--antenna-map-out", found], check=True, timeout=60)
        size, *live = own.read_text().splitlines()[1:]
        self.assertEqual(size, found.read_text().splitlines()[1])
        for a, b in zip(live, found.read_text().splitlines()[2:]):
            for x, y in zip(a.split(","), b.split(",")):
                self.assertAlmostEqual(float(x), float(y), delta=3e-4)
        lines = [json.loads(line) for line in status.read_text().splitlines()]
        counts = [[a["seen"].count("1") for a in line["antennas"]] for line in lines]
        self.assertTrue(all(line["mapping"] for line in lines))
        self.assertEqual({len(a["seen"]) for a in lines[-1]["antennas"]}, {92})
        self.assertTrue(all(x <= y for a, b in zip(counts, counts[1:]) for x, y in zip(a, b)))
        self.assertGreater(min(counts[-1]), 30)
        process = self.live(self.rtcm, "--nav", str(NAV), "--antenna-map", str(FLIGHT / "truth.csv"))
        self.assertIn("no antenna map of 4 antennas", process.communicate(timeout=60)[1])
        self.assertEqual(process.returncode, 1)
        for wrong in (FLIGHT / "truth.csv", self.dir / "none.csv"):
            done = subprocess.run([*command, "--out", out, "--antenna-map", wrong], capture_output=True, text=True, timeout=60)
            self.assertEqual(done.returncode, 1)
            self.assertIn("no antenna map of 4 antennas", done.stderr)

    def test_ubx_brings_its_own_ephemerides(self):
        # Clocks off by whole milliseconds as those of u-blox receivers, NMEA in between, no --nav and no week.
        sources = []
        reference = [APPS / "gnss_multi_antenna", "--nav", NAV, "--out", self.dir / "all.csv", "--quiet"]
        for k, ms in enumerate((0, 3, -2, 6), 1):
            sources.append(self.dir / f"ant{k}.ubx")
            subprocess.run([sys.executable, UBX, "--obs", FLIGHT / f"ant{k}.obs", "--nav", NAV, "--out", sources[-1],
                            "--clock-ms", str(ms)], check=True, timeout=60)
            reference += ["--obs", FLIGHT / f"ant{k}.obs", "--antenna", PLACES[k - 1]]
        subprocess.run([str(c) for c in reference], check=True, timeout=60)
        expected = {f"{float(t):.2f}": r for t, r in rows(self.dir / "all.csv").items()}

        # With --nav it is what the RINEX files give.
        live, _ = self.finish(self.live(sources, "--nav", str(NAV), option="--ubx"))
        live = {f"{float(t):.2f}": r for t, r in live.items()}
        self.assertEqual(live.keys(), expected.keys())
        self.assert_same_attitude(live, expected)

        # Without, it begins when the subframes 1 to 3 of enough satellites have come: 18 s after the start.
        server = subprocess.Popen([sys.executable, str(REPLAY), *map(str, sources), "--port", "0", "--speed", "4"],
                                  stdout=subprocess.PIPE, text=True)
        self.addCleanup(server.stdout.close)
        self.addCleanup(server.wait)
        self.addCleanup(server.kill)
        ports = [f"tcp://127.0.0.1:{int(server.stdout.readline())}" for _ in sources]
        live, err = self.finish(self.live(ports, "--max-wait-ms", "5000", "--max-lag-ms", "60000", option="--ubx"))
        times = sorted(map(float, live))
        self.assertAlmostEqual(times[0], 187218.0, delta=0.31, msg=err)
        self.assertGreater(len(times), 190)
        self.assertNotIn("Warning", err)
        # Fewer satellites than with --nav, for some were out of sight for a subframe.
        self.assert_same_attitude({f"{float(t):.2f}": r for t, r in live.items()}, expected, limit=6.0)

    def test_says_what_a_ubx_receiver_does_not_send(self):
        bare = self.dir / "bare.ubx"  # no subframes
        subprocess.run([sys.executable, UBX, "--obs", FLIGHT / "ant1.obs", "--out", bare], check=True, timeout=60)
        silent = self.dir / "nmea.ubx"
        silent.write_bytes(b"$GNRMC,,V,,,,,,,,,,N*4D\r\n" * 50)
        live, err = self.finish(self.live([bare, bare, silent], option="--ubx"))
        self.assertEqual(live, {})
        self.assertIn("antenna 3 sends no measurements (UBX-RXM-RAWX)", err)
        self.assertNotIn("antenna 1 sends no", err)
        self.assertIn("no receiver sends ephemerides (UBX-RXM-SFRBX)", err)

    def test_with_an_imu_two_antennas_give_the_same(self):
        live, _ = self.finish(self.live(self.rtcm[:2], "--nav", str(NAV), "--imu", str(self.imu)))
        self.assertGreater(len(live), 120)
        self.assertEqual(live.keys(), self.files_imu.keys())
        self.assert_same_attitude(live, self.files_imu)
        # With a rate, the samples of a file take their place between the epochs.
        steady, _ = self.finish(self.live(self.rtcm[:2], "--nav", str(NAV), "--imu", str(self.imu), "--rate", "10"))
        self.assertGreater(len(steady), 120)
        self.assertLess(max(float(r["epoch_age_s"]) for r in list(steady.values())[:-15]), 0.11)
        self.assert_same_attitude({t: r for t, r in steady.items() if t in self.files_imu}, self.files_imu, limit=3.0)
        *antennas, imu = self.replay("--imu", str(self.imu), "--delay-ms", "10,40", antennas=2)
        live, err = self.finish(self.live(antennas, "--nav", str(NAV), "--imu", imu,
                                          "--max-wait-ms", "5000", "--max-lag-ms", "60000"))
        self.assertEqual(live.keys(), self.files_imu.keys(), err)
        self.assert_same_attitude(live, self.files_imu)

    def test_rows_at_the_rate_of_the_imu_while_the_antennas_are_silent(self):
        # Lines without column names on stdin, one of them broken.
        *antennas, imu = self.replay("--imu", str(self.imu), "--silent", "1:8:10", "--silent", "2:8:10", antennas=2)
        host, port = imu[len("tcp://"):].split(":")
        feed = subprocess.Popen([sys.executable, "-c", f"""
import socket, sys
with socket.create_connection(("{host}", {port})) as s, s.makefile("rb") as f:
    f.readline()
    sys.stdout.buffer.write(b"1.5,-3.25\\n")
    for line in f:
        sys.stdout.buffer.write(line)
        sys.stdout.buffer.flush()
"""], stdout=subprocess.PIPE)
        self.addCleanup(feed.wait)
        self.addCleanup(feed.stdout.close)
        live, err = self.finish(self.live(antennas, "--nav", str(NAV), "--imu", "-", "--rate", "50",
                                          "--max-wait-ms", "5000", "--max-lag-ms", "60000", stdin=feed.stdout))
        self.assertIn("1 IMU lines not understood", err)
        times = [float(t) for t in live]
        self.assertEqual(times, sorted(times))
        self.assertLess(max(b - a for a, b in zip(times, times[1:])), 0.05)
        self.assertGreater(max(float(r["epoch_age_s"]) for r in live.values()), 1.5)
        both = {t: r for t, r in live.items() if t in self.files_imu}
        self.assertGreater(len(both), 100)
        self.assert_same_attitude(both, self.files_imu, limit=5.0)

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

    def test_status_names_swapped_antennas(self):
        def last_line(order):
            path = self.dir / "status.jsonl"
            self.finish(self.live([self.rtcm[k] for k in order], "--nav", str(NAV), "--status", str(path)))
            lines = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(len(lines), 151)  # of files one per epoch: 15 s, 10 a second
            return lines[-1]

        good = last_line((0, 1, 2, 3))
        self.assertEqual((good["epochs"], good["solved"], good["fixed"], good["orders"], good["without"]), (1, 1, 1, [], -1))
        self.assertEqual(len(good["antennas"]), 4)
        for antenna in good["antennas"]:
            self.assertTrue(antenna["measured"])
            self.assertFalse(antenna["apart"])
            self.assertGreaterEqual(sum(s[3] == "used" for s in antenna["satellites"]), 5)
        self.assertEqual(last_line((1, 0, 2, 3))["orders"], [[1, 0, 2, 3]])

    def test_errors(self):
        for sources, options, message in [
            (self.rtcm[:2], (), "at least three"),
            (self.rtcm[:1], ("--imu", str(self.imu)), "--initial-heading"),
            (self.rtcm, ("--rate", "50"), "needs --imu"),
            (self.rtcm[:2], ("--imu", "-"), "cannot be mixed"),
            ([*self.rtcm[:2], self.dir / "none.rtcm"], (), "cannot open"),
            (self.rtcm, ("--gps-week", "1.5"), "whole number"),
        ]:
            process = self.live(sources, *options)
            _, err = process.communicate(timeout=30)
            self.assertEqual(process.returncode, 1)
            self.assertIn(message, err)


if __name__ == "__main__":
    unittest.main()
