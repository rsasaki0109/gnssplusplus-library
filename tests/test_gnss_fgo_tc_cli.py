"""End-to-end regression tests for gnss_fgo_tc (IMU/GNSS tightly coupled FGO).

Runs the sequential, --batch and --hybrid --zupt pipelines on the 40 s PPC
Tokyo run1 excerpt in tests/fixtures/realtime_stress (RTCM3 converted to RINEX
with gnss_convert, 100 Hz IMU, 5 Hz reference) and checks the 3D error against
the reference, the output CSV layout and the argument validation. The --rtcm
mode reads the RTCM3 streams directly and must give the RINEX path's output
byte for byte when it uses the same navigation file. Fault injection (an IMU
gap, corrupt IMU samples, a GNSS outage, a start while moving) checks that the
sequential pass detects the fault, restarts and converges again. Served over
tcp:// the streams must give the file input's causal-pairing output (and stay
close to it when the base connection drops and --reconnect re-opens it); a
rover that falls behind skips to the newest epochs (--max-lag). The accuracy
bounds leave margin over the values at the time of writing (sequential 56% of
epochs within 0.5 m; batch and hybrid 100%, 3D RMS 0.056 m).

gnss_fgo_tc is only built with the optional GTSAM backend; without it the
tests skip.
"""

from __future__ import annotations

import csv
import datetime
import math
import os
import signal
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "tests" / "fixtures" / "realtime_stress"
EPOCHS = 201  # 40 s at 5 Hz, both ends included


def find_executable(name: str) -> Path:
    binary_dir = Path(os.environ["GNSSPP_BINARY_DIR"])
    executable = f"{name}.exe" if os.name == "nt" else name
    candidates = [
        binary_dir / "apps" / executable,
        *(binary_dir / "apps" / config / executable for config in ("Release", "RelWithDebInfo", "Debug")),
    ]
    found = next((c for c in candidates if c.is_file()), None)
    if found is None:
        raise RuntimeError(f"{name} executable not found; checked: {', '.join(map(str, candidates))}")
    return found


class RtcmServer:
    """Serves a file on a localhost port; with `drop_after` the first
    connection closes after that many bytes and the next one resumes."""

    def __init__(self, path: Path, drop_after: int = 0) -> None:
        self.data = path.read_bytes()
        self.drop_after = drop_after
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.sock.settimeout(60)
        self.url = f"tcp://127.0.0.1:{self.sock.getsockname()[1]}"
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self) -> None:
        pos = 0
        try:
            while pos < len(self.data):
                conn, _ = self.sock.accept()
                with conn:
                    end = self.drop_after if pos == 0 and self.drop_after else len(self.data)
                    conn.sendall(self.data[pos:end])
                    pos = end
        except OSError:
            pass
        finally:
            self.sock.close()


class GnssFgoTcCliTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        try:
            cls.tc = find_executable("gnss_fgo_tc")  # only built with GTSAM
        except RuntimeError as exc:
            raise unittest.SkipTest(str(exc)) from exc
        cls.temp = tempfile.TemporaryDirectory(prefix="gnss_fgo_tc_cli_")
        cls.dir = Path(cls.temp.name)
        probe = subprocess.run([str(cls.tc), "x", "x", "x", "x"], capture_output=True, text=True)
        if "needs a build with GTSAM" in probe.stderr:
            cls.temp.cleanup()
            raise unittest.SkipTest("gnss_fgo_tc was built without GTSAM")
        convert = find_executable("gnss_convert")
        for name, nav in (("rover", False), ("base", True)):
            args = [str(convert), "--input", str(FIXTURE / f"{name}.rtcm"), "--format", "rtcm",
                    "--gps-week", "2324", "--obs-out", str(cls.dir / f"{name}.obs"), "--quiet"]
            if nav:
                args += ["--nav-out", str(cls.dir / "base.nav")]
            subprocess.run(args, check=True, capture_output=True)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.temp.cleanup()

    def run_tc(self, *options: str, reference: bool = True) -> subprocess.CompletedProcess:
        args = [str(self.tc), str(self.dir / "rover.obs"), str(self.dir / "base.obs"),
                str(self.dir / "base.nav"), str(FIXTURE / "imu.csv")]
        if reference:
            args.append(str(FIXTURE / "reference.csv"))
        return subprocess.run([*args, "--quiet", *options], capture_output=True, text=True)

    def solve(self, *options: str) -> list[dict[str, str]]:
        out = self.dir / "epochs.csv"
        out.unlink(missing_ok=True)
        result = self.run_tc(*options, "--out", str(out))
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        with out.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def accuracy(self, rows: list[dict[str, str]]) -> tuple[float, float]:
        err = [float(r["err3d"]) for r in rows]
        self.assertTrue(all(math.isfinite(e) for e in err))
        within = sum(e < 0.5 for e in err) / len(err)
        rms = math.sqrt(sum(e * e for e in err) / len(err))
        return within, rms

    def test_sequential(self) -> None:
        rows = self.solve()
        self.assertEqual(len(rows), EPOCHS)
        self.assertEqual(list(rows[0])[:8], ["ep", "tow", "tag", "nb", "x", "y", "z", "err3d"])
        self.assertTrue({r["tag"] for r in rows} <= {"FIX", "FLT"})
        self.assertTrue(any(r["tag"] == "FIX" for r in rows))
        within, rms = self.accuracy(rows)
        self.assertGreaterEqual(within, 0.45)
        fixed = [float(r["err3d"]) for r in rows if r["tag"] == "FIX"]
        self.assertLess(math.sqrt(sum(e * e for e in fixed) / len(fixed)), 0.10)

    def check_batch(self, rows: list[dict[str, str]]) -> None:
        self.assertEqual(len(rows), EPOCHS)
        self.assertEqual(list(rows[0])[:9], ["ep", "tow", "fix", "fix_rejected", "ratio_pass",
                                             "x", "y", "z", "err3d"])
        within, rms = self.accuracy(rows)
        self.assertGreaterEqual(within, 0.98)
        self.assertLess(rms, 0.10)
        self.assertGreaterEqual(sum(r["fix"] == "1" for r in rows) / len(rows), 0.8)

    def test_batch(self) -> None:
        self.check_batch(self.solve("--batch"))

    def test_hybrid_with_zero_velocity(self) -> None:
        self.check_batch(self.solve("--hybrid", "--zupt"))

    def test_runs_without_a_reference(self) -> None:
        result = self.run_tc("--batch", "--out", str(self.dir / "noref.csv"), reference=False)
        self.assertEqual(result.returncode, 0, msg=result.stderr)

    def run_rtcm(self, nav: str, *options: str, imu: str | None = None,
                 stdin: str | None = None) -> subprocess.CompletedProcess:
        args = [str(self.tc), str(FIXTURE / "rover.rtcm"), str(FIXTURE / "base.rtcm"), nav,
                imu or str(FIXTURE / "imu.csv"), str(FIXTURE / "reference.csv"), "--rtcm",
                "--quiet", *options]
        return subprocess.run(args, capture_output=True, text=True, input=stdin)

    def test_rtcm_matches_rinex(self) -> None:
        rinex = self.dir / "rinex_epochs.csv"
        result = self.run_tc("--out", str(rinex))
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        streamed = self.dir / "rtcm_epochs.csv"
        result = self.run_rtcm(str(self.dir / "base.nav"), "--gps-week", "2324", "--out",
                               str(streamed))
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertEqual(streamed.read_text(encoding="utf-8"), rinex.read_text(encoding="utf-8"))

    def test_rtcm_stream_ephemerides_and_stdin_imu(self) -> None:
        out = self.dir / "rtcm_nav_epochs.csv"
        imu = (FIXTURE / "imu.csv").read_text(encoding="utf-8")
        result = self.run_rtcm("rtcm", "--out", str(out), imu="-", stdin=imu)
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        with out.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), EPOCHS)
        within, _ = self.accuracy(rows)
        self.assertGreaterEqual(within, 0.45)

    def run_faulty(self, rover: Path, imu: Path, *options: str) -> list[dict[str, str]]:
        out = self.dir / "faulty.csv"
        out.unlink(missing_ok=True)
        args = [str(self.tc), str(rover), str(self.dir / "base.obs"), str(self.dir / "base.nav"),
                str(imu), str(FIXTURE / "reference.csv"), "--quiet", "--out", str(out), *options]
        result = subprocess.run(args, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        with out.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def write_imu(self, name: str, edit) -> Path:
        lines = (FIXTURE / "imu.csv").read_text(encoding="utf-8").splitlines()
        rows = [edit(line) for line in lines[1:]]
        path = self.dir / name
        path.write_text("\n".join([lines[0], *[r for r in rows if r is not None]]) + "\n",
                        encoding="utf-8")
        return path

    def restarts(self, rows: list[dict[str, str]]) -> list[tuple[float, str]]:
        return [(float(r["tow"]), r["reinit"]) for r in rows if r["reinit"]]

    def test_clean_run_has_no_restart(self) -> None:
        rows = self.solve()
        self.assertEqual(self.restarts(rows), [])
        self.assertTrue({r["status"] for r in rows} <= {"FIX", "FLOAT"})
        vel = [float(r["vel_dist"]) for r in rows if r["vel_dist"] != "nan"]
        self.assertLess(max(vel), 2.0)

    def test_recovers_from_an_imu_gap(self) -> None:
        imu = self.write_imu("imu_gap.csv", lambda l: None if 187490 <= float(l.split(",")[0]) < 187491 else l)
        rows = self.run_faulty(self.dir / "rover.obs", imu)
        self.assertEqual(len(rows), EPOCHS)
        restarts = self.restarts(rows)
        self.assertEqual(len(restarts), 1)
        self.assertIn("IMU gap", restarts[0][1])
        # Coasted through the gap, converged after it.
        gap = [float(r["err3d"]) for r in rows if 187490 < float(r["tow"]) < 187491]
        self.assertLess(max(gap), 0.5)
        self.assertLess(max(float(r["err3d"]) for r in rows[-10:]), 0.6)

    def test_upstream_mode_stops_after_an_imu_gap(self) -> None:
        imu = self.write_imu("imu_gap.csv", lambda l: None if 187490 <= float(l.split(",")[0]) < 187491 else l)
        rows = self.run_faulty(self.dir / "rover.obs", imu, "--no-recover")
        self.assertGreater(float(rows[-1]["err3d"]), 10.0)

    def test_recovers_from_corrupt_imu_samples(self) -> None:
        def corrupt(line: str) -> str:
            v = line.split(",")
            if 187490 <= float(v[0]) < 187491:
                v[2:5] = [f"{float(v[2]) + 30:.6f}", f"{float(v[3]) - 20:.6f}", f"{float(v[4]) + 50:.6f}"]
            return ",".join(v)
        rows = self.run_faulty(self.dir / "rover.obs", self.write_imu("imu_bad.csv", corrupt))
        restarts = self.restarts(rows)
        self.assertTrue(restarts)
        self.assertLessEqual(restarts[0][0], 187491.2)  # about a second after the fault
        self.assertLess(max(float(r["err3d"]) for r in rows), 40.0)
        self.assertLess(max(float(r["err3d"]) for r in rows[-10:]), 0.6)

    def test_reacquires_after_a_gnss_outage(self) -> None:
        rover = self.dir / "rover_outage.obs"
        out, keep, header = [], True, True
        gps0 = datetime.datetime(1980, 1, 6)
        for line in (self.dir / "rover.obs").read_text(encoding="utf-8").splitlines(keepends=True):
            if header:
                out.append(line)
                header = "END OF HEADER" not in line
                continue
            if line.startswith(">"):
                f = line[1:].split()
                t = datetime.datetime(*map(int, f[:5])) + datetime.timedelta(seconds=float(f[5]))
                tow = (t - gps0).total_seconds() % 604800
                keep = not (187480 <= tow < 187490)
            if keep:
                out.append(line)
        rover.write_text("".join(out), encoding="utf-8")
        rows = self.run_faulty(rover, FIXTURE / "imu.csv")
        restarts = self.restarts(rows)
        self.assertEqual(len(restarts), 1)
        self.assertIn("GNSS back", restarts[0][1])
        self.assertTrue(any(r["status"] == "DR" for r in rows))
        after = [float(r["err3d"]) for r in rows if float(r["tow"]) >= 187491]
        self.assertLess(max(after), 0.6)

    def test_start_while_moving(self) -> None:
        rows = self.run_faulty(self.dir / "rover.obs", FIXTURE / "imu.csv", "--start-tow", "187490")
        self.assertEqual(len(rows), 101)
        within, _ = self.accuracy(rows)
        self.assertGreaterEqual(within, 0.95)

    def causal_file_run(self) -> str:
        out = self.dir / "causal_epochs.csv"
        result = self.run_rtcm("rtcm", "--base-sync", "causal", "--out", str(out))
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        return out.read_text(encoding="utf-8")

    def test_tcp_stream_matches_causal_file_run(self) -> None:
        rover, base = RtcmServer(FIXTURE / "rover.rtcm"), RtcmServer(FIXTURE / "base.rtcm")
        out = self.dir / "tcp_epochs.csv"
        result = subprocess.run(
            [str(self.tc), rover.url, base.url, "rtcm", str(FIXTURE / "imu.csv"),
             str(FIXTURE / "reference.csv"), "--rtcm", "--quiet", "--max-lag", "0", "--out",
             str(out)], capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertIn("Base pairing: causal (live base)", result.stdout)
        self.assertEqual(out.read_text(encoding="utf-8"), self.causal_file_run())

    @unittest.skipIf(os.name == "nt", "needs SIGINT")
    def test_reconnects_after_a_base_drop(self) -> None:
        rover = RtcmServer(FIXTURE / "rover.rtcm")
        base = RtcmServer(FIXTURE / "base.rtcm", drop_after=7000)
        out = self.dir / "reconnect_epochs.csv"
        out.unlink(missing_ok=True)
        proc = subprocess.Popen(
            [str(self.tc), rover.url, base.url, "rtcm", str(FIXTURE / "imu.csv"),
             str(FIXTURE / "reference.csv"), "--rtcm", "--quiet", "--reconnect", "--max-lag",
             "0", "--out", str(out)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        # With --reconnect the run only ends when interrupted.
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline and proc.poll() is None:
            if out.exists() and len(out.read_text(encoding="utf-8").splitlines()) > EPOCHS:
                break
            time.sleep(0.2)
        time.sleep(0.5)
        proc.send_signal(signal.SIGINT)
        stdout, stderr = proc.communicate(timeout=30)
        self.assertEqual(proc.returncode, 0, msg=stderr)
        self.assertIn("stopped by signal", stdout)
        self.assertNotIn(" 0 reconnects", stdout)
        # The message cut by the drop is lost and rover epochs during the
        # reconnect pair with an older base epoch, so the run is close to, not
        # equal to, the file run.
        with out.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), EPOCHS)
        ref_path = self.dir / "causal_ref.csv"
        ref_path.write_text(self.causal_file_run(), encoding="utf-8")
        with ref_path.open(newline="", encoding="utf-8") as f:
            ref = list(csv.DictReader(f))
        diff = [math.dist([float(r[k]) for k in "xyz"], [float(q[k]) for k in "xyz"])
                for r, q in zip(rows, ref)]
        self.assertLess(max(diff), 0.1)  # 3 mm at the time of writing
        within, _ = self.accuracy(rows)
        self.assertGreaterEqual(within, 0.45)

    def test_live_rover_catches_up(self) -> None:
        # The whole 40 s arrives at once, as if the solver had fallen 40 s
        # behind: it skips to the newest second and does not fill the gap.
        rover, base = RtcmServer(FIXTURE / "rover.rtcm"), RtcmServer(FIXTURE / "base.rtcm")
        out = self.dir / "catchup_epochs.csv"
        result = subprocess.run(
            [str(self.tc), rover.url, base.url, "rtcm", str(FIXTURE / "imu.csv"),
             str(FIXTURE / "reference.csv"), "--rtcm", "--quiet", "--max-lag", "1", "--out",
             str(out)], capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, msg=result.stderr)
        self.assertNotIn(" 0 rover epochs skipped", result.stdout)
        with out.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        self.assertLess(len(rows), EPOCHS // 2)
        self.assertEqual(float(rows[-1]["tow"]), 187510.0)
        self.assertNotIn("DR", {r["status"] for r in rows})

    def test_rejects_inconsistent_options(self) -> None:
        for options in (("--zupt",), ("--batch", "--hybrid"), ("--batch-gnss-seed",),
                        ("--rtcm", "--batch"), ("--rtcm", "--hybrid"),
                        ("--gps-week", "2324"), ("--start-tow", "1", "--batch"),
                        ("--base-sync", "latest"), ("--base-sync", "causal", "--batch"),
                        ("--reconnect",), ("--base-wait", "-1"), ("--max-lag", "-1")):
            with self.subTest(options=options):
                result = self.run_tc(*options)
                self.assertEqual(result.returncode, 2, msg=result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
