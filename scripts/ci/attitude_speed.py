#!/usr/bin/env python3
"""How long gnss multi-antenna-live takes on this machine: processor time per epoch, delay and memory.

Four receivers on made-up flights at 10 Hz with GPS and Galileo, on frames of several sizes, for the search without
an IMU takes longer the further the antennas are apart.  Every case runs twice: from files, as fast as it goes, for the
processor time; and over TCP at the pace of the receivers, for the delay from the first data of an epoch to its row.

    python3 scripts/ci/attitude_speed.py --out speed.json

Needs the built tools and numpy; Linux.
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import io
import json
import math
import os
import platform
import re
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT_DIR = Path(__file__).resolve().parents[2]
ANALYSIS = ROOT_DIR / "scripts" / "analysis"
sys.path.insert(0, str(ANALYSIS))
import simulate_drone_flight as flight  # noqa: E402

NAV = ROOT_DIR / "tests" / "fixtures" / "signal_sim" / "base.nav"
RATE_HZ = 10


@dataclass(frozen=True)
class Case:
    name: str
    side_m: float
    antennas: int = 4
    imu: bool = False
    status: bool = False
    swapped: bool = False
    max_tilt_deg: int = 60  # the default
    mapped: bool = False  # with --antenna-map


CASES = [
    Case("0.4 m, 3 antennas", 0.4, antennas=3),
    Case("0.4 m, 4 antennas", 0.4),
    Case("0.4 m, 4 antennas, connection check", 0.4, status=True),
    Case("0.4 m, 4 antennas, connection check, two swapped", 0.4, status=True, swapped=True),
    Case("0.4 m, 4 antennas, antenna map", 0.4, mapped=True),
    Case("1 m, 4 antennas", 1.0),
    Case("1 m, 4 antennas, --max-tilt 20", 1.0, max_tilt_deg=20),
    Case("2 m, 4 antennas", 2.0),
    Case("2 m, 4 antennas, antenna map", 2.0, mapped=True),
    Case("2 m, 4 antennas, --max-tilt 20", 2.0, max_tilt_deg=20),
    Case("0.4 m, 4 antennas and IMU", 0.4, imu=True),
    Case("0.4 m, 4 antennas and IMU, antenna map", 0.4, imu=True, mapped=True),
    Case("0.4 m, 2 antennas and IMU", 0.4, antennas=2, imu=True),
    Case("2 m, 4 antennas and IMU", 2.0, imu=True),
]


def make_flight(folder: Path, side_m: float, seconds: float) -> None:
    half = side_m / 2
    flight.SHAPES["quad"] = [[half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0], [-half, half, 0.0]]
    argv, sys.argv = sys.argv, ["flight", "--out", str(folder), "--seconds", str(seconds), "--seed", "7",
                                  "--agility", "1" if side_m < 1.0 else "0.3"]  # large ones are on the ground and tilt little
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            flight.main()
    finally:
        sys.argv = argv


def make_receiver(apps: Path, folder: Path, k: int, seconds: float) -> None:
    obs = folder / f"ant{k}.obs"
    subprocess.run([str(apps / "gnss_signal_sim"), "--nav", str(NAV), "--motion", str(folder / f"ant{k}.csv"), "--gps-week", "2324",
                    "--tow", "187199.5", "--duration", str(seconds), "--seed", str(k + 1), "--galileo", "--antenna-edge-loss", "12",
                    "--obs-out", str(obs)], check=True, stdout=subprocess.DEVNULL)
    subprocess.run([sys.executable, str(ANALYSIS / "rinex_to_ubx.py"), "--obs", str(obs), "--nav", str(NAV),
                    "--out", str(obs.with_suffix(".ubx")), "--clock-ms", str(k)], check=True, stdout=subprocess.DEVNULL)


def run(command: list[str]) -> tuple[str, float, float]:
    """What it said, its processor time (s) and its peak memory (MB)."""
    with tempfile.TemporaryFile("w+") as said:
        process = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=said)
        # The kernel counts the memory of this script as that of its child until the child starts: ask the child itself.
        memory = 0.0
        while not (ended := os.wait4(process.pid, os.WNOHANG))[0]:
            with contextlib.suppress(OSError, TypeError):
                memory = max(memory, int(re.search(r"VmHWM:\s+(\d+)", Path(f"/proc/{process.pid}/status").read_text())[1]) / 1024)
            time.sleep(0.02)
        _, code, usage = ended
        process.returncode = os.waitstatus_to_exitcode(code)
        said.seek(0)
        text = said.read()
    if process.returncode:
        raise RuntimeError(f"{' '.join(command)}\n{text}")
    return text, usage.ru_utime + usage.ru_stime, memory


def measure(apps: Path, case: Case, folder: Path, work: Path, live: bool) -> dict:
    half = case.side_m / 2
    places = [f"{half},{half},0", f"{half},{-half},0", f"{-half},{-half},0", f"{-half},{half},0"]
    order = [1, 0, 2, 3] if case.swapped else [0, 1, 2, 3]
    files = [folder / f"ant{k}.ubx" for k in range(case.antennas)]
    imu = folder / "imu.csv"
    out = work / "out.csv"
    command = [str(apps / "gnss_multi_antenna_live"), "--nav", str(NAV), "--out", str(out)]
    if case.max_tilt_deg != 60:
        command += ["--max-tilt", str(case.max_tilt_deg)]
    if case.mapped:  # what it says does not matter for the time
        (work / "map.csv").write_text(f"# antenna phase map\n8,{case.antennas}\n" + (",".join(["0"] * case.antennas) + "\n") * 80)
        command += ["--antenna-map", str(work / "map.csv")]
    if case.status:
        command += ["--status", str(work / "status.jsonl")]

    def add(sources: list[str]) -> None:
        for k, source in enumerate(sources[:case.antennas]):
            command.extend(["--ubx", source, "--antenna", places[order[k]]])
        if case.imu:
            command.extend(["--imu", sources[-1]])

    if not live and case.status:
        return {}  # from files it checks at every epoch, live once a second at most
    if not live:
        # The time to start and to read the ephemerides is not that of the epochs.
        add([*map(str, files), *([str(imu)] if case.imu else [])])
        empty = work / "empty.ubx"
        empty.touch()
        idle_command = command[:5]
        for place in places[:3]:
            idle_command += ["--ubx", str(empty), "--antenna", place]
        idle = min(run(idle_command)[1] for _ in range(3))
        text, cpu, _ = run(command)
        epochs = int(re.search(r"(\d+) epochs of", text)[1])
        return {"epochs": epochs, "cpu_ms_per_epoch": round((cpu - idle) * 1e3 / epochs, 2)}

    server = subprocess.Popen([sys.executable, str(ANALYSIS / "replay_rtcm_streams.py"), *map(str, files), "--port", "0",
                               *(["--imu", str(imu)] if case.imu else [])], stdout=subprocess.PIPE, text=True)
    try:
        assert server.stdout is not None
        add([f"tcp://127.0.0.1:{int(server.stdout.readline())}" for _ in range(case.antennas + case.imu)])
        text, cpu, memory = run(command)
    finally:
        server.kill()
        server.wait()
    epochs, skipped = int(re.search(r"(\d+) epochs of", text)[1]), int(re.search(r"(\d+) epochs skipped", text)[1])
    with out.open(newline="") as file:
        rows = list(csv.DictReader(file))
    result = {"epochs": epochs, "skipped": skipped, "attitudes": len(rows), "cpu_share": round(cpu * RATE_HZ / max(epochs, 1), 4),
              "peak_mb": round(memory, 1)}
    if rows:
        delay = np.array([float(row["latency_ms"]) for row in rows])
        result.update(delay_ms={"median": round(float(np.median(delay)), 1), "p95": round(float(np.quantile(delay, 0.95)), 1),
                                "largest": round(float(delay.max()), 1)},
                      satellites=float(np.median([float(row["satellites"]) for row in rows])))
    return result


def processor() -> str:
    try:
        text = subprocess.run(["lscpu"], capture_output=True, text=True, check=True).stdout
        return re.search(r"Model name:\s*(.+)", text)[1].strip()
    except (OSError, subprocess.CalledProcessError, TypeError):
        return platform.machine()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build-dir", type=Path, default=ROOT_DIR / "build")
    parser.add_argument("--seconds", type=float, default=20.0, help="length of the flight")
    parser.add_argument("--case", action="append", default=[], help="only the cases with this in their name")
    parser.add_argument("--jobs", type=int, default=2, help="live runs at the same time; at most half the processors")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 5.0 or args.jobs < 1:
        parser.error("--seconds needs 5 or more, --jobs 1 or more")
    apps = args.build_dir / "apps"
    cases = [case for case in CASES if not args.case or any(text in case.name for text in args.case)]
    with tempfile.TemporaryDirectory(prefix="attitude-speed-") as tmp, ThreadPoolExecutor(args.jobs) as pool:
        folders = {}
        for side in sorted({case.side_m for case in cases}):
            folders[side] = Path(tmp) / f"side{side}"
            make_flight(folders[side], side, args.seconds)
            list(pool.map(lambda k, side=side: make_receiver(apps, folders[side], k, args.seconds), range(4)))

        def one(case: Case, live: bool) -> dict:
            with tempfile.TemporaryDirectory(dir=tmp) as work:
                return measure(apps, case, folders[case.side_m], Path(work), live)

        files = [one(case, False) for case in cases]  # one after the other: they are timed
        live = list(pool.map(lambda case: one(case, True), cases))
    result = {"machine": platform.machine(), "processor": processor(), "processors": os.cpu_count(), "rate_hz": RATE_HZ,
              "cases": [{"name": case.name, "files": a, "live": b} for case, a, b in zip(cases, files, live)]}
    text = json.dumps(result, indent=1)
    if args.out:
        args.out.write_text(text + "\n")
    print(f"{result['processor']} ({result['machine']}, {result['processors']} processors), {RATE_HZ} epochs a second\n")
    print("| Case | Satellites | Processor time per epoch | Share of one processor, live | Delay: median | 95 % | largest | Attitudes | Skipped | Memory |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for case in result["cases"]:
        a, b = case["files"], case["live"]
        delay = b.get("delay_ms", {})
        print(f"| {case['name']} | {f"{b['satellites']:.0f}" if delay else '–'} | "
              + (f"{a['cpu_ms_per_epoch']} ms" if a else "–") + f" | {100 * b['cpu_share']:.1f} % | "
              + " | ".join(f"{delay[k]} ms" if delay else "–" for k in ("median", "p95", "largest"))
              + f" | {b['attitudes']} of {b['epochs']} | {b['skipped']} | {b['peak_mb']} MB |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
