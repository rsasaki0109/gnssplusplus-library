#!/usr/bin/env python3
"""Run gnss_live for days of data time and watch its memory.

Replays the start of the recorded fixture (tests/fixtures/realtime_stress) again
and again over local TCP, each pass `--period` seconds later: observations,
ephemerides and orbits are shifted together, so every pass brings a new
ephemeris of every satellite, as a real receiver gets every hour or two.
Resident memory must stay flat after the warm-up. Linux only (/proc).

    python3 scripts/ci/live_memory_soak.py --passes 2000
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT_DIR / "apps" / "commands"))

from support import gnss_rtstress as rt  # noqa: E402

FIXTURE = ROOT_DIR / "tests" / "fixtures" / "realtime_stress"
WARM_UP = 0.25  # share of the run before memory counts as settled


def pass_frames(name: str, seconds: float) -> list[bytes]:
    plan = rt.StreamPlan.load(name, FIXTURE / f"{name}.rtcm", FIXTURE / f"{name}.idx")
    epochs = [i for i, epoch in enumerate(plan.epochs) if epoch[0] - plan.tow0 <= seconds]
    return [frame for i in epochs for frame in rt.split_frames(plan.chunk(i))]


def run_soak(binary: str, passes: int, period_s: int = 7200, seconds: float = 3.0) -> dict:
    """Memory of one gnss_live run over `passes` replays of the first `seconds` of the fixture."""
    if period_s % 16 or period_s < seconds + 1:
        raise ValueError("the period must be a multiple of 16 s and longer than one pass")
    samples: list[tuple[int, float, float]] = []
    with tempfile.TemporaryDirectory(prefix="gnss-live-soak-") as tmp:
        root = Path(tmp)
        listeners = {name: socket.create_server(("127.0.0.1", 0)) for name in ("rover", "base")}
        for listener in listeners.values():
            listener.settimeout(30.0)
        urls = {name: f"tcp://127.0.0.1:{s.getsockname()[1]}" for name, s in listeners.items()}
        with open(root / "log", "w") as log:
            live = subprocess.Popen(
                [binary, "--rover-rtcm", urls["rover"], "--base-rtcm", urls["base"],
                 "--out", str(root / "live.pos"), "--quiet"],
                stdout=log, stderr=subprocess.STDOUT)

        def feed(name: str) -> None:
            frames = pass_frames(name, seconds)
            try:
                with listeners[name] as listener:
                    connection, _ = listener.accept()
                with connection:
                    # Small buffer: gnss_live must keep up, so a sample belongs to about this pass.
                    connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
                    for k in range(passes):
                        connection.sendall(b"".join(rt.shift_gps_frame_time(f, k * period_s) for f in frames))
                        if name == "rover":
                            sample = rt.read_proc_sample(live.pid)
                            if sample and sample.get("rss_mb"):
                                samples.append((k, sample["rss_mb"], sample["hwm_mb"]))
            except OSError:
                pass

        for name in ("rover", "base"):
            threading.Thread(target=feed, args=(name,), daemon=True).start()
        start = time.monotonic()
        try:
            exit_code = live.wait(timeout=60 + passes)
        finally:
            if live.poll() is None:
                live.kill()
                live.wait()
        epochs = sum(line[:1] != "%" for line in (root / "live.pos").read_text().splitlines())
    settled = [s[1] for s in samples if s[0] >= WARM_UP * passes]
    if exit_code != 0 or len(settled) < 2:
        raise RuntimeError(f"gnss_live ended with {exit_code} after {len(samples)} memory samples")
    return {
        "passes": passes,
        "data_days": round(passes * period_s / 86400.0, 1),
        "epochs": epochs,
        "wall_s": round(time.monotonic() - start, 1),
        "peak_mb": round(max(s[2] for s in samples), 2),
        "settled_mb": round(settled[0], 2),
        "end_mb": round(settled[-1], 2),
        "growth_mb": round(settled[-1] - settled[0], 2),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--binary", help="gnss_live (default: that of the build directory)")
    parser.add_argument("--passes", type=int, default=2000)
    parser.add_argument("--period", type=int, default=7200, help="data time between passes [s], a multiple of 16")
    parser.add_argument("--seconds", type=float, default=3.0, help="length of one pass (at most 40)")
    parser.add_argument("--max-growth-mb", type=float, default=1.5)
    args = parser.parse_args()
    binary = args.binary or rt.find_binary("gnss_live", os.environ.get("GNSSPP_BUILD_DIR"))
    result = run_soak(binary, args.passes, args.period, args.seconds)
    print(json.dumps(result, indent=2))
    if result["growth_mb"] > args.max_growth_mb:
        print(f"memory grew by {result['growth_mb']} MB, allowed {args.max_growth_mb} MB", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
