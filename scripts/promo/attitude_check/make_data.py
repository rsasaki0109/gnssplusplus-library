#!/usr/bin/env python3
"""The run shown in the film: a drone on a stand whose antenna cables 1 and 2 are swapped, then put right, then tilted.

    python3 make_data.py OUT_DIR

One take of 38 s in real time. The signals are simulated (gnss signal-sim --obs-out), sent as u-blox data over TCP and
computed by gnss multi-antenna-live --status. orders.json holds how often each of the 24 orders of the antennas gives an
attitude while the cables are swapped.
"""
from __future__ import annotations

import csv
import itertools
import json
import math
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts" / "analysis"))
from simulate_drone_flight import ecef, enu_axes  # noqa: E402

NAV = ROOT / "tests" / "fixtures" / "signal_sim" / "base.nav"
GNSS = [sys.executable, str(ROOT / "apps" / "gnss.py")]
PLACES = [(0.2, 0.15, 0.0), (0.2, -0.15, 0.0), (-0.2, -0.24, 0.0), (-0.2, 0.24, 0.0)]  # rear wider: no order is the same shape turned
WEEK, TOW, SECONDS = 2324, 187200.0, 38.0
UNPLUG, PLUG, TILT = 14.0, 16.5, 24.0  # seconds, as in film.js


def attitude(t: np.ndarray) -> np.ndarray:
    """Body axes (columns forward, left, up) in east-north-up: level, from TILT on tilted and turned by hand."""
    s = np.clip(t - TILT, 0.0, None)
    ramp = np.clip(s / 1.5, 0, 1) ** 2 * (3 - 2 * np.clip(s / 1.5, 0, 1))
    roll, pitch = np.radians(24 * ramp * np.sin(1.25 * s)), np.radians(17 * ramp * np.sin(0.9 * s + 0.4))
    heading = np.radians(90 + 32 * ramp * np.sin(0.7 * s))
    out = []
    for r, p, h in zip(roll, pitch, heading):
        ahead = np.array([math.sin(h) * math.cos(p), math.cos(h) * math.cos(p), math.sin(p)])
        flat = np.array([-math.cos(h), math.sin(h), 0.0])
        up = np.cross(ahead, flat)
        out.append(np.column_stack([ahead, math.cos(r) * flat + math.sin(r) * up, -math.sin(r) * flat + math.cos(r) * up]))
    return np.array(out)


def run(*command: object) -> str:
    return subprocess.run([str(c) for c in command], check=True, capture_output=True, text=True).stdout


def epochs(path: Path) -> tuple[list[str], list[tuple[float, list[str]]]]:
    lines = path.read_text().splitlines(keepends=True)
    end = next(i for i, line in enumerate(lines) if "END OF HEADER" in line) + 1
    out: list[tuple[float, list[str]]] = []
    for line in lines[end:]:
        if line.startswith(">"):
            hour, minute, second = line.split()[4:7]
            out.append((int(hour) * 3600 + int(minute) * 60 + float(second), []))
        out[-1][1].append(line)
    return lines[:end], out


def main() -> int:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    t = np.arange(0.0, SECONDS + 0.05, 0.01)
    axes = attitude(t)
    lat, lon = math.radians(35.6812), math.radians(139.7671)
    origin, world = ecef(lat, lon, 60.0), enu_axes(lat, lon)
    f, left, up = axes[:, :, 0], axes[:, :, 1], axes[:, :, 2]
    with (out / "truth.csv").open("w") as file:
        file.write("tow,roll_deg,pitch_deg,heading_deg\n")
        for k in range(0, len(t), 10):
            file.write(f"{TOW + t[k]:.4f},{math.degrees(math.atan2(left[k, 2], up[k, 2])):.5f},{math.degrees(math.asin(f[k, 2])):.5f},"
                       f"{math.degrees(math.atan2(f[k, 0], f[k, 1])) % 360:.5f}\n")
    for k, place in enumerate(PLACES, 1):
        rows = np.hstack([t[:, None], origin + (axes @ np.array(place)) @ world.T, up @ world.T])
        np.savetxt(out / f"motion{k}.csv", rows, fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f", header="seconds,x,y,z,ux,uy,uz")
        run(*GNSS, "signal-sim", "--nav", NAV, "--motion", out / f"motion{k}.csv", "--gps-week", WEEK, "--tow", TOW, "--duration", SECONDS,
            "--seed", 40 + k, "--galileo", "--antenna-edge-loss", 12, "--body-reflector", "0.05,14", "--obs-out", out / f"antenna{k}.obs")

    # Receivers 1 and 2 have each other's cable, then for a moment none, then their own.
    antennas = [epochs(out / f"antenna{k}.obs") for k in range(1, 5)]
    start = antennas[0][1][0][0]
    for k in range(4):
        head, own = antennas[k]
        if k < 2:
            own = [e for e in antennas[1 - k][1] if e[0] - start < UNPLUG] + [e for e in own if e[0] - start >= PLUG]
        (out / f"receiver{k + 1}.obs").write_text("".join(head + [line for _, lines in own for line in lines]))
        run(sys.executable, ROOT / "scripts" / "analysis" / "rinex_to_ubx.py", "--obs", out / f"receiver{k + 1}.obs", "--nav", NAV,
            "--out", out / f"receiver{k + 1}.ubx", "--clock-ms", k)

    def share(order: tuple[int, ...]) -> dict[str, object]:
        """`order[i]`: the place at which receiver i + 1 is taken to be."""
        path = out / f"order{''.join(map(str, order))}.csv"
        command = [*GNSS, "multi-antenna", "--nav", NAV, "--out", path, "--quiet"]
        for k in range(4):
            command += ["--obs", out / f"swapped{k + 1}.obs", "--antenna", ",".join(map(str, PLACES[order[k]]))]
        run(*command)
        with path.open(newline="") as file:
            fixed = sum(int(float(r["fixed"])) for r in csv.DictReader(file))
        path.unlink()
        return {"order": order, "fixed": fixed, "epochs": 100}

    for k in range(4):
        head, own = epochs(out / f"receiver{k + 1}.obs")
        (out / f"swapped{k + 1}.obs").write_text("".join(head + [line for e in own[:100] for line in e[1]]))
    with ThreadPoolExecutor(4) as pool:
        (out / "orders.json").write_text(json.dumps(list(pool.map(share, itertools.permutations(range(4))))))

    server = subprocess.Popen([sys.executable, str(ROOT / "scripts" / "analysis" / "replay_rtcm_streams.py"),
                               *[str(out / f"receiver{k}.ubx") for k in range(1, 5)], "--port", "0"], stdout=subprocess.PIPE, text=True)
    assert server.stdout is not None
    command = [*GNSS, "multi-antenna-live", "--nav", str(NAV), "--out", str(out / "live.csv"), "--status", str(out / "status.jsonl")]
    for place in PLACES:
        command += ["--ubx", f"tcp://127.0.0.1:{int(server.stdout.readline())}", "--antenna", ",".join(map(str, place))]
    try:
        subprocess.run(command, check=True)
    finally:
        server.terminate()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
