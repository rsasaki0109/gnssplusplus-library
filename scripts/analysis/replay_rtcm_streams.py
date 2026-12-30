#!/usr/bin/env python3
"""Serve recorded RTCM 3 files as receivers would: one TCP port each, every epoch at its time.

    gnss rtcm-encode --obs ant1.obs --nav brdc.nav --out ant1.rtcm --index ant1.idx ...   # per antenna
    python3 scripts/analysis/replay_rtcm_streams.py ant1.rtcm ant2.rtcm ant3.rtcm --port 5001

With --imu the lines of an IMU CSV (`gnss multi-antenna --imu`) come from the port after those of the antennas; for
--silent and --disconnect it is the antenna after the last.

Each file needs its index (the same name with .idx) from `gnss rtcm-encode --index`.  The clock starts once every
port has a client.  --delay-ms, --jitter-ms, --silent and --disconnect imitate bad links.
docs/multi_antenna_attitude.md uses this with `gnss multi-antenna-live`.
"""

from __future__ import annotations

import argparse
import random
import socket
import sys
import threading
import time
from pathlib import Path


def read_epochs(path: Path) -> list[tuple[float, bytes]]:
    data = path.read_bytes()
    epochs = []
    for line in path.with_suffix(".idx").read_text().splitlines():
        tow, week, offset, length = line.split()[:4]
        epochs.append((int(week) * 604800.0 + float(tow), data[int(offset):int(offset) + int(length)]))
    return epochs


def read_imu(path: Path) -> tuple[bytes, list[tuple[float, bytes]]]:
    lines = path.read_bytes().splitlines(keepends=True)
    names = [name.strip() for name in lines[0].decode().split(",")]
    tow, week = names.index("GPS TOW (s)"), names.index("GPS Week")
    rows = []
    for line in lines[1:]:
        fields = line.split(b",")
        rows.append((int(fields[week]) * 604800.0 + float(fields[tow]), line))
    return lines[0], rows


def antenna_times(text: str, count: int) -> tuple[int, list[float]]:
    parts = text.split(":")
    antenna = int(parts[0])
    if not 1 <= antenna <= count:
        raise argparse.ArgumentTypeError(f"no antenna {antenna}")
    return antenna - 1, [float(p) for p in parts[1:]]


class Stream(threading.Thread):
    def __init__(self, listener: socket.socket, epochs, delay_s: float, jitter_s: float, silent, disconnect, seed: int,
                 greeting: bytes = b""):
        super().__init__(daemon=True)
        self.listener, self.epochs = listener, epochs
        self.delay_s, self.jitter_s = delay_s, jitter_s
        self.silent, self.disconnect = silent, disconnect
        self.random = random.Random(seed)
        self.client: socket.socket | None = None
        self.greeting = greeting
        self.muted = False  # by hand, while it runs

    def welcome(self) -> None:
        self.client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.client.sendall(self.greeting)

    def begin(self, start: float, first: float, speed: float) -> None:
        self.start_time, self.first, self.speed = start, first, speed
        self.start()

    def run(self) -> None:
        for t, data in self.epochs:
            since = t - self.first
            due = self.start_time + since / self.speed + self.delay_s + self.random.uniform(0.0, self.jitter_s)
            time.sleep(max(due - time.monotonic(), 0.0))
            if self.muted or any(a <= since < b for a, b in self.silent):
                continue
            if self.disconnect and since >= self.disconnect[0]:
                self.disconnect.pop(0)
                self.client.close()
                self.client = None
            if self.client is None:
                self.listener.settimeout(0.0)
                try:
                    self.client = self.listener.accept()[0]
                    self.client.setblocking(True)
                    self.welcome()
                except OSError:
                    continue  # nobody listens: what a receiver sends meanwhile is gone
            try:
                self.client.sendall(data)
            except OSError:
                self.client.close()
                self.client = None
        if self.client is not None:
            self.client.close()


def serve(streams: list[Stream], speed: float = 1.0) -> None:
    """Wait for a client on every port, then send everything."""
    for stream in streams:
        stream.client = stream.listener.accept()[0]
        stream.welcome()
    first = min(stream.epochs[0][0] for stream in streams)
    start = time.monotonic() + 0.1
    for stream in streams:
        stream.begin(start, first, speed)
    for stream in streams:
        stream.join()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("rtcm", type=Path, nargs="+")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5001, help="of the first file, the next has the next; 0: any, printed")
    parser.add_argument("--speed", type=float, default=1.0, help="times real time")
    parser.add_argument("--delay-ms", default="0", help="of all, or one value per file with commas")
    parser.add_argument("--jitter-ms", type=float, default=0.0, help="further delay, random up to this")
    parser.add_argument("--silent", action="append", default=[], metavar="N:FROM:TO",
                        help="antenna N sends nothing from FROM to TO seconds after the start")
    parser.add_argument("--disconnect", action="append", default=[], metavar="N:AT",
                        help="antenna N closes its connection AT seconds after the start and takes a new one")
    parser.add_argument("--imu", type=Path)
    parser.add_argument("--imu-delay-ms", type=float, default=0.0)
    args = parser.parse_args()
    count = len(args.rtcm)
    delays = [float(d) for d in args.delay_ms.split(",")]
    if len(delays) == 1:
        delays *= count
    if len(delays) != count or args.speed <= 0.0:
        parser.error("--delay-ms needs one value or one per file, --speed more than 0")
    ports = count + (1 if args.imu else 0)
    silent: list[list[tuple[float, float]]] = [[] for _ in range(ports)]
    disconnect: list[list[float]] = [[] for _ in range(ports)]
    try:
        for text in args.silent:
            antenna, (begin, end) = antenna_times(text, ports)
            silent[antenna].append((begin, end))
        for text in args.disconnect:
            antenna, (at,) = antenna_times(text, ports)
            disconnect[antenna].append(at)
    except (ValueError, argparse.ArgumentTypeError) as error:
        parser.error(str(error))

    streams = []
    for k, path in enumerate(args.rtcm):
        listener = socket.create_server((args.host, args.port + k if args.port else 0))
        print(listener.getsockname()[1], flush=True)
        streams.append(Stream(listener, read_epochs(path), delays[k] / 1e3, args.jitter_ms / 1e3, silent[k],
                              sorted(disconnect[k]), seed=k))
    if args.imu:
        listener = socket.create_server((args.host, args.port + count if args.port else 0))
        print(listener.getsockname()[1], flush=True)
        names, rows = read_imu(args.imu)
        first = min(stream.epochs[0][0] for stream in streams)
        rows = [row for row in rows if row[0] >= first - 5.0]
        streams.append(Stream(listener, rows, args.imu_delay_ms / 1e3, 0.0, silent[count],
                              sorted(disconnect[count]), seed=count, greeting=names))
    serve(streams, args.speed)
    return 0


if __name__ == "__main__":
    sys.exit(main())
