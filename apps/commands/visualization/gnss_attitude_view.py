#!/usr/bin/env python3
"""Watch an attitude in 3D in the browser while `gnss multi-antenna-live` computes it.

    gnss attitude-view --demo
    gnss multi-antenna-live ... --out - | gnss attitude-view - --antenna 0.2,0.2,0 --antenna 0.2,-0.2,0 ...
    gnss attitude-view attitude.csv --antenna 0.2,0.2,0 ...      # a file that is being written

--demo sends the simulated flight of tests/fixtures/multi_antenna_flight over TCP as four receivers and an IMU would,
computes the attitude with gnss multi-antenna-live, and lets the page switch each of them off.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import webbrowser
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator
from urllib.parse import urlparse

from support.gnss_runtime import application_root, load_python_module, resolve_gnss_command

ROOT_DIR = application_root(__file__)
WEB_DIR = ROOT_DIR / "web"
FLIGHT_DIR = ROOT_DIR / "tests" / "fixtures" / "multi_antenna_flight"
FLIGHT_NAV = ROOT_DIR / "tests" / "fixtures" / "signal_sim" / "base.nav"
FLIGHT_ANTENNAS = [[0.2, 0.2, 0.0], [0.2, -0.2, 0.0], [-0.2, -0.2, 0.0], [-0.2, 0.2, 0.0]]
NEEDED = ("tow", "roll_deg", "pitch_deg", "heading_deg")
KEPT_EVENTS = 6000  # what a page opened late gets
MIME = {".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".csv": "text/csv"}


class Hub:
    """Events for every open page. The rows of the CSV are passed on as they come."""

    def __init__(self) -> None:
        self.changed = threading.Condition()
        self.events: deque[tuple[int, str, Any]] = deque(maxlen=KEPT_EVENTS)
        self.columns: list[str] = []
        self.count = 0

    def put(self, kind: str, value: Any) -> None:
        with self.changed:
            if kind == "columns":  # a new run
                self.events.clear()
                self.columns = value
            self.count += 1
            self.events.append((self.count, kind, value))
            self.changed.notify_all()

    def after(self, seen: int, timeout: float) -> list[tuple[int, str, Any]]:
        with self.changed:
            self.changed.wait_for(lambda: self.count > seen, timeout)
            return [event for event in self.events if event[0] > seen]


def feed(lines: Iterable[str], hub: Hub) -> None:
    """Header and rows of an attitude CSV into the hub; lines that are neither are left out."""
    width = 0
    for line in lines:
        fields = [field.strip() for field in line.split(",")]
        if fields[0] == "tow":
            if any(name not in fields for name in NEEDED):
                raise ValueError("not an attitude CSV of gnss multi-antenna")
            width = len(fields)
            hub.put("columns", fields)
            continue
        try:
            row = [float(field) for field in fields]
        except ValueError:
            continue
        if width and len(row) == width and all(abs(value) < 1e300 for value in row):
            hub.put("row", row)


def follow(path: Path, stop: threading.Event) -> Iterator[str]:
    """Complete lines of a file as they are written, from the start again when the file starts again."""
    handle = None
    part = ""
    while not stop.is_set():
        if handle is None:
            try:
                handle = path.open(encoding="utf-8", errors="replace")
            except FileNotFoundError:
                stop.wait(0.2)
                continue
        text = handle.read()
        if text:
            *lines, part = (part + text).split("\n")
            yield from lines
            continue
        try:
            state = path.stat()
            if state.st_size < handle.tell() or state.st_ino != _inode(handle):
                handle.close()
                handle, part = None, ""
                continue
        except FileNotFoundError:
            pass
        stop.wait(0.01)


def _inode(handle: Any) -> int:
    return os.fstat(handle.fileno()).st_ino


class Demo:
    """The simulated flight, sent and computed again and again."""

    def __init__(self, hub: Hub, rate: float, speed: float, folder: Path) -> None:
        self.hub, self.rate, self.speed, self.folder = hub, rate, speed, folder
        self.replay = load_python_module("gnssplusplus_replay_rtcm_streams",
                                         ROOT_DIR / "scripts" / "analysis" / "replay_rtcm_streams.py")
        self.off = [False] * (len(FLIGHT_ANTENNAS) + 1)  # the last is the IMU
        self.streams: list[Any] = []
        self.live: subprocess.Popen[str] | None = None
        self.stopped = threading.Event()
        self.lock = threading.Lock()

    def prepare(self) -> None:
        gnss = resolve_gnss_command(ROOT_DIR)
        self.epochs = []
        jobs = []
        for k in range(1, len(FLIGHT_ANTENNAS) + 1):
            stem = self.folder / f"ant{k}"
            jobs.append((stem, subprocess.Popen(
                [*gnss, "rtcm-encode", "--obs", str(FLIGHT_DIR / f"ant{k}.obs"), "--nav", str(FLIGHT_NAV),
                 "--out", f"{stem}.rtcm", "--index", f"{stem}.idx"],
                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)))
        for stem, job in jobs:
            _, err = job.communicate()
            if job.returncode:
                raise RuntimeError(f"gnss rtcm-encode: {err.strip()}")
            self.epochs.append(self.replay.read_epochs(stem.with_suffix(".rtcm")))
        self.names, rows = self.replay.read_imu(FLIGHT_DIR / "imu.csv")
        self.imu = [row for row in rows if row[0] >= self.epochs[0][0][0] - 5.0]

    def switch(self, index: int, off: bool) -> None:
        with self.lock:
            self.off[index] = off
            for stream, state in zip(self.streams, self.off):
                stream.muted = state
            self.hub.put("off", list(self.off))

    def lap(self) -> None:
        sources = [(epochs, b"") for epochs in self.epochs] + [(self.imu, self.names)]
        listeners = [self.replay.socket.create_server(("127.0.0.1", 0)) for _ in sources]
        streams = [self.replay.Stream(listener, epochs, 0.0, 0.0, [], [], seed=0, greeting=greeting)
                   for listener, (epochs, greeting) in zip(listeners, sources)]
        with self.lock:
            self.streams = streams
            for stream, state in zip(streams, self.off):
                stream.muted = state
        urls = [f"tcp://127.0.0.1:{listener.getsockname()[1]}" for listener in listeners]
        command = [*resolve_gnss_command(ROOT_DIR), "multi-antenna-live", "--nav", str(FLIGHT_NAV), "--quiet",
                   "--imu", urls[-1], "--rate", str(self.rate)]
        for url, place in zip(urls, FLIGHT_ANTENNAS):
            command += ["--obs", url, "--antenna", ",".join(map(str, place))]
        threading.Thread(target=self.replay.serve, args=(streams, self.speed), daemon=True).start()
        try:
            self.live = subprocess.Popen(command, stdout=subprocess.PIPE, text=True)
            assert self.live.stdout is not None
            feed(self.live.stdout, self.hub)
            code = self.live.wait()
            if code and not self.stopped.is_set():
                raise RuntimeError(f"gnss multi-antenna-live ended with exit code {code}")
        finally:
            for listener in listeners:
                listener.close()

    def run(self) -> None:
        while not self.stopped.is_set():
            self.lap()
            self.hub.put("end", None)
            self.stopped.wait(1.0)

    def stop(self) -> None:
        self.stopped.set()
        if self.live is not None and self.live.poll() is None:
            self.live.terminate()
            self.live.wait()


class Handler(BaseHTTPRequestHandler):
    server: "ViewServer"
    protocol_version = "HTTP/1.1"

    def log_message(self, *_: Any) -> None:
        pass

    def answer(self, body: bytes, kind: str = "application/json", status: HTTPStatus = HTTPStatus.OK) -> None:
        self.send_response(status)
        self.send_header("Content-Type", f"{kind}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def refuse(self, status: HTTPStatus) -> None:
        self.close_connection = True
        self.answer(json.dumps({"error": status.phrase}).encode(), status=status)

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        demo = self.server.demo
        if path == "/events":
            self.events()
        elif path == "/setup":
            self.answer(json.dumps({**self.server.setup, "off": demo.off if demo else []}).encode())
        elif path == "/truth.csv" and self.server.truth:
            self.answer(self.server.truth.read_bytes(), "text/csv")
        else:
            file = (WEB_DIR / ("live.html" if path == "/" else path.lstrip("/"))).resolve()
            if file.suffix in MIME and file.is_relative_to(WEB_DIR.resolve()) and file.is_file():
                self.answer(file.read_bytes(), MIME[file.suffix])
            else:
                self.refuse(HTTPStatus.NOT_FOUND)

    def do_POST(self) -> None:
        # JSON only: another site's page cannot send that here without asking first.
        demo = self.server.demo
        if demo is None or urlparse(self.path).path != "/switch":
            self.refuse(HTTPStatus.NOT_FOUND)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < size < 1000:
                raise ValueError
            wish = json.loads(self.rfile.read(size))
            index, off = wish["index"], wish["off"]
            if type(index) is not int or type(off) is not bool or not 0 <= index < len(demo.off):
                raise ValueError
        except (ValueError, KeyError, TypeError):
            self.refuse(HTTPStatus.BAD_REQUEST)
            return
        demo.switch(index, off)
        self.answer(b"{}")

    def events(self) -> None:
        self.close_connection = True
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seen = 0
        try:
            while not self.server.closing.is_set():
                fresh = self.server.hub.after(seen, 5.0)
                if not fresh:
                    self.wfile.write(b": still here\n\n")
                    continue
                seen = fresh[-1][0]
                message = json.dumps([[kind, value] for _, kind, value in fresh], separators=(",", ":"))
                self.wfile.write(f"data: {message}\n\n".encode())
        except OSError:
            pass  # the page was closed


class ViewServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address: tuple[str, int], hub: Hub, antennas: list[list[float]], truth: Path | None,
                 demo: Demo | None) -> None:
        super().__init__(address, Handler)
        self.hub, self.truth, self.demo = hub, truth, demo
        self.closing = threading.Event()
        self.setup = {"antennas": antennas, "truth": truth is not None, "demo": demo is not None,
                      "speed": demo.speed if demo else 1.0}


def place(text: str) -> list[float]:
    values = [float(part) for part in text.split(",")]
    if len(values) != 3:
        raise argparse.ArgumentTypeError("x,y,z in metres")
    return values


def parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="gnss attitude-view", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("attitude", nargs="?", help="CSV that gnss multi-antenna-live writes, - for stdin")
    parser.add_argument("--antenna", type=place, action="append", default=[], metavar="X,Y,Z",
                        help="place on the vehicle as given to multi-antenna-live, to draw it; once per antenna")
    parser.add_argument("--truth", type=Path, help="CSV with tow, roll_deg, pitch_deg, heading_deg to compare with")
    parser.add_argument("--demo", action="store_true", help="a simulated flight instead of a CSV")
    parser.add_argument("--rate", type=float, default=50.0, help="with --demo: rows per second (default: 50)")
    parser.add_argument("--speed", type=float, default=1.0, help="with --demo: times real time (default: 1)")
    parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 lets others in your network watch")
    parser.add_argument("--port", type=int, default=8088, help="0: any that is free (default: 8088)")
    parser.add_argument("--open", action="store_true", help="open the page in the browser")
    args = parser.parse_args(argv)
    if args.demo == bool(args.attitude):
        parser.error("give the CSV of gnss multi-antenna-live, - for stdin, or --demo")
    if args.demo and (args.antenna or args.truth):
        parser.error("--demo has its own antennas and truth")
    if not args.demo and not args.antenna:
        parser.error("give the place of every antenna with --antenna")
    if args.rate <= 0.0 or args.speed <= 0.0:
        parser.error("--rate and --speed must be more than 0")
    if args.truth and not args.truth.is_file():
        parser.error(f"no file {args.truth}")
    if not (WEB_DIR / "live.html").is_file() or (args.demo and not FLIGHT_DIR.is_dir()):
        parser.error("needs the source tree of libgnss++ (web/, tests/fixtures/)")
    return args


def interrupt(*_: Any) -> None:
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    args = parse(argv)
    signal.signal(signal.SIGTERM, interrupt)  # ends the programs of the demo too
    hub, problems, done = Hub(), [], threading.Event()
    with tempfile.TemporaryDirectory(prefix="gnss_attitude_view_") as folder:
        demo = Demo(hub, args.rate, args.speed, Path(folder)) if args.demo else None
        truth = FLIGHT_DIR / "truth.csv" if demo else args.truth
        server = ViewServer((args.host, args.port), hub, FLIGHT_ANTENNAS if demo else args.antenna, truth, demo)
        source: Callable[[], None]
        if demo:
            source = demo.run
        elif args.attitude == "-":
            source = lambda: feed(sys.stdin, hub)  # noqa: E731
        else:
            source = lambda: feed(follow(Path(args.attitude), server.closing), hub)  # noqa: E731

        def work() -> None:
            try:
                source()
                hub.put("end", None)
            except (OSError, RuntimeError, ValueError) as error:
                problems.append(str(error))
                done.set()

        threading.Thread(target=server.serve_forever, daemon=True).start()
        url = f"http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{server.server_address[1]}/"
        try:
            if demo:
                demo.prepare()
            threading.Thread(target=work, daemon=True).start()
            print(f"{url}  (Ctrl-C ends)", flush=True)
            if args.open:
                webbrowser.open(url)
            while not done.wait(0.5):
                pass
        except KeyboardInterrupt:
            pass
        except (OSError, RuntimeError) as error:
            problems.append(str(error))
        finally:
            server.closing.set()
            if demo:
                demo.stop()
            server.shutdown()
            server.server_close()
    for problem in problems:
        print(f"Error: {problem}", file=sys.stderr)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
