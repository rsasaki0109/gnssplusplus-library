#!/usr/bin/env python3
"""Convert a run of the GICI open dataset (Shanghai) to the PPC run layout.

Implements the "Conversion" section of docs/gici_hold_fix_holdout.md. Pure standard library plus the
gnss_convert app; the raw files are read as data only.

Input: --raw-root/<run>/ with
    gnss_rover.bin       NovAtel OEM binary, RANGE (43) messages, 10 Hz
    gnss_reference.bin   RTCM3 MSM4 + 1005 of the network's virtual base station, 1 Hz
    gnss_ephemeris.bin   RTCM3 broadcast ephemerides
    ground_truth.txt     Inertial Explorer smoothed GNSS/INS solution at the fibre-optic IMU, 100 Hz

Output: <output-root>/gici/<run>/{rover.obs,base.obs,base.nav,reference.csv,manifest.json}, the
reference moved to the rover antenna and reduced to the rover epochs.
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
import struct
import subprocess
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from convert_smartpnt_pos_to_ppc_layout import geodetic_to_ecef  # noqa: E402
from convert_urbannav_hk_to_ppc_layout import REFERENCE_HEADER  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
RUNS = ("1.1", "3.1", "3.2", "3.3", "4.1", "4.2", "4.3", "5.1", "5.2")
SYNC = b"\xaa\x44\x12"
RANGE_ID = 43
SYSTEMS = {0: ("G", 0), 1: ("R", 37), 3: ("E", 0), 4: ("C", 0), 5: ("J", 192)}  # OEM system -> RINEX, PRN offset
# (system letter, OEM signal type) -> RINEX band/attribute.
SIGNALS = {("G", 0): "1C", ("G", 9): "2W", ("G", 14): "5Q", ("G", 17): "2S",
           ("R", 0): "1C", ("R", 1): "2C",
           ("E", 2): "1C", ("E", 12): "5Q", ("E", 17): "7Q",
           ("C", 0): "2I", ("C", 4): "2I", ("C", 1): "7I", ("C", 5): "7I", ("C", 2): "6I", ("C", 6): "6I",
           ("C", 9): "5P",
           ("J", 0): "1C", ("J", 14): "5Q", ("J", 17): "2S"}
CODES = {"G": ("1C", "2W", "2S", "5Q"), "R": ("1C", "2C"), "E": ("1C", "5Q", "7Q"), "C": ("2I", "5P", "6I", "7I"),
         "J": ("1C", "2S", "5Q")}


def messages(data: bytes):
    """(message id, GPS week, ms of week, body) of every OEM long-header message with a valid CRC."""
    i = 0
    while (i := data.find(SYNC, i)) >= 0:
        if i + 28 > len(data):
            return
        header = data[i + 3]
        ident, = struct.unpack_from("<H", data, i + 4)
        length, = struct.unpack_from("<H", data, i + 8)
        end = i + header + length
        # The OEM CRC-32 is the zlib polynomial without the initial and final inversion.
        if end + 4 <= len(data) and (zlib.crc32(data[i:end], 0xFFFFFFFF) ^ 0xFFFFFFFF) == \
                struct.unpack_from("<I", data, end)[0]:
            week, ms = struct.unpack_from("<HI", data, i + 14)
            yield ident, week, ms, data[i + header:end]
            i = end + 4
        else:
            i += 1


class RoverDecoder:
    """RANGE messages to epochs of {satellite: {code: (pseudorange, phase, LLI, Doppler, C/N0)}}."""

    def __init__(self) -> None:
        self.lock: dict[tuple[str, str], float] = {}
        self.frequency_numbers: dict[str, int] = {}

    def epoch(self, body: bytes) -> dict[str, dict[str, tuple]]:
        out: dict[str, dict[str, tuple]] = {}
        seen = {}
        for j in range(struct.unpack_from("<I", body)[0]):
            prn, glo, psr, _, adr, _, doppler, cn0, lock, status = struct.unpack_from("<HHdfdffffI", body, 4 + 44 * j)
            system = SYSTEMS.get(status >> 16 & 7)
            code = SIGNALS.get((system[0], status >> 21 & 31)) if system else None
            if code is None:
                continue
            sat = f"{system[0]}{prn - system[1]:02d}"
            if system[0] == "R":
                self.frequency_numbers[sat] = glo - 7
            phase_lock, parity_known, code_lock = status >> 10 & 1, status >> 11 & 1, status >> 12 & 1
            phase = -adr if phase_lock and adr else None
            lli = 0
            if phase is not None:
                last = self.lock.get((sat, code))
                # The lock time falls when the loop was lost since the previous epoch.
                lli = (1 if last is None or lock < last else 0) | (0 if parity_known else 2)
                seen[sat, code] = lock
            if code_lock:
                out.setdefault(sat, {})[code] = (psr, phase, lli, doppler if phase_lock else None, cn0)
        self.lock = seen
        return out


def header_line(text: str, label: str) -> str:
    return f"{text:<60s}{label}\n"


def observation(value: float | None, lli: int = 0) -> str:
    return " " * 16 if value is None else f"{value:14.3f}{lli if lli else ' '}" + " "


def write_rover(src: Path, dst: Path) -> list[tuple[int, int]]:
    decoder = RoverDecoder()
    epochs = [(week, ms, decoder.epoch(body)) for ident, week, ms, body in messages(src.read_bytes())
              if ident == RANGE_ID]
    epochs = [e for e in epochs if e[2]]

    def stamp(week: int, ms: int) -> datetime.datetime:
        return datetime.datetime(1980, 1, 6) + datetime.timedelta(weeks=week, milliseconds=ms)

    with dst.open("w", encoding="ascii") as out:
        out.write(header_line("     3.04           OBSERVATION DATA    M: Mixed", "RINEX VERSION / TYPE"))
        out.write(header_line("GICI", "MARKER NAME"))
        out.write(header_line("        0.0000        0.0000        0.0000", "ANTENNA: DELTA H/E/N"))
        for system, codes in CODES.items():
            names = [f"{kind}{code}" for code in codes for kind in "CLDS"]
            for k in range(0, len(names), 13):
                lead = f"{system}  {len(names):3d}" if k == 0 else " " * 6
                out.write(header_line(lead + "".join(f" {n}" for n in names[k:k + 13]), "SYS / # / OBS TYPES"))
        out.write(header_line("     0.100", "INTERVAL"))
        t = stamp(*epochs[0][:2])
        out.write(header_line(f"{t.year:6d}{t.month:6d}{t.day:6d}{t.hour:6d}{t.minute:6d}"
                              f"{t.second + t.microsecond / 1e6:13.7f}     GPS", "TIME OF FIRST OBS"))
        slots = sorted(decoder.frequency_numbers.items())
        for k in range(0, max(len(slots), 1), 8):
            lead = f"{len(slots):3d} " if k == 0 else " " * 4
            out.write(header_line(lead + "".join(f"{s} {n:2d} " for s, n in slots[k:k + 8]), "GLONASS SLOT / FRQ #"))
        out.write(header_line("", "END OF HEADER"))
        for week, ms, sats in epochs:
            t = stamp(week, ms)
            out.write(f"> {t:%Y %m %d %H %M} {t.second + t.microsecond / 1e6:10.7f}  0{len(sats):3d}\n")
            for sat in sorted(sats):
                fields = []
                for code in CODES[sat[0]]:
                    psr, phase, lli, doppler, cn0 = sats[sat].get(code, (None, None, 0, None, None))
                    fields += [observation(psr), observation(phase, lli), observation(doppler), observation(cn0)]
                out.write((sat + "".join(fields)).rstrip() + "\n")
    return [(week, ms) for week, ms, _ in epochs]


def to_antenna(lat: float, lon: float, heading: float, pitch: float, roll: float,
               lever: tuple[float, float, float]) -> tuple[float, float, float]:
    """ECEF offset IMU -> antenna; Inertial Explorer attitude (x right, y forward, z up; Rz(-h) Rx(p) Ry(r))."""
    h, p, r = (math.radians(v) for v in (heading, pitch, roll))
    x, y, z = lever
    x, z = math.cos(r) * x + math.sin(r) * z, -math.sin(r) * x + math.cos(r) * z
    y, u = math.cos(p) * y - math.sin(p) * z, math.sin(p) * y + math.cos(p) * z
    e, n = math.cos(h) * x + math.sin(h) * y, -math.sin(h) * x + math.cos(h) * y
    a, b = math.radians(lat), math.radians(lon)
    return (-math.sin(b) * e - math.sin(a) * math.cos(b) * n + math.cos(a) * math.cos(b) * u,
            math.cos(b) * e - math.sin(a) * math.sin(b) * n + math.cos(a) * math.sin(b) * u,
            math.cos(a) * n + math.sin(a) * u)


def ecef_to_geodetic(x: float, y: float, z: float) -> tuple[float, float, float]:
    a, f = 6378137.0, 1.0 / 298.257223563
    e2, p = f * (2.0 - f), math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - e2))
    for _ in range(8):
        n = a / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
        lat = math.atan2(z + e2 * n * math.sin(lat), p)
    n = a / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
    return math.degrees(lat), math.degrees(math.atan2(y, x)), p * math.cos(lat) + z * math.sin(lat) - a * a / n


def write_reference(src: Path, dst: Path, epochs: list[tuple[int, int]]) -> int:
    lever = None
    wanted, rows = {ms for _, ms in epochs}, 0
    with src.open(encoding="latin-1") as text, dst.open("w", encoding="ascii") as out:
        out.write(",".join(REFERENCE_HEADER) + "\n")
        for line in text:
            if line.strip().startswith("x=") and lever is None:
                lever = tuple(float(part.split("=")[1].split()[0]) for part in line.split("(")[0].split(","))
            f = line.split()
            if len(f) != 9 or not f[0].isdigit():
                continue
            ms = round(float(f[1]) * 1000)
            if ms not in wanted:
                continue
            lon, lat, height, heading, pitch, roll = (float(v) for v in f[3:])
            offset = to_antenna(lat, lon, heading, pitch, roll, lever)
            xyz = tuple(a + b for a, b in zip(geodetic_to_ecef(lat, lon, height), offset))
            lat, lon, height = ecef_to_geodetic(*xyz)
            out.write(f"{ms / 1000:.1f},{f[0]},{lat:.10f},{lon:.10f},{height:.4f},{xyz[0]:.4f},{xyz[1]:.4f},"
                      f"{xyz[2]:.4f},{roll:.6f},{pitch:.6f},{heading % 360.0:.6f},,,,\n")
            rows += 1
    return rows


def convert(run: str, raw_root: Path, output_root: Path, gnss_convert: Path) -> dict:
    raw, out = raw_root / run, output_root / "gici" / run
    out.mkdir(parents=True, exist_ok=True)
    epochs = write_rover(raw / "gnss_rover.bin", out / "rover.obs")
    week = str(epochs[0][0])
    for name, flag, dst in (("gnss_reference.bin", "--obs-out", "base.obs"),
                            ("gnss_ephemeris.bin", "--nav-out", "base.nav")):
        subprocess.run([str(gnss_convert), "--input", str(raw / name), "--format", "rtcm", "--gps-week", week, flag,
                        str(out / dst), "--quiet"], check=True, stdout=subprocess.DEVNULL)
    rows = write_reference(raw / "ground_truth.txt", out / "reference.csv", epochs)

    def sha(path: Path) -> str:
        return hashlib.sha256(path.read_bytes()).hexdigest()

    manifest = {"run": run, "rover_epochs": len(epochs), "reference_rows": rows,
                "raw": {p.name: sha(p) for p in sorted(raw.iterdir()) if p.is_file()},
                "converted": {n: sha(out / n) for n in ("rover.obs", "base.obs", "base.nav", "reference.csv")}}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return manifest


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--raw-root", type=Path, required=True)
    ap.add_argument("--output-root", type=Path, required=True)
    ap.add_argument("--gnss-convert", type=Path, default=REPO / "build/apps/gnss_convert")
    ap.add_argument("--runs", nargs="+", choices=RUNS, default=RUNS)
    args = ap.parse_args()
    for run in args.runs:
        m = convert(run, args.raw_root, args.output_root, args.gnss_convert)
        print(f"{run}: {m['rover_epochs']} rover epochs, {m['reference_rows']} reference rows")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
