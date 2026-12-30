#!/usr/bin/env python3
"""Write RINEX observations as a u-blox receiver would send them: UBX-RXM-RAWX and, for GPS, RXM-SFRBX.

    python3 scripts/analysis/rinex_to_ubx.py --obs ant1.obs --nav brdc.nav --out ant1.ubx --clock-ms 3
    python3 scripts/analysis/replay_rtcm_streams.py ant1.ubx ant2.ubx ant3.ubx --port 5001

To try `gnss multi-antenna-live --ubx` without receivers.  Only L1 C/A and E1 are written, between NMEA lines as a
receiver at its defaults sends them.  The subframes 1 to 3 (the ephemeris) of each GPS satellite come every 30 s at the
time they are over; their parity bits are left zero, for a receiver has checked them.  --clock-ms puts the receiver's
clock ahead: time tag, pseudorange and carrier phase move together.  The index is for replay_rtcm_streams.py.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from datetime import datetime
from pathlib import Path

C = 299792458.0
L1 = 1575.42e6
NMEA = b"$GNTXT,01,01,02,made by rinex_to_ubx.py*00\r\n"
GPS_EPOCH = datetime(1980, 1, 6)


def frame(message_class: int, message_id: int, payload: bytes) -> bytes:
    body = struct.pack("<BBH", message_class, message_id, len(payload)) + payload
    a = b = 0
    for value in body:
        a = (a + value) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])


def number(text: str) -> float:
    text = text.strip().replace("D", "E").replace("d", "e")
    return float(text) if text else 0.0


def gps_seconds(fields: list[str]) -> float:
    whole = datetime(*(int(f) for f in fields[:5])) - GPS_EPOCH
    return whole.days * 86400.0 + whole.seconds + float(fields[5])


def read_ephemerides(path: Path) -> dict[int, list[dict[str, float]]]:
    """GPS records of a RINEX 3 navigation file."""
    lines = path.read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if "END OF HEADER" in line) + 1
    out: dict[int, list[dict[str, float]]] = {}
    names = ("af0 af1 af2 iode crs deltan m0 cuc e cus sqrta toe cic omega0 cis i0 crc omega omegadot idot codes week l2p "
             "accuracy health tgd iodc").split()
    for i in range(start, len(lines)):
        if not lines[i].startswith("G"):
            continue
        values = [number(lines[i][k:k + 19]) for k in (23, 42, 61)]
        for line in lines[i + 1:i + 7]:
            values += [number(line[k:k + 19]) for k in (4, 23, 42, 61)]
        eph = dict(zip(names, values))
        eph["toc"] = gps_seconds(lines[i][4:23].split()) % 604800.0
        out.setdefault(int(lines[i][1:3]), []).append(eph)
    return out


def subframe(number_: int, eph: dict[str, float], tow: float) -> bytes:
    """RXM-SFRBX words of subframe 1, 2 or 3 that ends at `tow` (IS-GPS-200, 24 data bits a word)."""
    pi = math.pi
    ura = next((i for i, m in enumerate((2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0)) if eph["accuracy"] <= m), 8)
    head = [(0x8B, 8), (0, 16), (round(tow / 6.0) % 100800, 17), (0, 2), (number_, 3), (0, 2)]
    scaled = lambda name, power, bits, unit=1.0: (round(eph[name] / unit * 2.0 ** power), bits)
    iodc = int(eph["iodc"])
    body = {
        1: [(int(eph["week"]) % 1024, 10), (int(eph["codes"]), 2), (ura, 4), (int(eph["health"]), 6), (iodc >> 8, 2),
            (0, 88), scaled("tgd", 31, 8), (iodc & 255, 8), scaled("toc", -4, 16), scaled("af2", 55, 8),
            scaled("af1", 43, 16), scaled("af0", 31, 22), (0, 2)],
        2: [(int(eph["iode"]), 8), scaled("crs", 5, 16), scaled("deltan", 43, 16, pi), scaled("m0", 31, 32, pi),
            scaled("cuc", 29, 16), scaled("e", 33, 32), scaled("cus", 29, 16), scaled("sqrta", 19, 32),
            scaled("toe", -4, 16), (0, 8)],
        3: [scaled("cic", 29, 16), scaled("omega0", 31, 32, pi), scaled("cis", 29, 16), scaled("i0", 31, 32, pi),
            scaled("crc", 5, 16), scaled("omega", 31, 32, pi), scaled("omegadot", 43, 24, pi), (int(eph["iode"]), 8),
            scaled("idot", 43, 14, pi), (0, 2)],
    }[number_]
    bits = "".join(format(value & ((1 << width) - 1), f"0{width}b") for value, width in head + body)
    return struct.pack("<10I", *(int(bits[k:k + 24], 2) << 6 for k in range(0, 240, 24)))


def read_epochs(path: Path):
    """(GPS seconds, {satellite: (code, phase, Doppler, C/N0)}) of L1 C/A and E1."""
    types: dict[str, list[str]] = {}
    with path.open() as file:
        for line in file:
            if "OBS TYPES" in line:
                system = line[0] if line[0] != " " else system
                types.setdefault(system, []).extend(line[7:60].split())
            if "END OF HEADER" in line:
                break
        time, row = None, {}
        for line in file:
            if line[0] == ">":
                if time is not None:
                    yield time, row
                time, row = gps_seconds(line[1:29].split()), {}
                continue
            columns = types.get(line[0], [])
            if line[0] not in "GE":
                continue
            for attribute in "CXB":
                try:
                    at = [3 + 16 * columns.index(f"{kind}1{attribute}") for kind in "CLDS"]
                except ValueError:
                    continue
                fields = [line[k:k + 14].strip() for k in at]
                if fields[0] and fields[1]:
                    row[line[:3]] = (*(number(f) for f in fields), line[at[1] + 14:at[1] + 15])
                break
        if time is not None:
            yield time, row


def convert(obs: Path, nav: Path | None, out: Path, clock_ms: float = 0.0) -> None:
    ephemerides = read_ephemerides(nav) if nav else {}
    clock = clock_ms * 1e-3
    locked: dict[str, float] = {}
    last_time = None
    index = []
    with out.open("wb") as file:
        for time, row in read_epochs(obs):
            data = NMEA
            # The subframes that ended since the last epoch.
            step = math.floor(time / 6.0)
            if last_time is not None and step > math.floor(last_time / 6.0):
                tow = step * 6.0 % 604800.0
                which = round(tow / 6.0 - 1) % 5 + 1
                for satellite in sorted(row) if which <= 3 else []:
                    known = ephemerides.get(int(satellite[1:]), []) if satellite[0] == "G" else []
                    if not known:
                        continue
                    eph = min(known, key=lambda e: abs(e["week"] * 604800.0 + e["toe"] - time))
                    data += frame(2, 0x13, bytes([0, int(satellite[1:]), 0, 0, 10, 0, 2, 0]) + subframe(which, eph, tow))
            measurements = b""
            for satellite, (code, phase, doppler, cn0, flag) in sorted(row.items()):
                locked.setdefault(satellite, time)
                half_open = flag.isdigit() and int(flag) & 2
                measurements += struct.pack(
                    "<ddfBBBBHBBBBBx", code + C * clock, phase + L1 * clock, doppler, 0 if satellite[0] == "G" else 2,
                    int(satellite[1:]), 0, 0, min(int((time - locked[satellite]) * 1e3) + 1, 64500), round(cn0), 4, 1, 5,
                    3 if half_open else 7)
            for satellite in set(locked) - set(row):
                del locked[satellite]
            label = time + clock
            week = int(label // 604800.0)
            data += frame(2, 0x15, struct.pack("<dHbBBB2x", label - week * 604800.0, week, 18, len(row), 1, 1) + measurements)
            true_week = int(time // 604800.0)
            index.append(f"{time - true_week * 604800.0:.3f} {true_week} {file.tell()} {len(data)}\n")
            file.write(data)
            last_time = time
    out.with_suffix(".idx").write_text("".join(index))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--obs", type=Path, required=True)
    parser.add_argument("--nav", type=Path, help="RINEX 3 broadcast ephemerides; without it no RXM-SFRBX")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--clock-ms", type=float, default=0.0)
    args = parser.parse_args()
    convert(args.obs, args.nav, args.out, args.clock_ms)
    return 0


if __name__ == "__main__":
    sys.exit(main())
