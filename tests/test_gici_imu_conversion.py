#!/usr/bin/env python3
"""Tests for scripts/convert_gici_imu_to_ppc_layout.py on synthetic logs."""

from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import convert_gici_imu_to_ppc_layout as gici  # noqa: E402

LOCKED = 1 << 10 | 1 << 11 | 1 << 12


def log(message: int, tow_ms: int, body: bytes) -> bytes:
    data = struct.pack("<3sBHBBHHBBHIIHH", b"\xaa\x44\x12", 28, message, 0, 0, len(body), 0, 0, 180, 2254, tow_ms, 0, 0, 0) + body
    return data + struct.pack("<I", zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF)


def range_record(status: int, prn: int, channel: int, psr: float, adr: float, lock: float) -> bytes:
    return struct.pack("<HHdfdffffI", prn, channel, psr, 0.1, adr, 0.01, -500.25, 45.0, lock, status)


class GiciConversionTest(unittest.TestCase):
    def rover(self, data: bytes) -> tuple[dict, list[str]]:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "rover.obs"
            stats, week = gici.write_rover_obs(data, path)
            self.assertEqual(week, 2254)
            return stats, path.read_text().splitlines()

    def test_range(self) -> None:
        def body(lock: float, first: int = LOCKED) -> bytes:
            return struct.pack("<I", 2) + range_record(first, 5, 0, 22000000.125, -115000000.25, lock) + \
                range_record(LOCKED | 1 << 16, 38, 8, 21000000.5, -112000000.5, lock)
        damaged = bytearray(log(43, 2000, body(9.0)))
        damaged[60] ^= 1
        stats, lines = self.rover(b"noise" + log(43, 1000, body(9.0)) + bytes(damaged) + log(43, 3000, body(2.0)) +
                                  log(43, 4000, body(3.0, LOCKED & ~(1 << 10))))
        self.assertEqual((stats["epochs"], stats["crc_errors"]), (3, 1))
        self.assertIn("  1 R01  1", next(line for line in lines if "GLONASS SLOT" in line))
        at = [i for i, line in enumerate(lines) if line.startswith(">")]
        self.assertEqual(lines[at[0]], "> 2023 03 19 00 00  1.0000000  0  2")
        self.assertEqual(lines[at[0] + 1], "G05  22000000.125   115000000.250        -500.250          45.000")
        self.assertEqual(lines[at[1] + 1][33:35], "1 ")  # the lock time went back: cycle slip
        self.assertEqual(lines[at[2] + 1].split(), ["G05", "22000000.125", "45.000"])  # no phase lock

    def test_compressed_range(self) -> None:
        cycles = 22000000.125*1575.42e6/gici.CLIGHT + 100.0
        rolled = round(-cycles*256) & 0xFFFFFFFF  # low 32 bits: the count rolls over at 2^23 cycles
        body = struct.pack("<II", 1, LOCKED) + (int(-500.25*256) & 0xFFFFFFF | (int(22000000.125*128) & 0xF) << 28).to_bytes(4, "little") + \
            (int(22000000.125*128) >> 4).to_bytes(4, "little") + struct.pack("<I", rolled) + b"\x00" + bytes([5]) + \
            struct.pack("<I", 9*32 | 25 << 21) + b"\x00\x00"
        self.assertEqual(len(body), 28)
        _, lines = self.rover(log(140, 1000, body))
        values = [float(v) for v in lines[-1].split()[1:]]
        self.assertAlmostEqual(values[0], 22000000.125, places=3)
        self.assertAlmostEqual(values[1], cycles, delta=0.005)
        self.assertEqual(values[2:], [-500.25, 45.0])

    def test_truth_in_vehicle_axes_at_the_antenna(self) -> None:
        # The truth frame points left, forward, down: roll near 180 deg for a level car. Heading east.
        text = "header\n" + "".join(f"2254 {t}.00 0 121.0 31.0 {10 + t} 90.0 0.0 180.0 0 0\n" for t in (1, 2, 3))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.txt"
            path.write_text(text)
            rows = gici.parse_truth(path)
        heading, pitch, roll = (float(rows[1][k]) for k in ("heading", "pitch", "roll"))
        self.assertLess(abs(heading - 90.0), 1.0)
        self.assertLess(abs(pitch), 1.0)
        self.assertLess(abs(roll), 1.0)
        base = gici.geodetic_to_ecef(31.0, 121.0, 12.0)
        east, north, up = (sum((rows[1]["xyz"][i] - base[i])*axis[i] for i in range(3)) for axis in gici.enu_axes(31.0, 121.0))
        self.assertAlmostEqual(east, 0.320 - 0.042, delta=0.01)
        self.assertAlmostEqual(north, -0.005 - 0.354, delta=0.02)
        self.assertAlmostEqual(up, -0.067 - 0.029, delta=0.02)
        self.assertAlmostEqual(rows[1]["vel_enu"][2], 1.0, places=6)

    def test_imu_packets(self) -> None:
        def packet(ns: int, values: tuple[int, ...]) -> bytes:
            bits = 0
            for v in values:
                bits = bits << 20 | v & 0xFFFFF
            data = b"\xfe\xcb\x1b" + struct.pack(">II", 315964800 + 2254*604800 + 10 - 18, ns) + bits.to_bytes(15, "big")
            check = 0
            for byte in data:
                check ^= byte
            return data + bytes([check])
        values = (43691, -4369, 8738, 262, -524, 1311)  # up 9.8, right -0.98, forward 1.96 m/s^2; 1, -2, 5 deg/s
        good = packet(0, values) + packet(5000000, values) + packet(10000000, values)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "imu.csv"
            stats, grid, _ = gici.convert_imu(b"\xfe\xcb" + good + good[:26] + b"\x00", path, 2254, (0.0, 100.0))
            row = [float(v) for v in path.read_text().splitlines()[1].split(",")]
        self.assertEqual((stats["raw_samples"], stats["bad_packets"], sorted(grid)), (3, 2, [1000, 1001]))
        for value, want in zip(row, (10.0, 2254.0, 1.96, 0.98, 9.8, 5.0, 2.0, 1.0)):
            self.assertAlmostEqual(value, want, delta=0.002)


if __name__ == "__main__":
    unittest.main()
