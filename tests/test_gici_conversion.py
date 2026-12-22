"""Synthetic-input tests for scripts/convert_gici_to_ppc_layout.py."""
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import convert_gici_to_ppc_layout as conv  # noqa: E402

LOCKED = 1 << 10 | 1 << 11 | 1 << 12


def status(system, signal, flags=LOCKED):
    return system << 16 | signal << 21 | flags


def message(ms, observations, week=2255):
    body = struct.pack("<I", len(observations)) + b"".join(
        struct.pack("<HHdfdffffI", prn, glo, psr, 0.1, adr, 0.01, dop, cn0, lock, st)
        for prn, glo, psr, adr, dop, cn0, lock, st in observations)
    header = bytearray(28)
    header[:4] = conv.SYNC + bytes([28])
    struct.pack_into("<HBBH", header, 4, conv.RANGE_ID, 0, 0, len(body))
    struct.pack_into("<HI", header, 14, week, ms)
    data = bytes(header) + body
    return data + struct.pack("<I", zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF)


class GiciConversionTests(unittest.TestCase):
    def test_range_messages_become_rinex_observations(self):
        good = message(114316900, [
            (3, 0, 21219990.1, -111512270.858, -100.5, 45.0, 5.0, status(0, 0)),
            (51, 6, 20000000.0, -106900000.0, 10.0, 40.0, 5.0, status(1, 0)),
            (194, 0, 36000000.0, -189000000.0, 1.0, 41.0, 5.0, status(5, 0)),
            (5, 0, 23000000.0, -120000000.0, 1.0, 30.0, 0.0, status(0, 0, 1 << 12)),
            (7, 0, 23000000.0, -120000000.0, 1.0, 30.0, 5.0, status(6, 0)),
        ])
        # Lock time went down (slip), and the parity is not known (half cycles).
        slipped = message(114317000, [(3, 0, 21219990.1, -111512270.858, -100.5, 45.0, 1.0,
                                       status(0, 0, 1 << 10 | 1 << 12))])
        kept = message(114317100, [(3, 0, 21219990.1, -111512270.858, -100.5, 45.0, 1.1, status(0, 0))])
        broken = bytearray(message(114317200, [(3, 0, 1.0, -1.0, 0.0, 45.0, 1.2, status(0, 0))]))
        broken[40] ^= 1
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = Path(tmp) / "rover.bin", Path(tmp) / "rover.obs"
            src.write_bytes(b"noise" + good + slipped + b"\xaa\x44" + kept + bytes(broken))
            self.assertEqual(conv.write_rover(src, dst), [(2255, 114316900), (2255, 114317000), (2255, 114317100)])
            header, body = dst.read_text().split("END OF HEADER\n")
        self.assertIn("  1 R14 -1 ", header)
        lines = body.splitlines()
        self.assertEqual(lines[0], "> 2023 03 27 07 45 16.9000000  0  4")
        self.assertEqual([line[:3] for line in lines[1:5]], ["G03", "G05", "J02", "R14"])
        self.assertEqual(lines[1], "G03  21219990.100   111512270.8581       -100.500          45.000")
        self.assertEqual(lines[2], "G05  23000000.000" + " " * 34 + " " * 11 + "30.000")
        self.assertEqual(lines[6][19:34], " 111512270.8583"[-15:])
        self.assertEqual(lines[8][33], " ")

    def test_lever_arm_uses_the_exported_attitude(self):
        # The exported frame is upside down (roll 180): the antenna is to the right and forward of the IMU, below it.
        lat, lon, lever = 31.0, 121.0, (-0.356, 0.278, 0.049)
        for heading, east, north in ((0.0, 0.356, 0.278), (90.0, 0.278, -0.356)):
            d = conv.to_antenna(lat, lon, heading, 0.0, 180.0, lever)
            a, b = math.radians(lat), math.radians(lon)
            e = -math.sin(b) * d[0] + math.cos(b) * d[1]
            n = -math.sin(a) * math.cos(b) * d[0] - math.sin(a) * math.sin(b) * d[1] + math.cos(a) * d[2]
            u = math.cos(a) * math.cos(b) * d[0] + math.cos(a) * math.sin(b) * d[1] + math.sin(a) * d[2]
            for got, want in zip((e, n, u), (east, north, -0.049)):
                self.assertAlmostEqual(got, want, places=9)

    def test_reference_is_reduced_to_the_rover_epochs(self):
        text = ("IMU to GNSS Antenna Lever Arms:\n             x=-0.356, y=0.278, z=0.049 m (x-right, y-fwd, z-up)\n"
                "Week     GPSTime     UTCTime       Longitude       Latitude     H-Ell  Heading  Pitch  Roll\n"
                "2255  114317.000  114299.000  121.5  31.2  16.692  -10.0  0.0  180.0\n"
                "2255  114317.010  114299.010  121.5  31.2  16.692  -10.0  0.0  180.0\n")
        with tempfile.TemporaryDirectory() as tmp:
            src, dst = Path(tmp) / "truth.txt", Path(tmp) / "reference.csv"
            src.write_text(text)
            self.assertEqual(conv.write_reference(src, dst, [(2255, 114316900), (2255, 114317000)]), 1)
            row = dst.read_text().splitlines()[1].split(",")
        self.assertEqual(row[:2], ["114317.0", "2255"])
        self.assertAlmostEqual(float(row[4]), 16.643, places=3)
        self.assertEqual(row[10], "350.000000")


if __name__ == "__main__":
    unittest.main()
