#!/usr/bin/env python3
"""Tests for the README choices of scripts/convert_smartpnt_msf_to_ppc_layout.py."""

from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import convert_smartpnt_msf_to_ppc_layout as conv  # noqa: E402

ROVE = """<ROVE><GNSS_OBSFile>ROVE_01.24O</GNSS_OBSFile><SINS_IMUType>{}</SINS_IMUType>
<SINS_LeverArm_GNSS>{}</SINS_LeverArm_GNSS><SINS_RotAngle_IMU>{}</SINS_RotAngle_IMU></ROVE>"""
README = """ <?xml version="1.0" encoding="UTF-8"?>
<!--
to ROVE_01:	0.0   -1.123  -0.123(Alloy)
to ROVE_02: -0.512  -0.284 0.187(PwrPak7)
-->
<DataInfo><BASE>
<ID>01</ID><GNSS_OBSFile>BASE_01.24O</GNSS_OBSFile><GNSS_BaseXYZ>1 2 3</GNSS_BaseXYZ>
<ID>02</ID><GNSS_OBSFile>BASE_WUH200CHN.24o</GNSS_OBSFile><GNSS_BaseXYZ>4 5 6</GNSS_BaseXYZ>
<GNSS_AntHeight>0.121</GNSS_AntHeight>
<ID>03</ID><GNSS_OBSFile>BASE_SGG.24O</GNSS_OBSFile><GNSS_BaseXYZ>7 8 9</GNSS_BaseXYZ></BASE>
""" + ROVE.format("ISA-100C", "0.0 -1.1 -0.1", "180.0 0.0 0.0") + ROVE.format("I300", "0.5 -0.5 -0.1", "0.0 -90.0 0.0") + "</DataInfo>"


class ReadmeTest(unittest.TestCase):
    def test_base_and_mount(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            readme = Path(tmp) / "README.xml"
            readme.write_text(README, encoding="utf-8")
            self.assertEqual(conv.read_base(readme, "BASE_WUH200CHN.24o"), ([4.0, 5.0, 6.0], 0.121))
            self.assertEqual(conv.read_base(readme, "BASE_SGG.24o"), ([7.0, 8.0, 9.0], 0.0))
            self.assertEqual(conv.antenna_from_100c(readme, "ROVE_01"), [0.0, -1.123, -0.123])
            self.assertEqual(conv.antenna_from_100c(readme, "ROVE_02"), [-0.512, -0.284, 0.187])
            with self.assertRaises(ValueError):
                conv.read_base(readme, "BASE_09.24O")
            self.assertEqual(conv.read_mount(readme, "I300"), ([0.5, -0.5, -0.1], [0.0, -90.0, 0.0]))

    def test_doppler_share(self) -> None:
        def types(*codes: str) -> str:
            return ("G    3 " + " ".join(codes)).ljust(60) + "SYS / # / OBS TYPES\n" + " " * 60 + "END OF HEADER\n"

        def epoch(satellites: int, doppler: str) -> str:
            row = "".join(v.rjust(14) + "  " for v in ("20000000.000", doppler, "45.000"))
            return "> 2024 07 09\n" + "".join(f"G{i:02d}{row}\n" for i in range(satellites))

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "x.obs"
            for codes, body, share in ((("C1C", "D1C", "S1C"), epoch(5, "-1.5") + epoch(4, "-1.5"), 0.5),
                                       (("C1C", "D1C", "S1C"), epoch(9, ""), 0.0), (("C1C", "L1C", "S1C"), epoch(9, "1.0"), 0.0)):
                path.write_text(types(*codes) + body, encoding="utf-8")
                self.assertEqual(conv.doppler_epoch_share(path), share)

    def test_relabel_beidou(self) -> None:
        def obs(labels: tuple[str, ...], order: tuple[str, ...]) -> str:
            header = f"{'C   12 ' + ' '.join(labels):<60}SYS / # / OBS TYPES\n{'':<60}END OF HEADER\n"
            meters = 2.2e7
            cells = {band: f"{meters:14.3f}  {meters * conv.BEIDOU_MHZ[band[0]] * 1e6 / 299792458:14.3f}  "
                           f"{'':16}{45.0:14.3f}  " for band in order}
            blank = {"C07": "7D", "C30": "7I"}
            rows = [prn + "".join(" " * 64 if band == without else cells[band] for band in order)
                    for prn, without in blank.items()]
            return header + "> 2024 07 12 00 00  0.0000000  0  2\n" + "\n".join(rows) + "\n"

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rover.obs"
            path.write_text(obs(conv.BEIDOU_LABELS, ("7D", "2I", "7I")), encoding="latin-1")
            rows = path.read_text(encoding="latin-1").splitlines()[1:]
            stats = conv.relabel_beidou(path)
            self.assertEqual(stats, {"mismatch_before": 0.75, "mismatch_after": 0.0})
            text = path.read_text(encoding="latin-1").splitlines()
            self.assertIn("C7D L7D D7D S7D C2I L2I D2I S2I C7I L7I D7I S7I", text[0])
            self.assertEqual(text[1:], rows)
            good = obs(conv.BEIDOU_LABELS, ("2I", "7I", "7D"))
            path.write_text(good, encoding="latin-1")
            with self.assertRaises(ValueError):
                conv.relabel_beidou(path)
            self.assertEqual(path.read_text(encoding="latin-1"), good)

    def test_drive_name(self) -> None:
        self.assertEqual(conv.drive_name("Data01_20240719_100C_CAR_opensky"), "20240719_data01")


if __name__ == "__main__":
    unittest.main()
