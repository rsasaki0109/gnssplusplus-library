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
            with self.assertRaises(ValueError):
                conv.read_base(readme, "BASE_09.24O")
            self.assertEqual(conv.read_mount(readme, "I300"), ([0.5, -0.5, -0.1], [0.0, -90.0, 0.0]))

    def test_drive_name(self) -> None:
        self.assertEqual(conv.drive_name("Data01_20240719_100C_CAR_opensky"), "20240719_data01")


if __name__ == "__main__":
    unittest.main()
