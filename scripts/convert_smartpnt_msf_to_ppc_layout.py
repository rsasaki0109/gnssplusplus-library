#!/usr/bin/env python3
"""Convert a SmartPNT-MSF car drive (Wuhan, July 2024) to the PPC run layout.

Implements the conversion of docs/heading_trust_holdout.md with the rules of
convert_smartpnt_pos_to_ppc_layout.py (GNSS epochs, IMU rates and axes, reference, base position); only
the file names, the choice of the base station and the drive names differ. Raw files are read as data only.

Input: --drive-dir, e.g. 01_MATE/Data00_20240715_100C_CAR_complex of http://smartpnt-datasets.com
Output: <output-root>/<drive>_{i300,100c}/{rover.obs,base.obs,base.nav,imu.csv,reference.csv} and
<name>.manifest.json beside it.
"""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ElementTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import convert_smartpnt_pos_to_ppc_layout as pos  # noqa: E402

CONTRACT = "docs/heading_trust_holdout.md"
IMUS = {"i300": ("I300", "I300.imr"), "100c": ("ISA-100C", "100C.imr")}
BASE_FILES = "BASE_(SGG|WUH200CHN)"
REFERENCE_FILES = r"ROVE(_01)?_GroundTruth\.ref"
MIN_DURATION_S = 300.0
MIN_TOP_SPEED_MPS = 5.0


def drive_name(folder: str) -> str:
    """Data00_20240715_100C_CAR_complex -> 20240715_data00."""
    data, date = folder.split("_")[:2]
    return f"{date}_{data.lower()}"


def read_xml(path: Path) -> ElementTree.Element:
    """One README has a space before its XML declaration, which the parser rejects."""
    return ElementTree.fromstring(path.read_bytes().lstrip())


def read_base(readme: Path, base_file: str) -> tuple[list[float], float]:
    """Position and antenna height listed after the given file name (one BASE element lists all stations)."""
    found = None
    for item in read_xml(readme).find("BASE"):
        text = (item.text or "").strip()
        if item.tag == "GNSS_OBSFile":
            if found:
                break
            found = {} if text.lower() == base_file.lower() else None
        elif found is not None and item.tag == "GNSS_BaseXYZ":
            found["xyz"] = [float(v) for v in text.split()]
        elif found is not None and item.tag == "GNSS_AntHeight":
            found["height"] = float(text)
    if not found or len(found.get("xyz", [])) != 3:
        raise ValueError(f"{readme}: no position for {base_file}")
    return found["xyz"], found.get("height", 0.0)


def read_mount(readme: Path, imu_type: str) -> tuple[list[float], list[float]]:
    """Lever arm (vehicle axes) and mounting angles of the IMU to the antenna of ROVE_01."""
    rovers = [r for r in read_xml(readme).findall("ROVE")
              if r.findtext("SINS_IMUType", "").strip() == imu_type
              and r.findtext("GNSS_OBSFile", "").strip().upper() == "ROVE_01.24O"]
    if len(rovers) != 1:
        raise ValueError(f"{readme}: expected one ROVE_01 entry with {imu_type}")
    return tuple([float(v) for v in rovers[0].findtext(tag).split()]
                 for tag in ("SINS_LeverArm_GNSS", "SINS_RotAngle_IMU"))


def convert(drive_dir: Path, imu: str, output_root: Path) -> dict:
    imu_type, imu_file = IMUS[imu]
    base_dirs = [d for d in (drive_dir / "00_GNSS/00_BASE").iterdir() if d.name.startswith("00_")]
    inputs = {
        "readme": drive_dir / "06_Description/README.xml",
        "rover_obs": pos.find_one(drive_dir / "00_GNSS/01_ROVE/01_TrimbleAlloy", r"ROVE_01\.24O"),
        "base_obs": pos.find_one(base_dirs[0], BASE_FILES + r"\.24O"),
        "nav": pos.find_one(drive_dir / "00_GNSS/02_Product", r"brdm\d{4}\.24p"),
        "imu": drive_dir / "01_SINS" / imu_file,
        "reference": pos.find_one(drive_dir / "04_GroundTruth", REFERENCE_FILES),
    }
    name = f"{drive_name(drive_dir.name)}_{imu}"
    target = output_root / name
    if target.exists():
        raise ValueError(f"output already exists: {target}")
    marker, height = read_base(inputs["readme"], inputs["base_obs"].name)
    lever, mounting = read_mount(inputs["readme"], imu_type)
    header, truth = pos.parse_truth(inputs["reference"])
    offset = math.dist(header["sensor_lever_arm"], header["antenna_lever_arm"])
    if offset > 0.05:
        raise ValueError(f"reference is {offset:.3f} m from the antenna")
    week = truth[0]["week"]

    target.mkdir(parents=True)
    stats = {}
    stats["imu.csv"], grid, means = pos.convert_imu(inputs["imu"], target / "imu.csv", week, mounting,
                                                     drop_non_increasing=True)
    times = {row["tow"] for row in truth}
    keep = {t for t in times if (t * 100).denominator == 1 and int(t * 100) in grid}
    stats["rover.obs"], kept = pos.filter_rover_obs(
        inputs["rover_obs"], target / "rover.obs", keep, times,
        drop_blank_lines_before_first_epoch=True, drop_non_increasing_epochs=True)
    if not kept or stats["rover.obs"]["week"] != week:
        raise ValueError("rover, reference and IMU have no common epoch")
    stats["base.obs"], _ = pos.assemble_base([inputs["base_obs"]], target / "base.obs", (kept[0], kept[-1]),
                                             allow_zero_approx_position=True)
    base_xyz = pos.base_phase_centre(marker, height)
    pos.rewrite_base_position(target / "base.obs", base_xyz)
    kept_set = set(kept)
    stats["reference.csv"] = pos.write_reference(truth, kept_set, target / "reference.csv")
    shutil.copyfile(inputs["nav"], target / "base.nav")
    stats["imu_axis_check"] = pos.check_imu_axes(means, truth, kept_set)
    stats["verification"] = pos.verify_converted(target)
    speeds = [math.hypot(*map(float, row["vel_enu"][:2])) for row in truth if row["tow"] in kept_set]
    stats["duration_s"], stats["top_speed_mps"] = float(kept[-1] - kept[0]), max(speeds)
    if stats["duration_s"] < MIN_DURATION_S or stats["top_speed_mps"] <= MIN_TOP_SPEED_MPS:
        raise ValueError(f"too short or too slow: {stats['duration_s']} s, {stats['top_speed_mps']} m/s")
    names = ("rover.obs", "base.obs", "base.nav", "imu.csv", "reference.csv")
    manifest = {
        "schema": "libgnsspp.smartpnt_msf_ppc_conversion.v1", "contract": CONTRACT, "name": name,
        "converter": pos.pin(__file__), "raw_inputs": {k: pos.pin(p) for k, p in inputs.items()},
        "outputs": {n: pos.pin(target / n) for n in names}, "base_ecef_m": base_xyz, "imu_mounting_deg": mounting,
        "reference_master_lat_lon_height": header["master_lat_lon_height"],
        "lever_arm_flu_m": [lever[1], -lever[0], lever[2]], "stats": stats}
    target.with_name(name + ".manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--drive-dir", type=Path, required=True)
    parser.add_argument("--imu", choices=IMUS, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    try:
        manifest = convert(args.drive_dir, args.imu, args.output_root)
    except (ValueError, OSError) as error:
        print(f"{args.drive_dir.name} {args.imu}: {error}", file=sys.stderr)
        return 2
    stats = manifest["stats"]
    print(json.dumps({"name": manifest["name"], "lever_arm_flu_m": manifest["lever_arm_flu_m"],
                      "duration_s": stats["duration_s"], "top_speed_mps": stats["top_speed_mps"],
                      "axes": stats["imu_axis_check"], "verification": stats["verification"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
