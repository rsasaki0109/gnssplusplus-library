#!/usr/bin/env python3
"""Convert a SmartPNT-MSF car drive (Wuhan, July 2024) to the PPC run layout.

Implements the conversion of docs/heading_trust_holdout.md (and _v2) with the rules of
convert_smartpnt_pos_to_ppc_layout.py (GNSS epochs, IMU rates and axes, reference, base position); only
the file names, the choice of the base station and the drive names differ. Raw files are read as data only.

Input: --drive-dir, e.g. 01_MATE/Data00_20240715_100C_CAR_complex of http://smartpnt-datasets.com
Output: <output-root>/<drive>_{i300,100c}/{rover.obs,base.obs,base.nav,imu.csv,reference.csv} and
<name>.manifest.json beside it.

--relabel-beidou is not part of those contracts: ROVE_02 of 20240712_data00 and 20240715_data01 holds the
BeiDou columns in the order 7D, 2I, 7I under a header that says 2I, 7I, 7D. The option corrects that header
and refuses a file in which code and phase do not show this mistake.
"""
import argparse
import json
import math
import re
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ElementTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import convert_smartpnt_pos_to_ppc_layout as pos  # noqa: E402

CONTRACTS = {"ROVE_01": "docs/heading_trust_holdout.md", "ROVE_02": "docs/heading_trust_holdout_v2.md"}
IMUS = {"i300": ("I300", "I300.imr"), "100c": ("ISA-100C", "100C.imr")}
BASE_FILES = "BASE_(SGG|WUH200CHN)"
ROVERS = {"ROVE_01": "01_", "ROVE_02": "02_"}
MIN_DOPPLER_SATELLITES = 5
MIN_DOPPLER_EPOCH_SHARE = 0.9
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


def antenna_from_100c(readme: Path, rover: str) -> list[float]:
    """ISA-100C to antenna of the rover in vehicle axes, from the comment of the README."""
    found = re.findall(rf"to {rover}:\s*(\S+)\s+(\S+)\s+(-?[0-9.]+)", readme.read_text(encoding="utf-8", errors="replace"))
    if len(found) != 1:
        raise ValueError(f"{readme}: no lever arm to {rover}")
    return [float(v) for v in found[0]]


def doppler_epoch_share(path: Path) -> float:
    """Share of the epochs of a RINEX 3 file with a Doppler value on enough GPS, Galileo and BeiDou satellites."""
    columns: dict[str, list[int]] = {}
    system, index, epochs, good, count = "", 0, 0, 0, 0
    with path.open(encoding="latin-1") as lines:
        for line in lines:
            if line[60:].startswith("SYS / # / OBS TYPES"):
                if line[0] != " ":
                    system, index = line[0], 0
                    columns[system] = []
                for code in line[7:60].split():
                    if code[0] == "D":
                        columns[system].append(3 + 16 * index)
                    index += 1
            elif line[60:].startswith("END OF HEADER"):
                break
        for line in lines:
            if line[0] == ">":
                good += count >= MIN_DOPPLER_SATELLITES
                epochs, count = epochs + 1, 0
            elif line[0] in "GEC":
                count += any(line[c:c + 14].strip() for c in columns.get(line[0], []))
    good += count >= MIN_DOPPLER_SATELLITES
    return good / epochs if epochs else 0.0


BEIDOU_LABELS = tuple("C2I L2I D2I S2I C7I L7I D7I S7I C7D L7D D7D S7D".split())
BEIDOU_MHZ = {"2": 1561.098, "7": 1207.14}


def beidou_phase_mismatch(path: Path, labels: tuple[str, ...]) -> float:
    """Share of the BeiDou code/phase pairs whose ratio does not fit the wavelength of the given labels."""
    pairs = wrong = 0
    with path.open(encoding="latin-1") as lines:
        for line in lines:
            if line[60:].startswith("END OF HEADER"):
                break
        for line in lines:
            if line[0] != "C":
                continue
            for i in range(0, len(labels), 4):
                code, phase = (line[3 + 16 * k:17 + 16 * k].strip() for k in (i, i + 1))
                if code and phase and float(code) > 0 and float(phase) > 0:
                    pairs += 1
                    cycles_per_m = BEIDOU_MHZ[labels[i][1]] * 1e6 / 299792458.0
                    wrong += abs(float(phase) / float(code) / cycles_per_m - 1.0) > 0.005
    if not pairs:
        raise ValueError(f"{path}: no BeiDou code and phase")
    return wrong / pairs


def relabel_beidou(path: Path) -> dict:
    """Correct a header that says 2I, 7I, 7D over columns in the order 7D, 2I, 7I."""
    fixed = BEIDOU_LABELS[8:] + BEIDOU_LABELS[:8]
    data = path.read_bytes()
    old, new = (" ".join(labels).encode() for labels in (BEIDOU_LABELS, fixed))
    if data.count(b"C   12 " + old) != 1:
        raise ValueError(f"{path}: unexpected BeiDou columns")
    before, after = beidou_phase_mismatch(path, BEIDOU_LABELS), beidou_phase_mismatch(path, fixed)
    if before < 0.5 or after > 0.01:
        raise ValueError(f"{path}: BeiDou labels are not rotated (mismatch {before:.3f}, corrected {after:.3f})")
    path.write_bytes(data.replace(b"C   12 " + old, b"C   12 " + new, 1))
    return {"mismatch_before": before, "mismatch_after": after}


def convert(drive_dir: Path, imu: str, output_root: Path, rover: str = "ROVE_01", relabel: bool = False) -> dict:
    imu_type, imu_file = IMUS[imu]
    base_dirs = [d for d in (drive_dir / "00_GNSS/00_BASE").iterdir() if d.name.startswith("00_")]
    rover_dirs = [d for d in (drive_dir / "00_GNSS/01_ROVE").iterdir() if d.name.startswith(ROVERS[rover])]
    inputs = {
        "readme": drive_dir / "06_Description/README.xml",
        "rover_obs": pos.find_one(rover_dirs[0], rover + r"\.24O"),
        "base_obs": pos.find_one(base_dirs[0], BASE_FILES + r"\.24O"),
        "nav": pos.find_one(drive_dir / "00_GNSS/02_Product", r"brdm\d{4}\.24p"),
        "imu": drive_dir / "01_SINS" / imu_file,
        "reference": pos.find_one(drive_dir / "04_GroundTruth", rf"(ROVE|{rover})_GroundTruth\.ref"),
    }
    name = f"{drive_name(drive_dir.name)}_{imu}"
    target = output_root / name
    if target.exists():
        raise ValueError(f"output already exists: {target}")
    marker, height = read_base(inputs["readme"], inputs["base_obs"].name)
    lever, mounting = read_mount(inputs["readme"], imu_type)
    header, truth = pos.parse_truth(inputs["reference"])
    antenna, antenna_01 = (antenna_from_100c(inputs["readme"], r) for r in (rover, "ROVE_01"))
    lever = [round(v + a - b, 4) for v, a, b in zip(lever, antenna, antenna_01)]
    offset = math.dist(header["sensor_lever_arm"], antenna)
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
    if relabel:
        stats["beidou_relabel"] = relabel_beidou(target / "rover.obs")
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
    stats["doppler_epoch_share"] = doppler_epoch_share(target / "rover.obs")
    if rover != "ROVE_01" and stats["doppler_epoch_share"] < MIN_DOPPLER_EPOCH_SHARE:
        raise ValueError(f"Doppler on only {100 * stats['doppler_epoch_share']:.0f} % of the epochs")
    names = ("rover.obs", "base.obs", "base.nav", "imu.csv", "reference.csv")
    manifest = {
        "schema": "libgnsspp.smartpnt_msf_ppc_conversion.v1", "contract": CONTRACTS[rover], "rover": rover, "name": name,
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
    parser.add_argument("--rover", choices=ROVERS, default="ROVE_01")
    parser.add_argument("--relabel-beidou", action="store_true", help="correct the BeiDou column order of two drives")
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    try:
        manifest = convert(args.drive_dir, args.imu, args.output_root, args.rover, args.relabel_beidou)
    except (ValueError, OSError) as error:
        print(f"{args.drive_dir.name} {args.imu}: {error}", file=sys.stderr)
        return 2
    stats = manifest["stats"]
    print(json.dumps({"name": manifest["name"], "lever_arm_flu_m": manifest["lever_arm_flu_m"],
                      "duration_s": stats["duration_s"], "doppler": stats["doppler_epoch_share"], "top_speed_mps": stats["top_speed_mps"],
                      "axes": stats["imu_axis_check"], "verification": stats["verification"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
