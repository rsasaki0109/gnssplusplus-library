#!/usr/bin/env python3
"""Convert the vehicle sample data of GREAT-MSF (Wuhan University) to the PPC run layout.

Implements the data section of docs/heading_hold_holdout.md. Pure standard library; the raw files are read
as data only. Input: --raw-root, holding the unpacked archives (MSF_20201027/, ...). Output:
<output-root>/<run>/{rover.obs,base.obs,base.nav,imu.csv,reference.csv} and <run>.manifest.json beside it.
"""
import argparse
from fractions import Fraction
import json
import math
from pathlib import Path
import shutil
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from convert_smartpnt_pos_to_ppc_layout import (  # noqa: E402  shared helpers, unchanged
    MAX_PAIR_GAP_S, base_phase_centre, check_imu_axes, ecef_to_geodetic, rewrite_base_position, write_reference)
from convert_urbannav_hk_to_ppc_layout import assemble_base, filter_rover_obs, verify_converted  # noqa: E402
from convert_urbannav_to_ppc_layout import PPC_IMU_HEADER, pin  # noqa: E402

BRDC = "BRDM00DLR_S_{}0000_01D_MN.rnx"


def _run(folder, rover, base, nav, imu, truth, truth_at_antenna, base_xyz, lever_rfu, base_height=0.0):
    root = f"{folder}/{folder}/"
    return dict(rover=root + rover, base=[root + b for b in base], nav=root + nav, imu=root + imu, truth=root + truth,
                truth_at_antenna=truth_at_antenna, base_xyz=base_xyz, lever_rfu=lever_rfu, base_height=base_height)


# Base coordinates and IMU-to-antenna lever arms (right, forward, up) are those of each session's own XML. All use
# axis order "garfu": gyro (deg/s) then accelerometer (m/s^2), each right, forward, up. base_height is the antenna
# height of the RINEX header, for the one session whose coordinates are the marker's. The 02:45 base file of
# 2020-10-27 has other observation types than the first and lies after both segments.
def _campus(segment):
    return _run("MSF_20201027", "GNSS/Rover/campus-day.20O",
                [f"GNSS/Base/WUH200CHN_R_2020301{t}_15M_01S_MO.crx.20O" for t in ("0130", "0145", "0200", "0215", "0230")],
                "GNSS/Product/" + BRDC.format(2020301), f"IMU/campus-{segment}-MEMS.txt",
                f"groundtruth/campus{segment}-groundtruth.txt", False,
                (-2267750.14853585, 5009154.50747098, 3221294.38263863), (-0.05, -0.41, 0.15), base_height=0.1206)


RUNS = {
    "MSF_20201027_campus01": _campus("01"),
    "MSF_20201027_campus02": _campus("02"),
    "MSF_20201029": _run("MSF_20201029", "GNSS/Rover/SEPT3030.20O", ["GNSS/Base/R2933030.20o"],
                         "GNSS/Product/" + BRDC.format(2020303), "IMU/ADIS.txt", "groundtruth/urban-groundtruth.txt",
                         False, (-2267776.01115, 5009357.43174, 3220982.10379), (0.01, -0.273, 0.009)),
    "MSF_20211012": _run("MSF_20211012", "GNSS/SEPT2850.21O", ["GNSS/WUDA2850.21o"], "GNSS/" + BRDC.format(2021285),
                         "IMU/smallimu_out.txt", "groundtruth/groundtruth_211012.txt", False,
                         (-2267761.14195, 5009370.8278, 3220970.5521), (0.01, -0.273, 0.09)),
    "MSF_20211013": _run("MSF_20211013", "GNSS/SEPT2860.21O", ["GNSS/R2932860.21o"], "GNSS/brdm2860.21p",
                         "IMU/smallimu_out_2.txt", "groundtruth/groundtruth_211013_GNSS.txt", True,
                         (-2267776.6563, 5009356.8058, 3220981.5585), (0.01, -0.273, 0.09)),
}


def rfu_to_enu(vector, heading_deg, pitch_deg, roll_deg):
    """Body right/forward/up to ENU: roll about forward, pitch about right, then heading clockwise from north."""
    r, f, u = vector
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    ch, sh = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    r, u = r*cr + u*sr, -r*sr + u*cr
    f, u = f*cp - u*sp, f*sp + u*cp
    return r*ch + f*sh, -r*sh + f*ch, u


def enu_axes(lat_deg, lon_deg):
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    return ((-math.sin(lo), math.cos(lo), 0.0),
            (-math.sin(la)*math.cos(lo), -math.sin(la)*math.sin(lo), math.cos(la)),
            (math.cos(la)*math.cos(lo), math.cos(la)*math.sin(lo), math.sin(la)))


def parse_truth(path, lever_rfu=None):
    """Rows of an Inertial Explorer export, located by the column names; moved by lever_rfu if given."""
    names, rows = None, []
    with Path(path).open("r", encoding="latin-1") as stream:
        for line in stream:
            tokens = line.replace("#", " ").split()
            if tokens[:1] == ["Week"]:
                names = tokens
                continue
            if tokens[:1] == ["Errors/warnings:"]:
                break  # trailer of the export
            if names is None or not tokens or tokens[0].startswith("("):
                continue
            # Latitude and longitude are three tokens (D M S) each under one name.
            expanded = [n for name in names for n in ([name]*3 if name in ("Latitude", "Longitude") else [name])]
            if len(tokens) < expanded.index("Roll") + 1:
                raise ValueError(f"{path}: short row {line!r}")
            at = lambda name: float(tokens[expanded.index(name)])  # noqa: E731
            xyz = [at("X-ECEF"), at("Y-ECEF"), at("Z-ECEF")]
            heading, pitch, roll = at("Heading"), at("Pitch"), at("Roll")
            lat, lon, _ = ecef_to_geodetic(*xyz)
            axes = enu_axes(lat, lon)
            if lever_rfu is not None:
                offset = rfu_to_enu(lever_rfu, heading, pitch, roll)
                xyz = [xyz[i] + sum(offset[k]*axes[k][i] for k in range(3)) for i in range(3)]
            lat, lon, height = ecef_to_geodetic(*xyz)
            velocity = (at("VX-ECEF"), at("VY-ECEF"), at("VZ-ECEF"))
            tow = Fraction(tokens[1])
            if rows and tow <= rows[-1]["tow"]:
                raise ValueError(f"{path}: truth time is not strictly increasing at {float(tow)}")
            rows.append(dict(week=int(float(tokens[0])), tow=tow, lat=f"{lat:.10f}", lon=f"{lon:.10f}",
                             height=f"{height:.4f}", ecef=[f"{v:.4f}" for v in xyz],
                             vel_enu=[sum(velocity[i]*axis[i] for i in range(3)) for axis in axes],
                             heading=f"{heading % 360.0:.6f}", pitch=f"{pitch:.6f}", roll=f"{roll:.6f}",
                             q=tokens[expanded.index("Q")]))
    if not rows or len({r["week"] for r in rows}) != 1:
        raise ValueError(f"{path}: no rows, or a GPS week boundary")
    return rows


def convert_imu(src, dst, week, span):
    """Garfu text to FLU on the 100 Hz grid, linearly interpolated, within `span`; no bridge over a gap."""
    stats = dict(raw_samples=0, grid_samples=0, gaps=0, non_increasing_dropped=0)
    grid, sums, previous = set(), {}, None
    with Path(src).open("r", encoding="latin-1") as stream, Path(dst).open("w", encoding="utf-8", newline="") as out:
        out.write(PPC_IMU_HEADER)
        for line in stream:
            tokens = line.split()
            if not tokens or tokens[0].startswith("#"):
                continue
            t, gr, gf, gu, ar, af, au = map(float, tokens[:7])
            if previous is not None and t <= previous[0]:
                stats["non_increasing_dropped"] += 1
                continue
            stats["raw_samples"] += 1
            current = (t, (af, -ar, au, gf, -gr, gu))
            if previous is None:
                first = math.ceil(t*100 - 1e-6)
            elif t - previous[0] > MAX_PAIR_GAP_S:
                stats["gaps"] += 1
                first = math.ceil(t*100 - 1e-6)
            else:
                first = math.floor(previous[0]*100 + 1e-6) + 1
            t0, v0 = previous or current
            for cs in range(first, math.floor(t*100 + 1e-6) + 1):
                if not span[0] <= cs/100 <= span[1]:
                    continue
                weight = 1.0 if t == t0 else min(1.0, max(0.0, (cs/100 - t0)/(t - t0)))
                row = [a + (b - a)*weight + 0.0 for a, b in zip(v0, current[1])]
                out.write(f"{cs//100}.{cs % 100:02d}, {week}, " + ", ".join(f"{v:11.8f}" for v in row) + "\n")
                grid.add(cs)
                acc = sums.setdefault((cs + 50)//100, [0.0]*7)
                for i, v in enumerate([*row, 1.0]):
                    acc[i] += v
                stats["grid_samples"] += 1
            previous = current
    if not grid:
        raise ValueError(f"{src}: no IMU samples in the span of the truth")
    return stats, grid, {s: [v/a[6] for v in a[:6]] for s, a in sums.items() if a[6] >= 90}


def convert(run, raw_root, output_root):
    spec, raw_root = RUNS[run], Path(raw_root)
    target = Path(output_root)/run
    if target.exists():
        raise ValueError(f"output already exists: {target}")
    truth = parse_truth(raw_root/spec["truth"], None if spec["truth_at_antenna"] else spec["lever_rfu"])
    week = truth[0]["week"]
    target.mkdir(parents=True)
    stats = {}
    stats["imu.csv"], grid, means = convert_imu(raw_root/spec["imu"], target/"imu.csv", week,
                                                (float(truth[0]["tow"]) - 30.0, float(truth[-1]["tow"]) + 1.0))
    times = {row["tow"] for row in truth}
    keep = {t for t in times if (t*100).denominator == 1 and int(t*100) in grid}
    stats["rover.obs"], kept = filter_rover_obs(raw_root/spec["rover"], target/"rover.obs", keep, times,
                                                drop_blank_lines_before_first_epoch=True, drop_non_increasing_epochs=True)
    if not kept or stats["rover.obs"]["week"] != week:
        raise ValueError("no rover epoch has both a truth row and an IMU sample")
    stats["base.obs"], _ = assemble_base([raw_root/b for b in spec["base"]], target/"base.obs", (kept[0], kept[-1]),
                                         allow_zero_approx_position=True)
    base_xyz = base_phase_centre(spec["base_xyz"], spec["base_height"])
    rewrite_base_position(target/"base.obs", base_xyz)
    stats["reference.csv"] = write_reference(truth, set(kept), target/"reference.csv")
    shutil.copyfile(raw_root/spec["nav"], target/"base.nav")
    stats["imu_axis_check"] = check_imu_axes(means, truth, set(kept))
    stats["verification"] = verify_converted(target)
    right, forward, up = spec["lever_rfu"]
    manifest = dict(
        schema="libgnsspp.great_ppc_conversion.v1", contract="docs/heading_hold_holdout.md", run=run, converter=pin(__file__),
        raw_inputs={key: pin(raw_root/spec[key]) for key in ("rover", "nav", "imu", "truth")}
        | {f"base{i}": pin(raw_root/b) for i, b in enumerate(spec["base"])},
        outputs={name: pin(target/name) for name in ("rover.obs", "base.obs", "base.nav", "imu.csv", "reference.csv")},
        lever_arm_flu_m=[forward, -right + 0.0, up], base_position_ecef=base_xyz,
        truth="Inertial Explorer export " + ("at the antenna" if spec["truth_at_antenna"]
                                             else "taken to be at the IMU and moved to the antenna by the lever arm"),
        stats=stats)
    Path(f"{target}.manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--run", choices=RUNS, required=True)
    parser.add_argument("--raw-root", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        manifest = convert(args.run, args.raw_root, args.output_root)
    except (ValueError, OSError) as error:
        print(f"convert_great_to_ppc_layout: {args.run}: {error}", file=sys.stderr)
        return 2
    print(json.dumps({k: manifest[k] for k in ("run", "lever_arm_flu_m", "stats")}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
