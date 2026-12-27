#!/usr/bin/env python3
"""Convert a drive of the GICI-LIB dataset (Shanghai, 2023) to the PPC run layout.

Implements the conversion rules of docs/heading_from_positions_holdout.md. Pure standard library; the raw files
are read as data only. The rover log of the Tersus receiver is NovAtel OEM binary (RANGE and RANGECMP are used);
the reference station and the ephemerides are RTCM 3 and go through `gnss_convert`.

Input: --raw-dir with gnss_rover.bin, gnss_reference.bin, gnss_ephemeris.bin, imu.bin, ground_truth.txt.
Output: <output-root>/<run>/{rover.obs,base.obs,base.nav,imu.csv,reference.csv} and <run>.manifest.json beside it.
"""
import argparse
import datetime
from fractions import Fraction
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parent))
from convert_great_to_ppc_layout import enu_axes  # noqa: E402
from convert_smartpnt_pos_to_ppc_layout import (  # noqa: E402
    MAX_PAIR_GAP_S, check_imu_axes, ecef_to_geodetic, geodetic_to_ecef, write_reference)
from convert_urbannav_hk_to_ppc_layout import assemble_base, filter_rover_obs, verify_converted  # noqa: E402
from convert_urbannav_to_ppc_layout import PPC_IMU_HEADER, pin  # noqa: E402

CLIGHT = 299792458.0
LEAP_SECONDS = 18  # GPS - UTC in 2023, as in the truth's header
GPS_EPOCH = datetime.datetime(1980, 1, 6)

# From the dataset's own tools. A is the frame of the truth, B the vehicle frame (right, forward, up) at the IMU.
T_AB_A = (-0.00509546, 0.320372, 0.0669864)        # nmea_pose_to_pose.cpp
ROT_AB_DEG = (179.928, -0.55273, -179.265)         # nmea_pose_to_pose.cpp, roll, pitch, yaw (ZYX)
ANTENNA_B = (0.354, -0.042, -0.029)                # nmea_pose_to_position.cpp
LEVER_ARM_FLU = [ANTENNA_B[1], -ANTENNA_B[0], ANTENNA_B[2]]

# (tracking-status system, signal type) -> RINEX letter, band and attribute, carrier (Hz); GLONASS: (base, step)
SIGNALS = {
    (0, 0): ("G", "1C", 1575.42e6), (0, 5): ("G", "2P", 1227.60e6), (0, 9): ("G", "2W", 1227.60e6),
    (0, 14): ("G", "5Q", 1176.45e6), (0, 16): ("G", "1L", 1575.42e6), (0, 17): ("G", "2S", 1227.60e6),
    (1, 0): ("R", "1C", (1602.0e6, 562500.0)), (1, 1): ("R", "2C", (1246.0e6, 437500.0)),
    (1, 5): ("R", "2P", (1246.0e6, 437500.0)),
    (3, 2): ("E", "1C", 1575.42e6), (3, 7): ("E", "6C", 1278.75e6), (3, 12): ("E", "5Q", 1176.45e6),
    (3, 17): ("E", "7Q", 1207.14e6), (3, 20): ("E", "8Q", 1191.795e6),
    (4, 0): ("C", "2I", 1561.098e6), (4, 1): ("C", "7I", 1207.14e6), (4, 2): ("C", "6I", 1268.52e6),
    (4, 4): ("C", "2I", 1561.098e6), (4, 5): ("C", "7I", 1207.14e6), (4, 6): ("C", "6I", 1268.52e6),
    (4, 7): ("C", "1P", 1575.42e6), (4, 9): ("C", "5P", 1176.45e6), (4, 11): ("C", "7D", 1207.14e6),
    (5, 0): ("J", "1C", 1575.42e6), (5, 14): ("J", "5Q", 1176.45e6), (5, 16): ("J", "1L", 1575.42e6),
    (5, 17): ("J", "2S", 1227.60e6),
}
PRN_OFFSET = {"R": 37, "J": 192}
MAX_PRN = {"G": 32, "R": 24, "E": 36, "C": 63, "J": 10}


def oem_messages(data):
    """(message id, week, tow in ms, body) of every NovAtel OEM4 binary log with a good CRC; plus counts."""
    counts = dict(messages=0, crc_errors=0, without_time=0)
    out, at = [], 0
    while True:
        at = data.find(b"\xaa\x44\x12", at)
        if at < 0 or at + 28 > len(data):
            return out, counts
        header = data[at + 3]
        length = struct.unpack_from("<H", data, at + 8)[0]
        end = at + header + length
        if header < 28 or end + 4 > len(data):
            at += 3
            continue
        # The CRC of the format is CRC-32 without the initial and final inversion.
        if zlib.crc32(data[at:end], 0xFFFFFFFF) ^ 0xFFFFFFFF != struct.unpack_from("<I", data, end)[0]:
            counts["crc_errors"] += 1
            at += 3
            continue
        week, tow_ms = struct.unpack_from("<HI", data, at + 14)
        counts["messages"] += 1
        if data[at + 13] == 20 or week == 0:
            counts["without_time"] += 1
        elif (data[at + 6] >> 4) & 3 == 0:
            out.append((struct.unpack_from("<H", data, at + 4)[0], week, tow_ms, data[at + header:end]))
        at = end + 4


def decode_observations(message, body):
    """(status, prn, frequency channel, range m, carrier cycles, Doppler Hz, C/N0, lock time s) of a RANGE or RANGECMP."""
    size = {43: 44, 140: 24}[message]
    count = struct.unpack_from("<I", body)[0]
    if len(body) < 4 + count*size:
        raise ValueError("observation log is shorter than its count")
    for at in range(4, 4 + count*size, size):
        if message == 43:
            prn, channel, psr, _, adr, _, doppler, snr, lock, status = struct.unpack_from("<HHdfdffffI", body, at)
            yield status, prn, channel - 7, psr, -adr, doppler, snr, lock
            continue
        status, word = struct.unpack_from("<II", body, at)
        doppler = ((word & 0xFFFFFFF) ^ 0x8000000) - 0x8000000
        psr = (int.from_bytes(body[at + 7:at + 12], "little") >> 4)/128.0
        adr = struct.unpack_from("<i", body, at + 12)[0]/256.0
        tail = struct.unpack_from("<I", body, at + 18)[0]
        yield (status, body[at + 17], None, psr, (adr,), doppler/256.0, ((tail >> 21) & 31) + 20.0, (tail & 0x1FFFFF)/32.0)


def carrier_hz(signal, channel):
    return signal[2] if isinstance(signal[2], float) else (None if channel is None else signal[2][0] + channel*signal[2][1])


def write_rover_obs(data, dst):
    """RINEX 3.04 of the rover log; Doppler, code or carrier is blank where the receiver reports no lock."""
    messages, stats = oem_messages(data)
    kinds = {}
    epochs, channels, lock_before = {}, {}, {}
    for message, week, tow_ms, body in messages:
        kinds[message] = kinds.get(message, 0) + 1
        if message not in (43, 140):
            continue
        epoch = epochs.setdefault((week, tow_ms), {})
        for status, prn, channel, psr, carrier, doppler, snr, lock in decode_observations(message, body):
            signal = SIGNALS.get(((status >> 16) & 7, (status >> 21) & 31))
            if signal is None:
                continue
            system, code = signal[:2]
            prn -= PRN_OFFSET.get(system, 0)
            if not 1 <= prn <= MAX_PRN[system]:
                continue
            parity_known, phase_lock, code_lock = (status >> 11) & 1, (status >> 10) & 1, (status >> 12) & 1
            sat = f"{system}{prn:02d}"
            if system == "R":
                if channel is not None:
                    channels[prn] = channel
                channel = channels.get(prn)
                if not parity_known:
                    continue
            if isinstance(carrier, tuple):  # RANGECMP: the count rolls over at 2^23 cycles
                hz = carrier_hz(signal, channel)
                if hz is None:
                    phase_lock = 0
                    carrier = 0.0
                else:
                    turns = (psr*hz/CLIGHT + carrier[0])/8388608.0
                    carrier = -carrier[0] + 8388608.0*math.floor(turns + (-0.5 if turns <= 0 else 0.5))
            now = week*604800.0 + tow_ms*1e-3
            before = lock_before.get((sat, code))
            slip = before is not None and lock - before[1] + 0.05 <= now - before[0]
            lock_before[sat, code] = (now, lock)
            epoch.setdefault(sat, {})[code] = (psr if code_lock else None, carrier if phase_lock else None,
                                               doppler if phase_lock else None, snr, int(slip) | (0 if parity_known else 2))
    epochs = {t: sats for t, sats in epochs.items() if sats}
    if not epochs:
        raise ValueError("no observation in the rover log")
    codes = {}
    for sats in epochs.values():
        for sat, obs in sats.items():
            codes.setdefault(sat[0], set()).update(obs)
    codes = {system: sorted(v) for system, v in sorted(codes.items(), key=lambda item: "GRECJ".index(item[0]))}
    line = lambda text, label: f"{text:<60}{label:<20}\n"  # noqa: E731
    first = GPS_EPOCH + datetime.timedelta(weeks=min(epochs)[0], milliseconds=min(epochs)[1])
    with Path(dst).open("w", encoding="ascii", newline="") as out:
        out.write(line(f"{'3.04':>9}{'':11}{'OBSERVATION DATA':<20}{'M: MIXED':<20}", "RINEX VERSION / TYPE"))
        out.write(line("GICI rover log", "MARKER NAME"))
        out.write(line("".join(f"{0.0:14.4f}" for _ in range(3)), "APPROX POSITION XYZ"))
        out.write(line("".join(f"{0.0:14.4f}" for _ in range(3)), "ANTENNA: DELTA H/E/N"))
        for system, names in codes.items():
            types = [kind + name for name in names for kind in "CLDS"]
            for i in range(0, len(types), 13):
                start = f"{system}  {len(types):3d}" if i == 0 else " "*6
                out.write(line(start + "".join(f" {t}" for t in types[i:i + 13]), "SYS / # / OBS TYPES"))
        out.write(line(f"{first.year:6d}{first.month:6d}{first.day:6d}{first.hour:6d}{first.minute:6d}"
                       f"{first.second + first.microsecond*1e-6:13.7f}     GPS", "TIME OF FIRST OBS"))
        slots = sorted(channels.items())
        for i in range(0, len(slots), 8):
            start = f"{len(slots):3d} " if i == 0 else " "*4
            out.write(line(start + "".join(f"R{p:02d} {k:2d} " for p, k in slots[i:i + 8]), "GLONASS SLOT / FRQ #"))
        out.write(line("", "END OF HEADER"))
        for week, tow_ms in sorted(epochs):
            sats = epochs[week, tow_ms]
            t = GPS_EPOCH + datetime.timedelta(weeks=week, milliseconds=tow_ms)
            out.write(f"> {t.year:4d} {t.month:02d} {t.day:02d} {t.hour:02d} {t.minute:02d}"
                      f"{t.second + t.microsecond*1e-6:11.7f}  0{len(sats):3d}\n")
            for sat in sorted(sats, key=lambda s: ("GRECJ".index(s[0]), s)):
                fields = [sat]
                for name in codes[sat[0]]:
                    psr, carrier, doppler, snr, lli = sats[sat].get(name, (None,)*5)
                    for value, flag in ((psr, " "), (carrier, str(lli) if lli else " "), (doppler, " "), (snr, " ")):
                        fields.append(" "*16 if value is None else f"{value:14.3f}{flag} ")
                out.write("".join(fields).rstrip() + "\n")
    stats.update(logs_by_id=dict(sorted(kinds.items())), epochs=len(epochs), obs_types=codes)
    return stats, min(epochs)[0]


def matrix(rows):
    return [list(r) for r in rows]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotation(axis, angle_deg):
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    return matrix({"x": ((1, 0, 0), (0, c, -s), (0, s, c)), "y": ((c, 0, s), (0, 1, 0), (-s, 0, c)),
                   "z": ((c, -s, 0), (s, c, 0), (0, 0, 1))}[axis])


R_AB = multiply(multiply(rotation("z", ROT_AB_DEG[2]), rotation("y", ROT_AB_DEG[1])), rotation("x", ROT_AB_DEG[0]))


def parse_truth(path):
    """Rows of the Inertial Explorer export (week, tow, -, lon, lat, height, heading, pitch, roll, ...), as
    ie_to_nmea.cpp reads them, moved to the antenna and to the vehicle axes. The velocity is the difference of
    the neighbouring positions."""
    rows = []
    for text in Path(path).read_text(encoding="latin-1").splitlines():
        f = text.split()
        if not f or not f[0].isdigit() or int(f[0]) == 0 or len(f) < 9:
            continue
        lon, lat, height, heading, pitch, roll = map(float, f[3:9])
        # Body axes right, forward, up; heading clockwise from north.
        r_wa = multiply(multiply(rotation("z", -heading), rotation("x", pitch)), rotation("y", roll))
        r_wb = multiply(r_wa, R_AB)
        shift = [sum(r_wa[i][k]*T_AB_A[k] + r_wb[i][k]*ANTENNA_B[k] for k in range(3)) for i in range(3)]
        axes = enu_axes(lat, lon)
        xyz = [v + sum(shift[k]*axes[k][i] for k in range(3)) for i, v in enumerate(geodetic_to_ecef(lat, lon, height))]
        tow = Fraction(f[1])
        if rows and tow <= rows[-1]["tow"]:
            raise ValueError(f"{path}: truth time is not strictly increasing at {float(tow)}")
        lat, lon, height = ecef_to_geodetic(*xyz)
        rows.append(dict(week=int(f[0]), tow=tow, lat=f"{lat:.10f}", lon=f"{lon:.10f}", height=f"{height:.4f}", xyz=xyz,
                         ecef=[f"{v:.4f}" for v in xyz], axes=axes, q="0",
                         heading=f"{math.degrees(math.atan2(r_wb[0][1], r_wb[1][1])) % 360.0:.6f}",
                         pitch=f"{math.degrees(math.asin(max(-1.0, min(1.0, r_wb[2][1])))):.6f}",
                         roll=f"{math.degrees(math.atan2(-r_wb[2][0], r_wb[2][2])):.6f}"))
    if len(rows) < 2 or len({r["week"] for r in rows}) != 1:
        raise ValueError(f"{path}: no rows, or a GPS week boundary")
    for i, row in enumerate(rows):
        a, b = rows[max(i - 1, 0)], rows[min(i + 1, len(rows) - 1)]
        dt = float(b["tow"] - a["tow"])
        row["vel_enu"] = [sum((b["xyz"][k] - a["xyz"][k])*axis[k] for k in range(3))/dt for axis in row["axes"]]
    return rows


def imu_samples(data):
    """(Unix seconds, nanoseconds, acceleration m/s^2, turn rate rad/s) of the 27-byte packets of imu.bin, in sensor axes."""
    acc_scale, gyro_scale = 9.8*24/2**20, 4000/math.degrees(1.0)/2**20
    signed = lambda v: (v ^ 0x80000) - 0x80000  # noqa: E731
    out, at, bad = [], 0, 0
    while True:
        at = data.find(b"\xfe\xcb", at)
        if at < 0 or at + 27 > len(data):
            return out, bad
        check = 0
        for byte in data[at:at + 26]:
            check ^= byte
        if check != data[at + 26]:
            bad += 1
            at += 1
            continue
        seconds, nanoseconds = struct.unpack_from(">II", data, at + 3)
        bits = int.from_bytes(data[at + 11:at + 26], "big")
        raw = [signed((bits >> (100 - 20*i)) & 0xFFFFF) for i in range(6)]
        out.append((seconds, nanoseconds, [v*acc_scale for v in raw[:3]], [v*gyro_scale for v in raw[3:]]))
        at += 27


def convert_imu(data, dst, week, span):
    """Sensor axes (up, right, forward) to FLU, deg/s, linearly interpolated on the 100 Hz grid within `span`."""
    samples, bad = imu_samples(data)
    stats = dict(raw_samples=len(samples), bad_packets=bad, grid_samples=0, gaps=0, non_increasing_dropped=0)
    unix_gps = 315964800 - LEAP_SECONDS + week*604800  # the packets carry UTC, counted from 1970
    grid, sums, previous = set(), {}, None
    with Path(dst).open("w", encoding="utf-8", newline="") as out:
        out.write(PPC_IMU_HEADER)
        for seconds, nanoseconds, acc, gyro in samples:
            t = seconds - unix_gps + nanoseconds*1e-9
            if previous is not None and t <= previous[0]:
                stats["non_increasing_dropped"] += 1
                continue
            gyro = [math.degrees(v) for v in gyro]
            current = (t, (acc[2], -acc[1], acc[0], gyro[2], -gyro[1], gyro[0]))
            if previous is None or t - previous[0] > MAX_PAIR_GAP_S:
                stats["gaps"] += previous is not None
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
                total = sums.setdefault((cs + 50)//100, [0.0]*7)
                for i, v in enumerate([*row, 1.0]):
                    total[i] += v
                stats["grid_samples"] += 1
            previous = current
    if not grid:
        raise ValueError("no IMU sample in the span of the truth")
    return stats, grid, {s: [v/a[6] for v in a[:6]] for s, a in sums.items() if a[6] >= 90}


def convert(run, raw, output_root, gnss_convert):
    target = Path(output_root)/run
    if target.exists():
        raise ValueError(f"output already exists: {target}")
    target.mkdir(parents=True)
    stats, scratch = {}, target/"scratch"
    scratch.mkdir()
    truth = parse_truth(raw/"ground_truth.txt")
    stats["rover_log"], week = write_rover_obs((raw/"gnss_rover.bin").read_bytes(), scratch/"rover.obs")
    if week != truth[0]["week"]:
        raise ValueError("rover and truth are not in the same week")
    stats["imu.csv"], grid, means = convert_imu((raw/"imu.bin").read_bytes(), target/"imu.csv", week,
                                                (float(truth[0]["tow"]) - 30.0, float(truth[-1]["tow"]) + 1.0))
    times = {row["tow"] for row in truth}
    keep = {t for t in times if (t*100).denominator == 1 and int(t*100) in grid}
    stats["rover.obs"], kept = filter_rover_obs(scratch/"rover.obs", target/"rover.obs", keep, times)
    if not kept:
        raise ValueError("no rover epoch has both a truth row and an IMU sample")
    for name, option, output in (("gnss_reference.bin", "--obs-out", scratch/"base.obs"),
                                 ("gnss_ephemeris.bin", "--nav-out", target/"base.nav")):
        subprocess.run([gnss_convert, "--input", raw/name, "--format", "rtcm", "--gps-week", str(week), "--quiet", option,
                        output], check=True, stdout=subprocess.DEVNULL)
    stats["base.obs"], _ = assemble_base([scratch/"base.obs"], target/"base.obs", (kept[0], kept[-1]))
    stats["reference.csv"] = write_reference(truth, set(kept), target/"reference.csv")
    stats["imu_axis_check"] = check_imu_axes(means, truth, set(kept))
    stats["verification"] = verify_converted(target)
    for path in scratch.iterdir():
        path.unlink()
    scratch.rmdir()
    names = ("gnss_rover.bin", "gnss_reference.bin", "gnss_ephemeris.bin", "imu.bin", "ground_truth.txt")
    manifest = dict(schema="libgnsspp.gici_ppc_conversion.v1", contract="docs/heading_from_positions_holdout.md", run=run,
                    converter=pin(__file__), raw_inputs={name: pin(raw/name) for name in names},
                    outputs={name: pin(target/name) for name in ("rover.obs", "base.obs", "base.nav", "imu.csv",
                                                                 "reference.csv")},
                    lever_arm_flu_m=LEVER_ARM_FLU, stats=stats)
    Path(f"{target}.manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--run", required=True, help="name of the output directory, e.g. GICI_1.1")
    parser.add_argument("--raw-dir", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--gnss-convert", default="build/apps/gnss_convert")
    args = parser.parse_args(argv)
    try:
        manifest = convert(args.run, args.raw_dir, args.output_root, args.gnss_convert)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"convert_gici_imu_to_ppc_layout: {args.run}: {error}", file=sys.stderr)
        return 2
    print(json.dumps({k: manifest[k] for k in ("run", "lever_arm_flu_m", "stats")}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
