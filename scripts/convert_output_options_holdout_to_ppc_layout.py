#!/usr/bin/env python3
"""Convert the drives of docs/output_options_holdout_v2.md to the PPC run layout.

UrbanV2X (Hong Kong Science Park), UrbanNav-HK-Tunnel-1 and the Melbourne multi-sensor dataset. The raw files are
read as data only. `--raw-root` holds the download as `uv2x/<sequence>/`, `satref/`, `unav/tunnel/`, `x/tunnel/`
(its GNSS archive), `x/<trip>/` (`ins_gnss.zip`) and `base/` (stations and navigation of `gnss_products.zip`).

Output: <output-root>/<drive>@<receiver>/{rover.obs,base.obs,base.nav,imu.csv,reference.csv} and a manifest beside it.
"""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from convert_great_to_ppc_layout import enu_axes  # noqa: E402
from convert_smartpnt_pos_to_ppc_layout import ecef_to_geodetic, geodetic_to_ecef  # noqa: E402
from convert_urbannav_hk_to_ppc_layout import (  # noqa: E402
    REFERENCE_HEADER, assemble_base, epoch_flag, epoch_time, merge_navigation, parse_obs_header, read_text_file)
from convert_urbannav_to_ppc_layout import PPC_IMU_HEADER, pin  # noqa: E402

CONTRACT = "docs/output_options_holdout_v2.md"
GPS_MINUS_UNIX = -315964800 + 18  # leap seconds from 2017 on
WEEK = 604800
MAX_TRUTH_GAP_S = 1.1
MAX_IMU_GAP_S = 0.2
MIN_LAG_S = 0.02
COURSE_MIN_MPS = 1.0

# IMU to antenna and point of the truth to antenna; forward, left, up (m)
UV2X = {  # published as antenna to IMU / SPAN in right, forward, up
    "hkstp_s_01": (2374, ((0.717, 0.294, -0.189), (0.723, 0.273, -0.057))),
    "hkstp_l_01": (2374, ((0.717, 0.294, -0.189), (0.723, 0.273, -0.057))),
    "hkstp_s_02": (2431, ((0.722, -0.276, -0.156), (0.718, -0.301, -0.024))),
}
TUNNEL = {  # the SPAN is 0.14 m above the IMU
    "novatel": ("20210518.tunnel.cht.novatel.flexpak6.obs", (-0.56, 0.0, -0.07)),
    "f9p": ("20210518.tunnel.cht.ublox.f9p.obs", (0.86, 0.0, -0.31)),
}
MELBOURNE_LEVER = {"ublox": (0.2547, -0.433, -0.003), "leica": (0.31, 0.44, 0.027)}  # /tf_static, sensor x left, y forward, z down
# Computer clock less GPS time (as UTC), from the Doppler velocity of the rover against the velocity of the truth
MELBOURNE_CLOCK_S = {"20241020_1": -47.372, "20241020_2": -29.600, "20241021_1": -49.740, "20241114_1": -6.360,
                     "20241114_2": -6.344, "20241114_3": -6.338, "20241114_4": -6.343}


def load(path, **options):
    return np.genfromtxt(path, delimiter=",", **options)


def gps_seconds(unix):
    return unix + GPS_MINUS_UNIX


def truth_dict(t, lat, lon, height, roll, pitch, heading, enu, quality):
    return dict(t=t, lat=lat, lon=lon, height=height, roll=roll, pitch=pitch, heading=np.degrees(np.unwrap(np.radians(heading))),
                enu=enu, q=quality)


def uv2x(raw, name):
    week, (lever, point) = UV2X[name]
    folder = raw/"uv2x"/name
    with (folder/"reference_original.csv").open(encoding="utf-8") as stream:
        table = list(csv.reader(stream))
    names, data = table[0], np.array([[float(v) for v in r] for r in table[1:]])
    column = lambda key: data[:, names.index(key)]  # noqa: E731
    if "GPSTime" in names:
        t = week*WEEK + column("GPSTime")
        keys = ("Latitude", "Longitude", "H-Ell", "Roll", "Pitch", "Heading", "VEast", "VNorth", "VUp", "Q")
        obs, hours = folder/"gnss"/"observations.obs", ["20251890700", "20251890800"]
        nav = sorted((raw/"satref").glob("HKST00HKG_R_20251890000_01D_?N.rnx.gz"))
    else:
        t = gps_seconds(column("timestamp_unix_utc"))
        keys = ("latitude_deg", "longitude_deg", "ellipsoid_height_m", "roll_deg", "pitch_deg", "heading_deg", "velocity_east_mps",
                "velocity_north_mps", "velocity_up_mps", "quality")
        obs, hours, nav = folder/"gnss"/"f9p"/"observations.obs", ["20262250800"], [folder/"gnss"/"f9p"/"broadcast.nav"]
    v = [column(k) for k in keys]
    imu = load(folder/"imu.csv", skip_header=1)
    base = [p for h in hours for p in (raw/"satref").glob(f"HKST00HKG_R_{h}_01H_01S_MO.crx.gz")]
    return dict(truth=truth_dict(t, *v[:6], np.column_stack(v[6:9]), v[9]), week=week, imu_t=gps_seconds(imu[:, 0]*1e-6),
                acc=rfu_to_flu(imu[:, 4:7]), gyro=rfu_to_flu(imu[:, 1:4]), rovers={"f9p": (obs, lever, point)}, bases=[base], nav=nav)


def rfu_to_flu(v):
    return np.column_stack([v[:, 1], -v[:, 0], v[:, 2]])


def tunnel(raw):
    rows = [line.split() for line in (raw/"unav"/"tunnel"/"gt.txt").read_text().splitlines()[2:]]
    data = np.array([[float(v) for v in r] for r in rows if len(r) == 20])
    dms = lambda a: a[:, 0] + a[:, 1]/60 + a[:, 2]/3600  # noqa: E731
    lat, lon, height = dms(data[:, 3:6]), dms(data[:, 6:9]), data[:, 9]
    t = data[:, 1]*WEEK + data[:, 2]
    imu = load(raw/"unav"/"tunnel"/"imu.csv", skip_header=1, usecols=(2, 17, 18, 19, 29, 30, 31))
    rovers = {k: (raw/"x"/"tunnel"/name, lever, (lever[0], lever[1], lever[2] - 0.14)) for k, (name, lever) in TUNNEL.items()}
    truth = truth_dict(t, lat, lon, height, data[:, 16], data[:, 17], data[:, 18], None, data[:, 19])
    truth["enu"] = np.array([body_to_enu(truth, i) @ (data[i, 11], -data[i, 10], data[i, 12]) for i in range(len(t))])
    return dict(truth=truth, week=2158, imu_t=gps_seconds(imu[:, 0]*1e-9), acc=rfu_to_flu(imu[:, 4:7]),
                gyro=rfu_to_flu(imu[:, 1:4]), rovers=rovers, bases=[list((raw/"satref").glob("HKSC00HKG_R_20211380700*.crx.gz"))],
                nav=sorted((raw/"satref").glob("HKSC00HKG_R_20211380000_01D_?N.rnx.gz")))


def melbourne(raw, trip):
    folder, clock = raw/"x"/trip, MELBOURNE_CLOCK_S[trip]
    fix = load(folder/"vectornav_navsatfix.csv")
    fix = fix[np.isfinite(fix).all(axis=1)]
    t, lat, lon, height = gps_seconds(fix[:, 0] - clock), fix[:, 3], fix[:, 4], fix[:, 5]
    xyz = np.array(geodetic_to_ecef_all(lat, lon, height))
    has_attitude = (folder/"vectornav_pose.csv").exists()
    h = 0.1 if has_attitude else 0.5  # wider for the course, against the noise of the positions
    difference = np.column_stack([(np.interp(t + h, t, a) - np.interp(t - h, t, a))/(2*h) for a in xyz])
    enu = difference @ np.array(enu_axes(lat[0], lon[0])).T
    if has_attitude:
        pose = load(folder/"vectornav_pose.csv", skip_header=1)
        pose = pose[np.isfinite(pose).all(axis=1)]
        x, y, z, w = pose[:, 4:8].T
        angles = (np.degrees(np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))), -np.degrees(np.arcsin(2*(w*y - z*x))),
                  90.0 - np.degrees(np.unwrap(np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))))
        roll, pitch, heading = (np.interp(t, gps_seconds(pose[:, 0] - clock), a) for a in angles)
    else:  # no attitude: the course, held where the car is slow; roll and pitch zero
        moving = np.hypot(enu[:, 0], enu[:, 1]) > COURSE_MIN_MPS
        course = np.degrees(np.unwrap(np.arctan2(enu[moving, 0], enu[moving, 1])))
        index = np.maximum(np.searchsorted(t[moving], t, side="right") - 1, 0)
        roll, pitch, heading = np.zeros(len(t)), np.zeros(len(t)), course[index]
    imu = load(folder/"vectornav_imu_uncompensated.csv")
    imu = imu[np.isfinite(imu).all(axis=1)]
    axes = lambda v: np.column_stack([v[:, 1], v[:, 0], -v[:, 2]])  # noqa: E731
    rovers = {"ublox": (folder/"ublox_raw.rnx", MELBOURNE_LEVER["ublox"], MELBOURNE_LEVER["ublox"])}
    for path in folder.glob("*_new.24o"):
        rovers["leica"] = (path, MELBOURNE_LEVER["leica"], MELBOURNE_LEVER["leica"])
    day = {"20241020": "2024294", "20241021": "2024295", "20241114": "2024319"}[trip[:8]]
    stations = [[p] for p in sorted((raw/"base").iterdir()) if p.suffix != ".zip" and not p.name.startswith("BRD")]
    return dict(truth=truth_dict(t, lat, lon, height, roll, pitch, heading, enu, np.zeros(len(t))), week=int(t[0]//WEEK),
                imu_t=gps_seconds(imu[:, 0] - clock), acc=axes(imu[:, 1:4]), gyro=axes(imu[:, 4:7]), rovers=rovers, course=not has_attitude,
                bases=stations, nav=[raw/"base"/f"BRDC00IGS_R_{day}0000_01D_MN.rnx"])


def geodetic_to_ecef_all(lat, lon, height):
    return np.array([geodetic_to_ecef(*p) for p in zip(lat, lon, height)]).T


def body_to_enu(truth, i):
    """Rotation from forward, left, up to east, north, up; roll right-down, pitch up, heading clockwise."""
    r, p, h = (math.radians(truth[k][i]) for k in ("roll", "pitch", "heading"))
    cr, sr, cp, sp, ch, sh = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(h), math.sin(h)
    ned = np.array([[ch*cp, ch*sp*sr - sh*cr, ch*sp*cr + sh*sr], [sh*cp, sh*sp*sr + ch*cr, sh*sp*cr - ch*sr], [-sp, cp*sr, cp*cr]])
    return np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]) @ ned @ np.diag([1, -1, -1])


def imu_lag(drive):
    """(seconds to add to the IMU time, correlation as recorded, at the best lag) of the turn rate against the truth."""
    truth = drive["truth"]
    t = np.arange(truth["t"][0] + 2, truth["t"][-1] - 2, 0.1)
    if np.median(np.diff(truth["t"])) > 0.5:  # truth at 1 Hz
        t = (truth["t"][1:] + truth["t"][:-1])/2
        t = t[2:-2]
    # A course is noisier than a heading and is not one: compared over 1 s, and never used to move the IMU.
    width = max(1.0 if drive.get("course") else 0.2, float(np.median(np.diff(truth["t"]))))
    moving = np.interp(t, truth["t"], np.hypot(truth["enu"][:, 0], truth["enu"][:, 1])) > (5 if drive.get("course") else 2)
    turned = -(np.interp(t + width/2, truth["t"], truth["heading"]) - np.interp(t - width/2, truth["t"], truth["heading"]))[moving]
    order = np.argsort(drive["imu_t"], kind="stable")
    imu_t, gyro = drive["imu_t"][order], np.degrees(drive["gyro"][order, 2])
    angle = np.concatenate([[0], np.cumsum((gyro[1:] + gyro[:-1])/2*np.diff(imu_t))])
    lags = np.arange(-1.0, 1.0025, 0.005)
    score = [np.corrcoef(np.interp(t + lag + width/2, imu_t, angle)[moving] - np.interp(t + lag - width/2, imu_t, angle)[moving],
                         turned)[0, 1] for lag in lags]
    best = int(np.argmax(score))
    return -float(lags[best]), float(score[len(lags)//2]), float(score[best])


def fixed_header_line(line):
    """A label pushed beyond column 60 is moved back to it (u-blox files of the Melbourne dataset)."""
    label = b"SYS / # / OBS TYPES"
    at = line.find(label)
    return line if at <= 60 or line[60:at].strip() else line[:60] + label + b"\n"


def write_rover(src, dst, ok):
    lines, start, system, _ = parse_obs_header(b"".join(map(fixed_header_line, src.read_bytes().splitlines(keepends=True))))
    if system != "GPS":
        raise ValueError(f"{src}: time system {system!r}")
    kept, keeping, dropped = [], False, 0
    with dst.open("wb") as out:
        out.writelines(lines[:start])
        for line in lines[start:]:
            if line.startswith(b">"):
                keeping = False
                if epoch_flag(line) in (0, 1):
                    week, tow = epoch_time(line)
                    keeping = ok(week*WEEK + float(tow)) and (not kept or (week, tow) > kept[-1])
                if keeping:
                    kept.append((week, tow))
                else:
                    dropped += 1
            if keeping:
                out.write(line)
    return kept, dropped


def write_reference(truth, point, epochs, dst):
    with dst.open("w", encoding="utf-8", newline="") as out:
        out.write(",".join(REFERENCE_HEADER) + "\n")
        at = {k: np.interp(epochs, truth["t"], truth[k]) for k in ("lat", "lon", "height", "roll", "pitch", "heading")}
        enu = np.column_stack([np.interp(epochs, truth["t"], truth["enu"][:, k]) for k in range(3)])
        quality = truth["q"][np.minimum(np.searchsorted(truth["t"], epochs), len(truth["t"]) - 1)]
        for i, t in enumerate(epochs):
            shift = body_to_enu(at, i) @ np.array(point) @ np.array(enu_axes(at["lat"][i], at["lon"][i]))
            xyz = np.array(geodetic_to_ecef(at["lat"][i], at["lon"][i], at["height"][i])) + shift
            lat, lon, height = ecef_to_geodetic(*xyz)
            out.write(",".join([f"{t % WEEK:.3f}", str(int(t//WEEK)), f"{lat:.10f}", f"{lon:.10f}", f"{height:.4f}",
                                *(f"{v:.4f}" for v in xyz), f"{at['roll'][i]:.6f}", f"{at['pitch'][i]:.6f}",
                                f"{(at['heading'][i] + 180) % 360 - 180:.6f}", *(f"{v:.6f}" for v in enu[i]),
                                str(int(quality[i]))]) + "\n")


def write_imu(drive, t, week, span, dst):
    """Linear interpolation on the 100 Hz grid; no sample inside a gap."""
    order = np.argsort(t, kind="stable")
    t, values = t[order], np.column_stack([drive["acc"], np.degrees(drive["gyro"])])[order]
    grid = np.arange(math.ceil(max(span[0], t[0])*100), math.floor(min(span[1], t[-1])*100) + 1)
    at = grid/100.0
    after = np.clip(np.searchsorted(t, at), 1, len(t) - 1)
    good = t[after] - t[after - 1] <= MAX_IMU_GAP_S
    rows = np.column_stack([np.interp(at, t, values[:, k]) for k in range(6)])
    with dst.open("w", encoding="utf-8", newline="") as out:
        out.write(PPC_IMU_HEADER)
        for cs, row in zip(grid[good], rows[good]):
            cs = int(cs) - week*WEEK*100
            out.write(f"{cs//100}.{cs % 100:02d}, {week}, " + ", ".join(f"{v:11.8f}" for v in row) + "\n")
    return dict(samples=int(good.sum()), grid_points_in_gaps=int((~good).sum()), mean_acc=[round(float(v), 3) for v in rows[:, :3].mean(0)])


def covering_station(groups, truth):
    """The nearest station whose files reach over the truth; (paths, median distance in km, interval in s)."""
    middle = np.median(geodetic_to_ecef_all(truth["lat"], truth["lon"], truth["height"]), axis=1)
    found = []
    for paths in groups:
        times, approx = [], None
        for path in paths:
            marks = []
            with (path.open("rb") if path.suffix != ".gz" else io.BytesIO(read_text_file(path))) as stream:
                for line in stream:
                    if line.startswith(b"> 2"):
                        marks.append(line)
                    elif line[60:].strip() == b"APPROX POSITION XYZ":
                        approx = [float(v) for v in line[:60].split()]
            times += [w*WEEK + float(s) for w, s in map(epoch_time, marks)]
        times = np.array(times)
        if times[0] <= truth["t"][0] + 60 and times[-1] >= truth["t"][-1] - 60:
            found.append((float(np.linalg.norm(np.array(approx) - middle))/1000, float(np.median(np.diff(times))), paths))
    if not found:
        raise ValueError("no station covers the drive")
    distance, interval, paths = min(found, key=lambda f: f[0])
    return paths, distance, interval


def convert(run, drive, output_root):
    truth, week = drive["truth"], drive["week"]
    add, recorded, best = imu_lag(drive)
    move = add if abs(add) > MIN_LAG_S and not drive.get("course") else 0.0
    imu_t = drive["imu_t"] + move
    bases, distance, interval = covering_station(drive["bases"], truth)
    speed = np.hypot(truth["enu"][:, 0], truth["enu"][:, 1])
    manifests = []
    for receiver, (rover, lever, point) in drive["rovers"].items():
        name = f"{run}@{receiver}"
        target = Path(output_root)/name
        target.mkdir(parents=True)

        def ok(t):
            i = np.searchsorted(truth["t"], t)
            exact = i < len(truth["t"]) and abs(truth["t"][i] - t) < 1e-6
            inside = 0 < i < len(truth["t"]) and truth["t"][i] - truth["t"][i - 1] <= MAX_TRUTH_GAP_S
            return (exact or inside) and imu_t[0] <= t <= imu_t[-1]

        kept, dropped = write_rover(rover, target/"rover.obs", ok)
        epochs = np.array([w*WEEK + float(s) for w, s in kept])
        write_reference(truth, point, epochs, target/"reference.csv")
        imu = write_imu(drive, imu_t, week, (truth["t"][0] - 30, truth["t"][-1] + 1), target/"imu.csv")
        base_stats, _ = assemble_base(bases, target/"base.obs", (math.floor(kept[0][1]) - 1, math.ceil(kept[-1][1]) + 1))
        if len(drive["nav"]) == 1:
            (target/"base.nav").write_bytes(drive["nav"][0].read_bytes())
        else:
            merge_navigation(drive["nav"], target/"base.nav")
        manifest = dict(
            schema="libgnsspp.output_options_holdout_conversion.v1", contract=CONTRACT, run=name, converter=pin(__file__),
            lever_arm_flu_m=lever, truth_to_antenna_flu_m=point, epochs=len(kept), epochs_dropped=dropped,
            length_s=float(epochs[-1] - epochs[0]), above_5mps_s=float(np.sum(np.diff(truth["t"])[speed[1:] > 5])),
            imu_time_added_s=move, imu_lag_s=add, yaw_correlation=[recorded, best], imu=imu,
            station=[p.name for p in bases], station_km=distance, station_interval_s=interval, base_epochs=base_stats["epochs_out"],
            outputs={n: pin(target/n) for n in ("rover.obs", "base.obs", "base.nav", "imu.csv", "reference.csv")})
        Path(f"{target}.manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        manifests.append(manifest)
    return manifests


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--run", required=True, help="a UrbanV2X sequence, 'tunnel' or a Melbourne trip")
    parser.add_argument("--raw-root", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.run in UV2X:
        name, drive = args.run, uv2x(args.raw_root, args.run)
    elif args.run == "tunnel":
        name, drive = "Tunnel1", tunnel(args.raw_root)
    else:
        attitude = (args.raw_root/"x"/args.run/"vectornav_pose.csv").exists()
        name, drive = ("MEL_" if attitude else "MELC_") + args.run, melbourne(args.raw_root, args.run)
    for m in convert(name, drive, args.output_root):
        print(m["run"], f"epochs {m['epochs']} (dropped {m['epochs_dropped']}) length {m['length_s']:.0f} s >5 m/s {m['above_5mps_s']:.0f} s "
              f"lag {m['imu_lag_s']:+.3f} added {m['imu_time_added_s']:+.3f} corr {m['yaw_correlation'][0]:.3f}/{m['yaw_correlation'][1]:.3f} "
              f"station {m['station'][0][:9]} {m['station_km']:.1f} km {m['station_interval_s']:.0f} s base epochs {m['base_epochs']} "
              f"imu {m['imu']} lever {m['lever_arm_flu_m']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
