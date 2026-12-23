# Usable positions from a driving log (proof of concept)

Outdoor robots and vehicles log camera or LiDAR data together with a GNSS
position. In a city that position can be 20 m off without any sign of it in the
log, which is bad for training data, maps and evaluation. These scripts work on
the raw log after the drive, without a reference trajectory:

1. [solve the log again and mark the positions that can be used](#1-keep-only-the-usable-positions)
2. [find where the vehicle's own localizer is off, and why](#2-check-a-localizer)

They need the receiver's raw observations (RINEX), a base station, wheel speed
and a gyro. Indoor robots have no GNSS and are out of scope.

The commands reproduce the figures on the public
[UrbanNav Tokyo](https://github.com/IPNL-POLYU/UrbanNavDataset) Shinjuku log, a
car drive of 35 minutes with a u-blox receiver.

## 1. Keep only the usable positions

```bash
D=<Tokyo_Data>/Shinjuku; O=output/diagnosis; mkdir -p $O
IN="--rover $D/rover_ublox.obs --base $D/base_trimble.obs --nav $D/base.nav --no-kml
    --base-ecef -3961904.9530 3348993.7578 3698211.7553"

# solve again, grade every epoch, bridge short gaps
build/apps/gnss_solve $IN --preset urban --max-fixed-carrier-track 0.3 --fixed-covariance \
    --rtk-reported-covariance spp-consistency --pos-uncertainty --out $O/track.pos
python3 scripts/report/log_diagnosis.py --pos $O/track.pos --rover-obs $D/rover_ublox.obs --out-dir $O
python3 scripts/report/bridge_track.py --graded $O/track_graded.csv --imu $D/imu.csv --out $O/track_bridged.csv
```

`track_bridged.csv` has one row per epoch. Keep grades A (solved) and D (bridged
with wheel speed and gyro, estimated radius at most 1 m); drop B and C:

```bash
python3 - $O <<'EOF'
import csv, sys
rows = list(csv.DictReader(open(f"{sys.argv[1]}/track_bridged.csv")))
keep = [r for r in rows if r["grade"] in "AD"]
with open(f"{sys.argv[1]}/usable.csv", "w", newline="") as f:
    w = csv.DictWriter(f, rows[0].keys())
    w.writeheader()
    w.writerows(keep)
print(f"{len(keep)} of {len(rows)} epochs usable")
EOF
```

Join your sensor frames to `usable.csv` on GPS time (`gps_tow`) and leave out
frames without a row close by.

| Checked against the reference afterwards | |
|---|---|
| Usable epochs | 6,521 of 10,476 (62 %) |
| Usable epochs within 1 m | 99.0 % |
| Median / largest horizontal error of usable epochs | 0.10 m / 1.35 m |

The estimated radius is optimistic: meant to hold for 95 % of the bridged
epochs, it held for 76 %. Heading and height are not graded.

### On a robot

The first step also ran on a small wheeled robot (AgileX Scout-Mini, West
Kowloon, Hong Kong; one hour, 3 km) from
[FieldNav](https://github.com/Baoshan-Song/FieldNav), with 1 s data of the base
station HKSC from the Hong Kong Lands Department (CSDI Portal):

| Horizontal error against the reference | Median | Largest | Within 1 m |
|---|---|---|---|
| `gnss_spp`, no corrections | 5.0 m | 11.0 m | 0 % |
| `gnss_solve --preset low-cost` | 0.29 m | 2.0 m | 99 % |

These are the solutions as computed: grading and bridging were not run, and the
offset between antenna and reference point (about 0.2 m) is included. The site is
fairly open. Commands: `scripts/promo/road_log/prepare_robot.py`. Farm and
construction machines are untested.

## 2. Check a localizer

Compares a localizer with the usable positions, lists the places where it is off
by more than 1 m, and tells whether its GNSS input or the localizer is to blame.
"The localizer" here is `example_localizer.py`, a textbook wheel + gyro + RTK
filter written for this sample, not a real product.

```bash
# the vehicle's side: its GNSS receiver and its localizer
build/apps/gnss_solve $IN --preset low-cost --out $O/receiver.pos
python3 scripts/report/example_localizer.py --gnss $O/receiver.pos --imu $D/imu.csv --out $O/localizer.csv

# compare
python3 scripts/report/score_localizer.py --graded $O/track_bridged.csv --localizer $O/localizer.csv \
    --gnss-input $O/receiver.pos --imu $D/imu.csv --reference $D/reference.csv --out $O/score.json
```

Result: 14 deviations, 7 from GNSS, 4 from the localizer, 3 unclear.

| Check against the reference | |
|---|---|
| Epochs flagged as off by > 1 m that are | 1,304 of 1,314 (99.2 %) |
| Causes that match, where one was given | 11 of 11 |
| Real > 1 m epochs that were flagged | 1,304 of 3,659 (36 %) |

It cannot judge 38 % of the drive, and most of the missed epochs are there. This
is one log; the rates will differ elsewhere.

`render_localizer_report.py` and `print_pdf.mjs` turn the scores into a
three-page Japanese PDF (map data: `osm_map.py`). The demo video is built by
`scripts/promo/road_log/`.
