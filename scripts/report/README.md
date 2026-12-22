# Driving-log diagnosis (proof of concept)

Given a driving log, find the places where a vehicle's own localizer is off by
more than 1 m and tell whether its GNSS input or the localizer is to blame. No
reference trajectory is needed; if there is one, it only checks the verdicts.

The commands below reproduce the sample on the public
[UrbanNav Tokyo](https://github.com/IPNL-POLYU/UrbanNavDataset) Shinjuku log.
"The localizer" is `example_localizer.py`, a textbook wheel + gyro + RTK filter
written for this sample, not a real product.

```bash
D=<Tokyo_Data>/Shinjuku; O=output/diagnosis; mkdir -p $O
IN="--rover $D/rover_ublox.obs --base $D/base_trimble.obs --nav $D/base.nav --no-kml
    --base-ecef -3961904.9530 3348993.7578 3698211.7553"

# 1. the vehicle's side: its GNSS receiver and its localizer
build/apps/gnss_solve $IN --preset low-cost --out $O/receiver.pos
python3 scripts/report/example_localizer.py --gnss $O/receiver.pos --imu $D/imu.csv --out $O/localizer.csv

# 2. our side: solve again, grade every epoch, bridge short gaps
build/apps/gnss_solve $IN --preset urban --max-fixed-carrier-track 0.3 --fixed-covariance \
    --rtk-reported-covariance spp-consistency --pos-uncertainty --out $O/track.pos
python3 scripts/report/log_diagnosis.py --pos $O/track.pos --rover-obs $D/rover_ublox.obs --out-dir $O
python3 scripts/report/bridge_track.py --graded $O/track_graded.csv --imu $D/imu.csv --out $O/track_bridged.csv

# 3. compare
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
three-page Japanese PDF (map data: `osm_map.py`). The video is built by
`scripts/promo/road_log/`.
