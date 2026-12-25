# Usable positions from a driving log (proof of concept)

Outdoor robots and vehicles log camera or LiDAR data together with a GNSS
position. In a city that position can be 20 m off without any sign of it in the
log, which is bad for training data, maps and evaluation. These scripts work on
the raw log after the drive, without a reference trajectory:

1. [solve the log again and mark the positions that can be used](#1-keep-only-the-usable-positions)
2. [find where the vehicle's own localizer is off, and why](#2-check-a-localizer)
3. [look for signs of jamming or false signals](#3-look-for-jamming-and-false-signals)

And before the drive, without a log:

4. [will RTK fix on this route, and if not, why and what helps](#4-before-the-drive-will-rtk-fix-on-this-route)

When a log has little FIX:

5. [change one thing at a time and see what gives more](#5-why-is-there-so-little-fix)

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
| Usable epochs | 5,307 of 10,476 (51 %) |
| Usable epochs within 1 m | 100 % |
| Median / largest horizontal error of usable epochs | 0.08 m / 0.76 m |

The estimated 95 % radius holds for 96 % of the bridged epochs. Heading and height
are not graded.

### On a robot

The same step on a small wheeled robot (AgileX Scout-Mini, West Kowloon, Hong
Kong; 62 minutes, 3 km, 1 Hz GNSS) from
[FieldNav](https://github.com/Baoshan-Song/FieldNav), with 1 s data of the base
station HKSC from the Hong Kong Lands Department (CSDI Portal):

```bash
F=<FieldNav>; O=output/robot; mkdir -p $O
ROVER=$F/gnss/rover/BFN15430184_2024-11-04_12-04-19.24O
NAV=$F/gnss/ephemeris/BRDM00DLR_S_20243090000_01D_MN.rnx
build/apps/gnss_solve --rover $ROVER --base <hksc_1s.obs> --nav $NAV --no-kml --preset urban \
    --max-fixed-carrier-track 0.3 --fixed-covariance --rtk-reported-covariance spp-consistency \
    --pos-uncertainty --max-consec-nonfix-reset 60 --out $O/track.pos
python3 scripts/report/fieldnav_imu.py --imu-odometer $F/imu_odometer/imu_odometer_GNSSpos.txt \
    --pos $O/track.pos --out $O/imu.csv
python3 scripts/report/log_diagnosis.py --pos $O/track.pos --rover-obs $ROVER --out-dir $O
python3 scripts/report/bridge_track.py --graded $O/track_graded.csv --imu $O/imu.csv --out $O/track_bridged.csv
```

| Checked against the reference afterwards | Epochs | Median | Largest | Within 1 m |
|---|---|---|---|---|
| `gnss_spp`, no corrections | 3,730 | 5.0 m | 11.0 m | 0 % |
| Usable epochs (A and D) | 3,197 of 3,730 (86 %) | 0.05 m | 0.54 m | 100 % |

Errors are at the antenna: the head of the reference file puts it 0.13 m ahead and
0.17 m to the left of the reference point. Without that, the median reads 0.2 m.

- The uncorrected median is 5.0 m at the usable epochs alone. Its track also runs
  through a building for 20 epochs (outline from OpenStreetMap); no usable epoch does.
- 30 % of the epochs are FIX in a stable run (0.03 m median); wheel and gyro
  carry the rest (0.07 m), so the result depends on them. Before the solver change of
  [section 5](#5-why-is-there-so-little-fix) it was 12 %, and 58 % of the epochs were usable.
- The estimated 95 % radius holds for 99.7 % of the bridged epochs. This log leaves too
  few moving epochs to calibrate it, and the script says so.
- Without the reference: 181 runs of FIX hidden in turn, 180 inside the circle predicted
  from wheel and gyro.
- Most of what is left out was fine: the grading is cautious here.
- Of the 533 unusable epochs, 344 have no wheel and gyro data.

This log led to three changes in `bridge_track.py`: the start heading (a robot
turning on the spot got a wrong one, and epochs up to 62 m off were graded usable),
the antenna offset to the side, and the gyro bias while standing. The last two were
chosen by hiding a quarter of the FIX runs at a time, on this log and on the Shinjuku
and Odaiba drives of UrbanNav, not by the reference.
Farm and construction machines are untested.

### On a second robot, a year in the forest

A Clearpath Warthog, on tracks in winter and wheels in summer, in a boreal forest near
Quebec City: [FoMo](https://fomo.norlab.ulaval.ca) (Boxan et al., IJRR 2026,
[doi:10.1177/02783649261491481](https://doi.org/10.1177/02783649261491481),
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/); cut to 5 Hz here). The solver
options are those of the first robot. All 39 runs that can be scored: 40 km, 9.1 h,
9 days from January to November 2025.

| Against the FoMo ground truth | Epochs | Median | 95 % | Largest | Within 1 m |
|---|---|---|---|---|---|
| Stable FIX (A) | 145,577 | 0.02 m | 0.12 m | 2.04 m | 99.9 % |
| Bridged with wheel and gyro (D) | 11,144 | 0.12 m | 0.65 m | 4.95 m | 98.0 % |
| Usable (A and D) | 156,721 | 0.02 m | 0.22 m | 4.95 m | 99.8 % |

96.1 % of the driving time is usable, 89.2 % on stable FIX alone.

- **The 1 m limit does not always hold here.** 24 of the 39 runs have every usable epoch
  within 1 m, 15 do not. The worst is the "green" route on 2025-09-24, 94 %.
- The estimated 95 % radius holds for 90 % of the bridged epochs.
- The truth is not independent. It is Emlid Studio on this receiver and two more on the
  same robot, and it is weak in the same places.
- The archive has no surveyed base position, so one constant shift per day, taken from
  the A epochs, is removed. A constant error of the day would not show.
- The first pass used the base's navigation file alone. From August on that file has no
  Galileo or BeiDou, and the 12 runs solved that way had FIX on 0 to 74 % of the epochs,
  so the rover's was joined to it for all runs.
- The truth of 2025-03-14 is 18.0 s off (GPS time); the wheel speed shows the same, and
  it is corrected. The three runs of 2024-11-28 are left out: their files do not say
  which antenna is the front one.

```bash
# gnss_data: the unpacked "GNSS Raw Logs" of the site; runs: the run folders of s3://fomo-dataset
python3 scripts/report/fomo_eval.py cut --archive gnss_data --runs runs --out out
for O in out/*; do
  build/apps/gnss_solve --rover $O/rover.obs --base $O/base.obs --nav $O/nav.rnx --no-kml --preset urban \
      --max-fixed-carrier-track 0.3 --fixed-covariance --rtk-reported-covariance spp-consistency \
      --pos-uncertainty --out $O/track.pos
  python3 scripts/report/fomo_imu.py --run runs/$(basename $O) --out $O/imu.csv
  python3 scripts/report/log_diagnosis.py --pos $O/track.pos --rover-obs $O/rover.obs --out-dir $O
  python3 scripts/report/bridge_track.py --graded $O/track_graded.csv --imu $O/imu.csv --out $O/track_bridged.csv
done
python3 scripts/report/fomo_eval.py score --runs runs --out out
```

This log changed how `bridge_track.py` estimates the radius, which was too small. The
wheel scale may now change with the ground, the runs of FIX between gaps are hidden in
turn to scale the noise, and the error of the FIX itself is added. Chosen against the
truth of four of the days; the other logs were scored once, after the choice (their
results with the old radius were known):

| | Share of bridged epochs inside the 95 % radius | Usable epochs |
|---|---|---|
| FoMo, the four days used | 73 → 90 % | 99 → 95 % |
| FoMo, the five other days | 84 → 90 % | 98 → 97 % |
| UrbanNav Shinjuku (car) | 79 → 96 % | 62 → 51 % |
| UrbanNav Odaiba (car) | 75 → 97 % | 83 → 71 % |
| FieldNav (first robot) | 98 → 100 % | 74 → 58 % |

The price is fewer usable epochs. On the five other days the epochs over 1 m only fell
from 185 to 167; in Odaiba the largest error fell from 1.27 to 0.96 m.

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

Result: 11 deviations, 5 from GNSS, 4 from the localizer, 2 unclear.

| Check against the reference | |
|---|---|
| Epochs flagged as off by > 1 m that are | 984 of 988 (99.6 %) |
| Causes that match, where one was given | 9 of 9 |
| Real > 1 m epochs that were flagged | 984 of 3,659 (27 %) |

It cannot judge 49 % of the drive, and most of the missed epochs are there. This
is one log; the rates will differ elsewhere.

`render_localizer_report.py` and `print_pdf.mjs` turn the scores into a
three-page Japanese PDF (map data: `osm_map.py`). The demo video is built by
`scripts/promo/road_log/`.

## 3. Look for jamming and false signals

`interference_check.py` needs the receiver's raw observations only, with Doppler
and C/N0. No SDR, base station or reference.

```bash
python3 scripts/report/interference_check.py --rover-obs $D/rover_ublox.obs --out $O/interference.json
python3 scripts/report/log_diagnosis.py --pos $O/track.pos --rover-obs $D/rover_ublox.obs \
    --interference $O/interference.json --out-dir $O
```

| Suspicion | What the log shows |
|---|---|
| `interference` | the pseudoranges of over 30 % of the satellites stop agreeing with their own Doppler |
| `false_signals` | in addition, satellites change to another copy of their signal, or the receiver clock steps by 10 ms or more |
| `weak_signals` | only the C/N0 of all satellites falls. Can be weak jamming, a deck or high buildings; not counted as interference |

With `--interference`, the diagnosis names the suspicion as a cause and grades no
epoch inside a `false_signals` episode A or B. With `--pos` and `--imu`,
`interference_check.py` also compares the solved track with the wheel speed: a
position that moves over 50 m further than the wheels did counts as `false_signals`.

Checked on real attacks: the 24 logs of
[JammerTest 2024](https://zenodo.org/records/15911589) (u-blox F9P, Norwegian test
range; GPL-3.0). The receiver's gain control (AGC), which the check does not see,
tells when a strong signal came in. Thresholds were chosen on 8 of the logs and
UrbanNav Odaiba; these are the 16 others:

| Attack | Logs | Seconds with low AGC flagged | Seconds with normal AGC flagged | Logs with `false_signals` |
|---|---|---|---|---|
| Jamming | 5 | 73 % | 0 % | 0 |
| Meaconing (genuine signals repeated) | 3 | 99 % | 1.3 % | 0 |
| Jamming + spoofing | 3 | 99 % | 0.1 % | 2 |
| Spoofing | 5 | 57 % | 6.9 % | 5 |

Seconds with normal AGC are not all free of attack: a weak false signal does not
move the AGC.

On ordinary driving, UrbanNav Tokyo Odaiba and Shinjuku with two receivers each
(56 minutes of driving), nothing was flagged as `interference` or `false_signals`.
The Trimble log of Shinjuku has three `weak_signals` episodes. That class was split
off because of them, after the held-out logs had been scored.

What it cannot do:

- Phone logs (GnssLogger text, or RINEX written by it) are judged by a rule of
  their own, `takeover`; its results and limits are in
  [docs/spoofing.md](../../docs/spoofing.md#checking-your-own-log).
- Meaconing is found as interference, never as false signals.
- The motion check has only been tried on ordinary drives (no alarm) and made-up
  tracks; the attack logs have no wheel speed.
- "Unnaturally even C/N0", often named as a sign of spoofing, was tried and left
  out: under attack the C/N0 of these logs was less even than before.
- One receiver type under attack and two drives in one city are little evidence. A quiet
  result does not prove that nothing happened.

```bash
python3 scripts/report/score_interference.py <JammerTest folder>   # the table above
```

## 4. Before the drive: will RTK fix on this route?

`rtk_plan.py` drives the planned track through a 3D city model with the
broadcast orbits (`gnss city-rtk-sim`), solves the simulated receiver data with
the real solver and answers four questions: where it gets a FIX, why not
elsewhere, how many FIX are wrong, and what helps.

```bash
# plan.csv: "seconds,lat,lon" lines, where the robot is and when, stops included
python3 scripts/report/rtk_plan.py --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav \
    --city-model shinjuku.gml --track plan.csv --start 2324 187200 --out-dir output/plan \
    --try-starts -5 -4 -3 -2 -1 1 2 3 4 5 --try-shifts -6 -3 3 6 --try-stops 30 60
```

```text
Predict: usable FIX on 37 % of 698 m
Diagnose: 300-698 m has 1 %; without reflections 56 %, without lock breaks 7 %, without blocked sky 100 % -> reflections
Trust: 55 of 3406 FIX epochs are off by more than 0.5 m, 23 of them thrown out, 32 left
Recover: start 1 h later: 54 %
Recover: start 5 h earlier: 52 %
Recover: stop 60 s before the longest stretch without FIX: 48 %
```

The city model comes from `scripts/signal/fetch_plateau_area.py` (Japan) or
`fetch_osm_area.py` (elsewhere). The best of many tries is partly luck: look for
gains well above the difference between seeds.

### Checked against recorded drives

`score_rtk_plan.py` simulates recorded drives at their true track and time and
compares every 50 m with what the recorded data gave. The simulator was adjusted
on UrbanNav Odaiba only and then scored on the six PPC-Dataset drives (Nagoya and
Tokyo, 46 km, 929 segments, 283 with FIX):

| | first run | with recorded antenna heights |
|---|---|---|
| AUC (0.5 is guessing) | 0.70 | 0.76 |
| AUC within speed bands | 0.64 | 0.76 |
| said FIX and was right | 53 % | 59 % |
| said no FIX and was right | 79 % | 83 % |

- The bar set beforehand was 0.70, and 0.65 within speed bands: **the first run
  missed the second one**. 89 segments were on bridges, where the simulator had put
  the car on the street below. The second column, which the script gives, uses the
  recorded antenna height. That was changed after seeing the result, so it is not an independent
  check.
- Tokyo run 2 stays at chance level (AUC 0.49); the reason is not known.
- 70 % of the segments have no FIX, so always saying "no FIX" would be right for
  70 % of them.
- Counting the satellites in view, without simulating the receiver, did not work: it
  scored 0.51 on UrbanNav Shinjuku.
- The drives were by car. **On the one robot log tried, the forecast was wrong**: for
  the FieldNav robot of section 1 it said usable FIX on 71 % of the epochs, and the
  recorded data gave 12 %. Part of that was a weakness of the solver at 1 Hz
  ([section 5](#5-why-is-there-so-little-fix)); with it mended it is 82 % against 30 %,
  so do not rely on the forecast for a robot. The model there is from OpenStreetMap,
  with a third of the heights unknown.
- Two things that did not explain it: giving the simulated receiver the lock losses of
  the real one (`gnss_city_rtk_sim --lock-loss`, rates from the first half of each log,
  scored on the second half: 80 % forecast, 16 % real), and putting the base where it
  was, 2.8 km away. On the second halves of the six car drives the lock losses took the
  AUC within speed bands from 0.76 to 0.81, nearly all of it from two Tokyo drives (run
  1 got worse, run 2 better); three seeds differ too much to say more. `rtk_plan.py`
  does not use the option.
- Start times, shifts and stops have only been compared in the simulation.
- Trees, vehicles, people and roof details are not in the model.

### Fewer wrong FIX with the map

The same city model can drop the reflected satellites of a recorded log: solve
once, run `gnss city-nlos` on the result, solve again with
`--nlos-weights nlos.csv --nlos-weight-mode exclude --nlos-min-los-sats 6`
(commands in [city_rtk_integrity.md](../../docs/city_rtk_integrity.md)). On the
six PPC drives, FIX off by more than 0.5 m went from 23 to 2 of about 32,000
epochs, and among grade A from 10 to 0. It is not a way to get more FIX: there
were 4 % fewer, on Nagoya run 2 28 % fewer.

All six are car drives. The robot log of section 1 cannot show the effect: before the
change of section 5 none of its 666 FIX was off by more than 0.5 m to begin with, and
with the map 658 were left.

## 5. Why is there so little FIX?

`why_no_fix.py` solves a log again and again with one thing changed: without each
satellite, without the second frequency of each system, with other solver settings. With
some forty tries one of them looks good by luck, so a change counts only if it gives at
least 10 % more FIX in the first half of the log and in the second half:

```bash
python3 scripts/report/why_no_fix.py --rover $ROVER --base <hksc_1s.obs> --nav $NAV --out-dir why
```

On the robot log of section 1 (62 minutes, 1 Hz) it pointed at our own solver. FIX was
18 %, and one change stood out: no Doppler slip check, 54 %. That check compares how
far the carrier phase moved since the last epoch with what the last Doppler predicts, and
restarts the ambiguity if they differ by 0.20 m. At 1 Hz a change of speed on the way is
enough: it fired on 9 % of the satellites with the robot standing and on 38 % while it
changed speed. It now predicts from the mean of the Dopplers at both ends when the
samples are more than 0.22 s apart. The threshold is unchanged.

| 1 Hz | FIX before | now | now, with `--max-consec-nonfix-reset 60` |
|---|---|---|---|
| Robot log | 666 of 3,730 (18 %) | 1,687 (45 %) | 1,711 (46 %) |
| of them off by more than 0.5 m | 0 | 0 | 0 |
| Six PPC drives thinned to 1 Hz | 3,594 | 5,065 | 5,434 |
| of them off by more than 0.5 m | 0 | 4 | 0 |
| The robot's two shorter logs (no reference) | 543, 801 | 612, 702 | 612, 865 |

- Right beside buildings (robot within 10 m of an outline in OpenStreetMap, 108 s, without
  one outline that is the edge of a raised square) FIX went from 24 % to 60 %, none off by
  more than 0.5 m. Among high-rises it stays rare:
  on the Shinjuku log of section 1 thinned to 1 Hz, 403 to 533 FIX in 35 minutes.
- The PPC drives and the shorter logs were not used to find the cause. The PPC drives
  had been scored once before, with a first attempt that only loosened the threshold
  (4,716 FIX, 5 wrong). It was dropped because one simulated drive then got no FIX
  for 35 minutes: a check that is too loose keeps a wrong ambiguity.
- False restarts also had a good side: they ended a wrong ambiguity by chance. Without
  them FIX can stay away for long (12 % fewer usable FIX on two of three simulated
  drives, and the 702 above). So at 1 Hz add `--max-consec-nonfix-reset 60`, which
  restarts after 60 epochs without FIX: more FIX than before on every log tried.
- At 5 Hz only epochs after a gap change: on the six PPC drives as recorded the number
  of FIX is the same on every drive (32,148 in all).
- More FIX is not the same as right FIX. Check a change against a reference, or on
  another log, before relying on it.
