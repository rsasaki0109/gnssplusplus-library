# Frozen holdout: the five output and RTK options together

Pushed before any of the data below is downloaded. It tests, as one set, the options for
`gnss fuse --navi776-tc` developed since the [last holdout](heading_from_positions_holdout.md), all
described in [navi776_techniques.md](navi776_techniques.md). One decision, once; it is recorded
whatever it is.

## Arms

`gnss_fuse` built from `09c2452`, SHA256
`4c887d25d5501b0bb7fe09c8b6919a709e3aa0689c5770a68f057ee94635f509`. Both arms read the same files and use

```text
--preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting --no-arfilter
--navi776-tc --output-lateral-constraint --heading-latch-direction-check --output-heading-hold
--attitude-yaw-sigma-scaling --output-mounting-yaw --output-heading-from-positions
```

- **base:** nothing else.
- **options:** adds `--tc-velocity-check 2 --rtk-doppler-slip-mean --min-fix-satellites 4
  --output-float-covariance --output-doppler-sigma-from-imu`.

The first three change the RTK stream, so the RTK positions of the arms differ. The test says nothing
about a single option.

## Data

12 car drives this repository has never used. Sizes are from the hosts' file listings and HTTP headers
on 2026-12-24. Images, lidar and ROS bags are not needed.

| Set | Drives | Rover, IMU | Truth | Files | Size |
| --- | --- | --- | --- | --- | ---: |
| [UrbanV2X](https://huggingface.co/datasets/polyutaslab/UrbanV2X), Hong Kong Science Park | `hkstp_s_01` (310 s), `hkstp_l_01` (601 s), `hkstp_s_02` (379 s) | u-blox F9P 1 Hz, Xsens MTi-30 400 Hz | SPAN-CPT7 | `gnss/`, `imu.csv`, `reference_original.csv`, calibration text | 0.13 GB |
| [UrbanNav](https://github.com/IPNL-POLYU/UrbanNavDataset), Hong Kong | `Tunnel-1` (2021-05-18, 398 s), pilot `Data20190428` (487 s) | u-blox and others, Xsens MTi-10 | SPAN-CPT | RINEX, IMU, truth | 0.07 GB |
| [Melbourne](https://github.com/zjjdes/melbourne_dataset) | 7 trips of 2024-10-20 to 2024-11-14, 8 to 18 min | u-blox F9P and Leica GS18 1 Hz, VectorNav VN-300 400 Hz | the VN-300 itself | `ins_gnss.zip` of each trip, `gnss_products.zip`, `calibration_results.zip` | 0.70 GB |
| [Hong Kong SatRef](https://www.geodetic.gov.hk/en/rinex/downv.aspx) | station for the first five drives | 1 s | | hourly observations, daily navigation | 0.03 GB |

- **The Melbourne truth is weak.** It is the solution the VN-300 computes itself, and the IMU under test is
  the same unit, so its roll, pitch and heading are not independent. The authors list this as a limitation. All their
  methods, RTK and PPP alike, are 4.8 to 6.0 m off in height, which points to a height above
  the geoid or another constant offset. These drives count, but not alone: see the rule.
- **Terms:** UrbanV2X is CC BY-NC-SA 4.0 and SatRef allows personal, non-commercial use. No data and no converted file
  is published here. The Melbourne page states no licence for the data.
- **Other sets looked at:** CardiffNav (no base station), UrbanLoco (no base station named, everything in
  bags of 6 to 67 GB), UrbanNav `Data20200314` (IMU only in a 27 GB bag), NavINST and MSD-VMMS-HK (no raw observations
  found), FieldNav (ground robot), TEX-CUP (server not reachable, and used for RTK tuning here). The 12 GICI drives served an
  earlier holdout and development since.

**What is already known:** the documents, file names and sizes, and for one Melbourne trip the authors' own
errors (u-blox RTK 16.8 m horizontal RMSE, Leica 2.4 m). For `hkstp_s_01` and `hkstp_l_01` the published summary of the RINEX file was
read: 2025-07-08, 310 and 601 epochs, GPS, GLONASS, Galileo and BeiDou on two frequencies with Doppler, epochs 5 to 7 ms after
the full second. No data file was opened.

**Not verified:** that the other rover files hold Doppler; interval and distance
of the Melbourne stations; the Melbourne lever arms (the paper has them only as a drawing); which point the UrbanV2X truth describes; the size of the
`Tunnel-1` GNSS folder. The two antenna offsets published for `Tunnel-1` contradict each other.

Conversion rules, fixed now:

- **Rover:** every geodetic-grade or u-blox F9P receiver of a drive that has carrier phase and Doppler is one input,
  `<drive>@<receiver>`; without one of those, the first u-blox M8T. Receivers of one drive are scored as one drive.
- **Station:** SatRef `HKST` for UrbanV2X and `HKSC` for UrbanNav at 1 s; for Melbourne the station of the archive nearest to
  the drive. Broadcast ephemerides from the rover, else from the station.
- **Time:** the GPS time of a record where there is one. A constant lag of the IMU against the truth's turn rate is removed if
  it exceeds 0.02 s. Truth at 1 Hz is interpolated to the rover epochs over gaps of at most 1.1 s.
- **Lever arm and axes:** from the calibration files. Where two values are published, the one that fits the positions of the
  other sensor in the same file set; if nothing decides, the drive's own `extrinsic.yaml`. Axes are permuted to forward, left, up and
  have to agree with gravity and with the turn rate of the truth.
- **Truth point:** moved to the antenna with the published offsets; the IMU where nothing is said.
- **Excluded:** an input without rover, station, ephemerides, IMU, truth or lever arm; without Doppler; whose station does not cover it,
  is over 30 km away or has an interval over 30 s; whose truth is above 5 m/s for less than 30 s; whose yaw rate correlates with the
  truth's by less than 0.9.
- **Ephemerides** are checked before the run: every satellite used has a reference time inside the week and within 4 h of the drive, and
  the SPP position of the station is within 20 m of its header position.

**Before the first estimator run** an addendum to this page is pushed with the drives kept and excluded and why, the lever arms,
and the SHA256 of the converted files. Checks up to then use the truth, the IMU, the ephemerides and the observation files only.

## Rule

`scripts/analysis/score_output_options_holdout.py` applies it, per drive.

- **Scores:** 3D position error after the first 60 epochs; the larger of the roll and pitch errors, each less its median over the
  drive; heading of the vehicle above 1 m/s from the latch on.
- **Melbourne:** the median error of the base arm, per axis, is taken from the positions of both arms. That favours the base arm.
- **Usable drive:** position p50 of at least one arm at most 10 m.
- **Worse** means by more than 10 % and by more than: p50 0.10 m, p95 0.30 m (Melbourne 0.50 and 1.00 m), roll and pitch 0.20 deg, heading 0.50 deg.
- **Fail at once,** on any drive: `options` has a heading p50 above 30 deg where `base` does not; or it gives less than 99 % of the epochs; or, on a
  usable drive, its position p95 is more than twice the base's and more than 5 m above it.
- **Undecided:** otherwise, fewer than 8 usable drives, or fewer than 3 usable ones outside Melbourne.
- **Pass:** all of the following on the usable drives; otherwise **fail**. *Few* is at most 2 drives, or a fifth of them if that is more.
  1. Position p95: geometric mean of the ratios to `base` at most 0.90, and at most 1.0 outside Melbourne alone.
  2. Position p50: geometric mean of the ratios at most 1.0.
  3. Position p50 or p95 worse on few drives.
  4. Roll and pitch p95: ratio at most 1.0, worse on few drives.
  5. Heading p95: ratio at most 1.0, worse on few drives.

*Few* is a number of drives because in the last holdout 2 of 9 decided against a limit of 20 %, which 9 drives cannot resolve.

**What follows.** Pass: the five are documented as the recommended set for `--navi776-tc`. Fail or undecided: they stay marked as development
results. The defaults change in neither case.

### On the development inputs

The same binary and rule on the 56 inputs the options were developed on: **pass**, which is no evidence, because the options were chosen
there. The limits were written and pushed (`84ed568`) before this was run. Every input counts as a drive here, although some share one.

| 55 usable inputs | ratio | better | worse | limit |
| --- | ---: | ---: | ---: | --- |
| position p50 | 0.60 | 21 | 0 | ratio 1.0 |
| position p95 | 0.33 | 49 | 2 | ratio 0.90, 11 worse for both |
| roll and pitch p95 | 0.54 | 12 | 0 | ratio 1.0, 11 worse |
| heading p95 | 0.56 | 15 | 0 | ratio 1.0, 11 worse |

- **Position p95 worse** on one drive, `20240718_data01`, with both IMUs: 1.0 to 1.5 m.
- **Not usable:** `HKMediumUrban1`, p50 31 and 10.1 m. `HKHarshUrban1` counts, but its p95 is still 252 m with the options.
- **None** of the *fail at once* cases occurred.
- **From the first download on nothing changes any more.**

## Addendum: 4 of 12 drives can be kept, so the holdout was not run

The files were downloaded on 2026-12-24 (0.85 GB, without the SatRef station). **No estimator has run on any of them.** Only headers,
truth, IMU and calibration files were read. By the rules above:

| Drive | Truth above 5 m/s (s) | Yaw-rate correlation, as recorded | Lag of the IMU (s) | |
| --- | ---: | ---: | ---: | --- |
| `hkstp_s_01` | 265 | 0.999 | -0.06 | kept |
| `hkstp_l_01` | 404 | 0.999 | -0.08 | kept |
| `hkstp_s_02` | 294 | 1.000 | 0.02 | kept |
| `Tunnel-1` | 275 | 1.000 | 0.00 | kept |
| `Data20190428` | 214 | 0.963 | -0.62 | excluded: no antenna lever arm published |
| Melbourne, 7 trips | 325-572 | 0.90-0.99 (against course) | -0.14 to -0.26 | excluded: no antenna lever arm |

- **Melbourne lever arms:** `calibration_results.zip` holds only camera intrinsics and the noise analysis of the IMU. The offsets are in the
  `/tf_static` topic of the bags of 137 to 291 GiB, which were not part of the download.
- **Melbourne attitude:** `vectornav_pose.csv` exists for `20241020_1` and `20241021_1` only. The other five trips have positions but no
  roll, pitch or heading.
- The assumption on this page that both were in the small archives was wrong. The page listed the lever arms as not verified, but not the attitude.

Four drives are fewer than the 8 the rule needs, so a run could end only in *undecided*, or in *fail* by one of the *fail at once* cases, never in
*pass*. It was therefore not started, and **the decision is undecided**. As nothing was run, the drives remain unused and can serve a new contract, which has to be
pushed before the first estimator run on them: [second version](output_options_holdout_v2.md), which ended in a pass.
