# Frozen holdout: heading from positions, without Doppler

Pushed before any of the data below is downloaded. It tests
[`--output-heading-from-positions`](attitude_ppc_validation.md#a-heading-from-positions-gnss-fuse---output-heading-from-positions)
as of `2034ad3` on input **without Doppler**, the case it was made for, against the guard it
builds on (`--output-prelatch-guard`). One decision, once; it is recorded whatever it is.

## Arms

`gnss_fuse` built from `2034ad3`, SHA256
`7f739fa40be8fe7ea5377c6963f0cc1a6cf77b22427fed5483aac640613ca209`. Both arms read the same
files, with every Doppler observation of the rover blanked by
`scripts/analysis/strip_rinex_doppler.py`, so that both have the same RTK positions, and use

```text
--preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting
--no-arfilter --navi776-tc --output-lateral-constraint --heading-latch-direction-check
--output-heading-hold --attitude-yaw-sigma-scaling --output-mounting-yaw
```

- **guard:** adds `--output-prelatch-guard`.
- **positions:** adds `--output-heading-from-positions`, which implies the guard.

## Data

16 car drives of two public datasets, sizes as listed on their download pages on 2026-12-23.
Camera and lidar files are not needed.

- **[GICI-LIB dataset](https://github.com/chichengcn/gici-open-dataset)** (Shanghai, 2023): all 12
  drives, `1.1` to `5.2`, open sky to dense urban. Rover Tersus David30, IMU Bosch BMI088,
  reference stream of a commercial network, truth from a fibre-optic IMU post-processed with the
  GNSS data. About 0.46 GB: `gnss_rover.bin`, `gnss_reference.bin`, `gnss_ephemeris.bin`,
  `imu.bin`, `ground_truth.txt` of every drive, the `.tag` files, and the RINEX files of
  `1.1-rinex-imutext` to check the conversion.
- **[GREAT Dataset](https://github.com/GREAT-WHU/great-dataset)** (Wuhan University): `campus-03`,
  `campus-night`, `urban-01` (2020) and `urban-02` (2022). Septentrio rover at 1 Hz, IMU
  ADIS-16470, truth from a tactical IMU post-processed with the GNSS data. The GNSS archive has
  15.9 MB, the IMU of `campus-03` 10.2 MB; the others were not looked up.
- **Left out beforehand:** `campus-01`, `campus-02`, `suburb-01` and `suburb-02` of GREAT. Their
  days, places and lengths match the GREAT-MSF runs used in development.

**What is already known:** the documents of both datasets, file names and sizes. No data file was
opened. From the sizes of `imu.bin`, at 27 bytes per sample and an assumed 400 Hz, the GICI drives
last 150-570 s and, for `5.1` and `5.2`, 40 and 28 min.

**Not verified:** that the reference stream covers each drive and at what distance the station is;
the IMU rate; which point the GREAT truth describes.

Conversion rules, fixed now:

- **GICI rover:** the Tersus log is decoded as NovAtel OEM binary, as GICI-LIB does. The decoder is
  compared on `1.1` with the RINEX file the authors supply. Reference and ephemeris: RTCM 3
  through `gnss_convert`.
- **IMU axes and lever arm:** from the tools and options of the dataset. Axes are permuted to
  forward, left, up; the result has to agree with gravity and with the turn rate of the truth.
- **Reference:** moved to the antenna with the offsets the dataset gives.
- **Excluded:** a drive without rover, reference station, ephemerides, IMU or truth; one whose truth is
  above 5 m/s for less than 30 s; one whose yaw rate correlates with the truth's by less than 0.9;
  one that overlaps in time and place with a development input.

**Before the first estimator run** an addendum to this page is pushed with the drives kept and
excluded and why, the lever arms, and the SHA256 of the converted files. Checks up to then use the
truth, the IMU and the observation files only.

## Rule

`scripts/analysis/score_heading_from_positions_holdout.py` applies it.

- **Scores:** 3D position error over all epochs after the first 60; the larger of the roll and pitch
  errors, each less its median over the drive; heading of the vehicle above 1 m/s from the latch on.
- **Usable drive:** the guard's position p50 is at most 3 m. Others are reported, and count only for
  the first two points of *fail*.
- **Fail at once:** on any drive the RTK streams of the arms differ, or the option's heading has a
  p50 above 30 deg (a wrong latch).
- **Undecided:** otherwise, fewer than 8 usable drives.
- **Pass:** all of the following on the usable drives; otherwise **fail**.
  1. The option latches a heading on at least 80 %.
  2. Median over the latched drives: heading p50 at most 1.0 deg and p95 at most 3.0 deg.
  3. Heading p95 at most 5 deg on at least 70 % of the latched drives.
  4. Position p95, geometric mean of the ratios to the guard, at most 0.90; and on at most 20 % is
     p50 more than 10 % and 0.05 m, or p95 more than 10 % and 0.10 m, above the guard's.
  5. Roll and pitch p95, geometric mean of the ratios, at most 1.0; and on at most 20 % more than
     10 % and 0.10 deg above the guard's.

### On the development inputs

The same binary, rule and Doppler removal on the 84 inputs used in development: **fail**, because of
one wrong latch. The limits were written before this table was made and were not changed for it.

| 80 usable inputs | guard | positions | limit |
| --- | ---: | ---: | --- |
| heading latched | 0 | 80 | at least 80 % |
| heading p50 / p95, median (deg) | - | 0.08 / 0.65 | 1.0 / 3.0 |
| heading p95 at most 5 deg | - | 71 of 80 | at least 70 % |
| position p50 / p95, median (m) | 0.49 / 13.3 | 0.37 / 5.0 | ratio of p95 0.62, at most 0.90 |
| position worse | - | 4 of 80 | at most 20 % |
| roll and pitch p95, median (deg) | 0.94 | 0.25 | ratio 0.27, at most 1.0 |

- **The wrong latch:** `HKMediumUrban1`, one of the four inputs that are not usable (guard p50 10.2 m).
  Heading p50 90 deg, p95 173 deg; position p50 10.2 to 52.9 m.
- **What may still change:** until the first data file is downloaded, the binary may be replaced by one that
  fixes this, with its commit and SHA256 given here. The data, the arms and the rule stay.
