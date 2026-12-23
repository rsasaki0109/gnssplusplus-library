# Frozen holdout: heading from positions, without Doppler

Pushed before any of the data below is downloaded. It tests
[`--output-heading-from-positions`](attitude_ppc_validation.md#a-heading-from-positions-gnss-fuse---output-heading-from-positions)
as of `d5364d5` on input **without Doppler**, the case it was made for, against the guard it
builds on (`--output-prelatch-guard`). One decision, once; it is recorded whatever it is.

## Arms

`gnss_fuse` built from `d5364d5`, SHA256
`fa92c0f6aaf4afe69b8be7edbf4477c3c8edb657b0689c9afb1aa3c5305067a4`. (The first version of this page
named `2034ad3`; [why it was replaced](#on-the-development-inputs).) Both arms read the same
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

The same binary, rule and Doppler removal on the 84 inputs used in development: **pass**. The
binary first named here, `2034ad3`, **failed** because of one wrong heading. It was replaced before
any file of the holdout was downloaded; the data, the arms and the rule are unchanged, and the
limits were written before either result.

| 80 usable inputs | guard | `2034ad3` | `d5364d5` | limit |
| --- | ---: | ---: | ---: | --- |
| heading latched | 0 | 80 | 80 | at least 80 % |
| heading p50 / p95, median (deg) | - | 0.08 / 0.65 | 0.08 / 0.64 | 1.0 / 3.0 |
| heading p95 at most 5 deg | - | 71 | 80 | at least 70 % |
| position p50 / p95, median (m) | 0.49 / 13.3 | 0.37 / 5.0 | 0.37 / 4.9 | ratio of p95 0.63, at most 0.90 |
| position worse | - | 4 | 5 | at most 20 % |
| roll and pitch p95, median (deg) | 0.94 | 0.25 | 0.24 | ratio 0.25, at most 1.0 |
| roll and pitch worse | - | 0 | 1 | at most 20 % |

- **The wrong heading:** `HKMediumUrban1`, one of the four inputs that are not usable (guard p50 10.2 m).
  Heading p50 90 deg and p95 173 deg before, 2.8 and 8.8 deg now. The latch was right; later a position
  far off changed the velocity, and the lateral constraint turned the heading to it.
- **The fix** was developed on these same inputs, so this table does not test it. The holdout does.
- **Position still worse than the guard** on 5: `nagoya_run3` (p95 96 to 145 m), `Shinjuku_trimble` (50 to
  64 m), `nd_20240720_data00` with both IMUs (84 to 97 m), `MSF_20201027_campus01` (3.6 to 5.5 m).
- **From the first download on nothing changes any more.**

## Addendum: data kept and excluded

Pushed after the download and the conversion, before the estimator ran on any of these files.

**Kept: all 12 GICI drives.** Lever arm IMU to antenna -0.042, -0.354, -0.029 m (forward, left, up).

| Drive | Length (s) | Above 5 m/s (s) | Yaw-rate correlation | Station (km) |
| --- | ---: | ---: | ---: | ---: |
| 1.1 | 178 | 113 | 0.999 | 1.6-2.0 |
| 1.2 | 131 | 105 | 0.997 | 0.5-1.0 |
| 2.1 | 383 | 288 | 0.997 | 1.7-2.4 |
| 2.2 | 161 | 133 | 0.974 | 0.5-1.7 |
| 3.1 | 472 | 153 | 0.996 | 0.6-0.9 |
| 3.2 | 417 | 199 | 0.987 | 1.0-2.6 |
| 3.3 | 553 | 267 | 0.992 | 2.0-3.6 |
| 4.1 | 386 | 137 | 0.997 | 1.1-1.7 |
| 4.2 | 239 | 131 | 0.996 | 0.2-0.5 |
| 4.3 | 456 | 313 | 0.986 | 1.8-3.7 |
| 5.1 | 2370 | 1534 | 0.996 | 1.0-7.4 |
| 5.2 | 1687 | 540 | 0.995 | 0.9-2.1 |

**Excluded: all 4 GREAT drives.**

- `urban-01`, `urban-02`: no rover observations. The archive's readme says they cannot be published.
- `campus-03`, `campus-night`: no reference station in the archive.

**Conversion** (`scripts/convert_gici_to_ppc_layout.py`):

- The decoded rover log of `1.1` equals the authors' RINEX file in all 924,187 values the two share. It
  also holds BeiDou B2a, which theirs leaves out and which is kept here.
- The IMU packets carry UTC, so 18 s are added; the script written before the download took it for GPS
  time. The IMU then lags the truth's turn rate by about 0.02 s on every drive, which is left as it is.
- Rover 10 Hz, station 1 Hz, IMU 400 Hz resampled to 100 Hz.
- The offsets of the tools give the same antenna point as the lever arm in the header of the truth
  file of `1.1`, except for 5 cm in height.

The SHA256 of the 60 converted files, rover files without Doppler, are in
[`heading_from_positions_holdout.sha256`](heading_from_positions_holdout.sha256).
