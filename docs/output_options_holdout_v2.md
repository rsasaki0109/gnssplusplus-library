# Frozen holdout, second version: the five output and RTK options together

Pushed after the download and the conversion, **before `gnss fuse` or any RTK ran on any of these files.** It replaces the
[first version](output_options_holdout.md), which could not reach a pass: the Melbourne archives lack the antenna offsets, and five of the
seven trips have no attitude truth. One decision, once; it is recorded whatever it is.

## Unchanged

- **Arms, flags and binary** of the first version: `09c2452`, SHA256
  `4c887d25d5501b0bb7fe09c8b6919a709e3aa0689c5770a68f057ee94635f509`.
- **All limits and the decision rule,** including *worse*, *few*, *fail at once*, the 8 usable drives and the 3 outside Melbourne.
- **The scorer,** `scripts/analysis/score_output_options_holdout.py`, except for the two points on Melbourne below.

## Changed, and why

None of these changes comes from a result: there is none.

- **Antenna offsets of Melbourne** come from the `/tf_static` topic of the bag of `20241020_1`, of which one chunk was read (37 MB in total from two
  bags, with their indexes). From the IMU, forward, left, up: u-blox 0.255, -0.433, -0.003 m; Leica 0.310, 0.440, 0.027 m. It agrees with the drawing in the paper. The bag
  of `20241114_2` does not repeat them; the same rig is assumed for all trips.
- **Course as heading truth** for the five Melbourne trips without attitude (`MELC_*`): direction of the truth positions over 1 s, compared above
  5 m/s. Their roll and pitch are not scored. `20241020_1` and `20241021_1` (`MEL_*`) are scored in full.
- **Time of the Melbourne IMU and truth.** They carry the time of the recording computer, 6 to 50 s off GPS time. The offset of each trip is the one at
  which the velocity of the truth fits the Doppler velocity of the rover (`SPPProcessor`, single epochs). The two receivers of a trip agree within 0.01 s, and so
  do most quarters of a trip. `20241020_1` has only the u-blox and a
  poor first quarter; the value of the other three quarters is used (47.37 instead of 47.42 s). On the two trips where one GPS time stamp of the unit was read, it differs by 0.03 and 0.04 s.
- **`vectornav_imu_uncompensated.csv`** is used, because the other file is corrected by the filter that also makes the truth.
- **Yaw-rate check:** a correlation of 0.9 *or* a turn per second that differs from the truth's by at most 1 deg in the median and 5 deg at p99. Two trips
  are so straight that the correlation is low (0.74 and 0.88) at the same difference as on the others (0.6 to 0.7 deg, p99 2.4 to 3.2 deg).
- **`Tunnel-1`:** the two published offsets are of two antennas, not a contradiction: the u-blox one in front of the IMU (0.86, 0, -0.31 m), the
  NovAtel one behind it (-0.56, 0, -0.07 m). The third file, `f9p.splitter`, does not say its antenna and is left out.

## Data kept

11 drives, 18 inputs. `Data20190428` stays excluded (no antenna offset).

| Drive | Receivers | Length (s) | Above 5 m/s (s) | Station (km) | Time added to the IMU (s) |
| --- | --- | ---: | ---: | --- | ---: |
| `hkstp_s_01` | F9P | 308 | 265 | HKST 4.4 | 0.065 |
| `hkstp_l_01` | F9P | 599 | 404 | HKST 4.4 | 0.075 |
| `hkstp_s_02` | F9P | 378 | 294 | HKST 4.4 | - |
| `Tunnel1` | NovAtel, F9P | 398 | 275 | HKSC 5.2 | - |
| `MEL_20241020_1` | u-blox | 664 | 325 | PKVL 1.1 | - |
| `MEL_20241021_1` | u-blox, Leica | 982 | 570 | MOBS 2.8 | - |
| `MELC_20241020_2` | u-blox, Leica | 584 | 327 | PKVL 1.1 | - |
| `MELC_20241114_1` | u-blox, Leica | 1036 | 473 | PKVL 2.5 | - |
| `MELC_20241114_2` | u-blox, Leica | 506 | 333 | PKVL 3.6 | - |
| `MELC_20241114_3` | u-blox, Leica | 946 | 471 | CBG2 3.6 | - |
| `MELC_20241114_4` | u-blox, Leica | 1076 | 539 | PKVL 2.6 | - |

- All rovers and stations at 1 Hz. The u-blox epochs are some milliseconds off the full second; `gnss fuse` interpolates the station.
- **Ephemerides:** every reference time lies inside its week. A few satellites have none within 4 h (`C32`, `C36`, `E18`, `R11` on `Tunnel1`; one to three on the UrbanV2X
  drives; `R26` on `MELC_20241114_2`); the files stay as published. The SPP position of the stations is 1.3 to 11.4 m from the header position (median), within the 20 m allowed.
- **Conversion:** `scripts/convert_output_options_holdout_to_ppc_layout.py`. The SHA256 of the 90 converted files are in
  [`output_options_holdout_v2.sha256`](output_options_holdout_v2.sha256).

**What was seen before this page:** headers, truth, IMU, ephemerides, and SPP positions and Doppler velocities of the Melbourne rovers, used for the time offset only.
Seven of the eleven drives have the weak truth, so a pass rests mainly on it and on four drives in Hong Kong; three of these are at one place.

## Result: pass

Run once on 2026-12-24 with the binary and the 90 files above, after `ca85c19` was pushed. All 11 drives are usable, all conditions hold and no *fail at once*
case occurred.

| Over the drives | Drives | Ratio options / base | Better | Worse | Limit |
| --- | ---: | ---: | ---: | ---: | --- |
| position p50 | 11 | 0.26 | 7 | 1 | ratio 1.0, 2 worse |
| position p95 | 11 | 0.19 | 11 | 0 | ratio 0.90, 2 worse |
| roll and pitch p95 | 6 | 0.55 | 5 | 0 | ratio 1.0, 2 worse |
| heading p95 | 11 | 0.37 | 9 | 0 | ratio 1.0, 2 worse |

| Drive, base > options | Position p50 (m) | Position p95 (m) | Roll and pitch p95 (deg) | Heading p95 (deg) |
| --- | ---: | ---: | ---: | ---: |
| `hkstp_s_01` | 65.5 > 6.35 | 146 > 23.9 | 1.44 > 0.77 | 10.3 > 3.9 |
| `hkstp_l_01` | 1475 > 4.76 | 2289 > 15.7 | 6.48 > 0.76 | 167 > 7.9 |
| `hkstp_s_02` | 68.6 > 2.97 | 264 > 10.3 | 1.30 > 0.99 | 11.0 > 5.6 |
| `Tunnel1` | 2.86 > 1.37 | 463 > 140 | 1.62 > 1.20 | 8.7 > 6.0 |
| `MEL_20241020_1` | 27.1 > 5.34 | 148 > 8.4 | 7.92 > 7.10 | 47.5 > 2.7 |
| `MEL_20241021_1` | 2.91 > 2.27 | 10.8 > 5.6 | 5.81 > 5.26 | 2.7 > 1.1 |
| `MELC_20241020_2` | 12.3 > 5.85 | 74.0 > 10.2 | - | 7.4 > 2.8 |
| `MELC_20241114_1` | 3.37 > 2.97 | 13.0 > 11.2 | - | 3.1 > 2.2 |
| `MELC_20241114_2` | 3.70 > 3.42 | 11.7 > 7.5 | - | 1.6 > 1.4 |
| `MELC_20241114_3` | 3.19 > 2.76 | 8.9 > 6.1 | - | 2.2 > 1.4 |
| `MELC_20241114_4` | 4.62 > 5.33 | 15.2 > 9.8 | - | 2.2 > 1.8 |

A drive with two receivers shows their geometric mean.

What the result does not say (looked at after the decision):

- **The size of the ratios comes partly from a base arm that fails.** It diverges on `hkstp_l_01` and is tens of metres off in the median on three other drives. The
  Melbourne drives alone give 0.67, 0.37 and 0.43 for position p50, p95 and heading p95.
- **It is a comparison, not an accuracy to rely on.** With the options the median position error is still 1.4 to 6.4 m and p95 5.6 to 24 m, and
  140 m on `Tunnel1`, where the NovAtel input has a p95 of 484 m.
- **One receiver got worse in heading:** the F9P on `Tunnel1`, p95 7.3 to 9.1 deg. The drive counts as better through the other receiver.
- **All data are at 1 Hz.** The holdout judges the five options together; it does not show what each one adds.
- The options stay opt-in; the default has not changed. `gnss fuse --preset vehicle-attitude` sets all 17 options of the
  options arm; its output on the 18 inputs is byte-identical to that of the holdout.
