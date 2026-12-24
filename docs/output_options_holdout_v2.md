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
