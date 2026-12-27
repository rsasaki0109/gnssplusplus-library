# Frozen holdout: options for outages

**Frozen before any arm ran on the data below.** It decides whether two options made after `gnss fuse --preset vehicle-attitude` join the preset. One decision, once; it is recorded whatever it is.
**Result: [undecided](#result-undecided)**, too few usable tunnels. The preset stays as it is.
The limits are those of the draft (`0d1bc64`).

- **Pair:** [`--output-outage-return 10`](attitude_ppc_validation.md#back-to-the-positions-after-an-outage-gnss-fuse---output-outage-return) and
  [`--output-rest-by-vibration`](attitude_ppc_validation.md#starts-without-gnss-gnss-fuse---output-rest-by-vibration). Decided here.
- **Trio:** `--output-rest-level-covariance --output-latch-turn-covariance --output-latch-course-sigma 8`. Reported, **not decided:** a first heading over 20 deg off came in 7 of 508
  development starts, and the data below have 23.

## Data: 12 GICI-LIB drives

The [GICI-LIB dataset](https://github.com/chichengcn/gici-open-dataset), Shanghai, March and May 2023: Tersus rover at 10 Hz, Bosch BMI088, station within 7.4 km, truth from a fibre-optic
IMU. Converted and described in [an earlier holdout](heading_from_positions_holdout.md#addendum-data-kept-and-excluded); the files are still here, so nothing has to be downloaded.

**Not a fresh set, but unused for these options.** It decided on `--output-heading-from-positions` on 2026-12-23 and served its development that day. The five options were
written on 2026-12-24 and 25 on 74 other inputs; no GICI drive is among them. What is known: which drives have poor RTK positions.

Counted on the truth alone. A tunnel has at least 60 s of driving before and 60 s after it and is at least 200 m long; tunnels of one kind do not overlap.

| | windows | drives |
| --- | ---: | ---: |
| tunnel of 60 s, beginning at a stop / while moving | 9 / 37 | 7 / 9 |
| tunnel of 180 s, beginning at a stop / while moving | 12 / 20 | 7 / 8 |
| starts after a stand of 20 s or more | 23 | 7 |

**Weak points:** one vehicle, one IMU model, one city; `5.1` and `5.2` hold over half of the windows, so scores are averaged per drive; the outages are made by leaving out rover epochs, without the poor signals at a real tunnel mouth.

## Arms and windows

`gnss_fuse` built from `fe7fe4e`, SHA256 `2e134fde8e61d527bf55f3c0934edfa88c8a4a3a5d258a11375d524be5fd83ef`. Same files for all: **base** `--preset vehicle-attitude`; **pair** adds the two options; **all** adds the trio too.

- **Files:** those with Doppler, with the ephemeris times of `4.1`, `5.1` and `5.2` back inside their week, as `gnss_convert` writes them since. SHA256 of the 60 files: [`outage_options_holdout.sha256`](outage_options_holdout.sha256).
  Lever arm -0.042, -0.354, -0.029 m.
- **Whole drives:** all 12, unchanged.
- **Pseudo tunnels:** 60 and 180 s without rover epochs, the drive from its beginning to 60 s after. None begins earlier than 60 s after the vehicle first exceeds 2 m/s.
  - *Stop:* begins 3 s, or half the stand if that is less, into a stand (at most 0.5 m/s) of at least 5 s.
  - *Moving:* begins on a grid of 10 s, not in a stand.
  - Within each kind and length a tunnel begins at least 60 s after the end of the last one.
- **Usable tunnel:** the RTK positions in the 60 s after it are within 10 m in the median. They are the same in all arms.
- **Usable whole drive:** position p50 of base or pair at most 10 m.

`scripts/analysis/replay_outages_holdout.py` places the tunnels, runs the arms and applies the rule (`list`, `run`, `score`).

## Rule for the pair

**Scores after the exit:** position error at the first epoch; position p95 from 5 s on; roll and pitch p95; heading p95 above 1 m/s. *Better* and *worse:* by more than 10 % and 1 m, 0.2 deg (tilt) or
0.5 deg (heading). Ratios are geometric means over the drives of the geometric means over their windows. Whole drives are scored as in the [options holdout](output_options_holdout.md#rule).

- **Fail at once:** a usable tunnel with a position p95 more than 5 times and 50 m above the base's; a heading p50 above 30 deg where the base has none; under 99 % of the epochs; another RTK stream;
  a usable whole drive with a position p95 more than twice and 5 m above the base's.
- **Undecided:** otherwise, fewer than 12 usable *stop* tunnels on 5 drives, or fewer than 25 usable *moving* tunnels on 6.
- **Pass:** all of the following; otherwise **fail.**
  1. *Stop* tunnels: error at the exit and position p95, ratio at most 0.70 each, and more better than worse.
  2. *Stop* tunnels: roll and pitch p95, ratio at most 0.90.
  3. *Moving* tunnels: exit error, position p95 and tilt p95, ratio at most 1.02 each, and not more worse than better, or worse on at most 5 %.
  4. *Moving* tunnels: heading p95, ratio at most 1.05.
  5. Whole drives: position p50 and p95, tilt p95 and heading p95, ratio at most 1.02 each, each worse on at most 2.

Pass: the pair joins the preset. Fail or undecided: both stay options. Run once, recorded whatever it is.

### On the development data

The same rule on the 296 usable tunnels of the development, 55 of which begin at a stop, and on its 74 whole inputs (54 drives without the receivers and IMUs counted apart): **pass**. **No evidence:** the options were made there,
and the limits for the tunnels were chosen with these figures at hand. Those for the whole drives were written before the two options had run together on them. No case of *fail at once* occurred.

| ratio (better / worse) | stop, 24 drives | moving, 41 drives | whole, 54 drives |
| --- | ---: | ---: | ---: |
| error at the exit; whole: position p50 | 0.05 (41 / 3) | 0.87 (53 / 14) | 0.98 (1 / 0) |
| position p95 | 0.04 (46 / 1) | 0.90 (33 / 7) | 0.93 (9 / 2) |
| roll and pitch p95 | 0.14 (37 / 3) | 0.96 (7 / 3) | 0.96 (2 / 0) |
| heading p95 | 0.29 (33 / 3) | 0.96 (17 / 5) | 0.99 (2 / 1) |

**Corrected on 2026-12-25, after the result below.** The heading row said 0.40 (35 / 6) and 1.00 (51 / 52) for the tunnels: the development script had used the IMU mounting angle of another input for many of them. The outcome
on the development data is the same. The holdout itself was scored by `replay_outages_holdout.py`, which does not have the error.

Worse on whole inputs: position p95 on `20240714_data00` with both IMUs (9.4 > 11.6 and 9.9 > 14.6 m), heading p95 on `HKMediumUrban1` (4.1 > 6.0 deg).

The trio on top of the pair would **fail at once** on one of these tunnels: `HKHarshUrban1` 186322, 180 s, position p95 56 > 1049 m.

## Result: undecided

Run once on 2026-12-25. Only **2 of the 21 *stop* tunnels (2 drives) and 6 of the 57 *moving* ones (2 drives)** are usable, where the rule asks for 12 on 5 and 25 on 6. The two options do not join the preset.

| ratio of the pair (better / worse) | stop, 2 windows | moving, 6 windows | whole, 12 drives |
| --- | ---: | ---: | ---: |
| error at the exit; whole: position p50 | 0.04 (2 / 0) | 0.57 (2 / 1) | 1.00 (0 / 0) |
| position p95 | 0.26 (1 / 0) | 1.01 (0 / 0) | 0.99 (0 / 0) |
| roll and pitch p95 | 0.14 (2 / 0) | 0.97 (0 / 0) | 1.00 (0 / 0) |
| heading p95 | 1.12 (0 / 0) | 0.87 (0 / 0) | 1.00 (0 / 0) |

- Nothing failed at once, and each of the five conditions is met on what is left. **That is not a pass:** eight tunnels on three drives carry no weight.
- On whole drives the pair changes nothing beyond the bands: no harm on 12 new drives, and no gain, as they have no long outage.
- The trio, not decided here, gives the same on the tunnels; on whole drives tilt p95 0.93 (1 / 1) and heading p95 0.97 (0 / 0).
- **The run was interrupted twice,** by a restart of the machine and by a time limit, and went on with the same script, binary and files. After the first stop it began anew, after the second it kept the finished windows.
  No score was read before the last window was done.

**Why so few.** In 70 of the 78 tunnels the RTK positions after the exit are 11 to 23 m off in the median, although the fused position on the whole drives has a median error of 0.07 to 0.34 m on ten of the twelve. The rule leaves such tunnels out, as made for places
without good signals, but here the signals are good. Looked at after the decision, on the first tunnel of `3.3`: after 60 s without rover epochs `gnss fuse` writes only code positions (status 1), for at least 5 minutes. With a gap of 2, 5, 10 or
20 s RTK is back at the first epoch; after 40 s it is not. So **the RTK filter itself does not come back after a long gap** on these data, before the output filter with the two options has a say. The cause was found later: a rejected FLOAT stays in the filter
([details and an option](navi776_techniques.md#rtk-after-a-long-outage---rtk-reseed-after-spp-gate)). The decision above stands.

These drives have now been looked at for this and cannot decide on the pair again.

## Other sets looked at on 2026-12-25

From public pages only. None can be used now.

| Set | For it | Against it |
| --- | --- | --- |
| [SensNav](https://github.com/dihe2012/SensNav-Dataset), car, January 2025, 6 drives of 14 to 38 min, CC BY-NC 4.0 | the best fit: Septentrio RINEX, station, three MEMS IMUs, lever arms, a real tunnel of 5.2 km | **downloads switched off** until the pictures are anonymised; attitude in the truth not confirmed |
| [UrbanV2X](https://polyu-taslab.github.io/UrbanV2X/download/) `hkstp_l_02`, `ek_s`, `ek_l`, 12 to 22 min, CC BY-NC-SA 4.0 | same car as three drives used here | still "To Be Released", no date |
| [gnssFGO](https://github.com/hz658832/gnssFGO), Aachen, Düsseldorf, Cologne, 78 min | real tunnels of 145 to 276 m, 3DM-GX5 | raw observations and station not confirmed; truth is the receiver's RTK, so none in the tunnels; terms of the data not stated |
| [SJTU_GVI](https://github.com/sjtuyinjie/SJTU_GVI), car, 5 drives of 2 to 6 min | F9P raw data, released | no station, IMU model, lever arm or truth system stated |
| [comma2k19](https://github.com/commaai/comma2k19), 33 h of motorway, MIT | large, raw u-blox | truth from the same GNSS data, 0.6 to 1.3 m; no station or lever arm |
| [TEX-CUP](https://radionavlab.ae.utexas.edu/texcup-desc/) | two drives of 2 h | file server answered 503 so far, not tried again; used for RTK tuning here |
| [ECMD](https://arclab-hku.github.io/ecmd/download/) | 81 drives, some in tunnels | no raw GNSS file on the download page |
| [Oxford RobotCar](https://arxiv.org/abs/2002.10152) | 72 traversals | site answered 503; raw observations not confirmed |

**[LUCOOP](https://data.uni-hannover.de/dataset/lucoop-leibniz-university-cooperative-perception-and-urban-navigation-dataset), Hannover, 9 December 2021, three vans, CC BY-NC 3.0:** downloaded on 2026-12-25 without its
LiDAR data, looked into, and **not usable** here. No solver ran on it.

- **No Doppler** in the rover files, although the README lists it. `--output-outage-return` needs it.
- **Two archives hold the wrong files.** `GNSS_raw_data/Reference_stations.zip` contains the GNSS file of vehicle 3, and `IMU/Vehicle3.zip` the IMU files of vehicle 2; both match the published checksums.
  So there is no station and no IMU of the third van. `Updates.zip` was not downloaded.
- **Only 770 s of IMU data** per van, at up to 6.3 m/s. By the rule above that gives 5 *stop* and 8 *moving* tunnels on 2 drives.

[MUN-FRL](https://mun-frl-vil-dataset.readthedocs.io/) has no car, and [awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets) no raw observations. The Google smartphone challenge could not be read beyond what is noted
[elsewhere](doppler_robust_holdout.md#candidates-on-2026-12-24).
