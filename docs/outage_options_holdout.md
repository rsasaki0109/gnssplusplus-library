# Draft rule: outage and start options

**A draft, not frozen.** Nothing in it has run on the data below. It is to decide whether options made after `gnss fuse --preset vehicle-attitude` may join the preset.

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
| tunnel of 60 s, any place / beginning at a stop | 41 / 9 | 9 / 7 |
| tunnel of 180 s, any place / beginning at a stop | 21 / 12 | 8 / 7 |
| starts after a stand of 20 s or more | 23 | 7 |

**Weak points:** one vehicle, one IMU model, one city; `5.1` and `5.2` hold over half of the windows, so scores are averaged per drive; the outages are made by leaving out rover epochs, without the poor signals at a real tunnel mouth.

## Arms and windows

Same files, one binary (commit and SHA256 to be added when this is frozen): **base** `--preset vehicle-attitude`; **pair** adds the two options; **all** adds the trio too.

- **Files:** those with Doppler, with the ephemeris times of `4.1`, `5.1` and `5.2` back inside their week, as `gnss_convert` writes them since. SHA256 to be added.
- **Whole drives:** all 12, unchanged.
- **Pseudo tunnels:** 60 and 180 s without rover epochs, the drive from its beginning to 60 s after. *Stop:* begins 2.5 to 3 s into a stand of at least 5 s, where the last did not end less than 60 s before;
  *moving:* a grid from 60 s after the first motion in steps of 10 s, the next one 60 s after the end of the last, without those that begin at a stand.
- **Usable tunnel:** the RTK positions in the 60 s after it are within 10 m in the median. They are the same in all arms.

## Rule for the pair

**Scores after the exit:** position error at the first epoch; position p95 from 5 s on; roll and pitch p95; heading p95 above 1 m/s. *Better* and *worse:* by more than 10 % and 1 m, 0.2 deg (tilt) or
0.5 deg (heading). Ratios are geometric means over the drives of the means over their windows. Whole drives are scored as in the [options holdout](output_options_holdout.md#rule).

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

### On the development tunnels

The same rule on the 296 usable tunnels of the development, 55 of which begin at a stop. **No evidence:** the options were made there, and the limits were chosen with these figures at hand. Conditions 1 to 4 are met, and
no case of *fail at once* occurred. Condition 5 has not been checked with the two options together.

| ratio (better / worse) | stop, 24 drives | moving, 41 drives |
| --- | ---: | ---: |
| error at the exit | 0.05 (41 / 3) | 0.87 (53 / 14) |
| position p95 | 0.04 (46 / 1) | 0.90 (33 / 7) |
| roll and pitch p95 | 0.14 (37 / 3) | 0.96 (7 / 3) |
| heading p95 | 0.40 (35 / 6) | 1.00 (51 / 52) |

The trio on top of the pair would **fail at once** on one of these tunnels: `HKHarshUrban1` 186322, 180 s, position p95 56 > 1049 m.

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

[MUN-FRL](https://mun-frl-vil-dataset.readthedocs.io/) has no car, and [awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets) no raw observations. The Google smartphone challenge could not be read beyond what is noted
[elsewhere](doppler_robust_holdout.md#candidates-on-2026-12-24).
