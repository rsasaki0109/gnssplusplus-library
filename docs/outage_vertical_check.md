# Check of `--output-outage-vertical`

**Result (2026-12-29): the option as it is now passes with both presets.** While GNSS is missing the height error falls by 53 to 82 %, and the horizontal
position and the pitch stay as they are. [Figures](#second-result).

The first form of the option had failed with *standard* ([first result](#result)), because it made the horizontal position worse, and was then changed.

<video src="../outage_height.mp4" poster="../outage_height.jpg" controls muted playsinline preload="metadata" width="100%" aria-label="Two model cars on a road cut open: while satellites are missing one sinks 8.8 m into the earth, the other stays within 1.7 m of the road"></video>

[Film](outage_height.mp4) (32 s, no sound): the PPC-Dataset Tokyo run1 (MIT licence, (c) 2025 Taro Suzuki) with `vehicle-attitude-outage` and an artificial outage of 180 s.
The height errors are those of the results, to scale. Both cars are drawn at the true horizontal position, where the results are up to 11 m off; the road is drawn straight, and
the town, the piers and the earth are a model. The example was picked because the effect is large; the figures of the check are below.
Made with `scripts/promo/outage_height/`.

The rule below was pushed after the six PPC-Dataset runs were scored, and before the option was run on any other drive.

**What the option does.** While GNSS is missing (neither a position nor a Doppler velocity for 2 s) the independent output filter takes the
velocity across the direction of travel as zero: a car follows the road. The direction of travel in the IMU frame is that of the
[mounting pitch estimator](mounting_pitch_check.md), squat included. The constraint waits until that angle has a sigma below 0.3 deg,
which takes some minutes above 5 m/s, and the angle is learnt only while GNSS velocities come. Off by default, in no preset.

**What was fixed on PPC.** The sigma: 0.3 m/s together with 1 deg of the speed, every 0.1 s, out of four settings (0.1, 0.3 and 1 m/s, and 0.3 m/s with the
1 deg). They differed little.

**Why it was tried.** To reduce the error of the *pitch* in an outage. It does not: that error is 0.1 to 0.2 deg already. What fell was the error
of the height, and the option is judged on that.

**On PPC** (development; medians over the outages that count, ratio and better/worse as defined below):

| Preset, outage | Height RMS | Ratio | Better / worse | Horizontal, pitch ratio |
| --- | ---: | ---: | ---: | ---: |
| standard, 60 s | 1.16 -> 0.75 m | 0.63 | 14 / 5 | 0.88, 0.95 |
| standard, 180 s | 3.23 -> 1.22 m | 0.30 | 9 / 1 | 0.98, 1.05 |
| outage, 60 s | 0.91 -> 0.65 m | 0.88 | 19 / 7 | 1.02, 0.96 |
| outage, 180 s | 1.33 -> 0.47 m | 0.41 | 18 / 1 | 0.93, 1.01 |

The limits were written before these figures. The score was then changed once: at first it was the error in the last 2 s of the outage, with which
*outage* failed here (60 s: height ratio 1.18 with 18 better and 5 worse; 180 s: horizontal 1.09). An error that happens to pass zero at that moment decides such
a ratio, so it is now the RMS over the outage. The figures are from the prototype with the same settings.

## Drives

All others at hand with truth, a base station and an IMU, in the conversions of the earlier checks: SmartPNT-POS, SmartPNT-MSF (one of its two IMUs, as in earlier
development), GICI-LIB, GREAT-MSF, UrbanNav Tokyo and Hong Kong. All were used before to develop other options, so this is weaker than a holdout.
**Not seen before the rule was fixed:** any run of the new option on them.

## Outages

- 60 and 180 s without rover epochs, in separate runs, several in one run. The first begins 360 s after the car first exceeds 2 m/s, the
  next ones 180 s after the end of the one before; each begins while the car moves and covers at least 200 m. The truth alone places them. GICI drives are mostly too short.
- **An outage counts** if, without the option, the mounting angle has a sigma below 0.3 deg at its begin and the height error in the 10 s before is at most 1 m
  in the median. The others say nothing about the constraint.

## Score

`scripts/analysis/check_outage_vertical.py` (`list`, `run`, `score`), with and without the option, on `vehicle-attitude` (*standard*) and
`vehicle-attitude-outage` (*outage*):

- RMS errors of the height and of the horizontal position in the outage;
- RMS of the pitch error in the outage, against its median in the 30 s before;
- height p95 of the uncut drives.

Ratios are geometric means over the drives of those over their outages, with floors of 0.1 m and 0.02 deg. Better and worse start at 10 %.

## Rule

One decision for each preset. **Pass** if all hold, for 60 s and for 180 s:

1. height: ratio at most 0.70 (*standard*) or 0.90 (*outage*), and more outages better than worse;
2. horizontal position and pitch: ratio at most 1.05 each;
3. no outage with a height error more than 3 times and 10 m above that without the option;
4. uncut drives, height p95: ratio at most 1.05, and not more worse than better (one is allowed).

**Undecided** with fewer than 12 outages or 5 drives at either length. **Fail** otherwise.

Whatever comes out is recorded here. The option enters no preset by it: `vehicle-attitude-outage` is
[frozen](outage_preset_holdout.md) until its own decision.

## Result

Run once, on 49 drives. Outages count on 34 to 37 of them. Medians over the outages that count:

| Preset, outage | Outages, drives | Height RMS | Ratio | Better / worse | Horizontal ratio | Better / worse | Pitch ratio |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| standard, 60 s | 262, 37 | 1.05 -> 0.42 m | 0.44 | 203 / 43 | 1.02 | 50 / 68 | 1.00 |
| standard, 180 s | 183, 34 | 5.81 -> 0.96 m | 0.18 | 161 / 14 | **1.08** | 35 / 69 | 1.00 |
| outage, 60 s | 435, 37 | 0.73 -> 0.32 m | 0.47 | 340 / 63 | 1.00 | 79 / 108 | 0.99 |
| outage, 180 s | 318, 36 | 3.13 -> 0.67 m | 0.22 | 287 / 23 | 1.03 | 51 / 83 | 0.99 |

| Uncut drives, height p95 | Ratio | Better / worse |
| --- | ---: | ---: |
| standard | 0.884 | 11 / 0 |
| outage | 0.949 | 9 / 0 |

- ***outage*: pass.** All four conditions hold at both lengths.
- ***standard*: fail,** by the horizontal ratio at 180 s alone.
- **The horizontal position pays a little with both presets.** More outages get worse than better in every row. The worst with *standard* went from
  3.4 to 60.5 m in 60 s and from 91.9 to 209.6 m in 180 s; with *outage*, from 9.6 to 45.2 m in 180 s. The cause is examined [below](#why-the-horizontal-position-got-worse).
- **The largest height errors** of the 180 s outages fell from 72 to 14 m (*standard*) and from 82 to 14 m (*outage*). No outage ran away by condition 3;
  the largest increase was 5.4 m (*standard*, 0.8 to 6.2 m).
- **The pitch does not change,** as on PPC.

The drives were used before to develop other options, and one score was changed on PPC before this run (above). A drive that was never used is still to come.

## Why the horizontal position got worse

Everything above is about the first form of the option (commit `5558d00b`). There the constraint corrected all states that are correlated with the vertical
velocity: tilt, accelerometer bias and the speed too. A road that is not quite as the constraint says then changes the speed: in the worst outage its RMS error
went from 13 to 38 m/s.

Four forms that correct less were tried on every second drive of the list above, in the order of their names (25 drives; outages count on 18). Horizontal
ratio, *standard*, 180 s: 1.10 for the first form, 1.10 without tilt and biases, 1.07 without the horizontal velocity and position, and 1.00 with **only the
height and the vertical velocity** corrected, whether or not the vertical accelerometer bias was too. The option now corrects those two only (a consider update:
the other states keep their uncertainty). On these 25 drives, first form -> new form:

| Preset, outage | Outages | Height ratio | Horizontal ratio | Horizontal better / worse |
| --- | ---: | ---: | ---: | ---: |
| standard, 60 s | 130 | 0.45 -> 0.45 | 1.09 -> 1.01 | 19 / 41 -> 2 / 6 |
| standard, 180 s | 99 | 0.19 -> 0.20 | 1.10 -> 1.00 | 16 / 43 -> 1 / 10 |
| outage, 60 s | 240 | 0.48 -> 0.48 | 1.05 -> 1.01 | 41 / 64 -> 3 / 10 |
| outage, 180 s | 179 | 0.24 -> 0.24 | 1.06 -> 1.00 | 26 / 51 -> 3 / 4 |

The price: where the first form happened to improve the horizontal position, the new one mostly does not.

## Second check

For the new form, on the other 24 drives. The outages, the score and the [rule](#rule) are unchanged, for both presets, and it is run once. This section is
pushed before the new form was run on any of them. The first form was judged on them, so they are not new data.

Drives: `20240709_data01_100c`, `20240712_data00_100c`, `20240715_data01_100c`, `20240718_data00_100c`, `20240718_data02_100c`, `20240719_data01_100c`, `Data02_20220309_rove_isa100c`, `Data04_20220315_rove_fsas`, `Data11_20221230_rove03_stim300`, `Data13_20211118_rove_isa100c`, `Data15_20200922_rove_fsas`, `Data17_20200617_rove_hg4930`, `Data19_20201214_rove_hg4930`, `GICI_1.1`, `GICI_2.1`, `GICI_3.1`, `GICI_3.3`, `GICI_4.2`, `GICI_5.1`, `HKDeepUrban1`, `HKMediumUrban1`, `MSF_20201027_campus02`, `MSF_20211012`, `Odaiba_trimble`.

### Second result

Run once. Outages count on 16 to 19 of the 24 drives. Medians over the outages that count:

| Preset, outage | Outages, drives | Height RMS | Ratio | Better / worse | Horizontal ratio | Better / worse | Pitch ratio |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| standard, 60 s | 132, 19 | 1.01 -> 0.45 m | 0.42 | 103 / 20 | 0.98 | 4 / 2 | 1.00 |
| standard, 180 s | 84, 16 | 6.04 -> 0.93 m | 0.18 | 76 / 7 | 0.99 | 3 / 3 | 1.00 |
| outage, 60 s | 195, 19 | 0.72 -> 0.33 m | 0.47 | 149 / 27 | 1.00 | 4 / 5 | 1.00 |
| outage, 180 s | 139, 18 | 2.94 -> 0.64 m | 0.22 | 125 / 11 | 0.99 | 2 / 3 | 1.00 |

Height p95 of the uncut drives: ratio 0.905 (*standard*) and 0.943 (*outage*), 5 better and none worse each. **Both pass.**

- **These 24 drives are the milder half.** The first form passes on them too: its horizontal ratio with *standard* at 180 s is 1.05 here, just within the limit,
  against 1.10 on the other half. So this check shows that the new form is good, not that the old one was bad; that is shown by the half on which the new form was chosen.
- **What it does confirm** is that the horizontal position is now left alone: 13 better and 13 worse outages over the four rows, against 113 and 129 with the first form.
- **The height can still get worse.** In one outage of 180 s with *standard* it went from 0.8 to 7.1 m, the largest increase. The largest errors fell from 68 to 14 m.
