# Check of `--output-outage-vertical`

The rule below is pushed after the six PPC-Dataset runs were scored, and before the option was run on any other drive.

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
