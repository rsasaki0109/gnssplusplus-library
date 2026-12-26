# Frozen holdout: `--preset vehicle-attitude-outage`

Decides whether [the preset for drives with tunnels](imu_fusion.md#with-tunnels---preset-vehicle-attitude-outage) loses the word *experimental*. The arms, the
choice of data and the rule are fixed here, on 2026-12-26. **The data are not here yet:** nothing was downloaded, and no estimator ran on any of them.
One decision, once; it is recorded whatever it is.

## First revision, 2026-12-26

Later on the same day, still without any of the data, the preset got a seventh option, `--output-rest-overrides-speed`, and with it the outage arm of this rule.

- **Why:** on a development tunnel the filter refused a stand-still for 50 s because of its own wrong speed, and the position ran away
  ([techniques](navi776_techniques.md#all-four-outage-options-together), "A stand-still the filter does not believe").
- **What changed here:** the commit and SHA256 of the binary, and the development figures. Data, windows, scores, limits and script are the same. The first version is in commit `29ac973`.
- **From now on** the arms stay as they are. A further change of the preset before the decision needs another dated revision, and none is possible once a file of the holdout has been opened.

## Second revision, 2026-12-26

Also on the same day, still without any of the data: the heading after a tunnel is now scored when the car does not move there.

- **Why:** the heading was scored above 1 m/s only. In a window without such an epoch nothing was left, and the script then took 180 deg for both arms. Both counted
  as reversed and as equal, so neither a gain nor a harm at rest could show.
- **What changed:** where the truth stays below 1 m/s for the whole 60 s, the heading is scored over all its epochs. A heading that was never latched still counts as 180 deg. Nothing else
  changed: arms, binary, data, windows, usable windows, limits and all other scores are the same. The version before is in commit `aaa87ea`.
- **Effect on the development data:** 6 of the 248 tunnels have such windows; they were run again. Heading p95 above 30 deg is now on 0 tunnels instead of 5 in the base arm; it was given as 6 instead of 11.
  The decision there is the same.
- **Earlier holdouts** used the old score. Their results stand as recorded and were not computed again.

## Arms

`gnss_fuse` built from `c0528a2`; the build used for the figures below has SHA256 `78deca9ce2c0694a8d5ad1bb7818bc6b0b89d8221a0e4bfcedde41f9b0e586dd`.
A build of the same commit elsewhere may have another one, which is then written down before the run. Both arms read the same files.

- **base:** `--preset vehicle-attitude`
- **outage:** `--preset vehicle-attitude-outage`

## Data

**First choice:** the UrbanV2X drives `hkstp_l_02` (722 s), `ek_s` (961 s) and `ek_l` (1302 s), Hong Kong, all three. On 2026-12-26 the
[download page](https://polyu-taslab.github.io/UrbanV2X/download/) still says "To Be Released" for them.
Conversion, station (SatRef) and terms as for the three UrbanV2X drives of the [options holdout](output_options_holdout.md#data).

**Otherwise,** car drives this repository has never used, with raw carrier phase and Doppler of the rover, a base station within 30 km, broadcast ephemerides, IMU, lever
arm, and truth with roll, pitch and heading from a better unit than the IMU under test. All usable drives of a set are taken, not a choice of them. Not allowed: GICI-LIB and every other
drive named in these documents as run before.

**Before the first estimator run** an addendum to this page is pushed: drives kept and excluded and why, lever arms, SHA256 of the converted files, and the tunnels that `list` prints.
Checks up to then use the truth, the IMU, the ephemerides and the observation files only. Drives released one by one are kept unread until the set is complete.

## Windows

- **Whole drives,** unchanged.
- **Pseudo tunnels:** 60 and 180 s without rover epochs, placed by the truth alone exactly as in the
  [last outage holdout](outage_options_holdout.md#arms-and-windows), at a stop and while moving.
- **Heading after a tunnel:** above 1 m/s, or at every epoch if the car never gets there (second revision).
- **Usable tunnel:** in the *whole* drive of the base arm, without the tunnel, the RTK positions of the 60 s after its end are within 10 m in the median. The signals are good enough there. The last holdout
  asked this of the run *with* the tunnel, and lost 70 of 78 tunnels because the RTK did not come back, which is what the new preset is for.
- **Usable whole drive:** position p50 of either arm at most 10 m.

## Rule

`scripts/analysis/score_outage_preset_holdout.py` places the tunnels, runs the arms and applies the rule (`list`, `run`, `score`). Scores after the exit, *better* and *worse*, and the ratios
(geometric means over the drives of those over their windows) as in the last outage holdout. Receivers or IMUs of one drive: the one with the lower noise
by its data sheet is taken, named in the addendum.

- **Fail at once,** on usable windows: a tunnel with a position p95 more than 5 times and 50 m above the base's; a whole drive with a position p95 more than twice and 5 m above it, or with a heading p50 above 30 deg where the base has none;
  under 99 % of the epochs.
- **Undecided:** otherwise, fewer than 12 usable tunnels, or tunnels on fewer than 3 drives.
- **Pass:** all of the following; otherwise **fail.** *Few* is at most 1, or a fifth of the windows if that is more.
  1. Tunnels, error at the exit and position p95: ratio at most 0.80 each, and more better than worse.
  2. Tunnels, roll and pitch p95 and heading p95: ratio at most 1.05 each.
  3. Tunnels: each of the four scores worse on few.
  4. Tunnels: not more than in the base arm with a position p95 above 50 m, nor with a heading p95 above 30 deg.
  5. Whole drives, position p50 and p95, roll and pitch p95, heading p95: ratio at most 1.10 each, each worse on few.

Another RTK stream is no failure here, because the preset restarts the RTK. Its position p95 on whole drives is in the result file and does not decide.

**What follows.** Pass: the help text and the documents name this holdout instead of *experimental*, with the number of drives, vehicles and cities. Fail or undecided: they say so. `--preset vehicle-attitude` and
the defaults change in no case.

**What a pass would not show:** three drives of one car in one city are few, and a pseudo tunnel lacks the poor signals at a real tunnel mouth.

### On the development data

The same rule, script and binary on 73 of the 86 development inputs (the second IMU of 13 drives left out), with at most one tunnel of each length and kind per input: **pass**. **This is no evidence:** the options were
chosen on these data, and the limits with these figures at hand.

| ratio (better / worse) | 231 usable tunnels of 248 | 73 whole inputs |
| --- | ---: | ---: |
| error at the exit; whole: position p50 | 0.19 (131 / 13) | 0.93 (3 / 1) |
| position p95 | 0.08 (195 / 12) | 0.86 (10 / 2) |
| roll and pitch p95 | 0.40 (78 / 5) | 0.97 (3 / 0) |
| heading p95 | 0.51 (75 / 7) | 0.96 (5 / 1) |

- Position p95 above 50 m on 5 tunnels instead of 90, heading p95 above 30 deg on 0 instead of 5. Nothing failed at once.
- The seventh option changed 7 of the 248 tunnels and 2 of the 73 whole inputs. Position p95 fell on all of them (`HKHarshUrban1` 373 to 55 m,
  `HKMediumUrban1` 130 to 8 m); one more tunnel counts as worse at the exit. The base arm, and the whole inputs that a separate test had shown not to change, were not run again.
- **The gain is smaller in Hong Kong,** where the first choice was recorded: 0.47, 0.26, 0.95 and 0.63 on 11 usable tunnels of 5 drives, none worse in position or heading. There 7 of 18 tunnels are not usable, so
  12 of the three drives are not certain.
- **How sharp the rule is with three drives:** three inputs drawn at random from the 73, 1500 times, leaving the smallest number of tunnels aside, meet every condition in 80 % of the draws. With a limit of 1.02
  on whole drives, as in the last holdout, it was 53 %: small changes of one drive decided. The limit was set to 1.10 for that reason.
