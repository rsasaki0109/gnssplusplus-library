# `--preset robot`: RTK between buildings

```bash
gnss solve --rover rover.obs --base base.obs --nav nav.rnx --preset robot --out track.pos
```

For a rover that drives between buildings and should rather say FLOAT than give
a wrong FIX.

## What was wrong

RTKLIB demo5 fixed many more epochs than libgnss++ on the log of a small robot
in Hong Kong (62 min, 1 Hz). Most of the gap came from our own cycle-slip test:
it predicts each satellite's carrier phase from its Doppler, and a rover that
speeds up or brakes between two epochs breaks that prediction on all satellites
at once. The solver then threw away ambiguities that had not slipped.

The rest came from single satellites with a biased phase. One of them is enough
to keep the integers of all satellites from resolving, and the solver had no way
to do without it: on this log, leaving out one satellite turned stretches of
minutes without any FIX into FIX throughout.

On car drives logged at 5 Hz demo5 was still ahead. The reasons:

- **The third band was never used.** The RINEX reader kept two bands per
  satellite, so `--enable-l5` had nothing to work with.
- **The position started again from the single-point position**, up to 80 m off
  in height, whenever the Doppler of one epoch gave no velocity.
- **Interference on L1** weakened all satellites by 15 dB at once in Tokyo, and
  the C/N0 mask took all of them for reflections.
- Ambiguities that had become certain of a wrong value stayed there for minutes.
- QZSS had a reference satellite of its own, and one satellite had to serve as
  reference on all bands, which costs double differences when few are left.

## What the preset does

It is `--preset low-cost` with these options, each of which can be overridden:

| Option | Effect |
|---|---|
| `--phase-motion-slip-threshold 0.05` | The phase changes of all satellites since the previous epoch must fit one displacement of the rover and one clock change. Only a signal more than 5 cm off that fit has slipped. Without such a fit the Doppler test is used |
| `--doppler-time-update-sigma 0.2` | The position is carried over from the previous epoch with the mean of both Doppler velocities, keeping its correlation with the ambiguities, instead of starting again from the single-point position |
| `--doppler-time-update-coast 10` | While the Doppler gives no velocity, goes on with the last one for up to 10 s |
| `--enable-l5` | Uses the third band: L5, E5a, BeiDou B2a or B3I (`--no-l5`: two bands) |
| `--share-reference-satellites` | GPS and QZSS share a reference satellite, chosen for each band apart |
| `--rtk-snr-elevation-mask 10 --rtk-snr-elevation-mask-adaptive 50 --rtk-snr-elevation-mask-common-drop` | Leaves out signals 10 dB weaker than this receiver usually has at that elevation, mostly reflections. What all satellites have lost together does not count |
| `--max-phase-innovation 1` | Leaves out a phase more than 1 m off its prediction, and restarts its ambiguity when that happens twice in a row |
| `--process-noise-ambiguity 1e-5` | Keeps the ambiguities open to correction (1e-8 otherwise) |
| `--hold-fix-max-update-nis-per-obs 5` | Does not hold integers that disagree with the filter |
| `--max-float-prefit-rms 0 --max-float-prefit-max 0` | Without the restart of low-cost after a large residual, which takes the position from the single-point solution |
| `--ar-leave-out-sats 3` | When the ambiguities of all satellites together do not resolve, solves again without one satellite at a time, up to 3 of them. All sets that resolve must give the same position, and the same correction of the float position for 3 s, before it is a FIX |
| `--min-ar-lock-epochs 3` | A signal takes part 3 epochs after a slip instead of 5 |
| `--low-ratio-guard-threshold 1e9 --low-ratio-min-fixed-ambiguities 8` | A FIX needs at least 8 fixed ambiguities |
| `--low-count-rescue-ratio 5 --low-count-rescue-min-fixed 5 --low-count-rescue-max-history-speed 30 --low-count-rescue-four-ratio 20` | or 5 to 7 with a ratio of at least 5, or 4 with one of at least 20, and a plausible distance from the last FIX |
| `--ratio sat-count` | Ratio threshold by number of satellites |
| `--max-consec-nonfix-reset 60 --nonfix-reset-min-sats 10` | Starts the ambiguities again after 60 epochs without a FIX, once at least 10 satellites are there to do it with |

The options written for this preset are off by default and in every other preset, whose output is
unchanged.

## Results

FIX share of all epochs, and FIX epochs more than 0.5 m (horizontal) off the
reference trajectory. demo5 is RTKLIB EX 2.5.1 with the urban configurations it
ships.

| | Hong Kong robot, 1 Hz | 6 PPC drives, cut to 1 Hz | 6 PPC drives, 5 Hz |
|---|---:|---:|---:|
| `--preset robot` | **99.1 %, 0 wrong** | **81.4 %**, 245 wrong | **88.8 %, 1003 wrong** |
| `--preset robot` before the third band | 97.9 %, 0 | 64.5 %, 19 | 72.3 %, 22 |
| `--preset low-cost` | 49.0 %, 1 | 58.4 %, 166 | 65.0 %, 991 |
| `--preset urban` | 45.3 %, 0 | 43.9 %, 10 | 55.6 %, 61 |
| demo5 `septentrio_urban` | 63.0 %, 8 | 63.5 %, 507 | 87.7 %, 2358 |
| demo5 `trimble_urban` | 63.7 %, 12 | 59.9 %, 255 | 75.5 %, 2116 |
| demo5 `f9p_urban` | 83.2 %, 5 | 59.0 %, 471 | not run |

Within 10 cm of the reference, as a share of all epochs: at 5 Hz 68.3 % for the
preset, 65.4 % for `septentrio_urban` and 56.5 % for `trimble_urban`; at 1 Hz
62.4 %, 44.7 % and 44.4 %.

The six drives at 5 Hz, FIX and wrong FIX epochs:

| | nagoya 1 | nagoya 2 | nagoya 3 | tokyo 1 | tokyo 2 | tokyo 3 |
|---|---:|---:|---:|---:|---:|---:|
| `--preset robot` | 88 %, 13 | 72 %, 868 | **94 %**, 14 | **90 %, 93** | **93 %**, 5 | **94 %**, 10 |
| demo5 `septentrio_urban` | **92 %, 0** | **84 %**, 1928 | 89 %, **7** | 79 %, 422 | 89 %, **1** | 93 %, **0** |

On 39 runs of a robot in snow (FoMo dataset, another receiver), which had no part
in choosing the values added for 5 Hz, the preset fixes 96.8 % of the epochs
(96.1 % before), demo5 `trimble_urban` 96.4 %, `f9p_urban` 95.4 % and
`septentrio_urban` 89.7 %. The reference of these runs is itself more than 0.5 m
off in places, so they say nothing about wrong FIX.

## Limits

- **demo5 `septentrio_urban` still fixes more on two of the six drives at 5 Hz**
  (nagoya 1 and 2), and the total is only 1.1 points apart.
- **More FIX came with more wrong FIX**: 1003 epochs at 5 Hz instead of 22, and
  245 at 1 Hz instead of 19. Most are on nagoya 2. There
  demo5 and the preset agree within 2 to 7 cm for minutes at positions 0.3 to
  0.7 m off the reference, so part of them may be the reference; they are
  counted as wrong for both.
- The values were chosen on the Hong Kong and PPC logs, so those columns are not
  a blind test. FoMo decided one of them: before satellites were left out, the
  FoMo runs had only 34.7 % FIX with the fixed C/N0 curve of a u-blox F9P
  (`--rtk-snr-elevation-mask-adaptive 0`).
- Zero wrong FIX is a count on one log, not a guarantee, and it depends on the
  values: before satellites were left out, the F9P curve and a mask of 11 instead
  of 8 gave 142 wrong FIX epochs on the same log.
- demo5's own Doppler slip test is off by default and on in the shipped urban
  configurations used here. With it off, `septentrio_urban` fixes 89.9 % of the
  Hong Kong log with 10 wrong.
- `gnss solve` only: `gnss live`, `gnss replay` and `gnss fuse` do not have it. `gnss fuse` takes two of its
  options, which [did not help its attitude](navi776_techniques.md#the-options-of---preset-robot-in-gnss-fuse).
