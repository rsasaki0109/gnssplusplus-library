# `--preset robot`: RTK between buildings at about 1 Hz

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

## What the preset does

It is `--preset low-cost` with these options, each of which can be overridden:

| Option | Effect |
|---|---|
| `--phase-motion-slip-threshold 0.05` | The phase changes of all satellites since the previous epoch must fit one displacement of the rover and one clock change. Only a signal more than 5 cm off that fit has slipped. Without such a fit the Doppler test is used |
| `--doppler-time-update-sigma 0.2` | The position is carried over from the previous epoch with the mean of both Doppler velocities, keeping its correlation with the ambiguities, instead of starting again from the single-point position |
| `--rtk-snr-elevation-mask 8 --rtk-snr-elevation-mask-adaptive 50` | Leaves out signals 8 dB weaker than this receiver usually has at that elevation: mostly reflections |
| `--low-ratio-guard-threshold 1e9 --low-ratio-min-fixed-ambiguities 8` | A FIX needs at least 8 fixed ambiguities |
| `--ratio sat-count` | Ratio threshold by number of satellites |
| `--max-consec-nonfix-reset 60` | Starts the ambiguities again after 60 epochs without a FIX |

The two new options are off by default and in every other preset, whose output is
unchanged.

## Results

FIX share of all epochs, and FIX epochs more than 0.5 m (horizontal) off the
reference trajectory. demo5 is RTKLIB EX 2.5.1 with the urban configurations it
ships.

| | Hong Kong robot, 1 Hz | 6 PPC drives, cut to 1 Hz | 6 PPC drives, 5 Hz |
|---|---:|---:|---:|
| `--preset robot` | 75.1 %, 0 wrong | 58.5 %, 2 wrong | 68.2 %, 20 wrong |
| `--preset low-cost` | 49.0 %, 1 | 58.4 %, 166 | 65.0 %, 991 |
| `--preset urban` | 45.3 %, 0 | 43.9 %, 10 | 55.6 %, 61 |
| demo5 `septentrio_urban` | 63.0 %, 8 | 63.5 %, 507 | 87.7 %, 2358 |
| demo5 `trimble_urban` | 63.7 %, 12 | 59.9 %, 255 | 75.5 %, 2116 |
| demo5 `f9p_urban` | 83.2 %, 5 | 59.0 %, 471 | not run |

On 39 runs of a robot in snow (FoMo dataset, another receiver) the preset fixes
95.0 % of the epochs, `--preset low-cost` 93.8 % and demo5 `septentrio_urban` 89.7 %. The
reference of these runs is itself more than 0.5 m off in places, so they say
nothing about wrong FIX.

## Limits

- **demo5 fixes more epochs on the PPC car drives**, by far at 5 Hz, and with
  `f9p_urban` on the Hong Kong log. What the preset has in every column is far
  fewer wrong FIX.
- The values were chosen on the Hong Kong and PPC logs, so those columns are not
  a blind test. FoMo came last and changed one choice: with the fixed C/N0 curve
  of a u-blox F9P (`--rtk-snr-elevation-mask-adaptive 0`) the Hong Kong log has
  88.0 % FIX, but the FoMo runs only 34.7 %.
- Zero wrong FIX is a count on one log, not a guarantee, and it depends on the
  values: with the F9P curve and a mask of 11 instead of 8 the same log has 142
  wrong FIX epochs.
- `--rtk-snr-elevation-mask 0` gives back some FIX epochs for more wrong ones:
  84.5 % with 0 wrong, 61.3 % with 4 and 69.9 % with 388 in the three columns.
- demo5's own Doppler slip test is off by default and on in the shipped urban
  configurations used here. With it off, `septentrio_urban` fixes 89.9 % of the
  Hong Kong log with 10 wrong.
- `gnss solve` only: `gnss live`, `gnss replay` and `gnss fuse` do not have it. `gnss fuse` takes two of its
  options, which [did not help its attitude](navi776_techniques.md#the-options-of---preset-robot-in-gnss-fuse).
