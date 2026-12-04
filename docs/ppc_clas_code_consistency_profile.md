# CLAS code-consistency profile (opt-in)

An opt-in kinematic CLAS profile for urban driving. It adds Galileo rows and
uses one runtime check, the code residuals at the float position, to decide
whether to trust the SPP seed. On the six PPC Tokyo/Nagoya runs it compares
with MRTKLIB v0.7.19 as follows:

- **More accurate FIX.** The share of epochs with a FIX within 0.3 m is
  37.66%, against 34.31% for MRTKLIB.
- **Far fewer wrong fixes.** 24 FIX epochs are above 3 m, against 870.
- **Lower FIX error on every run.** FIX RMS2D and p68 are lower on all six
  runs.
- **Close on the hardest runs.** Tokyo 3 and Nagoya 2 are within the
  run-to-run noise of the profile; see [Limits](#limits).

The default stays unchanged, and so does the published gate (GPS+QZSS, no FIX
above 3 m). With every switch below unset, all six `.pos` files are
byte-identical to the default.

## The profile

```bash
export GNSS_PPP_CLAS_GALILEO=1
export GNSS_PPP_CLAS_MAXDIFFP_CODE_CONSISTENCY_M=0.5
export GNSS_PPP_CLAS_UNTRUSTED_SEED_AR_CODE_M=1.0
export GNSS_PPP_CLAS_FIX_START_CODE_M=1.2
export GNSS_PPP_CLAS_POST_RESET_RATIO_FLOOR=0
export GNSS_PPP_CLAS_RECEIVER_TIDE=1
```

Run `gnss_ppp` exactly as in the [validation note](ppc_clas_validation.md):
the candidate command plus its parity environment.

## What the switches do

The **code median** is the median absolute prefit residual of the L1 DD code
rows at the predicted float position. It is computed on every epoch before
the filter update. When the float is right, it is about 0.3–0.5 m even in
the city. When the float has drifted, it grows with the offset.

- **`GNSS_PPP_CLAS_GALILEO=1`.** Adds Galileo E1/E5a rows; see the
  [Galileo note](ppc_clas_galileo_opt_in.md).
- **`GNSS_PPP_CLAS_MAXDIFFP_CODE_CONSISTENCY_M=0.5`** (keep the float).
  - **The watchdog.** The kinematic maxdiffp watchdog resets the filter to
    SPP after more than five epochs with the float over 10 m from SPP.
  - **When it is wrong.** In the six runs, about 15% of its 1,900 resets
    replaced a float within 1.5 m of the truth with an SPP seed more than
    5 m off: NLOS pulls SPP, not the float.
  - **The check.** The code median separates the two cases (AUC 0.82). The
    reset is skipped while it is below 0.5 m.
  - **Example.** tokyo/run3, TOW 181236: a reset to such a seed started a
    4 m wrong-fix cluster.
- **`GNSS_PPP_CLAS_UNTRUSTED_SEED_AR_CODE_M=1.0`** (allow AR).
  - **The suppression.** The parity path does not attempt AR on an epoch
    whose SPP seed is untrusted. This was added against a stable 12 m wrong
    fix on nagoya/run2.
  - **What triggers it.** Almost every such epoch is a single maxdiff sample:
    float more than 10 m from SPP. On tokyo/run2 that was 30% of all epochs.
  - **What was lost.** Where MRTKLIB fixed within 0.3 m and libgnss++ did
    not, the libgnss++ float was itself within 0.3 m about half the time.
  - **The switch.** AR is attempted when the code median is below 1.0 m.
- **`GNSS_PPP_CLAS_FIX_START_CODE_M=1.2`** (block bad segment starts).
  - **The check.** A fix that would start a FIX segment is published as FLOAT
    when the code median is above 1.2 m. The AR result stays internal, as
    for the post-reset quarantine.
  - **Why.** The remaining wrong fixes follow a float that converged metres
    away, for example 2.6 m on tokyo/run3 at TOW 182329.
  - **Effect.** This halves the FIX epochs above 3 m and costs no correct
    FIX.
- **`GNSS_PPP_CLAS_POST_RESET_RATIO_FLOOR=0`** (no quarantine).
  - **The quarantine.** It holds back FIX publication after a reset that saw
    a maxdiff sample, until the next full reset.
  - **Why it is off.** With this profile it blocked 169 fixes, 168 of them
    within 0.3 m.
- **`GNSS_PPP_CLAS_RECEIVER_TIDE=1`** (tide in the geometry).
  - **The switch.** Adds the receiver tide displacement to the geometric
    range, as MRTKLIB's `clas_osr_zdres()` does.
  - **Why.** Without it the Tokyo 2 and 3 FIX positions carry a +5–10 cm
    east bias against the reference, also in the GPS+QZSS default. With it,
    FIX p68 falls below MRTKLIB's on every run.

The switches are described in `ppp_env_overrides.hpp`.

## Scoring

`scripts/experiments/ppc/score_ppc_clas_vs_mrtklib.py` scores `.pos`
directories and MRTKLIB NMEA output under the same rules:

- **Matching.** Epochs are matched to `reference.csv` within 0.15 s.
- **Skip.** The first 60 matched epochs of each run are discarded.
- **FIX.** libgnss++ status 6, or GGA quality 4.
- **p68.** `numpy.percentile(h_fix, 68)`.
- **Same as MRTKLIB.** These rules follow MRTKLIB's `compare_ppc.py`.

**Datum alignment.** CLAS positions are in the current epoch of the Japanese
datum. The Nagoya reference is JGD2011 at its original epoch.

- **With `--semidyna`.** Given GSI's `SemiDyna2024.par`, the script removes
  the current-minus-original shift from the Nagoya errors of both solvers:
  E +0.37 m, N −0.23 m.
- **Tokyo.** Its reference already matches; Tokyo needs no shift.
- **Why it matters.** Without the alignment every Nagoya FIX carries about
  0.43 m of datum offset. Then "within 0.3 m" is near 0% for both solvers,
  as in the older tables.

MRTKLIB v0.7.19 was built from its tag and run with its
`scripts/benchmark/run_benchmark.py --mode clas` on the same L6 files.

```bash
python3 scripts/experiments/ppc/score_ppc_clas_vs_mrtklib.py \
    --dataset PPC-Dataset --semidyna SemiDyna2024.par \
    profile=lib:<profile .pos dir> mrtklib=nmea:<MRTKLIB NMEA dir>
```

## Results

Datum-aligned, against MRTKLIB v0.7.19. "≤ 0.3 m" is FIX within 0.3 m as a
share of scored epochs. RMS and p68 are over FIX epochs.

| Run | FIX | ≤ 0.3 m | > 1 m | > 3 m | FIX RMS2D | FIX p68 |
| --- | --- | --- | --- | --- | --- | --- |
| tokyo/run1 | 33.40 / 31.15% | **31.47** / 27.02% | 96 / 386 | 17 / 187 | **0.418** / 2.991 m | **0.063** / 0.121 m |
| tokyo/run2 | 44.79 / 47.04% | **43.22** / 41.50% | 24 / 436 | 4 / 331 | **0.230** / 1.510 m | **0.078** / 0.081 m |
| tokyo/run3 | 51.98 / 55.61% | 50.95 / **52.25%** | 115 / 241 | 3 / 178 | **0.310** / 1.327 m | **0.036** / 0.059 m |
| nagoya/run1 | 47.87 / 49.82% | **40.59** / 24.69% | 2 / 501 | 0 / 99 | **0.289** / 1.014 m | **0.262** / 0.914 m |
| nagoya/run2 | 33.23 / 33.27% | **29.41** / 29.06% | 297 / 171 | 0 / 75 | **0.457** / 1.349 m | **0.177** / 0.187 m |
| nagoya/run3 | 14.77 / 12.78% | **13.51** / 8.89% | 55 / 69 | 0 / 0 | **0.607** / 0.792 m | **0.200** / 0.278 m |
| **Six runs** | 40.24 / 41.16% | **37.66** / 34.31% | **589** / 1804 | **24** / 870 | | |

Each cell is profile / MRTKLIB. The GPS+QZSS default, scored the same way,
has 27.23% FIX, 23.39% within 0.3 m, 153 above 1 m and none above 3 m.

How each switch adds up on the six runs:

| Profile | FIX | ≤ 0.3 m | > 1 m | > 3 m |
| --- | ---: | ---: | ---: | ---: |
| default (GPS+QZSS) | 27.23% | 23.39% | 153 | 0 |
| Galileo | 35.87% | 33.09% | 609 | 76 |
| + keep the float (maxdiffp 0.5 m) | 36.51% | 33.85% | 493 | 22 |
| + allow AR (1.0 m) | 40.55% | 37.82% | 499 | 48 |
| + receiver tide | 40.01% | 37.38% | 619 | 51 |
| + no post-reset quarantine | 40.30% | 37.67% | 619 | 51 |
| + block bad segment starts (1.2 m) — the profile | 40.24% | 37.66% | 589 | 24 |

## Limits

- **Results are chaotic.** A small change, such as a reset that fires at
  10.001 m instead of 9.94 m, can swing one run by 1–3 points of FIX within
  0.3 m.
  - Tokyo 3 (50.95% against 52.25%) and Nagoya 2 (29.41% against 29.06%) are
    inside that noise.
  - Without the tide switch, Tokyo 3 reaches 52.43%. FIX p68 then loses to
    MRTKLIB on Tokyo 2, Tokyo 3 and Nagoya 2.
  - What holds across all variants is the six-run share of FIX within 0.3 m
    (37–38% against 34%) and the wrong-fix count (an order of magnitude
    fewer).
- **The raw FIX rate is still lower than MRTKLIB's** on four runs. Most of
  MRTKLIB's extra FIX are above 0.3 m.
- **Nagoya 2 has more FIX epochs above 1 m than MRTKLIB** (297 against 171).
  They are all below 3 m.
- **Nagoya 3 FIX RMS2D is above the default's** (0.607 against 0.163 m).
  The default fixes fewer epochs there.
- **No held-out data.** The thresholds were chosen on these same six runs.
  No held-out CLAS kinematic data with truth is available here.
- **Tried without gain.** Two variants did not help:
  - re-seeding position and velocity from the float at a FLOATCNT reset;
  - restarting the maxdiffp count after a skipped reset.
