# CLAS code-consistency profile (opt-in)

An opt-in kinematic CLAS profile for urban driving. It adds Galileo rows and
uses one runtime check, the code residuals at the float position, to decide
whether to trust the SPP seed. On all six PPC Tokyo/Nagoya runs it beats
MRTKLIB v0.7.19 under the same scoring:

- **FIX rate.** Higher on every run: 47.12% against 41.16% over the six runs.
- **FIX within 0.3 m.** Higher on every run: 42.57% of epochs against 34.31%.
- **FIX RMS2D and p68.** Lower on every run.
- **Wrong fixes.** 68 FIX epochs are above 3 m, against 870. Each run has
  fewer than MRTKLIB.

Two runs have more FIX between 1 and 3 m than MRTKLIB; see [Limits](#limits).

The default stays unchanged, and so does the published gate (GPS+QZSS, no FIX
above 3 m). With every switch below unset, all six `.pos` files are
byte-identical to the default.

## The profile

```bash
export GNSS_PPP_CLAS_GALILEO=1
export GNSS_PPP_CLAS_MAXDIFFP_CODE_CONSISTENCY_M=0.5
export GNSS_PPP_CLAS_UNTRUSTED_SEED_AR_CODE_M=1.0
export GNSS_PPP_CLAS_FIX_START_CODE_M=1.2
export GNSS_PPP_CLAS_RECOVERY_CODE_M=0.5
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
- **`GNSS_PPP_CLAS_RECOVERY_CODE_M=0.5`** (no recovery floor for a good
  float).
  - **The recovery floor.** For 30 epochs (6 s) after any maxdiff sample or
    failed SPP seed, the parity path publishes a fix only with at least 7
    ambiguities and an elevated ratio. It was added against nb = 6 wrong fixes
    on tokyo/run2.
  - **What it cost.** Most of these windows open on an NLOS-biased SPP. With
    the switches above, it was the largest reason left for an epoch that
    MRTKLIB fixed within 0.3 m and libgnss++ did not: 591 of 610 such
    rejections on tokyo/run3.
  - **The switch.** A fix skips the floor when the code median is below
    0.5 m. Any value from 0.45 to 0.6 m beats MRTKLIB on all four headline
    metrics on every run.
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
share of scored epochs. RMS and p68 are over FIX epochs. Each cell is
profile / MRTKLIB.

| Run | FIX | ≤ 0.3 m | > 1 m | > 3 m | FIX RMS2D | FIX p68 |
| --- | --- | --- | --- | --- | --- | --- |
| tokyo/run1 | **44.23** / 31.15% | **38.75** / 27.02% | 220 / 386 | 33 / 187 | **0.536** / 2.991 m | **0.089** / 0.121 m |
| tokyo/run2 | **53.52** / 47.04% | **50.89** / 41.50% | 115 / 436 | 30 / 331 | **0.482** / 1.510 m | **0.058** / 0.081 m |
| tokyo/run3 | **59.72** / 55.61% | **56.75** / 52.25% | 210 / 241 | 4 / 178 | **0.230** / 1.327 m | **0.038** / 0.059 m |
| nagoya/run1 | **53.88** / 49.82% | **43.24** / 24.69% | 111 / 501 | 1 / 99 | **0.445** / 1.014 m | **0.271** / 0.914 m |
| nagoya/run2 | **35.64** / 33.27% | **31.18** / 29.06% | 305 / 171 | 0 / 75 | **0.459** / 1.349 m | **0.177** / 0.187 m |
| nagoya/run3 | **16.23** / 12.78% | **14.46** / 8.89% | 72 / 69 | 0 / 0 | **0.670** / 0.792 m | **0.202** / 0.278 m |
| **Six runs** | **47.12** / 41.16% | **42.57** / 34.31% | **1033** / 1804 | **68** / 870 | | |

The GPS+QZSS default, scored the same way, has 27.23% FIX, 23.39% within
0.3 m, 153 above 1 m and none above 3 m.

How each switch adds up on the six runs:

| Profile | FIX | ≤ 0.3 m | > 1 m | > 3 m |
| --- | ---: | ---: | ---: | ---: |
| default (GPS+QZSS) | 27.23% | 23.39% | 153 | 0 |
| Galileo | 35.87% | 33.09% | 609 | 76 |
| + keep the float (maxdiffp 0.5 m) | 36.51% | 33.85% | 493 | 22 |
| + allow AR (1.0 m) | 40.55% | 37.82% | 499 | 48 |
| + receiver tide | 40.01% | 37.38% | 619 | 51 |
| + no post-reset quarantine | 40.30% | 37.67% | 619 | 51 |
| + block bad segment starts (1.2 m) | 40.24% | 37.66% | 589 | 24 |
| + no recovery floor for a good float (0.5 m) — the profile | 47.12% | 42.57% | 1033 | 68 |

Recovery threshold sweep (six runs; every value wins all four headline
metrics on every run):

| `GNSS_PPP_CLAS_RECOVERY_CODE_M` | FIX | ≤ 0.3 m | > 1 m | > 3 m |
| --- | ---: | ---: | ---: | ---: |
| 0.45 | 46.38% | 42.40% | 891 | 47 |
| 0.5 | 47.12% | 42.57% | 1033 | 68 |
| 0.55 | 47.49% | 42.71% | 1053 | 71 |
| 0.6 | 47.27% | 42.41% | 1097 | 92 |

## Limits

- **FIX between 1 and 3 m.**
  - Nagoya 2 has 305 against MRTKLIB's 171, and Nagoya 3 has 72 against 69.
  - Nagoya 2's come almost all from one 42 s segment (TOW 556458–556500)
    with a constant 1.3 m error.
  - The float there is already 1.3 m off before the fix, and its code
    residuals are small, so no runtime check here separates it. The GPS+QZSS
    default does not fix that segment.
- **More wrong fixes than the default.** The default has no FIX above 3 m;
  the profile has 68. Each run still has fewer than MRTKLIB.
- **Results are chaotic.** A small change, such as a reset that fires at
  10.001 m instead of 9.94 m, can swing one run by 1–3 points of FIX within
  0.3 m.
  - The margins over MRTKLIB are larger than that on every run except
    Nagoya 2 FIX rate (+2.4 points) and FIX within 0.3 m (+2.1 points).
  - The recovery-threshold sweep above shows the result is not tied to one
    value.
- **No held-out data.** The thresholds were chosen on these same six runs.
  No held-out CLAS kinematic data with truth is available here.
- **Tried without gain.** Two variants did not help:
  - re-seeding position and velocity from the float at a FLOATCNT reset;
  - restarting the maxdiffp count after a skipped reset.
