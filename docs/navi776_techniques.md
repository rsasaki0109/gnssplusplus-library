# navi.776 techniques (Motooka 2026, GSDC 2023-24 winner)

Introduction of three techniques from "Optimized GNSS/INS Integration with
Time Synchronization for High-Accuracy Smartphone Positioning" (NAVIGATION
Vol. 73, navi.776) into the KF/RTK path. Branch:
`feature/navi776-gnss-ins-techniques`. All knobs default-OFF and
bit-identical when off (verified: tokyo run1 first 1200 epochs, md5-equal
.pos against the pre-change binary).

Cycle-slip detection and NIS gating from the paper were not ported — this
library's existing implementations are already a superset.

## A. Innovation-based adaptive measurement variance

`RTKConfig::enable_adaptive_measurement_noise` (+ `--rtk-adaptive-noise`
on gnss_solve / gnss_fuse / ppc-demo).

Paper recursion `R <- a*R + (1-a)*(vv' - HPH')`, diagonal only, applied at
the **single-difference** level: the per-satellite EWMA of
`v^2 - HPH_ii - ref_var` replaces the model satellite variance fed into
`buildDoubleDifferenceCovariance`, clamped to
`[min_scale, max_scale] * model_variance` (model = varerr x SNR x NLOS, so
elevation trends stay the backbone). Reference-side variance stays at the
model value, keeping the DD block's correlated part known and the block PD
by construction. Keying is per satellite/frequency/kind, so the memory
survives reference switches. alpha: phase 0.9, code 0.5 (paper values).
Slip resets the phase entry; reacquisition clears the tracker; gate-rejected
epochs never adapt.

### Gate A result (2026-07-27, same binary, full runs, canonical flags*)

| run | variant | fix% | 50cm-matched% | official% | p95_h m |
|---|---|---|---|---|---|
| tokyo1 | OFF | 86.71 | 82.63 | 68.97 | 1.381 |
| tokyo1 | ON (paper defaults) | 84.78 | 84.38 | 69.33 | 1.891 |
| tokyo1 | ON2 (max-scale 4) | 84.37 | 82.89 | 68.90 | 1.857 |
| tokyo3 | OFF | 81.82 | 87.09 | 77.54 | 0.883 |
| tokyo3 | ON | **86.12** | **90.37** | 77.36 | 0.998 |
| tokyo3 | ON2 | 85.45 | 89.45 | 77.23 | 1.147 |
| nagoya1 | OFF | 86.42 | 80.34 | 54.12 | 0.755 |
| nagoya1 | ON | 76.15 | 79.95 | 51.44 | 1.869 |
| nagoya1 | ON2 | 75.91 | 79.81 | 51.17 | 1.848 |

\* `ppc-demo --solver rtk --preset low-cost --ratio 2.4
--max-subset-ar-drop-steps 18 --rtk-snr-weighting --no-arfilter
--max-epochs -1`

**Verdict: mixed-negative as a blanket default — flag stays OFF.**
tokyo3 is a clear win (fix +4.30 pp, 50cm +3.28 pp), tokyo1 trades fix for
50cm score, nagoya1 collapses (fix −10.3 pp, p95_h +147%). The one
permitted retune (max_variance_scale 25 → 4) did not rescue nagoya and
slightly hurt tokyo, so the ceiling is not the driver: on the 9.4 km
MEIJOBASE baseline the innovation stream contains real DD model error
(ionosphere), which the tracker faithfully absorbs into R, loosening the
filter exactly where the model needs to stay strict. The mechanism matches
the paper's context — short smartphone baselines with device-quality noise
as the dominant innovation source. Usable as an opt-in for short-baseline
urban runs; do not enable on long baselines.

### A3 follow-up: baseline-length gate (`adaptive_noise_max_baseline_m`)

`--rtk-adaptive-noise-max-baseline <m>` (0 = no gate): adaptation is
active only while the float baseline is at or below the threshold,
evaluated on the prior state each epoch. With the gate at 1000 m
(same binary, full runs, vs the same OFF baselines as gate A):

| run | variant | fix% | 50cm-matched% | official% | p95_h m | wall s |
|---|---|---|---|---|---|---|
| tokyo1 | OFF | 86.71 | 82.63 | 68.97 | 1.381 | 73.5 |
| tokyo1 | gated ON | **87.16** | 82.26 | 68.38 | 1.381 | 83.6 |
| tokyo3 | OFF | 81.82 | 87.09 | 77.54 | 0.883 | 218.1 |
| tokyo3 | gated ON | **83.09** | **88.57** | 77.56 | 0.880 | 234.1 |
| nagoya1 | gated ON | bit-identical to OFF (md5-equal .pos) | | | | |

**Verdict: PASSES the gate bar on all three runs** — fix +0.45 pp
(tokyo1) / +1.27 pp (tokyo3) / unchanged (nagoya1), p95_h flat
everywhere, nagoya1 exactly neutralized. The gate also fires on tokyo
SPP-reseed excursions (transient float baselines > 1 km), which
incidentally stops the tracker from learning during resets — that is why
gated tokyo1 beats ungated ON on fix by 2.4 pp. Cost: the ungated 50cm
gains shrink (tokyo1 +1.75 -> -0.37 pp; tokyo3 +3.28 -> +1.48 pp), and
wall +7-14%% from the extra bookkeeping. Recommended opt-in:
`--rtk-adaptive-noise --rtk-adaptive-noise-max-baseline 1000`.
The feature remains default-OFF pending a user decision on making this
combination a preset.

Other follow-up candidates (not pursued): phase-only adaptation,
per-system alpha.

## B. SD Doppler observation rows (velocity observability)

`RTKConfig::enable_doppler_measurement_rows` (+ gnss_fuse
`--tc-doppler-rows`, `--tc-doppler-sigma`; requires `--tc-velocity-states`).

Rover-only between-satellite SD Doppler rows in the RTK measurement update,
same observation model as FGO's opt-in `SingleDifferenceDopplerFactor`
(sigma 0.2 m/s). Receiver clock drift cancels in the between-satellite
difference; rows touch only the M4 velocity tail states (force-active mask
already in place), never ambiguities/AR/slip/locks. Doppler rows carry a
per-row outlier threshold (m/s domain) instead of the metre-domain scalar.
Rows are skipped until the first INS position/velocity time update
initializes the velocity covariance.

### Gate B result (2026-07-27, same binary, full runs)

Both arms `--tc-closed-loop --tc-velocity-states` + canonical RTK knobs +
per-city lever arm; scored on the `--rtk-pos-out` stream. OFF numbers
reproduce docs/tight_coupling.md's M4 table exactly (77.36/75.75/7.53 on
tokyo1), confirming measurement consistency.

| run | variant | fix% | 50cm-matched% | official% | p95_h m |
|---|---|---|---|---|---|
| tokyo1 | OFF (M4) | 77.36 | 75.75 | 70.07 | 7.53 |
| tokyo1 | ON (sigma 0.2) | 78.24 | 74.17 | 71.36 | 10.05 |
| tokyo1 | ON2 (sigma 0.5) | **78.39** | **76.20** | **72.66** | 8.23 |
| tokyo3 | OFF | 78.52 | 79.23 | 74.69 | 4.69 |
| tokyo3 | ON | 76.11 | 72.80 | 69.96 | 11.01 |
| tokyo3 | ON2 | 79.50 | 77.53 | 73.85 | 6.97 |
| nagoya1 | OFF | 78.27 | 74.39 | 55.46 | 9.66 |
| nagoya1 | ON | 78.14 | 69.26 | 53.30 | 10.37 |
| nagoya1 | ON2 | 73.27 | 63.81 | 45.91 | 9.92 |

**Verdict: mixed-negative as a blanket default — flag stays OFF.**
The paper sigma (0.2 m/s) over-constrains automotive urban Doppler:
50cm/p95 regress everywhere. The retune (sigma 0.5) turns tokyo1 into a
near-clean win (fix +1.03 pp, 50cm +0.46 pp, official +2.59 pp; only p95_h
+9% fails the bar) and improves tokyo3 fix (+0.98 pp) at small accuracy
cost, but nagoya1 regresses badly under both sigmas. Pattern mirrors gate
A: on the 9.4 km baseline the extra velocity coupling propagates
model-error-driven velocity into the position/ambiguity block through the
INS reanchor loop. Usable as an opt-in on short-baseline runs (sigma 0.5
recommended over the paper's 0.2); do not enable on long baselines.

## C. Offline GNSS-IMU time-offset search

Machinery: `ImuSeries::shiftTime` (week-rollover-safe), `gnss_fuse
--imu-time-offset <s>` (applied at load, 0.0 = guarded exact no-op, OFF
bit-identity verified), per-run `imu_time_offset_score:` stdout line
(J(dt) = mean squared Kalman position correction accumulated ONLY on
INS-time-update epochs), and `scripts/search_imu_time_offset.py`
(coarse 100 ms -> fine 20 ms, coverage guard, boundary warning;
`--coarse-fine off` gives the paper-faithful 101-candidate sweep).

### Gate C result (2026-07-27, 3000-epoch prefixes, closed-loop coupling)

| window | argmin dt | J spread across candidates | shape |
|---|---|---|---|
| tokyo run1 | -0.32 s | 0.063 vs 0.16 m^2 | bimodal noise (two solution branches, no convexity) |
| tokyo run3 | -0.30 s | 0.0143-0.0166 m^2 (1.16x) | flat |
| nagoya run1 | -0.90 s | 0.504-0.665 m^2 (1.32x) | flat, argmin near boundary |

**Verdict: null result — no reliable time offset detectable; the applied
offset stays 0.0.** The pre-registered acceptance criteria (locally convex
J around the argmin, two-window agreement) fail on every window: the
tokyo1 curve is a bimodal fix-branch lottery, tokyo3/nagoya1 are flat to
within run-to-run noise. Two causes, both expected in hindsight: (1) the
PPC-Dataset's Septentrio mosaic-X5 + tactical IMU logging is
hardware-synchronized, so the true offset is ~0 and there is no signal to
find; (2) the M3 closed loop re-anchors the INS at RTK's own posterior
every epoch, so a mistimed IMU only perturbs one ~0.2 s mechanization
interval per update — J barely responds even to a +/-1 s shift. The
paper's method needs an unanchored GNSS/INS EKF over device-quality data
(its smartphone context) to make J sharply dt-sensitive.

### ESKF / precomputed-solution extension (2026-07-27)

The adapter and non-RTK scoring path are now implemented:

- `gnss_fuse --gnss-pos <solution.pos>` feeds a precomputed LibGNSS++ or
  RTKLIB position/velocity stream directly to `LooseCouplingProcessor`; raw
  rover/base observations and navigation data are not required.
- `Solution::loadFromFile()` accepts RTKLIB calendar-time LLH rows and
  converts their full NEU position/velocity covariance to ECEF.
- `--imu-format rtklibexplorer-sf` loads the upstream GPST-referenced Unix
  timestamps, converts acceleration g to m/s2, and preserves gyro rad/s.
  `--imu-misalignment-rpy-deg` applies upstream `Euler_to_CTM` followed by
  FRD-to-FLU conversion.
- In this path, J uses only the accepted GNSS **position-update injection**,
  captured before the same-epoch velocity update. This avoids contaminating
  the position-correction objective with velocity-update cross-covariance.
  `--imu-time-offset-score-start-epoch` permits a warm-up prefix followed by
  a disjoint scoring window.
- `search_imu_time_offset.py` accepts `--gnss-pos`, `--imu`, the format and
  mounting arguments while retaining its original RTK-data-dir interface.

Validation used upstream `rtklibexplorer/GNSS_IMU` at commit
`a6d74e83f35636859c2cb9a3a397df39bd044a07`. These logs are on a common
GPST axis, but upstream documents a fixed logging-delay correction of
-0.125 s for `drive_0708` and 0 s for `walk_0827`, providing known targets.

| run / scoring window | expected dt | grid | argmin dt | result |
|---|---:|---:|---:|---|
| drive epochs 0-999 | -0.125 s | 50 ms | -0.100 s | pass, 25 ms error |
| drive epochs 1000-1999 | -0.125 s | 50 ms | -0.250 s | fail, route-dependent minimum |
| walk epochs 0-267 | 0.000 s | 50 ms | 0.000 s | pass |
| walk epochs 268-535 | 0.000 s | 50 ms | 0.000 s | pass |
| walk full run | 0.000 s | 50 ms | 0.000 s | pass |

The walk two-window acceptance criterion passes exactly, and the drive first
window recovers the documented nonzero delay within 25 ms. The drive second
window does not reproduce it: J instead bottoms near -0.25 s. Therefore the
extension is a **partial positive** demonstrating that the machinery can
recover both zero and nonzero known offsets, but the original safeguards
remain mandatory: never accept an offset without local shape and independent
window agreement. The drive failure also shows that an ESKF correction-norm
objective can remain motion/model dependent even without RTK re-anchoring.

Example (drive first window):

```bash
python scripts/search_imu_time_offset.py \
  --gnss-pos ../data/rtklibexplorer_gnss_imu/drive_0708/gnss_1934_sf.pos \
  --imu ../data/rtklibexplorer_gnss_imu/drive_0708/imu_1934_sf.csv \
  --imu-format rtklibexplorer-sf \
  --imu-misalignment-rpy-deg=179.71,-6.60,185.35 \
  --lever-arm 0,0.05,0 --coupling-flags= \
  --offset-min -0.2 --offset-max 0 --offset-step 0.05 \
  --coarse-fine off --max-epochs 1000 \
  --out-dir output/navi776_eskf_offset_drive_w1
```

## Final combined configuration and five-run sign-off

The public opt-in is `gnss_fuse --navi776-tc`. It enables the M4 closed
loop, velocity states, Doppler rows at sigma 0.5, and adaptive noise; both
Doppler and adaptive-noise paths are gated at a 1000 m baseline. With `--base`
it also writes `--out` from the
[independent output filter](imu_fusion.md#independent-output-filter), which
passed a [frozen holdout](smartpnt_fuse_output_holdout_results.md) and leaves
the RTK stream unchanged. It also enables two measured-update optimizations:

This preset is the only navi.776 control shown in the default
`gnss_fuse --help`. The component controls remain accepted for reproducible
experiments and are documented by `gnss_fuse --help-advanced`.

- the Kalman update returns the already-solved weighted innovation and
  `diag(H P H^T)`, avoiding a second innovation-matrix factorization while
  preserving the adaptive tracker's row statistics;
- carrier/code rows and Doppler rows are applied as two sequential,
  mathematically equivalent measurement blocks. This reduces the cubic
  solve size without discarding Doppler information.

The individual optimization flags are
`--tc-reuse-update-factorization` and
`--tc-sequential-doppler-update`. The first is on by default, the second only
in the preset.
The reuse path automatically stays off when the immediate NIS gate needs
its legacy pre-update calculation.

The table below is the authoritative accuracy sign-off. Every OFF/ON pair
is scored on its raw `--rtk-pos-out` stream:

| run | variant | fix% | 50cm-matched% | official% | p95_h m | prior wall s |
|---|---|---:|---:|---:|---:|---:|
| tokyo1 | OFF | 77.36 | 75.75 | 70.07 | 7.53 | 375.0 |
| tokyo1 | `--navi776-tc` | **79.77** | **77.87** | **76.30** | **7.24** | 408.3 |
| tokyo2 | OFF | 77.58 | 82.39 | 84.03 | **2.95** | 403.5 |
| tokyo2 | `--navi776-tc` | **85.09** | **84.85** | **84.57** | **2.81** | 490.0 |
| tokyo3 | OFF | 78.52 | **79.23** | 74.69 | 4.69 | 896.4 |
| tokyo3 | `--navi776-tc` | **80.31** | 78.08 | **75.71** | **4.59** | 921.3 |
| nagoya1 | OFF | 78.27 | 74.39 | 55.46 | 9.66 | 260.5 |
| nagoya1 | `--navi776-tc` | 78.27 | 74.39 | 55.46 | 9.66 | 259.2 |
| nagoya2 | OFF | 54.18 | 53.85 | 39.59 | 27.81 | 364.5 |
| nagoya2 | `--navi776-tc` | 54.18 | 53.85 | 39.59 | 27.81 | 362.4 |

The final preset improves fix rate on every short-baseline run by
+2.41/+7.50/+1.79 pp and improves official score on all three by
+6.23/+0.55/+1.02 pp. Raw p95 now improves on all three runs, including
tokyo2 from 2.95 m OFF to 2.81 m ON. The preset remains opt-in because it
still has active-path compute cost and is validated specifically for this
short-baseline tight-coupling profile.

The wall column retains the immediately preceding, identical-estimator
trajectory measurements so the historical compute comparison remains
reproducible. The FLOAT stabilizer described below runs after estimation,
does not change solve iterations, and fits at most the preceding 20 s of
FIX anchors only on eligible FLOAT epochs. A cool serial precursor replay
completed in 416 s; the exact-final isolated replay took 750 s after
sustained parallel validation load. The exact-final parallel and isolated
RTK files were byte-identical, so the wall spread is treated as host
thermal/power-state variance rather than an algorithm timing result.

The long-baseline guard is stronger than score equality: the OFF and ON
RTK files are bit-identical. Nagoya1 MD5 is
`ac8f1f079296a4f10ed3603b4e672f54`; Nagoya2 MD5 is
`30d61358688fd1a34f5f71b14c3e2803`. The ON wall times are also slightly
lower, so the disabled path is harmless in both 9.4 km validation runs.

Earlier tokyo1/tokyo3 “combined” numbers in the experiment log were
generated with explicit component flags before the Doppler baseline gate
became part of `--navi776-tc`. They remain useful ablations but are not
current-preset results; the table above supersedes them.

### Nine-run re-check (2026-10-30)

The sign-off above compares one run per arm. On these runs a 2–4 cm
lever-arm change moves a Tokyo run by up to 5 pp
([run-to-run spread](ppc_rtk_vs_gnss_imu_fusion.md#run-to-run-spread)). The
preset and its components were therefore rerun nine times each with
`scripts/analysis/ppc_fuse_spread.py` (FLU lever arms, current tree).

Each cell is correct FIX (3D < 0.5 m, % of epochs) / wrong FIX (% of FIX),
mean ± SD over the nine runs. "M4" is `--tc-closed-loop --tc-velocity-states`,
the OFF arm above.

| Run | M4 | M4 + adaptive noise | M4 + Doppler rows | `--navi776-tc` |
| --- | --- | --- | --- | --- |
| tokyo/run1 | 72.67 ± 1.47 / 6.38 ± 1.52 | 72.13 ± 0.93 / 7.54 ± 1.56 | 72.49 ± 3.26 / 7.33 ± 2.41 | 72.18 ± 2.52 / 7.39 ± 2.97 |
| tokyo/run2 | 74.68 ± 2.29 / 3.28 ± 0.79 | 77.76 ± 1.05 / 3.26 ± 0.85 | 81.49 ± 1.13 / 3.48 ± 1.20 | 81.39 ± 1.24 / 2.89 ± 1.14 |
| tokyo/run3 | 80.13 ± 2.04 / 3.02 ± 1.26 | 80.85 ± 2.08 / 3.18 ± 1.21 | 78.47 ± 1.64 / 5.01 ± 1.34 | 76.99 ± 1.60 / 5.11 ± 2.04 |
| Six-run mean ± SE | 67.58 ± 0.20 / 6.63 ± 0.14 | 68.12 ± 0.15 / 6.85 ± 0.14 | 68.40 ± 0.22 / 7.16 ± 0.18 | 68.09 ± 0.19 / 7.08 ± 0.22 |

The Nagoya runs are identical in all four arms. Their 9.4 km baseline turns
the Doppler rows and the adaptive noise off at the 1000 m gate. The six-run
mean includes them.

- **The tokyo/run2 gain is real.** It is +6.7 pp of correct FIX over M4, about
  eight standard errors. Most of it comes from the Doppler rows (+6.8 pp alone;
  adaptive noise alone +3.1 pp).
- **tokyo/run3 loses 3.1 pp of correct FIX against M4** (about 3.6 standard
  errors), and its wrong-FIX rate rises from 3.02% to 5.11%.
  - The Doppler rows alone lose 1.7 pp; adaptive noise on top loses 1.5 pp
    more.
  - The single-run sign-off also showed this run's 50 cm share falling, while
    its fix rate rose.
  - Why: while the car stands still the float drifts, and the hold-fix
    fallback then rounds pairs into a fix about 0.9 m off. The validated-only
    KF hold recovers the run
    ([tokyo/run3 against M4](ppc_rtk_vs_gnss_imu_fusion.md#why-tokyorun3-loses-to-m4)).
- **tokyo/run1 shows no difference.**
- **Over six runs the preset adds 0.51 pp of correct FIX** (about 1.8 standard
  errors) and 0.45 pp of wrong-FIX rate. Its benefit is concentrated on
  tokyo/run2.

```sh
python3 scripts/analysis/ppc_fuse_spread.py --without-navi776-tc \
  --dataset-root data/PPC-Dataset --out-dir output/ppc_fuse_spread/m4 \
  -- --tc-closed-loop --tc-velocity-states
```

### Known issue: the velocity state (2026-10-31)

Under `--tc-velocity-states`, and so under `--navi776-tc`, the RTK velocity
state is not a usable velocity, and the main loose ESKF's `--out` stream is not
reliable. Since 2026-11-01 `--navi776-tc` writes `--out` from the
[independent output filter](imu_fusion.md#independent-output-filter) instead,
which leaves the RTK stream byte-identical. The fused columns below are the
main filter's (now `--no-independent-output-filter`).

Measured with the unperturbed lever arm, one run per PPC run. The velocity
error is against the reference trajectory; the fused error is 3D.

| Run | Velocity error p50 / p90 (m/s) | Its σ, p50 (m/s) | Epochs with Doppler rows | Fused `--out` p50 / p90 (m) | `--tc-closed-loop` only: fused p50 / p90 (m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| tokyo/run1 | 22.70 / 77.5 | 0.033 | 20% | 6,101 / 81,479 | 2.11 / 37.62 |
| tokyo/run2 | 8.42 / 27.9 | 0.018 | 65% | 150 / 3,439 | 0.14 / 3.03 |
| tokyo/run3 | 20.05 / 65.4 | 0.032 | 16% | 7,814 / 103,958 | 0.08 / 1.40 |
| nagoya/run1 | 0.65 / 9.2 | 0.708 | 0% | 1.54 / 84.24 | 14.24 / 967 |
| nagoya/run2 | 0.25 / 9.3 | 0.626 | 0% | 33.98 / 330 | 0.48 / 28.77 |
| nagoya/run3 | 1.51 / 8.6 | 0.700 | 0% | 5.86 / 107 | 0.78 / 12.16 |

- **Why the velocity state is wrong.**
  - `TightCouplingProcessor::reanchor()` resets the closed-loop INS to the RTK
    position and velocity at every epoch. However, its attitude and IMU
    biases are copied from the loose ESKF only when the loop starts, and are
    never corrected after that.
  - The RTK time update then sets the velocity state to the INS velocity but
    keeps the RTK velocity covariance. While Doppler rows are present, that
    covariance shrinks to a few cm/s.
  - On tokyo/run3, the rows switch on at TOW 179497.8 with the velocity
    0.08 m/s off and a row RMS of 0.06 m/s. The error then grows steadily, to
    0.83 m/s within 10 s. Beyond the 1 m/s row outlier threshold the rows are
    rejected. 40 s after the switch-on the velocity is 16 m/s off, while the
    car moves at about 1 m/s.
  - The rows exist only within 1 km of the base. On the Tokyo runs that is
    16–65% of the epochs, and on Nagoya (9.4 km) none.
- **Why `--out` diverges.** The loose ESKF behind `--out` takes the RTK
  velocity, with its few-cm/s σ, as a velocity measurement. On Tokyo this
  puts the fused stream kilometres off. Even with `--tc-closed-loop` alone, the
  fused stream has long tails on tokyo/run1 and Nagoya. With
  `--independent-output-filter`, a second loose ESKF that takes the SPP
  Doppler velocity writes `--out`; on the PPC Tokyo runs its p50 is
  0.09–0.12 m.
- **The loose ESKF also fails on its own.** Without any tight-coupling flag
  (the same RTK flags, one run per PPC run), nagoya/run1 is kilometres off as
  well: fused p50 2,044 m, p90 13,274 m. Its gyro bias estimate grows to
  0.229 rad/s within about 300 s and stays there, and the heading is not
  converged at the end of the run. On tokyo/run1 and tokyo/run3 the estimate also reaches
  0.16 rad/s, though there the fused p50 stays at 2.43 m and 0.09 m. The
  other three runs are below 0.09 rad/s (fused p50 0.12–1.86 m). The cause
  and the opt-in `--consider-before-heading-latch` are in
  [the loose ESKF before the heading latch](imu_fusion.md#the-loose-eskf-before-the-heading-latch);
  that flag is not for `--navi776-tc`, where it changes the RTK stream.
- **Fixing the velocity makes the RTK stream worse.** Three experiment builds
  were measured:

  | Change | Velocity error p50 | Correct FIX, six runs | Wrong FIX, six runs |
  | --- | ---: | ---: | ---: |
  | None (`--navi776-tc`) | see above | 68.09% | 7.08% |
  | A: loose ESKF and closed-loop INS take the SPP Doppler velocity | 0.42–0.47 m/s | 65.43% | 10.43% |
  | B: A, and the closed-loop INS takes the loose ESKF's attitude and biases at every epoch | 0.13–0.19 m/s | 65.42% | 10.38% |

  - Correct FIX are at 0.5 m, nine runs per PPC run (six-run means). The
    velocity errors are from single tokyo/run2 and tokyo/run3 runs.
  - With A or B, the fused stream on those two runs is 0.08–0.10 m off
    (median).
  - With A or B, the nine runs of each PPC run give the same correct FIX
    within 0.1 pp, and their positions agree within 4 mm in 99% of epochs.
    Without them, a 2–4 cm lever-arm change moves a Tokyo run by up to 5 pp
    ([run-to-run spread](ppc_rtk_vs_gnss_imu_fusion.md#run-to-run-spread)), so
    that spread is a symptom of this loop.
  - C, changing only the loose ESKF's input, still changes the RTK stream: the
    closed loop restarts from the loose ESKF after a failed re-anchor. On one
    run per PPC run, correct FIX fall from 68.21% to 66.99%.
- **With the validated-only KF hold the gap remains.** B with
  `--hold-kalman-update --hold-kalman-update-validated-only` scores 68.14% /
  6.51%, against 70.57% / 5.68% for the preset with the same hold. It is
  lower on every run, by 0.6 (nagoya/run3) to 7.0 pp (nagoya/run1).
- **Most of the difference is a few stops.**
  - On nagoya/run1 and tokyo/run1, B loses 95 s and 110 s while the car stands
    still. It re-acquires a fix 0.7–1.9 m off and holds it, while the preset
    happens to be correct there.
  - With B the nine runs move together, so one such event counts nine times.
    The ± of its means then reflects only the lever arm, not these events.
- **A zero-velocity update for the RTK does not help either.**
  - The closed-loop INS has a ZUPT, but its velocity is reset to the RTK
    velocity state at every epoch, so it has no effect.
  - Its IMU-only detector is also unreliable. Of the epochs it flags as
    stationary on the six runs, 67% are (reference speed below 0.1 m/s), and
    7,488 are at more than 1 m/s.
  - The previous epoch's SPP Doppler speed below 0.1 m/s is a far better
    detector: 99.7% of its flags are stationary, one epoch is above 1 m/s, and
    it finds 74% of the stationary epochs (90% below 0.2 m/s).
  - With that detector, an experiment build sets the closed-loop time update
    to zero displacement and zero velocity. Over nine runs per PPC run:

    | | Correct FIX at 0.5 m | 0.25 m | Wrong FIX |
    | --- | ---: | ---: | ---: |
    | `--navi776-tc` | 68.09% | 62.93% | 7.08% |
    | `--navi776-tc`, RTK ZUPT | 67.44% | 62.58% | 7.88% |
    | `--navi776-tc`, validated-only KF hold | 70.57% | 68.35% | 5.68% |
    | `--navi776-tc`, validated-only KF hold, RTK ZUPT | 69.29% | 67.23% | 7.76% |

  - The ZUPT gains 3.2 pp on tokyo/run3, where the stop was lost. However, it
    loses 6.6 pp on nagoya/run1. There every carrier pair is lost for 0.4 s
    just as the car stops, the code-only float is pulled 6 m off, and a fix
    about 2 m off is then held for the rest of the stop.
- **Nothing is changed.** The preset's RTK results depend on this loop, and
  every fix tried scores worse on the six runs it was tuned on. A fix needs an
  attitude and bias correction for the closed-loop INS and an honest velocity
  covariance, and then a new sign-off. The
  [rework below](#closed-loop-ins-rework-2026-10-31-not-adopted) tried that.

### Two opt-ins for low-rate data: `--tc-velocity-check` and `--rtk-doppler-slip-mean`

With `--navi776-tc` the RTK was often better on a rover file without Doppler. On seven inputs, turning off the INS time
update and the Doppler slip test gave the RTK of the file without Doppler. Both parts go wrong mostly at 1 Hz:

- **The INS velocity runs away.** The closed-loop INS restarts from the RTK velocity state, and the Doppler rows that correct
  that state stop at a baseline of 1 km. Beyond it nothing does. On SmartPNT Data19 the velocity was up to 25 m/s off while the
  car drove at 8 m/s and the epoch Doppler velocity was good to about 0.1 m/s; FIX and SPP then alternated from epoch to epoch.
  `--tc-velocity-check 2` restarts the INS from the Doppler velocity whenever the two differ by more than 2 m/s.
- **Accelerating looks like a slip.** The slip test predicts the phase from the Doppler of the present epoch, so an acceleration
  a leaves a\*dt^2/2: at 1 Hz, 0.4 m/s^2 is over the 0.2 m limit. `--rtk-doppler-slip-mean` takes the mean of both epochs.
  Base files without Doppler never run this test. Since `develop` was merged on 2026-12-27 the RTK does this without
  the option for a moving rover when the epochs are more than 0.22 s apart, so the option now only matters below that.
  The table was made before.

56 development inputs with Doppler (PPC, UrbanNav, GREAT-MSF, SmartPNT-MSF), one run each. Better and worse: by more than 10 %
and 0.3 m (P95), 0.05 m (P50), 0.1 deg (roll / pitch) or 0.3 deg (heading).

| | `--navi776-tc` | + velocity check | + both |
| --- | ---: | ---: | ---: |
| RTK FIX, mean (%) | 45.7 | 52.1 | 54.8 |
| RTK FIX over 1 m off, mean (% of epochs) | 1.68 | 1.59 | 2.13 |
| RTK position P95, geometric mean ratio | 1 | 0.56 | 0.53 |
| RTK position P95, inputs better / worse | | 32 / 1 | 34 / 1 |
| Fused position P50, better / worse | | 21 / 2 | 23 / 1 |
| Fused position P95, better / worse | | 26 / 12 | 27 / 12 |
| Roll / pitch P95, better / worse | | 10 / 4 | 13 / 4 |
| Heading P95, better / worse | | 12 / 7 | 12 / 5 |

- **More wrong FIX on some drives:** nagoya/run1 0.6 → 9.9 %, HK Deep-Urban-1 6 → 26 %, nagoya/run2 1.3 → 4.0 %. On nagoya/run1
  eight lever arms 2-4 cm away give the same figures, so it is not chance. Use the options with `--min-fix-satellites 4`, see below.
- **The fused P95 can get worse with the same RTK.** On `20240714_data00` (43 → 109 m) the RTK is 30-50 m off after a gap in
  both cases; the output filter happened to refuse it before.
- **Off by default**, because the sign-off of the preset holds for the preset as it is. Not tested on a holdout.

**Where the wrong FIX come from, and the guard.** On nagoya/run1 the filter without the check happened to be on an integer set 0.6 m
off, corrected 13 s later. With the check it is FLOAT there, takes a wrong subset FIX of five ambiguities at ratio 3.9,
and the hold keeps it for 100 s; the RTK of the file without Doppler does the same. HK Deep-Urban-1 starts from four ambiguities.
Such fixes have one or two rows more than unknowns, and a high ratio does not vouch for them: with the validated-only KF hold,
9-46 % of the FIX with four ambiguities were over 1 m off on six inputs, against 0-3 % with eight or more (15 % on Deep-Urban-1).

The existing `--min-fix-satellites 4` refuses them. Same 56 inputs, means in % of epochs:

| | `--navi776-tc` | + both options | + both and `--min-fix-satellites 4` |
| --- | ---: | ---: | ---: |
| RTK FIX | 45.7 | 54.8 | 50.7 |
| RTK FIX over 1 m off | 1.68 | 2.13 | 0.72 |
| RTK FIX within 1 m | 44.0 | 52.7 | 50.0 |
| nagoya/run1, FIX / over 1 m off | 78.0 / 0.6 | 71.5 / 9.9 | 69.1 / 0.1 |
| HK Deep-Urban-1, FIX / over 1 m off | 26.7 / 6.4 | 67.3 / 26.4 | 33.6 / 6.3 |
| nagoya/run2, FIX / over 1 m off | 52.4 / 1.3 | 56.0 / 4.0 | 53.2 / 3.5 |
| RTK position P95, geometric mean ratio | 1 | 0.53 | 0.54 |
| Fused position P95, better / worse | | 27 / 12 | 25 / 14 |
| Roll / pitch P95, better / worse | | 13 / 4 | 11 / 1 |
| Heading P95, better / worse | | 12 / 5 | 12 / 4 |

- **Wrong FIX fall on 43 inputs** against both options alone and rise on 1, by 0.1 points. Against `--navi776-tc` they fall on 47
  and rise on 6, by up to 2.2 points (nagoya/run2).
- **It costs FIX**, most on nagoya/run3 (69.4 → 47.7 %, wrong 11.9 → 2.4 %) and Tokyo (7-9 points). nagoya/run2 keeps most of its
  wrong FIX: a 55 s hold about 1.3 m off.
- **Not better:** the validated-only KF hold (nagoya/run1 0.8 % and Shinjuku 12.8 → 5.1 %, but Odaiba 2.2 → 7.8 %), and, tried
  on three inputs and not kept, using thin FIX for the output but not for the hold (Deep-Urban-1 still 18 %).

### The error of a FLOAT for the output filter: `--output-float-covariance`

After those options the fused position could still be far off. On `20240714_data00_100c` it was 1.1 m off after a gap of 38 s, took a
FLOAT 15 m off at once, and then refused good ones: its P95 was 110 m. The RTK reports every FLOAT with a sigma of 0.1 m per axis
([why](rtk_float_covariance.md)); on that drive half of them were more than 2.9 m off and 5 % more than 32 m.

The option changes the input of the independent output filter in two ways. The RTK stream stays the same, byte for byte.

- **An estimated covariance for each FLOAT:** the existing `SPP_CONSISTENCY_SCALED` mode, plus the former 0.1 m as a floor. FLOAT
  positions more than 5 m off on that drive then report 6.4 m (median).
- **Epochs close in time share their error:** the covariance of a position that is not FIXED grows by 2 s over the epoch interval,
  and by 60 s over it at rest. Without this a car parked under cover followed a multipath error that stayed for minutes
  (nagoya/run3 P95 15 → 76 m; with it 8 m). 30 s and 120 s at rest gave much the same on ten inputs.

The same 56 development inputs, `--output-lateral-constraint --heading-latch-direction-check --output-heading-hold
--output-mounting-yaw --output-heading-from-positions` in every column, better / worse as above against the first column:

| | `--navi776-tc` | + the two options and `--min-fix-satellites 4` | + `--output-float-covariance` |
| --- | ---: | ---: | ---: |
| Fused position P50, ratio | 1 | 0.73 (22 / 4) | 0.61 (27 / 2) |
| Fused position P95, ratio | 1 | 0.69 (25 / 14) | 0.37 (48 / 2) |
| Fused position P99, ratio | 1 | 0.68 (31 / 14) | 0.35 (44 / 9) |
| Roll / pitch P95, ratio | 1 | 0.78 (11 / 1) | 0.51 (37 / 0) |
| Heading P95, ratio | 1 | 0.87 (12 / 4) | 0.57 (26 / 1) |
| `20240714_data00_100c`, position P95 (m) | 43.4 | 110.4 | 10.6 |
| UrbanNav Odaiba (m) | 22.8 | 22.0 | 2.7 |
| UrbanNav Shinjuku (m) | 24.0 | 23.7 | 7.7 |
| nagoya/run1 (m) | 20.8 | 23.6 | 3.8 |
| HK Medium-Urban-1 (m) | 129 | 127 | 125 |

(These are replays of the output filter with the recorded RTK, scored at the epochs that `gnss fuse` writes. They match it to 0.1 mm
on six inputs. The first figures here counted the epochs without RTK at half weight; corrected on 2026-12-24.)

`scripts/promo/render_float_trust.py` renders the Odaiba and Shinjuku drives before and after as a video.

- **Use it with the RTK options.** Alone, on six inputs, it helped Shinjuku (24 → 12 m) and nagoya/run2 (19 → 6 m), but nagoya/run3
  went from 9 to 17 m and `20240714_data00_100c` from 43 to 54 m.
- **Worse:** `20240718_data01` (two receivers of one drive), P95 1.0 → 1.9 m.
- **Not solved:** HK Medium-Urban-1 and Harsh-Urban-1 stay over 100 m off. A wrong FIX is still taken at 0.1 m.
- Default off; development data only, and the two times were chosen on it.

### The sigma of the Doppler velocity: `--output-doppler-sigma-from-imu`

With the options above UrbanNav Shinjuku was still up to 55 m off at 29 min. The filter took a FIX with a height 22 m off, and the
FLOAT positions that brought it back left a vertical velocity of -1.2 m/s. The Doppler velocity was right to about 0.2 m/s but
reported 2.5 to 4 m/s, so it corrected nothing, and the height sank for 60 s with few positions.

That sigma cannot be lowered for all. The SPP assumes 0.5 m/s per Doppler, and the errors are typically 5 to 10 % of the reported sigma
(median); but on the PPC runs 5 % of them exceed it. A constant factor of 0.2 raised the position P95 on three of eight inputs
(nagoya/run1 3.8 → 10.6 m).

The option measures it instead. The Doppler velocity less the free integral of the IMU is constant while both are good, whatever the
error of the filter's own velocity. The sigma becomes twice the scatter of that difference over the last 5 s, at least 0.1 m/s and
never more than reported; an outlier in the current epoch counts in full. It acts from the heading latch on. The RTK stream stays the
same, byte for byte.

The 56 development inputs, better / worse as above:

| | against `--output-float-covariance` | against `--navi776-tc` |
| --- | ---: | ---: |
| Fused position P50, ratio | 0.99 (1 / 0) | 0.60 (27 / 2) |
| Fused position P95, ratio | 0.92 (10 / 0) | 0.34 (49 / 2) |
| Roll / pitch P95, ratio | 0.96 (0 / 0) | 0.49 (36 / 0) |
| Heading P95, ratio | 0.98 (1 / 0) | 0.56 (28 / 1) |
| UrbanNav Shinjuku, position P95 / largest (m) | 7.7 / 55 → 2.7 / 19 | |
| UrbanNav Odaiba, position P95 (m) | 2.7 → 1.7 | |

- **Use it with the options above.** On eight inputs with none of them it helped three, but HK Deep-Urban-1 went from 37 to 50 m.
- **Limit:** after a long run of FIX the filter is so sure of its velocity that a lower sigma changes little. A wrong FIX that drifts
  for seconds still takes the velocity with it (seen on synthetic data).
- **Not solved:** HK Medium-Urban-1 and Harsh-Urban-1 stay over 100 m off.
- Default off; development data only. The factor, window and floor were compared on eight of these inputs. A factor of 1 gave a lower
  P95 (18 / 0) but raised the P99 on three.

### Closed-loop INS rework (2026-10-31, not adopted)

An experiment build (not merged) reworked the closed-loop INS as the previous
section asks. Every change is switched by an environment variable; with all of
them unset, the output is byte-identical to the preset.

- **The INS keeps and corrects its own velocity.**
  - `reanchor()` keeps the INS velocity instead of overwriting it with the RTK
    velocity state.
  - At every RTK epoch the INS takes an ESKF update with the epoch SPP Doppler
    velocity, so attitude and IMU biases are corrected through the
    covariance. The SPP velocity covariance is too large on these runs
    (nagoya/run1: error p50 0.07 m/s, against a σ of 1.27 m/s over the
    three axes), so it is
    scaled by 0.01 and floored at (0.1 m/s)².
  - After five rejected updates in a row, the velocity restarts from the SPP
    velocity and the yaw variance is reopened to (30°)².
  - A non-holonomic constraint (no lateral or vertical body velocity) is
    applied at every epoch. The IMU-only ZUPT is off: with a kept velocity, a
    false ZUPT no longer disappears at the next re-anchor.
- **The RTK gets the INS covariance.** The INS position block is zero at the
  anchor, so its propagated covariance is the covariance of the displacement.
  That covariance, and the INS velocity covariance, are the RTK time-update
  noise. The RTK velocity block is replaced, not accumulated.
- **The INS is now right.** On one run per PPC run, against the reference
  (25 m² floor):
  - roll and pitch medians within 0.5° and 1.3°, with a p90 deviation from
    the median below 0.8° (a constant mounting offset would also show here);
  - heading median within 0.7°, p90 deviation 2.6–15.6°;
  - velocity error p50 0.07–0.20 m/s.

  Before, on nagoya/run1, the closed-loop INS heading error while moving
  (above 3 m/s) was 59° (median, p90 152°), and its velocity error p50 was
  0.91 m/s. It inherits the heading from the loose ESKF at the start, and
  nothing corrected it. The Doppler updates alone leave 51°. Reopening the
  yaw brings it to 5.6°, and the non-holonomic constraint to 2.1° (p90
  12.7°).
- **A float far from SPP can lock in.** This is a separate RTK issue that the
  rework exposed.
  - The RTK gate that rejects a FLOAT more than 150 m from SPP restores the
    remembered state and emits SPP. Unlike the `ins_prior_min_code_rows`
    gate, it does not make the next epoch re-seed from SPP.
  - Under the INS time update, the filter then keeps propagating the
    far-off float. On nagoya/run3, with the rework, that lasted 632 epochs
    (about 130 s), 150–280 m from SPP.
  - The preset hits this gate too. On one run per PPC run it fires in 196
    epochs on tokyo/run1, 27 on nagoya/run2 and 7 on nagoya/run1.
  - Making the gate re-seed from SPP is needed for the rework (nagoya/run3:
    40.44% → 53.94% correct FIX). On the preset it changes nothing beyond the
    lever-arm spread: 67.97% / 7.34% against 68.09% / 7.08%, nine runs per
    PPC run.
- **The position floor hides the broken velocity.** The RTK time update adds
  `ins_time_update_position_q_floor_m2 = 25` (σ 5 m) at every epoch, so the
  INS displacement carries almost no information. Lowering the floor on the
  preset makes it worse (one run per PPC run, correct / wrong FIX):

  | Floor (m²) | 25 | 1 | 0.1 |
  | --- | ---: | ---: | ---: |
  | `--navi776-tc` | 68.21% / 6.41% | 64.73% / 12.46% | 66.73% / 8.90% |

  A lower floor needs an INS covariance that matches its errors. With the
  default (tactical) IMU noise, the rework's velocity error is 1.8–3.9 times
  its σ (median over the epochs of a run). On nagoya/run1 and tokyo/run2,
  `--imu-grade consumer` lowers that from 2.6 and 3.4 to 1.5 and 2.4, but the
  p90 stays near 9.

Results, nine runs per run, correct FIX (% of epochs) / wrong FIX (% of FIX)
at 0.5 m, and correct FIX at 0.25 m in parentheses. Both rework columns
include the 150 m re-seed.

| Set | `--navi776-tc` | Rework, floor 25 m² | Rework, final |
| --- | ---: | ---: | ---: |
| PPC, six runs | 68.09 / 7.08 (62.93) | 66.25 / 7.51 (60.74) | 68.02 / 6.60 (61.47) |
| UrbanNav Odaiba | 64.67 / 3.60 (62.46) | 65.10 / 3.47 (62.81) | 65.76 / 2.61 (63.57) |
| UrbanNav Shinjuku | 64.87 / 17.63 (53.93) | 62.20 / 18.92 (48.12) | 66.96 / 15.00 (53.70) |
| UrbanNav HK Deep-Urban-1 | 17.07 / 32.22 (12.65) | 19.36 / 29.25 (14.03) | 19.00 / 34.99 (13.79) |

- **How the final variant was chosen.** It adds `--imu-grade consumer`, a NIS
  gate of 5 per row on the Doppler update (20 in the other column) and
  `--tc-ins-position-q-floor 0.1`. It was chosen after about 10 variants on
  one run per PPC run, and more on nagoya/run1 alone, so its PPC numbers are
  in-sample. UrbanNav (Tokyo and Hong Kong) was not used to choose among the
  variants, but the 25 m² column had been measured on it first.
- **It does not pass the rule.** By the rule of the
  [UrbanNav out-of-sample check](ppc_rtk_vs_gnss_imu_fusion.md#urbannav-out-of-sample-check)
  (wrong-FIX rate lower, and correct FIX at 0.25 m not more than 1 pp lower):
  - it passes on Odaiba and Shinjuku;
  - it fails on PPC, where the 0.25 m correct FIX is 1.46 pp lower;
  - it fails on HK Deep-Urban-1, where the wrong-FIX rate is higher.

  HK Medium-Urban-1 fixes under 5% of its epochs in every arm, so it is not
  counted.
- **The lever arm no longer matters.** With the rework, the nine runs of a PPC
  run agree: SD 0.00 pp with the 25 m² floor, against up to 2.5 pp on Tokyo
  for the preset. For the final variant the largest SD is 0.61 pp
  (Shinjuku).
- **Most per-run differences are single events.** Against the preset, the
  25 m² column loses 5.7 pp on tokyo/run2 and 6.6 pp on nagoya/run1.
  - tokyo/run2: after a hold, at TOW 177084 the preset re-fixes with ratio
    10–21 and the rework stays FLOAT for 76 s.
  - nagoya/run1: at TOW 550943.8 both arms reset every ambiguity (prefit RMS
    69 m). The rework's float then falls 15 m off and holds a wrong fix for
    100 s while the car stands still.
  - On nagoya/run3 the rework has 4 pp fewer wrong FIX.
- **Nothing is changed.** Merging the rework would need a frozen holdout, and
  no unused data with a base station is at hand.

### Tokyo2 tail and runtime diagnosis

Full-run ablations identified the Doppler rows as the main source of both
fix gain and tail/compute cost. Adaptive noise alone is not a clean score
win, but in combination it recovers much of the Doppler-only official and
50 cm loss and lowers p95. Primary-frequency-only Doppler and sigma
0.35/0.75/1.0 all lost more accuracy, so sigma 0.5 and all accepted
Doppler rows were retained.

The raw Tokyo2 tail is specifically a non-fixed-solution problem: FIX p95
improves from 0.196 m OFF to 0.164 m ON, while the original combined
configuration's FLOAT p95 was about 12 m. This rules out fixed-solution
degradation as the cause.

The estimator-side follow-up uses a causal fixed-anchor motion model for
high-uncertainty FLOAT output. It is armed only after the validated
short-baseline region has been entered, fits constant ECEF velocity over
the preceding 20 s of accepted FIX positions, and may replace a FLOAT
position only when all of these truth-free checks pass:

- the latest FIX anchor is no more than 15 s old;
- float position covariance trace exceeds 10 m²;
- the FIX trajectory's linear-fit RMS is at most 2 m; and
- the prediction disagrees with the raw FLOAT position by at least 2 m.

The prediction is output-only: it is never fed into the float Kalman
state, covariance, ambiguity state, or fix decision. Compared epoch by
epoch with the preceding sign-off, it changes only 46/82/65 FLOAT rows on
tokyo1/2/3; every FIX row and every status is unchanged. Final results are
7.238/2.806/4.590 m p95_h. The 50 cm scores are maintained or improved
and the official scores are maintained or improved. Nagoya1 and Nagoya2
remain byte-identical to the preceding sign-off (MD5
`ac8f1f079296a4f10ed3603b4e672f54` and
`30d61358688fd1a34f5f71b14c3e2803`) because a trajectory that never
enters the short-baseline region cannot arm the stabilizer.

The first factorization prototypes either changed downstream NIS consumers
or changed the RTK trajectory and were rejected. The final implementation
instead preserves the legacy `H P H^T` evaluation used by adaptive
statistics, reuses the Kalman LU result only for the weighted innovation,
and splits independent observation blocks sequentially. Unit tests verify
the reused row statistics and joint-versus-sequential update equivalence;
the final five-run table verifies the end-to-end behavior.

For offline tail recovery, the existing reference-free Hermite-horizontal
fixed-anchor bridge can be applied with the same configuration to OFF and
ON:

```text
python scripts/experiments/ppc/bridge_pos_fixed_anchors.py \
  --max-anchor-gap-s 30 --anchor-max-post-rms-m 0 \
  --anchor-max-nis-per-observation 0 --replace-nonfixed \
  --no-fill-missing --interpolation hermite-horizontal ...
```

| run | variant after bridge | fix% | 50cm-matched% | official% | p95_h m |
|---|---|---:|---:|---:|---:|
| tokyo1 | OFF | 77.36 | 76.83 | 71.67 | 7.91 |
| tokyo1 | ON | **79.77** | **79.30** | **78.63** | **7.14** |
| tokyo2 | OFF | 77.58 | 78.80 | 77.53 | 4.56 |
| tokyo2 | ON | **85.09** | **86.79** | **85.76** | **2.29** |
| tokyo3 | OFF | 78.52 | **81.58** | **78.82** | **3.66** |
| tokyo3 | ON | **80.31** | 79.64 | 78.37 | 4.00 |

The bridge resolves the Tokyo2 ON tail and preserves fix statuses, but it
is not a universal preset: bridged OFF is better on tokyo3 and the bridge
hurts the tokyo2 OFF p95. Keep it as an explicit offline recovery option,
not an automatic part of `--navi776-tc`.

## RTK after a long outage (`--rtk-reseed-after-spp-gate`)

After a gap of a minute, RTK often did not come back: `gnss fuse --preset
vehicle-attitude` wrote only code positions (status 1), in one case for at
least 5 minutes with good signals.

**Cause.** The IMU carries the RTK position through the gap and it drifts. The
first FLOAT is then more than 150 m from the code position and is rejected, but
the filter keeps it and moves it on with the IMU at the next epoch, so the next
FLOAT is rejected too (see "A float far from SPP can lock in" above).

**Option.** With `--rtk-reseed-after-spp-gate` (default off, not in the preset)
the epoch after such a rejection starts from the code position.

**Check on development data (2026-12-25).** All of these data had been used
before, so this is no holdout. Preset with and without the option:

- 399 simulated tunnels of 60 or 180 s without rover epochs: 321 on 74
  development inputs, 78 on the GICI drives; scored over the 60 s after the
  exit.
- the same 86 inputs as whole runs, nothing removed.

The option changed the RTK output in 335 of the 399 tunnels. For those, the median
over tunnels of each tunnel's median RTK error, and the number of tunnels at
least 20% better / 25% worse:

| Data | Gap | Tunnels | Without | With | Better / worse |
| --- | ---: | ---: | ---: | ---: | ---: |
| Development | 60 s | 123 | 3.88 m | 0.83 m | 90 / 14 |
| Development | 180 s | 136 | 4.23 m | 0.86 m | 97 / 9 |
| GICI | 60 s | 44 | 14.93 m | 0.12 m | 41 / 1 |
| GICI | 180 s | 32 | 14.79 m | 0.07 m | 29 / 0 |

RTK status over the 60 s, share of the seconds with a reference. A FIX is
wrong above 0.5 m. Left out are 29 inputs where over 90% of the FIX epochs of the
whole run are above 0.5 m (on most, the offset from the reference looks
constant, so they cannot tell right from wrong), and tunnels whose status and
reference epochs could not be paired:

| Data | Option | Correct FIX | Wrong FIX | FLOAT | Code only |
| --- | --- | ---: | ---: | ---: | ---: |
| Development (162 tunnels) | without | 10.3% | 0.2% | 10.2% | 79.3% |
| | with | 44.0% | 2.2% | 47.7% | 6.1% |
| GICI (70 tunnels) | without | 3.4% | 0.7% | 0.9% | 95.1% |
| | with | 67.5% | 8.1% | 23.0% | 1.4% |

Fused position, P95 over the 60 s, median over the changed tunnels:

| Data | Gap | Without | With | Better / worse |
| --- | ---: | ---: | ---: | ---: |
| Development | 60 s | 6.76 m | 3.55 m | 75 / 18 |
| Development | 180 s | 8.15 m | 7.00 m | 74 / 26 |
| GICI | 60 s | 8.89 m | 1.03 m | 37 / 2 |
| GICI | 180 s | 20.86 m | 3.94 m | 19 / 2 |

**What gets worse.**

- More wrong FIX in absolute terms, as the tables show. Of all FIX, the wrong
  share rises from 1.7% to 4.7% on the development data and falls from 18% to
  11% on GICI.
- The first positions after a re-seed can be far off and still pull the fused
  position. On a GICI `5.1` tunnel (60 s) it was about 47 m off for five
  seconds, against 5 to 16 m without the option. On nagoya/run3 (180 s) its P95
  went from 31 to 121 m.
- With `--output-outage-return 10 --output-rest-by-vibration` as well, the
  changed tunnels gain more (180 s: 5.66 to 3.84 m, GICI 13.21 to 0.81 m), but
  one drive whose fused position was already kilometres off took 6 s
  instead of 2 s to return.
- Tilt P95 got 25% worse on 76 tunnels and 20% better on 48; its median rose from
  0.15° to 0.16°. Heading P95 gained overall: 20% better on 96 and 25% worse on
  53, median 0.80° to 0.66°, most of it after gaps of 60 s.

**Whole runs.** 61 of the 86 score the same. On the 24 development inputs that
change, the fused position P95 is over 5% lower on 6 and higher on 1
(`Data02_20220309`, 5.39 to 6.28 m), and heading P95 lower on 3 and higher on 2 (by
0.03° at most). On the 45 development inputs left for the FIX check, correct FIX
goes from 57.6% to 58.0% and wrong FIX stays at 2.0%. On GICI `4.3` the median
error of the fused position falls from 6.88 to 0.45 m, but wrong FIX rises
from 1 to 44 epochs and heading P95 from 1.16° to 1.52°. On `HKHarshUrban1`,
heading P95 falls from 21.3° to 12.8°, but with the two output options
it rises from 10.1° to 17.1°.

### Uncertain first positions after the restart (`--output-reseed-settle`)

The first RTK positions after a re-seed can be 14 to 45 m off and pull the fused
position with them (28 of the 335 tunnels above). With `--output-reseed-settle
<s>` (default off, not in the preset; needs `--rtk-reseed-after-spp-gate`) the
independent output filter compares each RTK position in the first seconds after a
re-seed with the code position of the epoch. If they differ by more than 6 m
horizontally, it takes the code position with its covariance. The height is left
out, as code heights can be 15 m off. The RTK stream is unchanged.

**Check with 10 s,** on the same 335 tunnels. The 6 m and the 10 s were chosen on
these data, so this is no holdout. Fused position P95 over the 60 s after the
exit, median; better / worse (20% / 25%) against the run without either option:

| Data | Gap | Without | Re-seed | Re-seed and settle | Better / worse, re-seed | With settle |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Development | 60 s | 6.76 m | 3.55 m | 3.55 m | 75 / 18 | 75 / 17 |
| Development | 180 s | 8.15 m | 7.00 m | 6.23 m | 74 / 26 | 75 / 20 |
| GICI | 60 s | 8.89 m | 1.03 m | 1.03 m | 37 / 2 | 36 / 1 |
| GICI | 180 s | 20.86 m | 3.94 m | 3.94 m | 19 / 2 | 18 / 1 |

- **It limits the harm; it adds little gain.** It changes 70 of the 335 tunnels.
  The tunnels more than 10 m worse than without re-seed fall from 25 to 18. With
  `--output-outage-return 10 --output-rest-by-vibration` in all runs they fall
  from 14 to 8.
- **Against re-seed alone** 12 tunnels are 20% better and 4 are 25% worse. Best:
  GICI `5.1` 46.9 to 12.7 m. Worst: GICI `4.3` 159 to 230 m (253 m without
  re-seed) and `nagoya/run1` 0.1 to 11.3 m (17.8 m without).
- **Attitude** stays as with re-seed alone: heading P95 is better on 6 tunnels and
  worse on 2, tilt P95 on 3 and 2.
- **Whole runs,** the 25 of 86 inputs that re-seed changes: 24 score practically
  the same as with re-seed. `HKHarshUrban1` loses the gain: position P95 399 m
  without, 257 m with re-seed, 405 m with settle; heading P95 21.3°, 12.8° and
  23.1°. With the two output options it is the other way round for the heading:
  10.1°, 17.1° and 10.0°.
- **Tried and dropped:** distrusting every RTK position for the first 10 s. It lost
  most of the gain, because most first positions are good.

### All four outage options together

Preset `vehicle-attitude` without and with `--output-outage-return 10
--output-rest-by-vibration --rtk-reseed-after-spp-gate --output-reseed-settle 10`,
on all 399 simulated tunnels, changed or not. Fused position P95 over the 60 s
after the exit:

| | 60 s, 203 tunnels | 180 s, 196 tunnels |
| --- | ---: | ---: |
| median, without > with | 6.99 > 2.01 m | 10.73 > 3.04 m |
| above 50 m | 32 > 9 | 53 > 10 |
| 20% better / 25% worse | 137 / 18 | 139 / 21 |
| more than 10 m worse | 0 | 2 |

Development data again, no holdout.
`scripts/promo/render_tunnel_exit.py` shows one of them as a video (PPC-Dataset
`tokyo/run1`, 60 s, 1151 > 3.1 m), picked because the effect is large. There
the first gain comes from `--output-rest-by-vibration`: without it the filter
takes the start of the car for a slope and is 468 m off at the exit, with it 5 m.

**The 39 that got 25% worse.** They are 27 different outages (some drives were
recorded with two IMUs). Their median P95 goes from 3.7 to 7.2 m; most lose a few
metres where the preset was already good.

- **36 come from the RTK re-seed.** 28 of the 39 are from one data set, SmartPNT-MSF
  (28 of its 144 tunnels, 11 of the other 255). The re-seeded RTK starts from the
  code position of the first epoch and keeps part of its error until the integers
  are fixed. Its FLOAT claims far too little error in that time: 5 to 10 s after
  the restart 0.35 m against 2.1 m real (medians, 97 replayed tunnels).
- **3 come from `--output-rest-by-vibration`,** among them the largest loss:
  `HKHarshUrban1`, 180 s, 288 to 417 m. The rest test itself is right there, see below.
- **Not seen beforehand:** at the restart the code position error, its sigma, the
  number of satellites and the sigma of the filter look alike in both groups.

**Tried and dropped: a larger error for the FLOAT until the first FIXED.** Replayed
on the 37 worse tunnels that the re-seed changes and on 60 drawn at random from the
other 362; better / worse than the four options as they are:

| | the 37 | the 60 |
| --- | ---: | ---: |
| 1 m more per axis | 2 / 0 | 1 / 9 |
| 2 m more per axis | 7 / 0 | 3 / 15 |
| 2 m more, first 10 s only | 5 / 0 | 2 / 13 |
| three times the sigma | 6 / 0 | 3 / 12 |

At least 30 of the 37 stay worse than the preset, and the 60 stand for six times as
many tunnels: in most of them the FLOAT is soon good, and the filter needs it.

**The rest test of `--output-rest-by-vibration`.** Checked against the reference on
all 399 tunnels, with that option alone:

- **It is rarely wrong.** It took the car to stand 549 times. 7 times the car moved
  faster than 0.3 m/s, all in one tunnel of `Data03_20150722` where it creeps at
  about 2 m/s (P95 4.9 to 292 m; with all four options 0.2 m). It finds 62 % of the
  time at rest.
- **Tried and dropped: only below 1 m/s of the filter's own speed.** It mends that
  tunnel, but the filter's speed is often wrong at a real stop. On the 38 tunnels
  it could change, P95 is better on 4 and worse on 18; with all four options, 1 and 9.
- **`HKHarshUrban1`, 288 to 417 m:** 94 of 121 s at rest found, no false one. The
  heading is lost instead: 5 deg off before the outage, 90 deg or more after it,
  with and without the option. The filter's yaw gyro bias is wrong, so the heading
  turns at about 0.3 deg/s while the car stands, and the heading hold needs a good
  bias to notice the stop.

**A fifth option: `--output-heading-hold-steady-rate`.** It notices a stop
[without the bias](attitude_ppc_validation.md#a-stop-test-that-does-not-need-the-gyro-bias---output-heading-hold-steady-rate).
All 399 tunnels, the four options without > with it:

| | 60 s, 203 tunnels | 180 s, 196 tunnels |
| --- | ---: | ---: |
| heading P95, median | 0.45 > 0.42 deg | 0.60 > 0.55 deg |
| heading P95, better / worse (20 or 25 %, and 0.3 deg) | 10 / 1 | 12 / 4 |
| heading P95 above 20 deg | 18 > 17 | 21 > 17 |
| position P95, median | 2.01 > 2.01 m | 3.04 > 2.92 m |
| position P95, 20 % better / 25 % worse | 5 / 0 | 3 / 5 |
| position P95 above 50 m | 9 > 8 | 10 > 8 |

On the `HKHarshUrban1` tunnel the heading P95 falls from 85 to 14 deg, but the position
P95 rises from 417 to 500 m. The number of tunnels 25 % worse than the preset in
position stays about the same (39 and 40). The largest losses are
`HKMediumUrban1` (228 to 437 m, 180 s) and `MELC_20241114_3` Leica (heading 58 to
179 and 46 to 94 deg, its attitude was broken before). Development data, no holdout,
not in the preset.

**Why the yaw gyro bias goes wrong, and a sixth option.** On that `HKHarshUrban1`
tunnel the car stands for 60 s before it first moves:

- The stand-still gives the bias well, -0.20 deg/s against -0.15 deg/s in truth. Its
  sigma stays at the first value, 0.57 deg/s. It is the
  [known flaw](attitude_ppc_validation.md#why-the-attitude-tips-over-at-a-start-gnss-fuse---output-rest-level-covariance)
  that also tips the car over at a start.
- In the first turn the sideways constraint then moves the bias, and at the next
  stops the sideways constraint and the zero velocity move it on, to -0.46 deg/s.
- `--output-rest-level-covariance` sets the sigma after a rest (0.1 deg/s) and stops the first
  part, `--output-heading-hold-steady-rate` the second. With both the bias is
  -0.16 deg/s when the outage begins. With the first alone it is -0.31 deg/s.

Bias error when the outage begins, 155 tunnels of 60 s with a heading, without GICI:
above 0.1 deg/s on 15 with the four options and on 5 with all six; 90 % are below
0.094 and 0.043 deg/s.

All 399 tunnels, the four options > with both added:

| | 60 s, 203 tunnels | 180 s, 196 tunnels |
| --- | ---: | ---: |
| heading P95, median | 0.45 > 0.42 deg | 0.60 > 0.59 deg |
| heading P95, better / worse | 18 / 3 | 14 / 7 |
| heading P95 above 20 deg | 18 > 14 | 21 > 16 |
| position P95, median | 2.01 > 2.03 m | 3.04 > 2.95 m |
| position P95, better / worse | 10 / 2 | 8 / 7 |
| position P95 above 50 m | 9 > 5 | 10 > 6 |
| roll and pitch P95, better / worse (and 0.1 deg) | 8 / 1 | 5 / 4 |
| position P95 25 % worse than the preset | 18 > 16 | 21 > 22 |

- **`--output-rest-level-covariance` alone is not safe here:** `HKHarshUrban1` 186322,
  180 s, goes from 55 to 1000 m. With both options it is 27 m.
- **Losses with both:** `Data15_20200922`, 180 s, 4 to 26 m and heading 1.7 to 17 deg;
  `HKMediumUrban1`, 180 s, 228 to 312 m (437 m with the steady rate alone);
  `20240720_data00_100c`, 180 s, heading 87 to 178 deg (position 166 to 18 m).
- **Not mended:** the position on the `HKHarshUrban1` tunnel above, 417 to 386 m, although its
  heading P95 falls from 85 to 4 deg.
  Against the preset it is worse, 288 to 386 m (heading 84 to 4 deg). RTK gives no position in the
  60 s after the outage, and the estimate moves on at about 20 km/h while the car stands.
  Over all epochs of the 60 s: heading P95 105 to 7 deg, position 289 to 392 m.
  The heading figures above count the moving epochs only, here about 3 of 61.
- **Whole runs,** 86 inputs, the four options > all six, changes above 10 % and 0.3 m or
  0.5 deg. Position P95 better on 5 (`HKHarshUrban1` 150 > 124, `HKMediumUrban1` 41 > 26,
  `Tunnel1` F9P 41 > 21, `Tunnel1` NovAtel 483 > 382, `Data04_20220315` 0.85 > 0.11 m), worse on
  1 (`20240709_data00_100c` 6.9 > 8.4 m). Heading P95 better on 5 (`HKHarshUrban1` 10.0 > 5.3,
  `HKMediumUrban1` 6.0 > 2.8, `hkstp_l_01` 7.9 > 2.9, `Tunnel1` F9P 9.1 > 6.8,
  `HKDeepUrban1` 2.9 > 2.3 deg), worse on 1 (`Tunnel1` NovAtel 4.0 > 8.1 deg).

Development data, no holdout, none of it in the preset.

**A stand-still the filter does not believe (`gnss fuse --output-rest-overrides-speed`).** Why the position still runs away on the
`HKHarshUrban1` tunnel 185535, with all six options:

- **The speed goes wrong before:** in the last 5 s before the car pulls away the gyro reports a pitch of 0.7 deg that
  neither the accelerometers nor the reference show. The filter follows it, because its pitch sigma is 0.08 deg. The speed
  is then 4 to 5 m/s too low, and the braking ends in 5 m/s backwards.
- **The stand-still is refused:** without GNSS a rest needs a steady IMU and an own speed of at most 0.5 m/s plus
  three sigma. The IMU is steady 8 s after the outage, but the speed is 4.8 m/s and its sigma 0.5 m/s. The rest counts
  50 s after the outage, once the sigma has grown to 2 m/s.

When is the IMU that steady while the car moves? 83 inputs, 61 h moving and 19 h at rest, inputs of one drive counted
apart, epochs without a reference left out:

| steady for at least | stretches | above 1 m/s | highest speed |
| --- | ---: | ---: | ---: |
| 2 s | 1980 | 13 | 3.4 m/s |
| 3 s | 1769 | 7 | 2.6 m/s |
| 10 s | 1118 | 1 | 1.8 m/s |
| 15 s | 865 | 0 | - |

All 13 are from `Data03_20150722`, a car that creeps. So a steady IMU overrules the own speed after 3 s if that is
above 4 m/s, and after 12 s in any case. The six options > with this one as well:

- **399 tunnels:** it acts on 10 and changes nothing on the others. Position P95 better on 7, none worse (limits 2 % and 0.05 m):
  `HKHarshUrban1` 386 > 131 m (289 m with the preset) and 38 > 23 m, `Data15_20200922` 26 > 14 m, `HKDeepUrban1` 25 > 20 m and
  6.2 > 3.1 m, GICI 3.3 3.8 > 1.6 m, GICI 5.2 0.8 > 0.7 m. Heading P95 up to 5 deg better; `nagoya_run2` 1.8 > 2.5 deg.
- **86 whole runs:** 4 change. `HKHarshUrban1` position P95 124 > 43 m (399 m with the preset) and heading P95 5.3 > 2.7 deg; the other three by less than
  0.1 m and 0.1 deg.
- **Limits:** the thresholds were chosen on these data, no holdout. A train or a boat can be steady at speed: not for those.
  Off by default; part of `--preset vehicle-attitude-outage` since 2026-12-26, as its [holdout rule](outage_preset_holdout.md#first-revision-2026-12-26) says.
- **Not mended:** the pitch that follows the gyro at rest, see next.

**Gyros noisier than the table says (`gnss fuse --output-gyro-noise-from-rest`).** Why the pitch follows the gyro there: the filter
takes 4.0e-5 rad/s/sqrt(Hz), the `tactical` default of `--imu-grade`. Measured from the differences of 1 s means at rest:

| IMU | density, noisiest axis (1e-5 rad/s/sqrt(Hz)) |
| --- | ---: |
| UrbanNav and UrbanV2X, Hong Kong | 127 to 152 |
| GICI | 14 to 31 |
| the others | 0.3 to 15, one Melbourne input 31 |

Means over 2 and 5 s give about the same, so it is white noise. Over 5 s it turns the pitch by 0.13 deg in the median at Hong Kong, while
the accelerometers move by 0.02 deg.

The option measures it while the IMU is steady (`GyroRestNoise`, from the 11th second on) and uses it where it is higher than the table.
The seven options that `--preset vehicle-attitude-outage` had then > with this one as well, 399 tunnels, changes above 10 % and 0.3 m, 0.3 deg or, for roll and pitch, 0.1 deg:

| | 60 s, 203 tunnels | 180 s, 196 tunnels |
| --- | ---: | ---: |
| position P95, better / worse | 7 / 1 | 4 / 1 |
| heading P95, better / worse | 2 / 0 | 8 / 0 |
| roll and pitch P95, better / worse | 4 / 1 | 3 / 1 |

- **Mostly Hong Kong:** `HKHarshUrban1` 185 > 62 m (heading 35 > 3.7 deg), 131 > 48 m, 23 > 11 m. Its tunnel 185535 is now at 48 m, 289 m with
  `--preset vehicle-attitude`. `scripts/promo/render_standing_heading.py` shows it as a video.
- **All eight options against `--preset vehicle-attitude`:** position P95 above 50 m on 10 instead of 85 of the 399, heading P95 above 30 deg on
  5 instead of 24; position P95 at least 25 % worse on 37.
- **Corrected 2026-12-26:** this said 28 instead of 46. The score takes the heading only while the car moves, and gives 180 deg where it never
  does. On 28 of the 399 the car stood for all of the 60 s, and 24 (preset) or 23 (all eight) of those counted as reversed, though only 2 and
  none were above 30 deg. They are now scored over all epochs. The better / worse counts above leave them out as equal, or nearly so.
- **The 5 that remain are 3 cases, two of them with two IMUs each:**
  - `20240720_data00`: the heading was latched while RTK was 30 to 50 m off, 48 deg wrong with a sigma of 3 deg. Turning it back while driving left a
    wrong gyro bias of about 0.8 deg/s, which the outage integrates to 153 deg while the sigma says 1 deg. The only one of the three that a filter could avoid.
  - `20240715_data01`: no position before the outage and no usable Doppler after it, so the heading was never latched. The sigma says 180 deg.
  - `HKHarshUrban1`: hardly any driving with GNSS before the outage, none after it, never latched. The sigma says 180 deg, but the position runs off by 4 km.
  - `--output-doppler-robust` settles two of the three, see [below](#a-wrong-doppler-velocity-at-the-heading-latch).
- **Worse:** `tokyo_run2` 8.4 > 10.3 m, `HKDeepUrban1` 2.7 > 3.4 m, and roll and pitch of `tokyo_run2` 0.98 > 1.42 deg.
- **86 whole runs:** position P95 better on 3 (`HKDeepUrban1` 37 > 8 m, `HKHarshUrban1` 43 > 31 m, `HKMediumUrban1` 26 > 21 m) and worse on none,
  heading P95 better on 2 and worse on none; the median position error of `HKMediumUrban1` 3.5 > 4.5 m.
- **What helped less:** holding roll and pitch at rest, or levelling them with the accelerometers. On 14 Hong Kong tunnels the mean ratio of the
  heading P95 was 0.78 and 1.00, with the measured noise 0.51.
- **Limits:** development data, no holdout; part of `--preset vehicle-attitude-outage` since 2026-12-26. It needs 11 steady seconds at rest with GNSS before; until then the table counts.
  Vibration of the engine at rest is part of what it measures.

### A wrong Doppler velocity at the heading latch

The first case above: `20240720_data00` latched its heading 65 deg wrong, with a sigma of 5 deg. The car drove at 4 m/s towards 198 deg, but
three Doppler velocities in a row said 12 to 15 m/s towards 133 to 135 deg, and the filter took that for the heading. `scripts/promo/render_wrong_start.py` shows it as a video. The later corrections put the rest of the error into the gyro bias.

No new option was needed. The existing `--output-doppler-robust` weights the signals by C/N0 and against each other; with it the speed is within 0.2 m/s of the truth at the
latch, the heading is 1 deg off, and 0.4 instead of 152 deg at the end of the 180 s (other IMU: 0.1 instead of 97). `--output-prelatch-guard` changed nothing there;
`--output-latch-course-sigma 10` latched 6 s later and still reached 20 deg.

On the 399 pseudo tunnels, windows above a limit (P95 of the 60 s after the tunnel, heading at rest scored as well):

| | `vehicle-attitude` | eight options | and `--output-doppler-robust` |
| --- | ---: | ---: | ---: |
| position above 50 m | 85 | 10 | 8 |
| heading above 30 deg | 24 | 5 | 2 |
| heading above 10 deg | 38 | 8 | 2 |
| position, median | 8.4 m | 2.5 m | 2.3 m |
| position at least 25 % worse than `vehicle-attitude` | - | 37 | 39 |

*Eight options* is the preset for outages with seven options, as it was then, and `--output-gyro-noise-from-rest`. The changes from there, better / worse:

| | tunnels of 60 s | of 180 s | 86 whole runs |
| --- | ---: | ---: | ---: |
| position P95 | 45 / 11 | 32 / 17 | 26 / 2 |
| heading P95 | 26 / 4 | 39 / 7 | 9 / 2 |
| roll and pitch P95 | 17 / 6 | 22 / 4 | 7 / 1 |

- **`HKHarshUrban1` latches too:** heading 6.6 deg, position 107 m instead of 4.1 km. Which part of the option does it was not looked into.
- **The two that remain** are `20240715_data01` with both IMUs, without a position before the tunnel.
- **Worse:** `Tunnel1` F9P as a whole run 21 > 59 m, known from [its evaluation](attitude_ppc_validation.md#doppler-velocity-in-the-city-gnss-fuse---output-doppler-robust); `GICI_3.1` heading 1.3 > 4.2 deg;
  among the tunnels `HKHarshUrban1` 62 > 76 m and `20240719_data01` 5 > 13 m.
- **Limits:** development data. The [holdout of the option](doppler_robust_holdout.md) is not decided. Both options are
  part of `--preset vehicle-attitude-outage` since 2026-12-26, as its [holdout rule](outage_preset_holdout.md#third-and-last-revision-2026-12-26) says.

### The options of `--preset robot` in `gnss fuse`

[`--preset robot`](rtk_robot_preset.md) of `gnss solve` has far fewer wrong FIX. Does that help the attitude? Its options on top of
`--preset vehicle-attitude`, whole development drives (2026-12-28). Better / worse: changes above 10 % and 0.3 m, 0.3 deg or, for roll
and pitch, 0.1 deg.

| | drives | FIX share | position P95 | heading P95 | roll and pitch P95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `--low-ratio-guard-threshold 1e9 --low-ratio-min-fixed-ambiguities 8` | 73 | 60.7 > 57.2 % | 10 / 3 | 3 / 1 | 1 / 2 |
| `--phase-motion-slip-threshold 0.05` | 73 | 60.7 > 64.8 % | 13 / 7 | 2 / 4 | 0 / 0 |
| both | 25 | 65.9 > 65.9 % | 6 / 4 | 2 / 1 | 1 / 0 |
| `--doppler-time-update-sigma 0.2` | 25 | 65.9 > 62.7 % | 3 / 9 | 2 / 2 | 1 / 1 |
| guard and `--rtk-snr-elevation-mask 8 --rtk-snr-elevation-mask-adaptive 50` | 24 | 66.8 > 61.8 % | 6 / 6 | 3 / 2 | 1 / 1 |

- **No gain for the attitude:** most drives do not change, so no preset takes any of them.
- **The slip test keeps wrong FIX as well.** The Doppler test often drops good ambiguities, and wrong ones with them. On `GICI_3.2`
  RTK stayed 15 m off for two minutes with the new test, mostly with 8 or more fixed ambiguities, so the guard does not see it: position P95
  0.9 > 15 m, with the guard too. Better: `MSF_20201029` 1.1 > 0.2 m.
- **The guard** helps `nagoya_run3` (7.4 > 4.2 m) and `HKHarshUrban1` (399 > 191 m), but `Tunnel1` F9P, three minutes with a tunnel, went from 41 m to 2.5 km.
- **With `--preset vehicle-attitude-outage`,** 13 of the harder drives: the guard has position P95 4 / 1 and heading 0 / 0, `Tunnel1` 59 > 62 m;
  the slip test 4 / 4 and 1 / 1, `GICI_3.2` again 15 m.
- `gnss fuse` takes the first two, off by default. The other two are left out.
- **Limits:** development data; the values are those of `--preset robot`, chosen in part on PPC and Hong Kong, not tuned for `gnss fuse`.
