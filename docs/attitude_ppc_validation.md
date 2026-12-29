# Attitude on the PPC runs: sigma, mounting angle and two rejected latch fixes

Roll, pitch and heading of `gnss fuse` (the `--navi776-tc` PPC command of
`gnss_ppc_native_replay.py`, plus `--attitude-csv`) scored with
`gnss attitude-eval` against the Applanix POS LV attitude in each run's
`reference.csv`, on all six PPC-Dataset runs. Heading statistics use moving
epochs (reference speed >= 1 m/s).

```bash
gnss_fuse --data-dir PPC-Dataset/<city>/<run> --lever-arm <FLU> --preset low-cost \
    --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting --no-arfilter \
    --navi776-tc --out fused.pos --attitude-csv attitude.csv
gnss attitude-eval --attitude attitude.csv --reference-csv PPC-Dataset/<city>/<run>/reference.csv
```

Lever arms are those of `gnss_ppc_native_replay.py` (Tokyo `0.31,0,0.55`,
Nagoya `0.593,0.670,1.216`).

## Baseline: a constant offset, and a sigma 5-10x too small

| run | roll mean | pitch mean | roll std | pitch std | median roll 1σ | inside 3σ: roll / pitch / heading (%) |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| tokyo run1 | +0.35 | -0.44 | 0.28 | 0.22 | 0.029 | 6 / 6 / 18 |
| tokyo run2 | +0.26 | -0.40 | 0.18 | 0.16 | 0.027 | 14 / 4 / 12 |
| tokyo run3 | +0.24 | -0.32 | 0.18 | 0.25 | 0.033 | 10 / 6 / 17 |
| nagoya run1 | -0.89 | -2.17 | 3.04 | 2.03 | 0.035 | 5 / 5 / 0 |
| nagoya run2 | +0.48 | -0.80 | 0.39 | 0.29 | 0.031 | 9 / 3 / 25 |
| nagoya run3 | -0.25 | -0.77 | 0.26 | 0.28 | 0.031 | 17 / 6 / 50 |

Degrees. A Gaussian puts 99.7 % inside 3σ.

- **Mounting angle.** Tokyo's offsets repeat run to run (roll +0.24 to
  +0.35, pitch -0.32 to -0.44, heading median -1.26 to -1.49): the IMU frame
  is turned against the POS LV frame. Nagoya's pitch repeats (-0.77 to
  -0.80); its roll does not (+0.48 on run2, -0.25 on run3).
- **The attitude sigma is overconfident.** After the heading latch the
  roll/pitch 1σ is about 0.03 deg, while the spread *after* removing the
  offset is 0.16-0.39 deg. Removing the offset does not make it honest.
- **Nagoya run1** latches the heading backwards while reversing out of the
  parking space (heading |error| median 96 deg; `--heading-recovery-*` is off
  by default, see `fusion_processor.hpp`). Its roll/pitch follow.
- The 40 s fixture's "heading lock" time (error below 5 deg *for good*) is not
  a useful figure on a 30-60 minute run: one late excursion resets it. Use
  `heading_lock.moving_fraction_within` instead.

## Boresight: `gnss fuse --imu-boresight-rpy-deg`, cross-validated

`--imu-boresight-rpy-deg r,p,y` rotates the IMU samples into the vehicle
frame after the axis convention. The values are the offsets
`gnss attitude-eval` reports (`suggested_boresight_rpy_deg`: median roll and
pitch error, median heading error while moving). Each run below got the
average of the **other** runs of its city, never its own; Nagoya run1 is not
used as a source (its heading is wrong).

| run | roll RMS | pitch RMS | heading p50 | heading p95 | heading < 5° (%) |
| --- | --- | --- | --- | --- | --- |
| tokyo run1 | 0.44 → 0.29 | 0.49 → 0.25 | 1.64 → 0.90 | 5.35 → 5.98 | 93.9 → 94.1 |
| tokyo run2 | 0.32 → 0.16 | 0.43 → 0.13 | 1.34 → 0.38 | 2.47 → 1.81 | 99.32 → 99.96 |
| tokyo run3 | 0.30 → 0.21 | 0.41 → 0.20 | 1.36 → 0.49 | 2.95 → 3.84 | 99.9 → 96.2 |
| nagoya run1 | 3.17 → 2.71 | 2.97 → 2.55 | 96.1 → 94.9 | 171 → 172 | 2.1 → 2.1 |
| nagoya run2 | 0.62 → 0.84 | 0.85 → 0.29 | 1.61 → 1.60 | 8.01 → 8.11 | 87.4 → 87.1 |
| nagoya run3 | 0.36 → 0.82 | 0.82 → 0.31 | 0.79 → 0.81 | 4.04 → 4.36 | 97.2 → 96.4 |

- Where the offset repeats it transfers: Tokyo roll and pitch RMS fall by a
  third to two thirds and the heading median by half or more; Nagoya pitch
  falls from 0.8 to 0.3 deg. Nagoya roll gets worse, as its roll offset
  changes sign between runs.
- The heading tail does not follow the median. On Tokyo run3 the fraction
  under 5 deg drops from 99.9 to 96.2 % (one 40 s stretch near t = 600 s and
  four short episodes, all below 8 deg). Yaw-only boresight on run3 gives
  heading p50 0.41 deg, p95 2.33 deg, 99.88 %; tilt-only gives roll/pitch RMS
  0.20/0.20 deg but 98.7 %. A 0.01 deg roll perturbation leaves it at
  99.94 %, so this is not run-to-run noise.
- **Noise floor.** The same 0.01 deg roll perturbation moves run3's roll/pitch
  RMS by up to 0.05 deg, and Tokyo run1's fused 3D error p90 from 4.89 to
  5.87 m (`scripts/analysis/score_fused_output.py`): that run's position
  quantiles hinge on the RTK fix sequence. With the boresight, positions
  change within that noise (Tokyo run2/run3 p90 2.58 → 2.02 m and 2.16 →
  1.44 m, run1 4.89 → 5.90 m, Nagoya run2/run3 equal), so no position claim
  is made either way.

The option is off by default and the default output is unchanged
(`--imu-boresight-rpy-deg 0,0,0` is byte-identical to leaving it out). Use it
when the attitude must refer to a vehicle or reference frame and the
mounting angle has been calibrated on other drives of the same installation.

## Reported sigma: process noise does not help, a floor does

**A noisier IMU model is worse.** With `--imu-grade industrial` or
`consumer` instead of the default `tactical`, attitude gets worse on every
run (Nagoya run2 heading p95 8.0 → 18.9 → 29.1 deg, Tokyo run1 5.4 → 11.0 →
14.1 deg) and 3σ coverage barely moves (Tokyo run2 roll/pitch/heading
14/4/12 → 12/6/23 → 48/21/74 %). The missing error is not white sensor noise
but slowly varying error (mounting residual, vehicle flex, frame
differences), which no process-noise setting describes.

**`gnss fuse --attitude-sigma-floor-deg r,p,y`** (default `0,0,0`) adds a
per-axis floor in quadrature to the `--attitude-csv` sigma columns and
nothing else: angles and positions are byte-identical. `gnss attitude-eval`
suggests the floor (`suggested_sigma_floor_deg`: 68th percentile of
`|error - median|` after the latch, heading while moving). Each run below got
the average boresight and floor of the **other** runs of its city (Nagoya
run1 again excluded as a source), through the tools themselves:

| run | floor (deg) | inside 3σ, roll / pitch / heading (%): filter σ → + boresight → + floor |
| --- | --- | --- |
| tokyo run1 | 0.10, 0.14, 0.66 | 6/6/18 → 30/56/38 → **84/90/80** |
| tokyo run2 | 0.13, 0.14, 0.88 | 14/4/12 → 45/69/68 → **99/99/99** |
| tokyo run3 | 0.13, 0.11, 0.87 | 10/6/17 → 69/54/58 → **92/91/93** |
| nagoya run2 | 0.13, 0.22, 1.61 | 9/3/25 → 4/37/26 → 13/**97**/**87** |
| nagoya run3 | 0.28, 0.22, 3.06 | 17/6/50 → 5/24/49 → 71/**97**/**100** |

Whole runs, pre-latch epochs included (a Gaussian puts 99.7 % inside 3σ).
The errors are heavier-tailed than Gaussian (|error| p95/p68 of 2.5-4
against 1.96), so a floor fixed at the 1σ level stays short at 3σ on Tokyo
run1. Nagoya roll stays poor because its offset does not transfer between
runs; a floor cannot repair a calibration that does not hold.

## Reverse starts (Nagoya run1)

Nagoya run1 is the only reverse start among these runs. The opt-in
`--heading-latch-direction-check` turns its heading 4 s after the latch: with
`--output-lateral-constraint` and no boresight, 3D p90 is 5.4 m instead of
65 m. The check failed its holdout (no wrong turn, 80 % found); see
[reverse starts](imu_fusion.md#reverse-starts). The tables on this page are
without it.

## Rejected: two changes at the heading latch

On the 40 s fixture roll/pitch jump by about 2.5 deg right after the latch,
while the pre-latch roll/pitch sigma reads 7-10 deg with a true error of
0.3 deg. Two changes aimed at it were tried and dropped:

1. **Reset the tilt and bias covariance at each pre-latch stand-still
   re-alignment** (the re-alignment resets the nominal values but not their
   covariance). Fixture only: roll max 5.1 → 2.4 deg, pitch RMS 0.76 → 0.86
   deg, heading worse.
2. **Reset the attitude covariance along world up instead of body z at the
   latch.** The pre-latch 180 deg yaw uncertainty lies along world up in the
   body frame; with a 2.5 deg tilt its sin(tilt) share (about 8 deg) stays on
   roll/pitch after a body-z reset, which explains the 7-10 deg. Projecting it
   out is the consistent reset, but on the six runs it was mixed (Tokyo run1
   roll max 3.9 → 6.6 deg, heading p95 5.4 → 8.2 deg; Nagoya run3 heading p95
   4.0 → 6.9 deg; small gains elsewhere).

Neither is in the code.

## Heading drift: `gnss fuse --output-lateral-constraint`

A car does not slide sideways. The independent output filter (the source of
`--out` and `--attitude-csv` under `--navi776-tc`) takes that as a zero
sideways-velocity measurement at every IMU sample once its heading is latched,
which ties the heading to the direction of travel. Default off.

The first version diverged on five of ten usable runs of
[another data set](lateral_constraint_holdout_results.md). The option now also
waits until roll and pitch are known to 1 deg, updates once per 0.1 s, and does
not let a GNSS position beyond 3 sigma correct the attitude and the biases. In
that form it [passed a second holdout](lateral_constraint_holdout_v2_results.md)
on five other runs. The PPC runs below were used to choose these settings, so
they are development figures. Boresight and floor are the leave-one-out values
above, calibrated without the constraint.

| run | heading p50 | heading p95 | heading < 5° (%) | roll std | pitch std | 3D p90 (m) |
| --- | --- | --- | --- | --- | --- | --- |
| tokyo run1 | 0.90 → 0.45 | 5.98 → 1.31 | 94.1 → 100.0 | 0.24 → 0.13 | 0.25 → 0.14 | 5.90 → 2.83 |
| tokyo run2 | 0.38 → 0.29 | 1.81 → 1.42 | 100.0 → 100.0 | 0.15 → 0.15 | 0.13 → 0.17 | 2.02 → 1.66 |
| tokyo run3 | 0.49 → 0.42 | 3.84 → 1.06 | 96.2 → 100.0 | 0.20 → 0.14 | 0.20 → 0.15 | 1.44 → 1.39 |
| nagoya run1 | 94.86 → 4.35 | 171.77 → 177.14 | 2.1 → 51.6 | 2.43 → 2.11 | 2.08 → 2.00 | 65.44 → 60.37 |
| nagoya run2 | 1.60 → 0.51 | 8.11 → 3.24 | 87.1 → 97.4 | 0.39 → 0.23 | 0.29 → 0.17 | 18.94 → 9.43 |
| nagoya run3 | 0.81 → 0.41 | 4.36 → 1.79 | 96.4 → 99.5 | 0.27 → 0.22 | 0.31 → 0.23 | 8.89 → 8.05 |

- **Nagoya run1 is not fixed by this option alone** ([reverse starts](#reverse-starts-nagoya-run1)).
  It still latches backwards. The heading comes
  round later than with the first version, which held it within 5 deg for
  74.3 % of the moving epochs instead of 51.6 %.
- **SmartPNT Data16 gets worse** (heading p95 2.68 → 9.09 deg), see the
  [second contract](lateral_constraint_holdout_v2.md#development-evidence).
- A vehicle that can move sideways must not use it.

Tried on Tokyo with the first version and not adopted:

- **The existing `--nhc`** (sideways and vertical, all filters). Heading p95
  falls on all six runs, but pitch std rises 1.9-4.2 times on the five
  runs that latch forwards: its vertical half
  assumes that the vehicle frame is level with the direction of travel, and
  this frame is 2-3 deg nose-up.
- **Sideways only, in every filter.** Heading p95 1.46 / 1.69 / 2.04 deg, but
  3D p90 rises on all three runs (5.90 → 8.77, 2.02 → 2.92, 1.44 → 5.47 m),
  since it also steers the closed-loop INS and with it the RTK stream. Weaker
  sigmas (1 and 3 m/s) were worse on heading.
- **Zero-angular-rate update** (1 s mean gyro at rest observes the gyro bias).
  Alone it was mixed (heading p95 5.98 → 4.23, 1.81 → 3.12, 3.84 → 3.16 deg);
  on top of the constraint it did not improve the heading consistently and
  raised the 3D p90 on all three runs.

## Heading at rest: `gnss fuse --output-heading-hold`

A parked car does not turn, but the filter keeps integrating the gyro and its
bias error. On five PPC runs (all but nagoya run1) the heading moves 0.2-0.6 deg
at a typical stop and up to 3.4 deg at the worst; on Tokyo run1 and run3 about
40 % of the time outside the antenna beam (next section) starts at a stop.

With the option (default off, output filter only), after the heading latch,
while the ZUPT stationarity test holds **and** the yaw rate averaged over 0.5 s
is within 0.05 deg/s of the gyro bias:

- the measured yaw rate is not integrated and no update moves the yaw. Its
  covariance is left alone, so the yaw sigma still grows as before;
- every second at rest gives one measurement of the yaw gyro bias (0.01 deg/s).

Both parts were added after a first version, which only held the yaw, made
nagoya run2 worse (83.7 → 79.1 % in the beam, 3D p90 9.3 → 12.8 m):

- The ZUPT test also passes a car that creeps through a turn at up to about
  1 deg/s, and the hold lost that turn. The rate condition brings the beam
  figure back to 84.2 %, but not the position.
- The position error remained until the hold also measured the bias. That brings the 3D p90 back to 9.6 m.
- Holding only when the yaw sigma is small was considered and not built: on
  282 stops the hold helped more often than it hurt at every sigma level.

Development figures, `--output-lateral-constraint` without → with the hold:

| run | in the antenna beam (%) | heading p95, moving (deg) | 3D p90 (m) |
| --- | --- | --- | --- |
| tokyo run1 | 94.7 → 99.3 | 1.30 → 1.05 | 2.81 → 2.81 |
| tokyo run2 | 96.9 → 98.3 | 1.41 → 1.24 | 1.65 → 1.64 |
| tokyo run3 | 97.4 → 99.8 | 1.06 → 0.94 | 1.38 → 1.38 |
| nagoya run2 | 83.7 → 83.4 | 3.24 → 2.58 | 9.33 → 9.63 |
| nagoya run3 | 87.5 → 96.9 | 1.78 → 1.26 | 8.00 → 7.99 |

On 20 other runs (nagoya run1, UrbanNav Tokyo and Hong Kong, SmartPNT-POS; both
sides also with `--heading-latch-direction-check`), geometric means of the
ratio with / without the hold:

| | all 20 | 17 without Hong Kong |
| --- | --- | --- |
| heading p95, all epochs | 0.72 (15 better, 1 worse) | 0.65 (15 better, 0 worse) |
| heading p95, moving | 0.96 (7 better, 2 worse) | 0.91 (6 better, 1 worse) |
| 3D p50 / p90 | 1.03 / 1.01 | 1.00 / 0.99 |

Better and worse count changes of more than 5 %. Hong Kong Medium-Urban-1 gets
clearly worse: heading p95 32 → 67 deg, 3D p50 38 → 101 m. Its heading is
already unusable without the hold.

The heading sigma becomes too small on some runs: the share of moving epochs
within 3 sigma falls from 48 to 14 % on SmartPNT Data03, 29 to 13 % on Data02
and 12 to 1 % on Data14, where a constant heading offset of 0.9-2.3 deg dominates.

Limits:

- **Small holdout.** The form and its limits were chosen on the runs above. It then
  [passed](heading_hold_holdout_results.md) on five unused runs: heading p95 over all
  epochs 38 % lower on average, none worse.
- **Not safe where the position is already unusable**, as Hong Kong Medium-Urban-1
  shows.
- **A wrong heading is held too.** Use it with `--heading-latch-direction-check`
  where the car may start in reverse.
- Not for a vehicle that is turned while it stands: a ferry, a turntable, a boat.
- A bias error above 0.05 deg/s at the latch is not learned at rest; the filter
  then behaves as without the option until its other updates have reduced it.

### A stop test that does not need the gyro bias: `--output-heading-hold-steady-rate`

On the UrbanV2X drive `hkstp_l_01` the hold was never on during a stop of 50 s, and the heading turned by 40 deg:

- the Doppler velocity read 1.5 to 2.6 m/s at rest, so the speed gate of the ZUPT test (0.5 m/s) was shut;
- the yaw gyro bias had gone wrong, to +0.6 deg/s where the gyro showed -0.14, and the hold needs the rate within 0.05 deg/s of the bias;
- that IMU, as the one of the UrbanNav Hong Kong drives, has 0.5 deg/s of noise per sample. Its mean over 0.5 s scatters by 0.07 deg/s, so even with the
  right bias the rate condition fails about half of the time;
- for 25 s the car shook too much for the ZUPT test.

The option (default off, implies `--output-heading-hold`) also takes the vehicle to be at rest when the means of the yaw rate over 1 s stayed within
0.02 deg/s, or 4 sigma of their noise, for 5 s, and the GNSS speed is at most 3 m/s. The mean is then the bias, whatever the filter had.
Checked offline against the truth of 52 inputs with stops, one IMU per drive, it found 87-100 % of the time at rest (66 % on
`Data03`). It also passed 2,527 s of slow creeping, where its rate was more than 0.05 deg/s off the bias in 80 s (0.29 at most).

All 74 development inputs (the 56 and the 18 of the [last holdout](output_options_holdout_v2.md)), `--preset vehicle-attitude` without > with the option:

| | ratio | better | worse |
| --- | ---: | --- | --- |
| heading p95, all epochs | 0.96 | 6 | 1 |
| heading p95, moving | 0.98 | 5 | 1 |
| roll and pitch p95 | 1.00 | 1 | 0 |
| position p50 / p95 | 1.00 / 0.99 | 1 / 2 | 1 / 0 |

| heading p95, all epochs (deg) | without | with |
| --- | ---: | ---: |
| `hkstp_l_01` | 13.9 | 2.1 |
| HKHarshUrban1 | 11.9 | 5.4 |
| HKMediumUrban1 | 4.6 | 2.7 |
| HKDeepUrban1 | 4.3 | 3.1 |
| nagoya run2 | 2.1 | 1.5 |
| `Tunnel1`, F9P | 9.0 | 6.7 |
| `Tunnel1`, NovAtel | 3.9 | 8.0 |

Better and worse: by more than 10 % and 0.5 deg (heading), 0.2 deg (tilt), 0.1 / 0.3 m (position). The other inputs hardly change. The worse one has no GNSS for 178 s;
both runs enter that gap with the same bias, within 0.005 deg/s of the truth, and drift apart inside it, so it does not speak against the test.

- **Development figures only,** no holdout yet ([rule](heading_hold_steady_holdout.md), data still missing); the option is not part of `--preset vehicle-attitude`.
- A turntable or a ferry that turns at a constant rate is taken for a bias, whatever the rate. The first 5 s of a stop are not covered.

## Doppler velocity in the city (`gnss fuse --output-doppler-robust`)

The wrong velocity at rest comes from weak signals. On `hkstp_l_01` the median Doppler residual is 0.03-0.06 m/s for strong
signals and 0.65 m/s below 25 dB-Hz (99th percentile 5 m/s), and the output filter's velocity weights by elevation only.

The option (default off, needs `--independent-output-filter`; the RTK stream is unchanged) weights by C/N0 as well, down-weights
signals that disagree with the others, and takes the sigma from their scatter. An epoch with fewer than 5 good satellites or without
agreement gives no velocity. Speed error p95 of the velocity alone: `hkstp_l_01` at rest 2.04 to 0.12 m/s, tokyo run1 moving 1.81 to 0.32,
nagoya run2 moving 2.45 to 0.70.

Earlier versions sent two SmartPNT drives (`Data05`, `Data20`) off by tens of kilometres and made the position P95 worse on eight inputs. A small sigma
exposes weaknesses of the filter that a large one hides. The option therefore brings a remedy for each of them:

- **Roll and pitch sigma at the heading latch.** Before the latch it grows without limit, to hundreds of degrees, while the angles
  themselves were mostly within 0.5 deg. The first tight velocity then turned the vehicle upside down. It is now at most 3 deg at the latch
  (`--output-latch-tilt-limit`, also usable alone, [evaluated alone](latch_tilt_limit_holdout.md)).
- **Return after an outage.** On `20240714_data00` FIXED positions good to 0.1 m were refused for 130 s. With no position accepted for 10 s, three refused FIXED ones in a row now
  move the filter there, instead of 30.
- **Stand-still without GNSS.** The last GNSS speed decided for ever whether the ZUPT test may stop the car. If it was below 0.5 m/s, a car that crept on at
  3 m/s through a stretch without GNSS was held at zero. When the speed is older than 2 s, the spread of accelerometer and gyro over 1 s now has to be below twice
  its median at rest, learned on the same drive. Of the time at 0.5 to 5 m/s, checked against the truth on 12 inputs,
  that passes at most 0.1 % on 5, about 1 % on nagoya run1 and `MEL_20241020_1`, 15 % on tokyo run1 and 3 to 53 % on the four with the noisy Hong Kong IMU.
- **Few satellites.** With 5 to 9 the velocity error was 2 to 3 times what its sigma said. The sigma now grows by 1 + 2.5 / (satellites - 4).
- **Epochs without an RTK position** give their Doppler velocity too. On three SmartPNT drives 23 to 35 % of those epochs have one.

- **Position jumps.** On nagoya run3 a FIX ended 5 m of FLOAT error just before a stop. The correction kicked the velocity, the next Doppler
  velocities took that kick for a tilt of 0.5 to 1 deg, and the heading turned by 3 deg over the next metres. A position far outside its expected error now corrects the position alone,
  if a velocity is at most 1 s old. In a synthetic FLOAT that jumps by 5 m this cuts the tilt from 0.64 to 0.12 deg. In one that drifts off at 0.5 m/s it doubles
  the tilt, from 0.12 to 0.24 deg, because the velocity is then wrong as well.

All 74 development inputs, `--preset vehicle-attitude` without > with the option:

| | ratio | better | worse |
| --- | ---: | ---: | ---: |
| heading p95, moving | 0.89 | 8 | 2 |
| heading p95, all epochs | 0.89 | 9 | 2 |
| roll and pitch p95 | 0.86 | 5 | 0 |
| position p50 | 0.94 | 8 | 0 |
| position p95 | 0.81 | 30 | 2 |

Better and worse as in the table above. The heading gain is on the Hong Kong and Melbourne drives; elsewhere it hardly changes.

| heading p95, all epochs (deg) | without | with | with, and `--output-heading-hold-steady-rate` |
| --- | ---: | ---: | ---: |
| `hkstp_l_01` | 13.9 | 3.7 | 2.6 |
| HKHarshUrban1 | 11.9 | 5.9 | 3.2 |
| `Tunnel1`, F9P | 9.0 | 3.5 | 3.6 |
| HKMediumUrban1 | 4.6 | 4.0 | 2.8 |
| HKDeepUrban1 | 4.3 | 1.8 | 1.4 |
| `MEL_20241020_1` | 2.3 | 0.8 | 0.8 |
| `Data16` | 1.4 | 0.5 | 0.5 |
| nagoya run3 | 0.8 | 0.7 | 0.7 |
| **`hkstp_s_02`** | 5.5 | 6.9 | 6.9 |
| **`Tunnel1`, NovAtel** | 3.9 | 7.4 | 6.8 |

| position p95 (m) | without | with |
| --- | ---: | ---: |
| HKHarshUrban1 | 252 | 36 |
| `Tunnel1`, NovAtel | 483 | 243 |
| HKMediumUrban1 | 126 | 81 |
| `Data16` | 50 | 8.2 |
| HKDeepUrban1 | 37 | 10 |
| `20240720_data00`, both IMUs | 14.3 / 13.5 | 10.3 / 10.2 |
| **`Tunnel1`, F9P** | 41 | 60 |
| **`Data04`** | 0.9 | 1.5 |

- **Not solved:** the inputs in bold. On `Tunnel1` there is no GNSS at all for 178 s and the result hangs on the IMU errors at the entry.
  The heading of `hkstp_s_02` is off while it settles, in the first 50 s after the latch.
- **Development figures only:** the option was designed and corrected on these inputs, there is no holdout yet ([rule](doppler_robust_holdout.md), data still missing), and it is not part of `--preset vehicle-attitude`.
- The combination with `--output-heading-hold-steady-rate` was run on the 10 inputs of the heading table only.

### Antenna offset of the Hong Kong drives

HKDeepUrban1, HKMediumUrban1 and HKHarshUrban1 are replayed everywhere in this documentation with a zero lever arm and scored at the point of the truth: a declared assumption, as
their data set publishes no lever arm. It is wrong by about 0.6 m. `Tunnel1`, made in the same week, publishes an IMU to antenna offset of -0.56, 0, -0.07 m (forward, left, up,
measured by hand to 0.1 m) for the same receiver, that is -0.56, 0, -0.21 m from the truth. The good FIXED positions of HKDeepUrban1 lie at -0.57, 0.01, -0.23 m and the five of
HKMediumUrban1 at one heading at -0.57, 0.01, -0.20 m. HKHarshUrban1 has too few to tell; its forward median is the same.

With that offset the median 3D error of the FIXED positions falls from 0.63 to 0.16 m (HKDeepUrban1) and 0.09 m (HKMediumUrban1). The fusion, zero > corrected:

| | position p95 (m) | heading p95, all epochs (deg) | roll and pitch p95 (deg) |
| --- | ---: | ---: | ---: |
| HKDeepUrban1, preset | 36.9 > 39.1 | 4.3 > 4.8 | 1.18 > 1.24 |
| with `--output-doppler-robust` | 10.5 > 9.6 | 1.8 > 1.8 | 0.68 > 0.74 |
| HKMediumUrban1, preset | 126 > 123 | 4.6 > 4.2 | 1.13 > 1.15 |
| with `--output-doppler-robust` | 81 > 78 | 4.0 > 4.1 | 0.96 > 0.96 |
| HKHarshUrban1, preset | 252 > 399 | 11.9 > 18.8 | 1.30 > 1.41 |
| with `--output-doppler-robust` | 36 > 36 | 5.9 > 5.5 | 0.75 > 0.75 |

- **The conclusions on both options hold.** With the corrected inputs, the [rule for the Doppler option](doppler_robust_holdout.md) still finds every limit met on the 67 development
  drives (city position p95 0.72 instead of 0.73), the [rule for the steady rate](heading_hold_steady_holdout.md) the same *undecided* (target heading 0.36 instead of 0.42).
- **The preset is not stable on HKHarshUrban1.** Lever arms within the 0.1 m of the measurement give a position p95 of 251 to 400 m and a heading p95 of 11.6 to 18.8 deg. One figure of the
  preset on that drive therefore says little. With `--output-doppler-robust` the same range is 35.9 to 36.1 m and 5.4 to 5.5 deg.
- **Nothing was replaced.** Contracts, holdout results and the tables above keep the zero lever arm they were made with. For new work: `scripts/move_reference_to_antenna.py
  --offset-flu=-0.56,0,-0.21` on the reference, and `--lever-arm -0.56,0,-0.07`.

### How much of a gain is chance

A single replay per drive cannot tell a gain from chance. So all 74 development inputs were replayed with the lever arm moved by 10 cm forward, backward, left and right (592 replays;
Hong Kong with the corrected offset), a change that by itself should hardly matter. `--preset vehicle-attitude` without > with `--output-doppler-robust`, better and worse as above:

| | ratio, nominal | ratio, moved | better / worse, nominal | better in all 5 | worse in all 5 |
| --- | ---: | ---: | ---: | ---: | ---: |
| position p50 | 0.93 | 0.93-0.94 | 8 / 0 | 8 | 0 |
| position p95 | 0.80 | 0.80-0.81 | 30 / 2 | 27 | 2 (`Data04`, `Tunnel1` F9P) |
| heading p95, moving | 0.88 | 0.86-0.89 | 7 / 2 | 7 | 0 |
| heading p95, all epochs | 0.88 | 0.87-0.89 | 8 / 2 | 8 | 1 (`hkstp_s_02`) |
| roll and pitch p95 | 0.83 | 0.83-0.84 | 5 / 0 | 4 | 0 |

The ratios are without `Data05`, see below; with it the moved ones go down to 0.66-0.80, which is that one failure and not a gain.

- **The gains are not chance.** Of the 58 nominal ones 54 stay in all five replays. The three position ones that do not are tokyo run2, nagoya run2 and `20240717_data00_100c`.
- **The noise of the measure.** With the same options, the 10 cm alone count as better or worse in 55 of 1440 comparisons for the preset and 22 of 1440 with the option.
  A single changed drive close to the limits is not evidence.
- **`--preset vehicle-attitude` can diverge.** On `Data05_20201128` with the lever arm 10 cm further left it ends hundreds of kilometres off, although 97 % of the RTK positions are FIXED;
  10 cm further right the heading p95 is 6 deg instead of 0.4. The car stands for 380 s before the heading is found. Meanwhile the sigma of roll and pitch grows to 213 deg, and the first
  corrections after the latch then tip the attitude by more than 100 deg. `--output-latch-tilt-limit` alone repairs both replays (position p95 0.09 m, heading 0.4 deg); it is part of
  `--output-doppler-robust`, but not of the preset.
- **The state behind it is common.** On 46 of the 74 inputs the roll or pitch sigma of the preset exceeds 30 deg. Of these whole runs only this one was
  seen to diverge from it. `--output-latch-tilt-sigma 30 --output-latch-tilt-keep-correlations` repairs both replays (heading p95 0.4 deg) and made none of the 74 inputs worse, but it
  [failed its holdout](latch_tilt_limit_holdout.md#step-2-fails) and is not in the preset: on two of 523 other starts the position ended far worse with it.
  [`--output-rest-level-covariance`](#why-the-attitude-tips-over-at-a-start-gnss-fuse---output-rest-level-covariance) removes the cause and is the better choice for such a drive.

## Why the attitude tips over at a start (`gnss fuse --output-rest-level-covariance`)

Before the first heading the output filter levels itself at every stand-still: tilt, gyro bias and accelerometer bias are set to what the IMU measures at rest. Their covariance was left
alone. The gyro bias kept the sigma of its first value, 0.57 deg/s, which adds to the tilt sigma for as long as the stop lasts: 109 deg after 193 s, with a tilt that was right to about 1 deg.
The first velocities after the heading latch then turn the vehicle over. `--output-rest-level-covariance` sets the covariance with the values: tilt 1 deg and accelerometer bias 0.01 m/s² as
after the first alignment, gyro bias 0.1 deg/s, correlations zero. The RTK stream is unchanged. Off by default and not in the preset.

**523 starts after stops of 20 to 600 s** ([how they were cut](latch_tilt_limit_holdout.md#step-2-long-stands-replayed)), 90 s after moving off, preset without and with the option. The table
counts the 497 with positions and a first heading; the other 26 have neither or only one of them, with every option on this page:

| | without | with |
| --- | --- | --- |
| roll and pitch p95 above 5 deg | 41 | 6 |
| roll and pitch p95 above 10 deg | 28 | 1 |
| heading p95 above 20 deg | 21 | 8 |
| position p95 above 50 m | 12 | 8 |

| 475 usable starts | mean ratio over the drives | better | worse |
| --- | --- | --- | --- |
| position p50 | 0.968 | 23 | 19 |
| position p95 | 0.940 | 22 | 17 |
| heading p95 | 0.714 | 169 | 44 |
| roll and pitch p95 | 0.887 | 100 | 95 |

No start runs away, and none loses epochs or its heading.

**74 whole runs, each with three lever arms** (as is, 10 cm to the left, 10 cm to the right): the divergence of `Data05_20201128` is gone (position p95 0.09 m). With all three lever arms one input
is better, `Data04_20220315` (position p95 0.85 > 0.11 m), and one worse, HKMediumUrban1 (heading p95 4.1 > 4.9 deg moving, 4.2 > 5.1 deg over all epochs). The other mean ratios are 0.97 to 1.00
with the lever arm as it is: over a whole run the start matters little.

- **The price is a small tilt error on good starts.** The 95 worse ones lose 0.5 deg in the median and 2.7 deg at most; the median over all starts stays at 0.5 deg, that of
  the heading p95 falls from 1.8 to 1.4 deg.
  Most of it comes from the [correlations at the first heading](#the-first-heading-turns-the-vehicle-not-its-covariance-gnss-fuse---output-latch-turn-covariance), not from the 1 deg.
- **This is development data.** The option was written after looking at four of these starts, and the starts had been used for another decision before. It needs other data to be judged for the
  preset. By the count of step 1 of that rule it would fail, on HKMediumUrban1.

## The first heading turns the vehicle, not its covariance (`gnss fuse --output-latch-turn-covariance`)

Before the first heading the output filter has some yaw, up to 180 deg off, and its covariance says how a tilt or bias error would have moved position and velocity along it. The heading latch
turned the attitude and left these correlations along the old heading, so the first updates corrected the tilt the wrong way, by several deg in a second. The option turns the covariance of
position and velocity with the attitude. The RTK stream is unchanged. Off by default and not in the preset.

The same 523 starts as above; the first three rows count the same 497, ratios and better / worse are against the preset, 474 or 475 usable:

| | preset | `--output-rest-level-covariance` | both options | this option alone |
| --- | --- | --- | --- | --- |
| roll and pitch p95 above 10 deg | 28 | 1 | 1 | 14 |
| heading p95 above 20 deg | 21 | 8 | 7 | 19 |
| median heading p95 (deg) | 1.84 | 1.36 | 1.19 | 1.61 |
| position p95: ratio, better / worse | | 0.940, 22 / 17 | 0.913, 26 / 17 | 0.992, 16 / 12 |
| heading p95: ratio, better / worse | | 0.714, 169 / 44 | 0.659, 188 / 24 | 0.879, 83 / 36 |
| roll and pitch p95: ratio, better / worse | | 0.887, 100 / 95 | 0.849, 106 / 73 | 0.912, 90 / 69 |
| starts that run away | | 0 | 1 | 3 |

- **Use both or only the first.** Alone this option leaves the tilt sigma growing, and starts still tip over.
- **The one that runs away with both** (`20240720_data00` i300, position p95 2.5 > 143 m) starts in poor reception with a first heading that is 65 deg off in every arm. With the first option
  alone it happens to find back; the other receiver of the same drive does with both.
- **Whole runs, both options, 74 inputs with three lever arms.** Changes with all three: position p95 better on `Data04_20220315` (0.85 > 0.11 m) and `Tunnel1` F9P (41 > 27 m); roll and pitch
  better on `Tunnel1` F9P (2.3 > 1.9 deg), worse on HKMediumUrban1 (1.2 > 1.4 deg); heading over all epochs worse on `MELC_20241114_1` u-blox (6.3 > 7.4 deg). HKMediumUrban1 no longer counts as
  worse in heading. The mean ratios of the five measures are 0.96 to 0.99 with the lever arm as it is.
- **Tried and dropped:** tying the tilt error to the accelerometer bias that a levelling at rest cannot tell from it, for a bias of 0.03, 0.1 and 0.17 m/s². The median roll and pitch p95 rose
  from 0.53 to 1.06, 1.27 and 1.57 deg, and 8 starts ran away with each. Moving the position with the antenna at the latch did not clearly help on the six starts tried.
- **Development data,** as above. Both options need other data before they can join the preset.

## Waiting for a good first heading (`gnss fuse --output-latch-course-sigma`)

The first heading is the mean of three courses from the Doppler velocity that agree within 10 deg, from 1 m/s on. On the same 523 starts, with both options above, 7 of 508 first headings are more
than 20 deg off. Two are starts in reverse, which `--heading-latch-direction-check` turns within 20 s. The other five:

- **Doppler velocity far off** (2, one start with two receivers): 12 m/s while the car did 4, and sinking at 12 m/s.
- **Too slow** (2): 1 to 2 m/s with a velocity sigma of 0.4 to 0.8 m/s. Three such courses can agree by chance.
- **In a turn** (1): 92 deg within the 3 s of the courses.

`--output-latch-course-sigma <deg>` weights the courses of the last 10 s by speed over velocity sigma and waits until their mean is good to the given sigma. It takes them against the heading the
gyro carries, so a turn does not matter, and leaves out velocities that climb or sink by more than 15 % of the speed and three sigma. The RTK stream is unchanged. Off by default and not in the
preset. All arms with `--output-rest-level-covariance --output-latch-turn-covariance`:

| | without | 3 deg | 5 deg | 8 deg |
| --- | --- | --- | --- | --- |
| starts with a heading within 90 s | 508 | 474 | 492 | 501 |
| first heading more than 20 deg off | 7 | 0 | 0 | 1 (reverse) |
| time to the first heading, median / 90 % (s) | 4 / 15 | 7 / 27 | 5 / 21 | 5 / 17 |
| heading p95 above 20 deg, 465 starts with a heading in all | 4 | 0 | 1 | 0 |
| starts that run away, against the preset | 1 | 0 | 1 | 0 |

**8 deg** loses the least. A score that starts with the heading favours waiting; over the seconds with a heading in both, the heading p95 with 8 deg has a mean ratio of 0.93, 70 starts better and
39 worse.

**Whole runs with 8 deg,** 74 inputs with three lever arms, changes with all three against the two options without it:

| | better | worse |
| --- | --- | --- |
| position p95 (m) | `hkstp_s_02` 10.2 > 6.3 | **`Tunnel1` F9P 27 > 2560** |
| heading p95, moving (deg) | `nagoya_run2` 2.6 > 1.4, `Tunnel1` F9P 8.3 > 5.8, `hkstp_l_01` 8.1 > 5.3, `hkstp_s_01` 3.8 > 2.1, `hkstp_s_02` 5.6 > 3.1, `MELC_20241020_2` u-blox 4.9 > 3.9 | `MEL_20241020_1` u-blox 2.7 > 4.0 |
| roll and pitch p95 (deg) | - | `hkstp_s_02` 0.7 > 2.8 |

- **`Tunnel1` is not a matter of the start.** Its first heading is better. After 164 s without GNSS both arms are more than 2 km off, 40 times their own sigma. The first position after the tunnel then
  falls on either side of the gate of `--max-position-nis` (500): without the option it is let in, with it 17 s of positions are refused. With a gate of 1000 both return at once
  (p95 27 and 82 m), with one of 400 neither does (without the option 2279 m). The preset has this weakness after every long outage;
  the next section treats it.
- **Development data,** as above.

## Back to the positions after an outage (`gnss fuse --output-outage-return`)

A long outage leaves the output filter further off than its covariance says. `--max-position-nis` then refuses good positions, or lets one in by luck. With `--output-outage-return <s>`, a position
that is far outside the covariance and comes after that long without an accepted one opens a return. Once at least three positions over at least 2 s move as their Doppler velocity says (within
10 m), position and velocity are set to them. The attitude and the biases stay. The RTK stream is unchanged. Off by default and not in the preset; all below with 10 s.

**Pseudo tunnels:** 60 s of driving after a stand, then all rover observations taken out for 180 or 60 s, then 60 s with them; up to four in each of 59 inputs. Position p95 from 5 s after the end:

| | 180 s, 162 tunnels | 60 s, 157 tunnels |
| --- | --- | --- |
| above 200 m, preset > with the option | 26 > 1 | 18 > 5 |
| above 50 m | 37 > 12 | 23 > 9 |
| 90 % of the tunnels below (m) | 647 > 31 | 238 > 22 |
| never within 20 m for 5 s | 31 > 5 | 22 > 5 |
| better / worse by 20 % and 1 m | 30 / 1 | 18 / 0 |

- The one worse is 9 > 11 m. On top of the three options of the last sections it is 29 / 2 and 15 / 0; the worst is `HKDeepUrban1`, 20 > 31 m.
- Setting the position alone left the wrong velocity to carry it off again. With the velocity too, 24 tunnels of 180 s were better and one worse (preset and three options together).
- It does not mend an attitude: heading p95 above 20 deg stays at 25 and 15 (confirmed with the [corrected heading scores](#starts-without-gnss-gnss-fuse---output-rest-by-vibration)).

**Whole runs,** 74 inputs, with the preset and with the three options. It acted in 5 inputs each; the lever arms 10 cm longer and shorter were run for those.

| | position p95 (m) | other |
| --- | --- | --- |
| `Tunnel1` F9P, three options | 2560 > 17 | roll and pitch p95 2.3 > 3.1 deg |
| `HKHarshUrban1`, preset | 399 > 302 | heading p95 21 > 17 deg; does not act with the other lever arms |
| `Data12_20230104_rove03`, both | 12.6 > 10.7 | |
| `20240720_data00`, two IMUs, both | 14.3 > 13.6, 13.5 > 13.1 | |
| `HKMediumUrban1`, both | no change | position p50 10.1 > 5.5 and 9.4 > 5.1 |

`Tunnel1` F9P with the preset alone does not change: there the first position is let in.

**The 523 starts:** it acted in 6 with the preset, all with a broken attitude, and in none with the three options. One is better, none worse.

These are development data, and the pseudo tunnels were used to choose between the two ways of returning.

`scripts/promo/render_outage_return.py` shows one of the 60 s tunnels (PPC-Dataset `tokyo/run1`, position p95 1159 > 16 m) with and without the option as a video. Most of its error comes from a
start in the tunnel: the filter takes the acceleration for a slope, pitch goes from 2 to 10 deg while the road rises by 1, and the speed stays behind. The next section treats that.

## Starts without GNSS (`gnss fuse --output-rest-by-vibration`)

The zero-velocity update needs a quiet IMU and a last GNSS speed below 0.5 m/s, however old. When GNSS goes away at a stop, the updates go on after the car has pulled away, as the IMU limits also
pass smooth driving. The filter then takes the acceleration for a slope: on the `tokyo/run1` tunnel of the last section it is 468 m off after 60 s, with a pitch 4 deg wrong. With
`--output-rest-by-vibration` it is 5 m and 0.5 deg. Off by default and not in the preset; the RTK stream is unchanged.

Without a GNSS speed for 2 s, the car stands only if

1. the vibration is at most twice the median at rest so far (as in `--output-doppler-robust`),
2. the mean acceleration over 1 s has stayed within 0.05 m/s^2 of that 1 s earlier, for 2 s, and
3. the filter's own speed is at most 0.5 m/s plus three sigma.

The first alone also takes smooth driving for a stand-still. On the IMU data of 164 pseudo tunnels of 180 s it does so for 625 s in all (above 0.3 m/s); with the second 51 s, and it still finds 72 % of
the real stand-still instead of 84 %. If the vibration at rest has not been learned yet, the last GNSS speed decides as before.

**Pseudo tunnels** of the last section, preset > with the option. Better and worse mean 20 % and 1 m, or 0.3 deg:

| | 180 s, 162 tunnels | 60 s, 157 tunnels |
| --- | --- | --- |
| error at the exit above 50 m | 41 > 12 | 27 > 14 |
| error at the exit, 90 % below (m) | 554 > 22 | 262 > 34 |
| error at the exit, better / worse | 67 / 14 | 36 / 3 |
| position p95 from 5 s after the exit, better / worse | 53 / 7 | 23 / 1 |
| the same with the first condition alone | 45 / 28 | - |
| roll and pitch p95 above 2 deg | 32 > 12 | 31 > 19 |
| heading p95, better / worse | 42 / 5 | 13 / 3 |

**Corrected on 2026-12-25:** the heading row said 54 / 40 and 39 / 34. The development script had scored the heading of many inputs with the IMU mounting angle of another input. All other rows are unaffected.

- **Worse:** `MELC_20241114_3` Leica, whose attitude was broken before (1.7 > 106 km; the wrong updates had held it back), and `Data03_20150722`, which creeps at 3 m/s (4 > 289 m).
- **With `--output-outage-return 10`** the position p95 after the exit is above 50 m in 9 tunnels each (12 and 9 with the return alone), and a return is needed in 6 instead of 33 and in 6 instead of 19.
- **With the three start options and the return too,** the exit error is above 50 m in 11 instead of 40 and in 8 instead of 23.

**Whole runs,** 74 inputs with the preset: 57 are identical; 14 change by more than 3 % and were also run with the lever arm 10 cm longer and shorter. Position p95 (m):

| better | worse |
| --- | --- |
| `Data16_20211118` 49.8 > 8.0, `HKHarshUrban1` 399 > 150 (251 > 150, 266 > 151), `HKMediumUrban1` 123 > 41, `HKDeepUrban1` 39 > 37, `20240709` and `20240715`, two IMUs each, by 11 to 14 % | `20240714`, two IMUs, 9.4 > 11.6 and 9.9 > 14.6 |

The heading p95 falls on `HKHarshUrban1` (21 > 10 deg), `HKDeepUrban1` and `Data16_20211118`, and rises on `HKMediumUrban1` (4.1 > 6.0 deg) and `20240720_data00` (0.7 > 1.2 deg).

**The 523 starts:** 11 change; position p95 better in 3 and worse in none, heading worse in one.

These are development data: the conditions were chosen on the pseudo tunnels.

## Yaw sigma from the yaw corrections (`gnss fuse --attitude-yaw-sigma-scaling`)

The reported yaw sigma is too small for two reasons, measured on 30 runs (14
SmartPNT-POS, 6 PPC, 5 UrbanNav, 5 GREAT-MSF) with the three output-filter options on:

- **A constant offset, 0.1-2.3 deg outside Hong Kong.** It is the mounting angle: on
  the 22 runs without a boresight and outside Hong Kong the offset agrees with the
  course-minus-heading angle of the reference alone (correlation 0.98; removing that
  angle lowers the RMS from 0.79 to 0.17 deg). No sigma can come from the filter for
  it; calibrate it with `--imu-boresight-rpy-deg`.
- **GNSS errors that last for seconds**, which the filter takes for white noise. With
  the offset removed, the moving errors still reach 1.8 times the reported sigma at
  the 68 % level (median outside Hong Kong).

The option (default off) deals with the second one. Over 20 s the yaw corrections
should add up to about the variance they removed from the covariance. The ratio of the
two, averaged with a 300 s memory and starting from 2 squared, scales the yaw sigma
in `--attitude-csv`, never below 1. It needs no reference. Angles, positions and the
filter covariance stay identical (checked on all 30 runs).

Moving epochs within 1 / 2 / 3 sigma, **offset of each run removed** (a normal
distribution gives 68 / 95 / 99.7 %):

| Runs | Without | With |
| --- | --- | --- |
| SmartPNT-POS (14) | 65 / 85 / 93 % | 79 / 96 / 99 % |
| PPC (6) | 30 / 55 / 71 % | 69 / 91 / 98 % |
| GREAT-MSF (5) | 44 / 69 / 82 % | 74 / 93 / 98 % |
| UrbanNav Tokyo (2) | 20 / 35 / 49 % | 50 / 76 / 88 % |
| UrbanNav Hong Kong (3) | 9 / 16 / 21 % | 36 / 51 / 60 % |

Limits:

- **Holdout passed** on [eleven other drives](heading_trust_holdout_v2_results.md); the figures here are from development. The block length, memory and start value were picked from 24
  combinations on these runs. The choice matters little: 95-98 % within 3 sigma on
  average outside Hong Kong for all of them.
- **With the offset left in, only 74 % of the epochs outside Hong Kong lie within 3
  sigma** (48 % without the option).
- **Still too small on both UrbanNav Tokyo runs, and useless as a warning on two Hong
  Kong runs**, where the heading is tens of degrees wrong and the sigma 4-7 deg.
- Yaw only; roll and pitch have [their own option](#roll-and-pitch-sigma-gnss-fuse---attitude-tilt-sigma-scaling).

## Roll and pitch sigma (`gnss fuse --attitude-tilt-sigma-scaling`)

With `--preset vehicle-attitude` the roll and pitch errors on the PPC runs are a constant offset of 0.2-0.8 deg and,
once it is removed, 0.05-0.17 deg (68 %). The reported sigma is 0.03 deg. The option (default off, not in the
preset) scales it as `--attitude-yaw-sigma-scaling` scales the yaw sigma, with the same constants and one factor for
both angles. Angles, positions and the yaw sigma stay identical. Epochs within 1 / 2 / 3 sigma, offset of each run
removed, median of the runs:

| Runs | Roll without → with | Pitch without → with |
| --- | --- | --- |
| PPC (6, development) | 37/64/79 → 71/93/97 % | 35/60/76 → 68/90/98 % |
| Others (58) | 72/93/98 → 81/96/99 % | 66/89/96 → 76/94/98 % |

It [passed its check](tilt_sigma_check.md) on the others, which are not unseen data. Pitch still falls short of 90 %
within 3 sigma on five of them.

**The offset needs a floor.** It is the angle between the IMU and the reference, which the sigma of the filter
leaves out. If it was never calibrated,

```bash
gnss fuse ... --preset vehicle-attitude --attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1
```

allows for it: with nothing removed from the errors, at least 90 % of the epochs lie within 3 sigma in all three
angles on all 64 runs. Without the two options this holds on none of the PPC runs and 43 % of the others. The floor comes
from the two PPC cars. It is too wide for a calibrated mount, where `gnss attitude-eval` gives a better one.

**It does not cover the angle between the IMU and the vehicle.** That is up to 3 deg in pitch on these inputs (2.6 deg on the PPC car in Tokyo, whose
reference is mounted at 3.0 deg itself). [The next option](#pitch-mounting-angle-gnss-fuse---attitude-mounting-pitch) finds it.

## Pitch mounting angle (`gnss fuse --attitude-mounting-pitch`)

<video src="../mounting_pitch.mp4" poster="../mounting_pitch.jpg" controls muted playsinline preload="metadata" width="100%" aria-label="A model car drives off; the fan that shows the possible mounting angles of its sensor closes on 2.6 degrees"></video>

[Film](mounting_pitch.mp4) (27 s, no sound): the solved PPC-Dataset Tokyo run1 (MIT licence, (c) 2025 Taro Suzuki). The numbers are those of the CSV, each step of the estimate
spread over the following second; the mounting angle is drawn 5 times larger, and the car, the road and the place of the sensor are a model.
Made with `scripts/promo/mounting_pitch/render.cjs`.

A car follows the road, so on average its velocity lies along the body. What remains between the pitch of the IMU and the slope of
the velocity is the mounting angle, plus the squat of the body, 0.15-0.4 deg per m/s2 of forward acceleration. The option (default off, not in a
preset) estimates both from one-second means above 5 m/s and adds two columns to `--attitude-csv`, `mounting_pitch_deg` and
`mounting_pitch_sigma_deg`. Pitch of the vehicle = `pitch_deg - mounting_pitch_deg`. Nothing else changes.

- **The angle repeats on the same car:** Tokyo 2.62 / 2.60 / 2.57 deg, Nagoya 1.37 / 1.23 / 1.52, UrbanNav Tokyo -0.59 / -0.64.
- **Pitch of the vehicle on PPC:** RMS 2.04 → 0.12 deg (median of the six runs), once the reference is corrected by its own mounting angle.
- **It [passed its check](mounting_pitch_check.md) on 48 other inputs:** the angle is within 0.015 deg (median) and 0.20 deg (worst) of
  the one from the reference velocity.
- **It takes minutes:** on Nagoya run2 the angle was 0.5 deg off after 2 minutes above 5 m/s and 0.2 after 5.
- For road vehicles only. It says nothing about roll: a car does not show which way is level across the road.

The same angle can hold the height while GNSS is missing: `--output-outage-vertical`, [checked](outage_vertical_check.md) with
`vehicle-attitude-outage`. It does not change the pitch.

## Yaw mounting angle (`gnss fuse --output-mounting-yaw`)

`--output-lateral-constraint` takes the IMU for aligned with the vehicle, so its
heading is close to that of the vehicle, not of the IMU. GNSS velocity against the
accelerometer gives the IMU heading without that assumption, whenever the car speeds
up, brakes or turns. The option (default off, needs the constraint) therefore adds
the angle between the two as a constant state, starting from 0 with a sigma of 3 deg.

The heading in `--attitude-csv` is then **that of the IMU**, and two columns are added,
`mounting_yaw_deg` and `mounting_yaw_sigma_deg`. Heading of the vehicle =
`yaw_deg - mounting_yaw_deg`. For later drives of the same installation, pass the angle
at the end of a drive as the third value of `--imu-boresight-rpy-deg`: on Tokyo run2
-0.81 deg given back leaves 0.03 deg.

Same 30 runs and options as in the previous section, without → with:

- **The angle, checked against the reference** (SmartPNT-POS, 14 runs, where the
  reference has the axes of the IMU): 0.14 deg RMS from the course-minus-heading angle of
  the reference, on mounts of up to 2.5 deg. The worst is 0.39 deg.
- **The angle, repeated on the same installation:** Tokyo -0.89 / -0.81 / -0.81, Nagoya
  -0.32 / -0.65 / -0.29, UrbanNav Tokyo 1.50 / 1.44, GREAT-MSF 2021 0.77 / 0.99 deg.
- **Vehicle heading**, against the reference heading corrected by its own mounting angle,
  27 runs outside Hong Kong: median error 21 % lower on average, p95 6 % lower.
- **Position** of those runs: 3D p50 2 % lower, p90 1 % higher.

Limits:

- **Holdout passed** on [eleven other drives](heading_trust_holdout_v2_results.md); the figures here are from development. All 30 runs were looked at.
- **It takes minutes.** After 5 minutes the angle was still more than 1 deg from its final value
  on 3 of the 27 runs (4.5 deg on GREAT-MSF 2020-10-29); the IMU heading is as wrong until then.
- **The sigma of the angle is too small** (0.01-0.06 deg on SmartPNT-POS, against errors of 0.14 deg).
- Hong Kong Harsh-Urban-1, unusable without the option, gets worse (3D p50 36 → 55 m); Medium-Urban-1
  gets better (101 → 38 m), and is still unusable.
- A reference on another IMU has its own mounting angle, so the raw error against it can grow
  (PPC Tokyo, UrbanNav Tokyo, GREAT-MSF 2021).

`scripts/promo/render_heading_trust.py` shows this option, the heading hold and the sigma
scaling side by side with a run without them.

## Without a heading (`gnss fuse --output-prelatch-guard`)

The output filter takes its heading from the GNSS course, so a rover file without usable Doppler never gets one. On
all 32 such inputs at hand the fused position then left the RTK position, by up to 18,000 km. Two causes:

- **False stand-stills.** The IMU stationarity test sees a car at constant speed as parked in 30-35 % of its driving
  time (three drives). The GNSS speed overrules it, but not if there never was one, or if the last one said "parked".
  The filter then takes zero velocities and re-levels itself while driving.
- **Runaway velocity.** Coarse positions that jump push the velocity to 50-80 m/s; the positions after them are then
  rejected as outliers.

The option acts until the heading latch, unless Doppler velocities have kept coming for 3 s without a gap of over 3 s. Without
a heading the accelerometers cannot tell the speed, so it comes from the RTK positions:

- **Velocity and stand-stills.** The velocity is set from the last two positions if it agrees with the one before within 10 m/s,
  else the last one that did stays. The stationarity test uses the same speed.
- **Position.** When the filter is more than 10 m from two solutions in a row, or from the first one after a gap of over 3 s,
  it returns to the RTK position.
- **Roll and pitch.** The accelerometers, less the forward and the centripetal acceleration (from that speed and the yaw rate),
  give the direction of gravity without a heading. Tilt and gyro bias follow it with a time constant of 40 s. The IMU has to be
  mounted along the driving direction.
- **Gaps.** From 1.5 s after the last solution the position moves on at the last horizontal velocity.

| 3D position error (m), medians over the inputs | Inputs | P50, before → after | P95 | P95 in GNSS gaps | P95 of RTK itself |
| --- | --- | --- | --- | --- | --- |
| No heading (28 of ROVE_01, 4 mislabelled) | 32 | 21.2 → 0.7 | 559 → 15 | 971 → 169 | 7.5 |
| Doppler removed on purpose | 56 | 9.0 → 0.7 | 331 → 19 | 589 → 139 | 10.7 |

| Roll / pitch error (deg), medians over the inputs | Inputs | P50, before → after | P95 |
| --- | --- | --- | --- |
| No heading | 32 | 2.6 → 0.3 | 14.0 → 1.1 |
| Doppler removed on purpose | 56 | 1.6 → 0.3 | 9.8 → 1.2 |

- **The P95 of roll / pitch fell on all 88.** Before the levelling the option made it worse on 9 and 17 of them: the false
  stand-stills it removes had also re-levelled the filter, by luck about right.
- **P50 and P95 fell on all 32.** With the Doppler removed, P50 fell on all 56; P95 rose on Tokyo run1 (32 → 35 m) and
  Nagoya run3 (74 → 99 m).
- **On the 52 inputs that latch, almost nothing changes:** P50 moves by at most 0.03 m, the heading P95 by about 0.1 deg.
- **Long gaps stay long misses.** The largest error is 4.3 km, at the end of a gap of 7 minutes: nothing measures the car's turns.
  While RTK is within 50 m, 3 epochs of the 32 inputs are over 100 m off.
- **It does not give a heading**, and the yaw sigma says so; [the next option](#a-heading-from-positions-gnss-fuse---output-heading-from-positions) does.
- **Correction.** The figures first published here left out the epochs without a GNSS solution (3-4 % of the output) and so
  missed the largest errors: that version reached 112 km in a gap. It took the jump between two coarse positions for the
  speed and carried it through the gap, and position updates overshot the velocity to hundreds of m/s.
- **Development figures.** The 56 are the 30 development runs and the 26 inputs of the last holdout; the design was changed on
  them several times, so expect less on other drives.
- **What did not work:** resetting the tilt covariance at each stand-still, alone, made P50 7-9 times worse on five drives.
- The figures replay the recorded inputs of the output filter, which reproduces the output of `gnss fuse` to 0.1 mm.

`scripts/promo/render_lost_heading.py` shows the worst of these drives (18,000 km, mislabelled signals) without an option,
with this one, and with the next one, which also gives a heading. `--output-doppler-label-check` brings the Doppler itself back.

## A heading from positions (`gnss fuse --output-heading-from-positions`)

Without Doppler, the RTK positions still give the course. Over 2 s intervals above 3 m/s, FIXED positions that agree with their
neighbours give it to 0.03 deg (median; 99 %: 1.6 deg), FLOAT ones to 0.23 deg (99 %: 11 deg). The option implies
`--output-prelatch-guard` and adds:

- **Latch.** Before the latch the gyro carries the heading but for a constant. Each interval of about 1 s between FIXED or FLOAT
  positions gives that constant. Ten within 20 s, at 3 m/s or more and within 5 deg of their mean, latch the heading. Position
  and velocity then start anew from RTK.
- **Afterwards**, while there is no Doppler, the velocity from the last three positions replaces it (coarser positions count too,
  with a sigma of 3 m/s). Without that the false stand-stills come back.
- **Check.** Such a velocity is left out if it is more than 3 m/s from the filter's own, up to nine times in a row.
- **Return.** After ten such velocities in a row with the filter more than 10 m from RTK, it returns to the RTK position.

| Medians over the inputs | No heading (32), guard → this option | Doppler removed (56), guard → this option | The same 50 latched drives, with Doppler → removed |
| --- | --- | --- | --- |
| Heading latched | 0 → 32 | 0 → 54 | 50 → 50 |
| Heading error P50 / P95 (deg) | none → 0.23 / 0.97 | none → 0.29 / 1.58 | 0.28 / 1.21 → 0.29 / 1.58 |
| Position error P50 (m) | 0.67 → 0.50 | 0.72 → 0.58 | 0.56 → 0.54 |
| Position error P95 (m) | 15.0 → 8.5 | 18.6 → 11.4 | 8.7 → 9.5 |
| Position error P95 in GNSS gaps (m) | 169 → 53 | 139 → 28 | |
| Roll / pitch error P95 (deg) | 1.12 → 0.41 | 1.24 → 0.51 | 0.46 → 0.54 |

- **On the 32 inputs without a heading**, no P50 or P95 of position, roll or pitch rose. The largest error fell from 4.3 km to 0.6 km.
- **With the Doppler removed it can be worse than the guard alone.** The position P95 rose on 6 of 56, most on
  `MSF_20211013` (21 → 31 m). The worst roll / pitch P95 is 3.1 deg.
- **Doppler stays better.** On 9 of the 54 the heading P95 is over 5 deg (up to 19 deg). The worst follows a long GNSS gap:
  the filter is 540 m off by its end and takes ten positions to return.
- **Corrected after the first version.** That one had neither the check nor the restart at the latch. On SmartPNT
  `20240718_data02` with the i300, wrong ambiguities drifted by 25 m/s for 5 s, partly labelled FIXED; the filter took it for
  braking and pitched by 9 deg, and the coarse positions of the next minutes gave no velocity to undo it (position P95 91 m,
  now 9 m; roll / pitch P95 13 deg, now 1.5 deg). The changes made the position P95 worse by over 2 m on 5 of the 56 (at most
  33 → 43 m) and better on 9.
- **Corrected again:** a position far off leaves the attitude alone but moves the velocity, and the lateral constraint then
  turned the heading to that velocity (HKMediumUrban1: 90 deg off). Until the next good position, 30 s at most, the constraint
  now leaves heading and gyro bias alone, and a rest before the latch measures the yaw gyro bias. With Doppler taken out of
  the rover files, the inputs with a heading P95 over 5 deg went from 11 to 2 of 84. The figures above are from before this.
- **Corrected a third time:** FLOAT positions that are metres off still report 0.1 m, ten times a second on GICI, and the filter
  took their error for a tilt. For 5 s after a position far off, FLOAT positions now get another 0.7 m (1.4 m in height), and
  positions that are not FIXED count at most once per second. On the two GICI drives where the option had made roll / pitch worse
  than the guard alone, their P95 went from 1.13 to 1.05 deg on 2.1 (guard: 0.94) and from 2.61 to 0.97 deg on 4.3 (guard: 1.33).
  Without Doppler in the rover files, on the 84 development inputs: position P95 better on 28 and worse on 15, roll / pitch P95
  better on 8 and worse on 8, heading P95 better on 11 and worse on 10 and over 5 deg on 3 as before (`nagoya_run2` 2.4 → 6.1 and
  HKMediumUrban1 8.6 → 28 deg got worse, one SmartPNT drive with a FSAS IMU 5.3 → 3.6 deg better). GICI is development data
  since then; the holdout result stands.
- **What did not work:** weighing every FLOAT position less brought 4.3 down as well, but turned the heading of other drives and
  failed the synthetic drive. Returning sooner after a long gap helped several drives but left `20240720_data00` with the i300
  reversed by 180 deg.
- **Two Hong Kong drives stay without a heading** (HKMediumUrban1, HKHarshUrban1): too few positions agree.
  These figures reuse RTK positions solved with Doppler. With Doppler taken out of the rover file as well, both
  latch: heading P50 / P95 2.8 / 8.8 and 2.9 / 23 deg ([all inputs](heading_from_positions_holdout.md#on-the-development-inputs)).
- **On inputs that latch from Doppler little changes**: the option acts only while the Doppler is older than 3 s.
- **It needs ten intervals at 3 m/s or more**, so a short or slow drive gets no heading.
- **The figures above are development figures.** The [holdout](heading_from_positions_holdout.md#result-fail) on nine other
  drives **failed**: heading (P50 / P95 0.19 / 1.05 deg, 8 of 9 latched) and position met their limits, but roll and pitch got
  worse on two of the nine, one more than allowed. The option stays off by default.

## Application: holding an antenna on a satellite

`gnss antenna-pointing` steers a simulated 2.5 deg (half-power) antenna at J07
(geostationary QZSS; about 201 deg azimuth, 46 deg elevation from Tokyo) with
the attitude above, boresight leave-one-out. The comparison is a level deck
with the course over ground as heading, given its own constant deck tilt and
course offset leave-one-out (medians of the other two runs of the city, from
the reference). The receiver did not record J07 on Tokyo run1, so that run
uses the fixed direction 201.39,46.36.

Share of epochs with the satellite inside the half-power beam, and median / 95 %
pointing error (deg):

| Run | Attitude | Attitude, `--output-lateral-constraint` | Course, receiver Doppler (`gnss vel-d`) | Course, reference velocity |
|---|---|---|---|---|
| Tokyo run1 | 73.5 % · 0.57 / 4.22 | 94.7 % · 0.43 / 1.27 | 54.4 % · 1.12 / 20.66 | 81.2 % · 0.68 / 2.73 |
| Tokyo run2 | 92.8 % · 0.30 / 1.51 | 96.9 % · 0.22 / 1.09 | 51.1 % · 1.21 / 33.62 | 76.6 % · 0.73 / 2.60 |
| Tokyo run3 | 85.4 % · 0.39 / 2.71 | 97.4 % · 0.33 / 0.96 | 55.2 % · 1.12 / 13.96 | 76.1 % · 0.57 / 2.74 |
| Nagoya run1 | 0.2 % · 58.00 / 86.02 | 33.8 % · 2.67 / 84.70 | 46.4 % · 1.44 / 5.96 | 79.6 % · 0.53 / 2.59 |
| Nagoya run2 | 57.9 % · 1.03 / 8.60 | 83.7 % · 0.80 / 2.30 | 35.6 % · 1.95 / 8.99 | 75.7 % · 0.84 / 6.36 |
| Nagoya run3 | 56.2 % · 1.11 / 2.79 | 87.5 % · 0.88 / 1.45 | 37.0 % · 1.63 / 18.67 | 63.0 % · 1.05 / 3.30 |

- The constraint is the current version; the first one gave 87.4, 99.8, 98.6,
  55.0, 78.5 and 77.2 % in the beam.
- With the constraint the attitude beats a course from survey-grade velocity
  on five runs; without it, on two. The level deck is a strong baseline on
  flat roads.
- Nagoya run1 stays the failure: its heading latches backwards and is wrong
  for the first minutes.
- The Nagoya figures also carry the roll offset that does not transfer
  between runs.
- Without `--level-mount-rpy-deg` the course law (reference velocity) scores
  2-13 % on every run, because the reference frame sits 2-3 deg nose-up on
  these vehicles. That comparison would flatter the attitude and is not used.

## Video

`scripts/promo/render_antenna_pointing.py` draws the Tokyo run2 drive of the
table above; its docstring has the commands. The clip uses the
current version of the constraint (96.9 % in the beam on that run) and also shows
a stretch where the satellite leaves the beam.

`scripts/promo/render_attitude.py` draws one run (`--attitude`,
`--reference-csv`); for a whole run use `--speed 20 --trace-window-s 120
--heading-range-deg 5 --minimap` and `--baseline-attitude` for a
before/after end card.
