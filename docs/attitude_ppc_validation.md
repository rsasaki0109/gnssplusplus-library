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

## Video

`scripts/promo/render_attitude.py` draws one run (`--attitude`,
`--reference-csv`); for a whole run use `--speed 20 --trace-window-s 120
--heading-range-deg 5 --minimap` and `--baseline-attitude` for a
before/after end card.
