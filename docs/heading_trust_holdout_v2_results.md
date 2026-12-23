# Yaw sigma scaling and yaw mounting angle: holdout result

**Decision: pass for both options.** The [second contract](heading_trust_holdout_v2.md) was applied once on 2026-12-23,
after its addendum was pushed (`d5a03f3`). 11 of 13 main inputs and 11 of 13 angle inputs are usable. The
[first attempt](heading_trust_holdout_results.md) had been undecided for lack of Doppler.

| Quantity | Needed | Result |
| --- | --- | --- |
| **`--attitude-yaw-sigma-scaling`** | | **pass** |
| Positions, angles and RTK as in the control | all | all |
| Median share within 3 sigma | 95 % | 97.5 % (control 91.7 %) |
| At least 90 % within 3 sigma | 80 % of inputs | 11 of 11 |
| Median share within 1 sigma | at most 85 % | 79.4 % (control 61.1 %) |
| **`--output-mounting-yaw`** | | **pass** |
| RTK as in the control | all | all |
| Angle error against the reference, ISA-100C | RMS 0.30, worst 1 deg | RMS 0.06, worst 0.16 deg |
| Within 0.50 deg of the median of the installation, I300 | 80 % | 10 of 10, worst 0.10 deg |
| Vehicle heading median error, mean ratio | 0.95 | 0.92 |
| Inputs that got worse | 20 % | 0 of 11 |

Main inputs (I300), control → sigma for the shares, control → mount for the rest:

| Drive | Within 3 sigma (%) | Within 1 sigma (%) | Mounting angle (deg) | Vehicle heading p50 (deg) | p95 (deg) | 3D p90 (m) |
| --- | --- | --- | ---: | --- | --- | --- |
| 20240709_data00 | 81 → 93 | 58 → 76 | -0.36 | 0.11 → 0.10 | 2.85 → 2.84 | 20.52 → 18.59 |
| 20240709_data01 | 89 → 100 | 41 → 68 | -0.27 | 0.29 → 0.28 | 1.02 → 0.99 | 2.38 → 2.39 |
| 20240710_data00 | 94 → 95 | 59 → 62 | -0.37 | 0.12 → 0.11 | 0.47 → 0.44 | 0.45 → 0.45 |
| 20240712_data00 | not usable: no heading latch | | | | | |
| 20240714_data00 | 64 → 93 | 26 → 56 | -1.58 | 0.41 → 0.18 | 1.25 → 1.00 | 9.52 → 9.25 |
| 20240715_data01 | not usable: no heading latch | | | | | |
| 20240717_data00 | 87 → 99 | 44 → 81 | -0.05 | 0.21 → 0.22 | 0.95 → 0.94 | 2.98 → 3.03 |
| 20240718_data00 | 96 → 97 | 72 → 80 | -0.07 | 0.08 → 0.08 | 0.66 → 0.70 | 3.11 → 3.09 |
| 20240718_data01 | 98 → 100 | 66 → 79 | +0.01 | 0.08 → 0.08 | 0.31 → 0.31 | 0.87 → 0.87 |
| 20240718_data02 | 95 → 98 | 69 → 84 | -0.10 | 0.08 → 0.08 | 0.47 → 0.46 | 7.20 → 7.20 |
| 20240719_data00 | 92 → 97 | 63 → 79 | +0.11 | 0.09 → 0.09 | 1.19 → 1.20 | 4.88 → 4.88 |
| 20240719_data01 | 98 → 99 | 80 → 84 | +0.01 | 0.06 → 0.06 | 0.24 → 0.25 | 1.07 → 1.07 |
| 20240720_data00 | 90 → 99 | 61 → 80 | +0.05 | 0.12 → 0.12 | 1.40 → 1.36 | 12.92 → 12.92 |

## What it does and does not show

- **Both can be recommended for road vehicles**, with the options of the contract. The defaults stay off.
- **The mounting angle itself is well supported:** 11 comparisons with a reference, over angles from 0 to -1.3 deg.
- **The heading gain of the MEMS inputs rests on one drive.** On 14 July the I300 sat 1.6 deg off, and the median error fell
  from 0.41 to 0.18 deg. Without that drive the ratio is 0.99, which would fail the 5 % rule: on the other ten the
  angle is 0.0-0.4 deg and there is little to correct. The option helps when the IMU is misaligned and is neutral
  when it is not. On the ISA-100C inputs, which no rule covers, the ratio is 0.65, and 0.70 without that drive.
- **The control was already better here** than in development (91.7 against 80.9 % within 3 sigma), so the sigma scaling had
  less to correct.
- **Same university, city and reference software** as 14 of the 30 development runs. The eleven drives use two car
  set-ups, so they are not eleven independent vehicles.

## Two drives never got a heading

On 12 July and the second drive of 15 July the heading did not latch in any arm, with either IMU. On the second one the
fused position diverged by more than 1,000 km while the RTK position stayed within metres.

**Explained after the decision, which is unchanged: the headers of these two rover files are wrong.** The BeiDou
columns hold 7D, 2I, 7I, while the header says 2I, 7I, 7D; the ratio of phase to code range shows it. The Doppler was
scaled with the wrong wavelength, the satellites disagreed, and the velocity solve refused all but about 20 epochs per
drive. The latch needs three velocities in a row while driving. With only the header corrected
(`convert_smartpnt_msf_to_ppc_layout.py --relabel-beidou`), or with the uncorrected file and
`gnss fuse --output-doppler-label-check`, all four inputs latch:

| Input | Heading error p50 / p95 (deg), label check | Header corrected | 3D error p90 (m), before → label check → corrected |
| --- | --- | --- | --- |
| 20240712_data00, ISA-100C | 0.06 / 0.37 | 0.07 / 0.31 | 18.26 → 1.86 → 1.33 |
| 20240712_data00, I300 | 0.40 / 0.69 | 0.43 / 0.76 | 5.45 → 2.00 → 1.78 |
| 20240715_data01, ISA-100C | 0.25 / 2.19 | 0.10 / 2.93 | over 1,000 km → 32.46 → 8.41 |
| 20240715_data01, I300 | 0.22 / 1.85 | 0.49 / 1.74 | over 1,000 km → 26.36 → 6.09 |

The heading here is that of the IMU, over epochs with a yaw sigma below 30 deg, so the mounting angle of the I300 is
part of the error. Correcting the header is better for the position, as it also repairs the signals for RTK.
These are development figures: the option was made on these drives. On the other 52 of 56 inputs (30 development
runs, 26 of this holdout) it changes one, Data03, slightly, and without it all 56 are byte-identical to before.

A drive that gets no heading for another reason diverges in the same way. `gnss fuse` warns about it, and
[`--output-prelatch-guard`](attitude_ppc_validation.md#without-a-heading-gnss-fuse---output-prelatch-guard) limits it.
