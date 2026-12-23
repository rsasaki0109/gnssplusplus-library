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

On 12 July and the second drive of 15 July the heading did not latch in any arm, with either IMU, although RTK
and Doppler are there; the yaw sigma stays near 180 deg for over 80 minutes. On the second one the fused position diverges
by more than 1,000 km while the RTK position stays within metres. The options cannot cause this, as they act after
the latch, and the rules only count these drives as not usable. **It is a serious failure of the output filter and
is not explained yet.**
