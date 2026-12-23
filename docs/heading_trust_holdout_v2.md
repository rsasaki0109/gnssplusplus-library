# Frozen holdout, second attempt: yaw sigma scaling and yaw mounting angle

Pushed before the rover files below are downloaded. The [first attempt](heading_trust_holdout_results.md) was undecided
because its rover files have no Doppler, so the heading never latched. This one uses another receiver of the same
drives. **Binary, flags, arms, thresholds and scorer are those of the [first contract](heading_trust_holdout.md)**,
including its changed rule of three installations. Each option gets one decision, recorded whatever it is; there is
no third attempt on these drives.

## What has been seen

- Seen: positions, RTK status, the reference (heading, speed, its mounting angle) and the IMU axis checks of all 14 drives.
- Not seen: any latched heading, its sigma or a mounting angle estimate on any of them, with either option or without.
- Of the new rover files, the first 16 KB each: header and first epochs.

## What changes

- **Rover:** `ROVE_02` (NovAtel PwrPak7) for every drive. It was chosen because it is the first receiver listed whose
  headers name Doppler on all 14; no other one is run.
- **Antenna:** on `00_MINI` the one of `ROVE_01`; on `01_MATE` another one. Its lever arm is that of `README.xml` to
  `ROVE_01` plus the difference of the two antennas in the comment of that file:

  | Set-up | IMU | Lever arm FLU (m) |
  | --- | --- | --- |
  | `01_MATE` | I300 | `0.292,0.011,0.239` |
  | `01_MATE` | ISA-100C | `-0.284,0.512,0.187` |
  | `00_MINI` | I300 | `-1.058,0.052,-0.488` |
  | `00_MINI` | ISA-100C | `-1.05,0.052,-0.078` |

- **Reference:** exported at that antenna (`ROVE_02_GroundTruth.ref`; `ROVE_GroundTruth.ref` on `00_MINI`).
- **One more exclusion:** an input with Doppler on at least five GPS, Galileo and BeiDou satellites on less than
  90 % of its epochs.
- **Not blind to the position:** without a heading, eight of the fourteen main inputs had a fused 3D p50 above
  10 m in the first attempt (4.7-663 m over all). The limit for a usable run stays at 10 m.

An addendum with the kept inputs and their SHA256 is pushed before the first estimator run.
