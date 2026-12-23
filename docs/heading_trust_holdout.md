# Frozen holdout: yaw sigma scaling and yaw mounting angle

Pushed before any of the data below is downloaded. It tests
[`--attitude-yaw-sigma-scaling`](attitude_ppc_validation.md#yaw-sigma-from-the-yaw-corrections-gnss-fuse---attitude-yaw-sigma-scaling)
and [`--output-mounting-yaw`](attitude_ppc_validation.md#yaw-mounting-angle-gnss-fuse---output-mounting-yaw)
as of `cd08676`. Each option gets its own decision, once; both are recorded whatever they are.

## Arms

`gnss_fuse` built from `cd08676`, SHA256
`9457073b907faef4c5f9e9434120b68d8a84b5a4387d188c5f367718b259c21f`. One run per arm, all with

```text
--preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting
--no-arfilter --navi776-tc --output-lateral-constraint --heading-latch-direction-check
--output-heading-hold
```

- **control:** nothing more.
- **sigma:** adds `--attitude-yaw-sigma-scaling`.
- **mount:** adds `--attitude-yaw-sigma-scaling --output-mounting-yaw`.

No boresight, no sigma floor.

## Data

[SmartPNT-MSF](https://arxiv.org/abs/2507.19079) (Wuhan University), from
<http://smartpnt-datasets.com>, no login. **All 14 car (SUV) drives** its file list shows on 2026-12-23:

| Set-up | Drives (July 2024) |
| --- | --- |
| `01_MATE` | 9 (two), 10, 12, 14, 15 (two) |
| `00_MINI` | 17, 18 (three), 19 (two), 20 |

The seven drives of 2-7 July are left out: they were made by a remote-controlled car, says the
manual of the site.

- **Files per drive:** the first base station (`00_SGG` or `00_WUH2`), rover `ROVE_01` (Trimble
  Alloy), `brdm*.24p`, `I300.imr`, `100C.imr`, the ground truth of `ROVE_01`, of both IMUs, and the
  description. 4 to 5 GB for all; no camera, LiDAR or rosbag file.
- **Two inputs per drive.** *main*, with the HGuide I300, a MEMS IMU: used for the sigma, for harm
  and for how well the angle repeats. *angle*, with the ISA-100C, the IMU of the reference: used only for
  the error of the angle, because the axes of the reference are then those of the IMU. The ISA-100C is
  close to navigation grade, so that error says little about a MEMS IMU.
- **Not seen before:** no file of this set has been opened by this repository. The paper, the manual
  and the file list have been read.
- **Not independent of the development data in everything:** the same university, city and
  reference software as SmartPNT-POS, which supplied 14 of the 30 development runs. Car set-up,
  I300 and dates are new.
- **The site is plain HTTP** (its HTTPS port resets the connection), so the files cannot be
  authenticated. They are read as data only and their hashes are recorded. No licence is stated;
  nothing of the set is redistributed.

Conversion rules, fixed now: those of `scripts/convert_smartpnt_pos_to_ppc_layout.py`, extended to the
file names and formats of this set. Lever arm and IMU axes come from `README.xml` and
`Data_Description.pdf`. Two drives are the same installation if they have the same set-up folder
and the same I300 lever arm.

**Excluded:** an input without base, rover, navigation, IMU or reference heading; shorter than 300 s;
whose gyro z correlates with the reference heading rate below 0.9; or whose reference never exceeds 5 m/s.

**Before the first estimator run** an addendum to this page is pushed with the inputs kept and
excluded and why, installations, lever arms and the SHA256 of the converted files. Checks up to then use
the reference, the IMU and the file headers only.

## Rules

`scripts/analysis/score_heading_trust_holdout.py` applies them.

- **Vehicle heading.** The reference heading is corrected by the median angle between it and the
  reference course above 5 m/s. The estimate is `yaw_deg`, minus `mounting_yaw_deg` in the mount arm.
- **Usable:** the control has a fused 3D p50 of at most 10 m and a raw heading within 5 deg on at least
  half of the moving epochs. Others are reported, not counted.
- Shares and errors are over the moving epochs (1 m/s) since the heading latch.

**`--attitude-yaw-sigma-scaling`**, on the main inputs. *Undecided* with fewer than 8 usable. *Pass* if

- positions and angles equal those of the control, and all RTK streams are identical, on every input;
- the median share within 3 sigma is at least 95 %, and it is at least 90 % on four in five of them;
- the median share within 1 sigma is at most 85 %, so that a sigma that is merely large does not pass.

**`--output-mounting-yaw`.** *Undecided* with fewer than 8 usable main or 6 usable angle inputs. *Pass* if

- all RTK streams are identical;
- the final angle on the angle inputs is within 0.30 deg RMS of that of the reference, none off by more than 1 deg;
- on installations with at least three usable main inputs, four in five angles are within 0.50 deg of
  the median of their installation (this part is void if there is no such installation);
- the median vehicle heading error is at least 5 % lower than in the control on average (geometric mean, main);
- at most one in five main inputs is worse: vehicle heading p95 up by more than 10 % and 0.1 deg,
  or fused 3D p50 or p90 up by more than 25 % and 0.1 m.

Anything else is a *fail*.

On the 30 development runs, without the RTK comparison, both options pass:

| Quantity | Needed | Development |
| --- | --- | --- |
| Usable | 8 | 28 |
| Median within 3 sigma | 95 % | 97.8 % (control 80.9 %) |
| At least 90 % within 3 sigma | 80 % of runs | 24 of 28 |
| Median within 1 sigma | at most 85 % | 71.7 % |
| Angle error, RMS (14 runs) | 0.30 deg | 0.14 deg (0.92 deg if taken for 0) |
| Vehicle heading median error, ratio | 0.95 | 0.79 |
| Worse | 20 % | 3 of 28 |

A pass supports recommending the option for road vehicles, with those in the arms above; the
defaults stay off. It does not cover drives whose position is unusable, nor the first minutes of the
mounting angle, which are in the scores but have no rule of their own.
