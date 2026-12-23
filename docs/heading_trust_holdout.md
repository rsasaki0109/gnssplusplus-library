# Frozen holdout: yaw sigma scaling and yaw mounting angle

Pushed before any of the data below is downloaded. It tests
[`--attitude-yaw-sigma-scaling`](attitude_ppc_validation.md#yaw-sigma-from-the-yaw-corrections-gnss-fuse---attitude-yaw-sigma-scaling)
and [`--output-mounting-yaw`](attitude_ppc_validation.md#yaw-mounting-angle-gnss-fuse---output-mounting-yaw)
as of `cd08676`. Each option gets its own decision, once; both are recorded whatever they are.
**Result: [undecided](heading_trust_holdout_results.md)**, because the rover files have no Doppler.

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

## Addendum: the converted data

Pushed on 2026-12-23, before any estimator ran on these files.
`scripts/convert_smartpnt_msf_to_ppc_layout.py` writes them. All 14 drives give both inputs: **28
inputs, none excluded.** First 16 digits of the SHA256; the angle is that of the reference axes
(heading minus course above 5 m/s).

| Input | Installation | Lever arm FLU (m) | Length (s) | Epochs | Stand-still (s) | Base (km) | Angle (deg) | rover.obs | base.obs | imu.csv | reference.csv |
| --- | --- | --- | ---: | ---: | ---: | --- | ---: | --- | --- | --- | --- |
| 20240709_data00_100c | mate_9-12 | `-1.123,0,-0.123` | 5193 | 4806 | 1351 | 0.1-6.9 | -0.04 | `b80b22076b1794ab` | `4df95f231820f8f2` | `6c0092fe81cee345` | `1864f243e4df91ee` |
| 20240709_data00_i300 | mate_9-12 | `-0.547,-0.501,-0.071` | 5193 | 4806 | 1351 | 0.1-6.9 | -0.04 | `b80b22076b1794ab` | `4df95f231820f8f2` | `a5f6e422574ad3f6` | `1864f243e4df91ee` |
| 20240709_data01_100c | mate_9-12 | `-1.123,0,-0.123` | 4953 | 4954 | 873 | 0.1-1.8 | -0.06 | `b3942ef1ee45ef16` | `5c3c28216ca4c8fc` | `b22371e546641f24` | `9b07e09e609f53dc` |
| 20240709_data01_i300 | mate_9-12 | `-0.547,-0.501,-0.071` | 4896 | 4897 | 816 | 0.1-1.8 | -0.06 | `1cf44250646d5403` | `0858dbc9f2848609` | `57931afb3459430a` | `a52119934e9b4e17` |
| 20240710_data00_100c | mate_9-12 | `-1.123,0,-0.123` | 3415 | 3416 | 830 | 3.9-7.9 | -0.05 | `a886ac2c422a0e0a` | `5d5af8f734be4566` | `16c13fcfcc83973d` | `6000997b8879f166` |
| 20240710_data00_i300 | mate_9-12 | `-0.547,-0.501,-0.071` | 3402 | 3403 | 817 | 3.9-7.9 | -0.05 | `bc307b1fea03df88` | `f7278941b615d1b8` | `1b0667d7876905b5` | `5ed2fe4c995d4f70` |
| 20240712_data00_100c | mate_9-12 | `-1.123,0,-0.123` | 5899 | 5900 | 1466 | 0.5-4.4 | -0.03 | `fae201a1de89ee1d` | `0b511af74e339f17` | `88e4beac2d36ffc5` | `73f602985baf84ab` |
| 20240712_data00_i300 | mate_9-12 | `-0.547,-0.501,-0.071` | 5877 | 5878 | 1444 | 0.5-4.4 | -0.03 | `6167bdafe785ab26` | `ad0f867ce4522b08` | `d4a33ebc759c2f44` | `b9e3d6941b2c1836` |
| 20240714_data00_100c | mate_14-15 | `-1.123,0,-0.123` | 3450 | 3412 | 819 | 0.1-4.3 | -1.28 | `66119a22d542d926` | `ea01e444eb40cb7b` | `3aec5696a690f1b3` | `e313c683b5b67d08` |
| 20240714_data00_i300 | mate_14-15 | `-0.547,-0.501,-0.071` | 3450 | 3412 | 819 | 0.1-4.3 | -1.28 | `66119a22d542d926` | `ea01e444eb40cb7b` | `258f1f125bd94a0f` | `e313c683b5b67d08` |
| 20240715_data00_100c | mate_14-15 | `-1.123,0,-0.123` | 2500 | 1784 | 167 | 0.8-8.6 | -1.25 | `b81b1e400e289556` | `4dc8c99f47fbfdb4` | `95349e35c1d1c04a` | `2b6f33f5d5b2d526` |
| 20240715_data00_i300 | mate_14-15 | `-0.547,-0.501,-0.071` | 2500 | 1784 | 167 | 0.8-8.6 | -1.25 | `b81b1e400e289556` | `4dc8c99f47fbfdb4` | `f23abde2808baa78` | `2b6f33f5d5b2d526` |
| 20240715_data01_100c | mate_14-15 | `-1.123,0,-0.123` | 4823 | 4513 | 849 | 0.1-10.2 | -1.22 | `bd07748c9c0c8abb` | `5e01ec3d5325f3ae` | `e2262bd41206aa43` | `a28e6ce2fa1c7674` |
| 20240715_data01_i300 | mate_14-15 | `-0.547,-0.501,-0.071` | 4803 | 4493 | 829 | 0.1-10.2 | -1.22 | `0bb57b7813c6d74e` | `50f00b095630a3e5` | `6e540fbd7360796b` | `cdc7cefbbcc81894` |
| 20240717_data00_100c | mini | `-1.05,0.052,-0.078` | 3910 | 3901 | 307 | 0.1-1.8 | -0.56 | `b83154832e7e7117` | `9c8166bab152e95a` | `5775f5462a354753` | `f9e04e09080e2dd6` |
| 20240717_data00_i300 | mini | `-1.058,0.052,-0.488` | 3910 | 3901 | 307 | 0.1-1.8 | -0.56 | `b83154832e7e7117` | `9c8166bab152e95a` | `56cdc72aa2e89f6b` | `f9e04e09080e2dd6` |
| 20240718_data00_100c | mini | `-1.05,0.052,-0.078` | 4948 | 4163 | 670 | 0.1-6.7 | -0.57 | `171e86b7f2ccca5b` | `1fd7fb793b8babbb` | `d1e1f378ae51a87c` | `4cd34e71bf5b0600` |
| 20240718_data00_i300 | mini | `-1.058,0.052,-0.488` | 4948 | 4163 | 670 | 0.1-6.7 | -0.57 | `171e86b7f2ccca5b` | `1fd7fb793b8babbb` | `82386d3acbf3a1ae` | `4cd34e71bf5b0600` |
| 20240718_data01_100c | mini | `-1.05,0.052,-0.078` | 3337 | 3338 | 222 | 10.0-15.8 | -0.58 | `abc44f358bbcf3db` | `bc6e80e4c44802cd` | `0918eb8ebd7c4b8f` | `3ad0c24113b6b045` |
| 20240718_data01_i300 | mini | `-1.058,0.052,-0.488` | 3337 | 3338 | 222 | 10.0-15.8 | -0.58 | `abc44f358bbcf3db` | `bc6e80e4c44802cd` | `487132b7a3e29834` | `3ad0c24113b6b045` |
| 20240718_data02_100c | mini | `-1.05,0.052,-0.078` | 1894 | 1895 | 92 | 0.1-11.8 | -0.58 | `d33886a3f0597ead` | `649bd078e84cfa01` | `503d483ed0e80992` | `c226502010ac0154` |
| 20240718_data02_i300 | mini | `-1.058,0.052,-0.488` | 1894 | 1895 | 92 | 0.1-11.8 | -0.58 | `d33886a3f0597ead` | `649bd078e84cfa01` | `ea8bee189ad67074` | `c226502010ac0154` |
| 20240719_data00_100c | mini | `-1.05,0.052,-0.078` | 5628 | 5564 | 589 | 5.1-16.8 | -0.55 | `0ee960a8c839a94d` | `0ce22659302b3435` | `be5ba99351433615` | `8bd5dc201793e717` |
| 20240719_data00_i300 | mini | `-1.058,0.052,-0.488` | 5628 | 5564 | 589 | 5.1-16.8 | -0.55 | `0ee960a8c839a94d` | `0ce22659302b3435` | `fe8c71a9ffad786f` | `8bd5dc201793e717` |
| 20240719_data01_100c | mini | `-1.05,0.052,-0.078` | 3664 | 3665 | 1006 | 15.8-18.9 | -0.58 | `57ccc4d75eac7ef9` | `1cb6146e2d61306f` | `46c2b19a4881e7d2` | `8fa4c1ad56f0f32b` |
| 20240719_data01_i300 | mini | `-1.058,0.052,-0.488` | 3664 | 3665 | 1006 | 15.8-18.9 | -0.58 | `57ccc4d75eac7ef9` | `1cb6146e2d61306f` | `c4a8b4e56d84b089` | `8fa4c1ad56f0f32b` |
| 20240720_data00_100c | mini | `-1.05,0.052,-0.078` | 7158 | 6498 | 1400 | 0.1-8.0 | -0.58 | `df7c0759f0820a0d` | `573ba77ecabe4bb7` | `79ebb70af7cd2af1` | `1044c038abd06985` |
| 20240720_data00_i300 | mini | `-1.058,0.052,-0.488` | 7158 | 6498 | 1400 | 0.1-8.0 | -0.58 | `df7c0759f0820a0d` | `573ba77ecabe4bb7` | `5601804e6b937317` | `1044c038abd06985` |

- **Changed rule: three installations, not two.** By the rule above, all seven `01_MATE` drives would be one
  installation. The angle of the reference is -0.03 to -0.06 deg on 9-12 July but -1.22 to -1.28 deg on
  14-15 July, so something was remounted in between although the README files do not say so. With one
  group, a correct estimate would count as three outliers. `01_MATE` is therefore split at that date. This makes the
  repeatability part easier to pass; it was decided from the reference alone. The seven `00_MINI` drives
  agree within 0.03 deg.
- **Source:** the download service of the site points to port 8007 of another address, which this environment
  could not reach. The same paths on the site itself (port 80) serve files whose sizes match its list.
- **Checks, without an estimator:** the gyro z correlates with the reference heading rate at 0.995-0.999
  on every input, and both accelerometer axes have the right sign.
- **I300 of `01_MATE`:** its files hold rates at 600 Hz, not increments; the converter now reads both. A
  record not later than the one before it is dropped: the last one of 12 July, whose time is garbage, and
  600 at the start of 14 July, where the clock steps back by 1 s. Both lie outside the reference.
- **Epochs** are fewer than seconds on some drives because the rover file has gaps there.
- **Base on 19 and 20 July:** `00_WUH2`, while the reference was computed from other stations. A constant
  offset between them would be the same in all arms; it was not measured.
