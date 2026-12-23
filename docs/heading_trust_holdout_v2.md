# Frozen holdout, second attempt: yaw sigma scaling and yaw mounting angle

Pushed before the rover files below are downloaded. The [first attempt](heading_trust_holdout_results.md) was undecided
because its rover files have no Doppler, so the heading never latched. This one uses another receiver of the same
drives. **Binary, flags, arms, thresholds and scorer are those of the [first contract](heading_trust_holdout.md)**,
including its changed rule of three installations. Each option gets one decision, recorded whatever it is; there is
no third attempt on these drives.
**Result: [pass for both](heading_trust_holdout_v2_results.md).**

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

## Addendum: the converted data

Pushed on 2026-12-23, before any estimator ran on these files. **26 inputs of 13 drives are kept.** First 16 digits of
the SHA256; Doppler is the share of the epochs that meet the rule above.

| Input | Installation | Epochs | Doppler (%) | Reference angle (deg) | rover.obs | base.obs | imu.csv | reference.csv |
| --- | --- | ---: | ---: | ---: | --- | --- | --- | --- |
| 20240709_data00_100c | mate_9-12 | 4544 | 94 | -0.05 | `85169fd11631d0c9` | `4df95f231820f8f2` | `6c0092fe81cee345` | `96eb4dbd36d69db1` |
| 20240709_data00_i300 | mate_9-12 | 4544 | 94 | -0.05 | `85169fd11631d0c9` | `4df95f231820f8f2` | `a5f6e422574ad3f6` | `96eb4dbd36d69db1` |
| 20240709_data01_100c | mate_9-12 | 4950 | 100 | -0.03 | `45a2f01070e384d9` | `5c3c28216ca4c8fc` | `b22371e546641f24` | `fb8ac7ae4bf6d010` |
| 20240709_data01_i300 | mate_9-12 | 4893 | 100 | -0.03 | `b2d68ca92d13acbe` | `0858dbc9f2848609` | `57931afb3459430a` | `c6d20e1f5350f471` |
| 20240710_data00_100c | mate_9-12 | 3416 | 100 | -0.07 | `a0cb2435d3d736b4` | `5d5af8f734be4566` | `16c13fcfcc83973d` | `fe9f3df1323121e2` |
| 20240710_data00_i300 | mate_9-12 | 3403 | 100 | -0.07 | `2e370b8ebb74c91a` | `f7278941b615d1b8` | `1b0667d7876905b5` | `a6adfc830bf2776f` |
| 20240712_data00_100c | mate_9-12 | 5796 | 100 | -0.02 | `caf96b8576052d5d` | `0b511af74e339f17` | `88e4beac2d36ffc5` | `abc5d2901ee28f02` |
| 20240712_data00_i300 | mate_9-12 | 5774 | 100 | -0.02 | `52931b76cf77f936` | `ad0f867ce4522b08` | `d4a33ebc759c2f44` | `573eb2fe4509c474` |
| 20240714_data00_100c | mate_14-15 | 3325 | 93 | -1.28 | `a689c57c9c5a0abc` | `ea01e444eb40cb7b` | `3aec5696a690f1b3` | `bbe3647c8d4c9da9` |
| 20240714_data00_i300 | mate_14-15 | 3325 | 93 | -1.28 | `a689c57c9c5a0abc` | `ea01e444eb40cb7b` | `258f1f125bd94a0f` | `bbe3647c8d4c9da9` |
| 20240715_data01_100c | mate_14-15 | 4387 | 95 | -1.23 | `ce6fb60e1f267a42` | `5e01ec3d5325f3ae` | `e2262bd41206aa43` | `fa888dd55f850986` |
| 20240715_data01_i300 | mate_14-15 | 4367 | 95 | -1.23 | `764f45ebace680fb` | `50f00b095630a3e5` | `6e540fbd7360796b` | `bcc979c49896021a` |
| 20240717_data00_100c | mini | 3892 | 98 | -0.56 | `534a0e59f0e62576` | `9c8166bab152e95a` | `5775f5462a354753` | `811f38b82bddea5c` |
| 20240717_data00_i300 | mini | 3892 | 98 | -0.56 | `534a0e59f0e62576` | `9c8166bab152e95a` | `56cdc72aa2e89f6b` | `811f38b82bddea5c` |
| 20240718_data00_100c | mini | 4012 | 94 | -0.57 | `5b5140805a494a2c` | `1fd7fb793b8babbb` | `d1e1f378ae51a87c` | `8e183dc4c742be2a` |
| 20240718_data00_i300 | mini | 4012 | 94 | -0.57 | `5b5140805a494a2c` | `1fd7fb793b8babbb` | `82386d3acbf3a1ae` | `8e183dc4c742be2a` |
| 20240718_data01_100c | mini | 3338 | 100 | -0.58 | `019512cb1c634f08` | `bc6e80e4c44802cd` | `0918eb8ebd7c4b8f` | `3ad0c24113b6b045` |
| 20240718_data01_i300 | mini | 3338 | 100 | -0.58 | `019512cb1c634f08` | `bc6e80e4c44802cd` | `487132b7a3e29834` | `3ad0c24113b6b045` |
| 20240718_data02_100c | mini | 1880 | 97 | -0.58 | `54ee3202737466ac` | `649bd078e84cfa01` | `503d483ed0e80992` | `f70d88b6d2fe732d` |
| 20240718_data02_i300 | mini | 1880 | 97 | -0.58 | `54ee3202737466ac` | `649bd078e84cfa01` | `ea8bee189ad67074` | `f70d88b6d2fe732d` |
| 20240719_data00_100c | mini | 5517 | 95 | -0.55 | `de93e796b6e79022` | `0ce22659302b3435` | `be5ba99351433615` | `9bc4fe80ce340943` |
| 20240719_data00_i300 | mini | 5517 | 95 | -0.55 | `de93e796b6e79022` | `0ce22659302b3435` | `fe8c71a9ffad786f` | `9bc4fe80ce340943` |
| 20240719_data01_100c | mini | 3665 | 100 | -0.58 | `66d95a649133d806` | `1cb6146e2d61306f` | `46c2b19a4881e7d2` | `8fa4c1ad56f0f32b` |
| 20240719_data01_i300 | mini | 3665 | 100 | -0.58 | `66d95a649133d806` | `1cb6146e2d61306f` | `c4a8b4e56d84b089` | `8fa4c1ad56f0f32b` |
| 20240720_data00_100c | mini | 6371 | 94 | -0.58 | `d4d0e2d396839342` | `573ba77ecabe4bb7` | `79ebb70af7cd2af1` | `8e1850903ccd4ceb` |
| 20240720_data00_i300 | mini | 6371 | 94 | -0.58 | `d4d0e2d396839342` | `573ba77ecabe4bb7` | `5601804e6b937317` | `8e1850903ccd4ceb` |

- **Excluded:** both inputs of the first drive of 15 July, with Doppler on 88 % of the epochs. It is close to
  the limit, but the limit was set before.
- `mate_14-15` is left with two drives, too few for the repeatability part.
- The lever arms are those of the table above. The reference states the same antenna, within 5 cm.
