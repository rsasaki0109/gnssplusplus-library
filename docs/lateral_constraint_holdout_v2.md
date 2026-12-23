# Frozen holdout v2: the sideways constraint of the output filter

Pushed before any estimator runs with `--output-lateral-constraint` on its
data. Successor of the [failed v1](lateral_constraint_holdout_results.md).
Decided once, by the rule below; the result is recorded whatever it is.

## Candidate and control

The flags of [v1](lateral_constraint_holdout.md), unchanged: no boresight, no
sigma floor, `--output-lateral-constraint` on the candidate only. `gnss_fuse`
built from `430cde7`, SHA256
`ba5dce4e376fde169a27b356d80cea6424350b36c47cb79df6880c38ea0871e2`. One run per
arm. Since v1 the option

- waits until the roll and pitch 1-sigma are below 1 deg;
- updates once per 0.1 s instead of at every IMU sample;
- lets a GNSS position beyond 3 sigma (NIS per axis above 9) correct position
  and velocity only, not attitude and biases.

## Development evidence

Sixteen runs, all used for choosing the above (SmartPNT-POS without Data01 and
Data14, whose controls never hold a heading; PPC with its leave-one-out boresight and floor). Heading and
3D error, control → candidate:

| Run | Heading p95 (deg) | Heading p50 (deg) | 3D p50 (m) | 3D p90 (m) | Heading / position |
| --- | --- | --- | --- | --- | --- |
| Data02 | 3.94 → 1.67 | 0.27 → 0.87 | 0.22 → 0.21 | 12.56 → 3.08 | better / better |
| Data03 | 1.90 → 1.70 | 0.48 → 1.45 | 2.76 → 2.97 | 7.57 → 7.84 | better / equal |
| Data05 | 2.41 → 0.51 | 0.19 → 0.12 | 0.07 → 0.08 | 1.19 → 1.26 | better / equal |
| Data11 | 4.16 → 1.39 | 0.78 → 0.73 | 0.79 → 0.68 | 4.42 → 3.81 | better / equal |
| Data12 | 5.14 → 1.64 | 0.41 → 0.64 | 0.14 → 0.13 | 9.44 → 5.33 | better / better |
| Data13 | 3.38 → 0.58 | 0.30 → 0.23 | 0.12 → 0.12 | 0.79 → 0.69 | better / equal |
| Data15 | 11.71 → 1.86 | 1.35 → 0.60 | 1.19 → 1.04 | 20.04 → 9.28 | better / better |
| Data16 | 2.68 → 9.09 | 0.39 → 0.46 | 0.16 → 0.16 | 76.43 → 76.85 | worse / equal |
| Data19 | 1.14 → 0.42 | 0.27 → 0.20 | 1.26 → 1.26 | 1.82 → 1.97 | better / equal |
| Data20 | 0.76 → 0.47 | 0.20 → 0.20 | 0.19 → 0.19 | 3.31 → 3.21 | better / equal |
| nagoya run1 | 171.77 → 177.14 | 94.86 → 4.35 | 2.03 → 0.35 | 65.44 → 60.37 | not usable |
| nagoya run2 | 8.11 → 3.24 | 1.60 → 0.51 | 0.49 → 0.48 | 18.94 → 9.43 | better / better |
| nagoya run3 | 4.36 → 1.79 | 0.81 → 0.41 | 0.46 → 0.40 | 8.89 → 8.05 | better / equal |
| tokyo run1 | 5.98 → 1.31 | 0.90 → 0.45 | 0.18 → 0.14 | 5.90 → 2.83 | better / better |
| tokyo run2 | 1.81 → 1.42 | 0.38 → 0.29 | 0.09 → 0.09 | 2.02 → 1.66 | better / equal |
| tokyo run3 | 3.84 → 1.06 | 0.49 → 0.42 | 0.08 → 0.08 | 1.44 → 1.39 | better / equal |

- The interval was chosen among 0, 0.1, 0.5 and 1 s by a criterion fixed
  before the runs: fewest worse runs (1 for each), then the lowest mean ratio of
  heading p95 (0.57, **0.50**, 0.63, 0.69). The position rule brings it to 0.41.
- A 3 sigma gate on the constraint itself did nothing for Data16 and was
  dropped.
- **Data16 is still worse.** For about 13 minutes FLOAT positions that claim
  0.1 m are 30-150 m off. Both arms lose about 10 deg there. The control gets
  its heading back when a position 47 m off, just under the NIS gate of 500,
  happens to turn it 12 deg the right way; the candidate refuses such turns and
  comes back about 9 minutes later.

## Data

| Run | Lever arm FLU (m) | rover.obs | imu.csv | reference.csv |
| --- | --- | --- | --- | --- |
| Data04_20220315_rove_fsas | `-0.282,-0.500,0.021` | `64eb1bc68c52b761` | `288029e8c0ced0d4` | `ef70c715489bdf85` |
| Data17_20200617_rove_hg4930 | `0.203,-0.105,0.441` | `ace8f122902f3c35` | `7a1b6822ffd62b88` | `f563080d9356a503` |
| Data18_20200618_rove_hg4930 | `0.203,-0.105,0.441` | `8700d7532728aa08` | `67154770591ff511` | `ece068381b5473d8` |
| Odaiba_trimble | `0,0,0` | `4bcca70a597823ca` | `6763eb11c1f3e14a` | `f5f2e357a6f3cd6c` |
| Shinjuku_trimble | `0,0,0` | `43651af3d631d1f2` | `508e37a4c8b0957b` | `a7fe41dffb600ff9` |

First 16 digits of the SHA256 of the converted files. The SmartPNT-POS files
match those of [an earlier contract](smartpnt_prelatch_realign_holdout.md)
byte for byte. UrbanNav Tokyo is converted with
`scripts/convert_urbannav_to_ppc_layout.py`; it documents no lever arm, so it is
taken as zero, as before. UrbanNav Hong Kong is left out: its controls are
unusable (3D p50 27-908 m).

**What is already known.** The control's position results on all five runs are
published, and they were development data for position. No heading error of
either arm and no result with this option has been looked at. From the truth
alone, course minus heading above 5 m/s was checked (a frame check).

## Rule

`scripts/analysis/score_lateral_constraint_holdout.py --min-usable 4`: the rule
of [v1](lateral_constraint_holdout.md#rule), except that four usable runs are
enough, since only five exist.

**A pass alone does not change the default.** Data16 is a known run that gets
worse, and v1 would count it. A pass supports recommending the option for road
vehicles; a default-on is a separate decision that has to accept Data16.
