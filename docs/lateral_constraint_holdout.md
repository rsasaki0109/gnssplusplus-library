# Frozen holdout: the sideways constraint of the output filter

This contract is committed before any estimator of this repository runs with
`--output-lateral-constraint` on its data. It decides, once and by the rule
below, whether `--navi776-tc` may turn that option on by default. The result
is recorded whatever it is.

## Candidate and control

| | Flags |
| --- | --- |
| Control | `--data-dir <run> --lever-arm <run> --preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting --no-arfilter --navi776-tc` |
| Candidate | the control plus `--output-lateral-constraint` |

The binary is `gnss_fuse` built from the commit that adds this file. One run
per arm. No setting is tuned on these runs; no boresight and no sigma floor.

## Development evidence

[The six PPC runs](attitude_ppc_validation.md#heading-drift-gnss-fuse-output-lateral-constraint)
(two cities, one data set). They count for nothing here.

## Data

SmartPNT-POS (Kaggle `fengzhusgg/smartpnt-pos`), road vehicles in China with
several IMU models, Inertial Explorer truth, converted with
`scripts/convert_smartpnt_pos_to_ppc_layout.py`; lever arms from each manifest.
Twelve runs: Data01, Data02, Data03, Data05, Data11, Data12, Data13, Data14,
Data15, Data16, Data19, Data20. All twelve converted. Data04, Data17 and Data18 are left
out for the reasons in
[an earlier contract](smartpnt_reverse_start_holdout.md#holdout-data) (rejected
rover file, base files over 400 MB).

| Run | Lever arm FLU (m) | Manifest SHA256 (first 16) |
| --- | --- | --- |
| Data01_20230102_rove_isa100c | `-0.284,0.512,0.187` | `91d77cde98db992f` |
| Data02_20220309_rove_isa100c | `-0.140,0.450,1.160` | `670875249b309362` |
| Data03_20150722_rove_fsas | `0.573,0.016,0.010` | `91e6a387d56c9eb0` |
| Data05_20201128_rove_hg4930 | `-0.005,-0.044,0.182` | `4a43c269694ce039` |
| Data11_20221230_rove03_stim300 | `-0.282,0.500,-0.057` | `084e5eec22ef319e` |
| Data12_20230104_rove03_stim300 | `-0.282,0.500,-0.057` | `f507d9fa39f94317` |
| Data13_20211118_rove_isa100c | `-0.284,0.512,0.187` | `f142e3c7fc5ac736` |
| Data14_20200828_rove_fsas | `-0.516,0.000,0.337` | `bec739519f5dcee4` |
| Data15_20200922_rove_fsas | `-0.516,0.000,0.337` | `9013a5129b7510f0` |
| Data16_20211118_rove_fsas | `-0.282,-0.500,0.021` | `8e4a4d2af4256a1f` |
| Data19_20201214_rove_hg4930 | `-0.005,-0.044,0.182` | `27f4132ed2f010f5` |
| Data20_20210115_rove_hg4930 | `-0.005,-0.044,0.182` | `3f555a31b49f1bb5` |

Each manifest holds the SHA256 of every raw input and converted file.

**What is already known.** These runs were used by earlier holdouts, so the
control's position results on most of them are published. Data01 and Data14
start in reverse; Data13 and Data15 under `--navi776-tc` diverged. No result
with this option, and no heading error of either arm, has been looked at.

## Rule

`scripts/analysis/score_lateral_constraint_holdout.py` applies it.

- **Usable run:** the control has a fused 3D p50 of at most 10 m and a heading
  within 5 deg on at least half of the moving epochs. Other runs are reported,
  not counted.
- **Heading** (|error| p95, moving epochs, raw, no offset removed): *better* or
  *worse* if it changes by more than 10 % and more than 0.1 deg.
- **Position** (fused 3D p50 and p90): *worse* if either rises by more than
  25 % and more than 0.1 m. On PPC a 0.01 deg input change alone moves the p90
  by 20 %.
- **Pass:** at least five usable runs, none of them worse in heading or
  position, at least half of them better in heading, and the RTK stream
  byte-identical between the arms on every run.
- **Undecided:** fewer than five usable runs. **Fail:** anything else.

On a pass the default may change in a separate commit. On a fail or an
undecided result the option stays opt-in.
