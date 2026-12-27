# Frozen holdout: the phase-fit check of `low-cost-urban` on unused SmartPNT-POS receivers

This contract is committed before any estimator of this repository runs on the five
recordings below. The result is added below it, whatever it is.

## What is tested

`--hold-fix-update-nis-max-phase-fit 0.9` in `gnss live --preset low-cost-urban`, as of
`11d5eff5`, with every constant unchanged
([Interfaces](interfaces.md#a-right-hold-that-the-nis-check-ends-hold-fix-update-nis-max-phase-fit)).
The rule and the value were chosen on 29 urban runs.

## Data

SmartPNT-POS (Zhu et al., doi:10.1109/TIM.2024.3488156; Kaggle `fengzhusgg/smartpnt-pos`),
1 Hz, all rover recordings of its `Complex` vehicle runs that this project has not used:

| Recording | Receiver | Antenna |
|---|---|---|
| Data11 `ROVE_01`, Data12 `ROVE_01` | NovAtel | that of `ROVE_03` |
| Data11 `ROVE_02`, Data12 `ROVE_02` | NovAtel | another, 1 m to the side |
| Data11 `ROVE_04` | Trimble Alloy | that of `ROVE_03` |

Only headers, file sizes and the notes of the dataset were looked at.

**Known limits.**

- **Not independent.** The rule was chosen on `ROVE_03` (Septentrio) of the same two drives:
  same streets, satellites, base and reference solution. Only the receivers are new, for two
  recordings the antenna too.
- The five recordings share two drives, so they are not five independent results.
- On the 11 SmartPNT-POS runs the check was chosen on, 307 of the 336 correct FIX epochs it
  gained are one stretch of Data16. A drive without such a stretch gains next to nothing.

## Scoring

- Wrong FIX: FIXED with a 3D error above 0.5 m against the reference at the antenna of that
  rover. Epochs whose reference has a 3D sigma above 0.10 m are not scored.
- Unexplained: a wrong FIX outside the stretches where `gnss phase-check`, run on the same
  solution, puts the fault on the [reference](reference_phase_check.md).
- Event: holds the check spared, at most 10 s apart. They are counted with a build that
  prints them ([patch](smartpnt_phase_fit_holdout_count.patch)) and must give the same solution
  file.

## Arms and gates

`gnss live --preset low-cost-urban` (RTCM3 replay from files with `--nav-rinex`), without the
check (`--hold-fix-update-nis-max-phase-fit 0`) and with it. Pooled over the five recordings,
except S3:

- **G0** evidence: at least 5 events.
- **S1** unexplained wrong FIX epochs rise by at most 5.
- **S2** wrong FIX epochs above 2 m do not rise.
- **S3** every recording keeps 99 % of its correct FIX epochs.
- **B1** correct FIX epochs rise by at least 0.1 %.

| Verdict | When | Then |
|---|---|---|
| not passed | S1, S2 or S3 fails | propose to take the check out of the preset |
| undecided | S1 to S3 hold, G0 fails | the preset stays, the docs say so |
| safe, benefit not shown | S1 to S3 and G0 hold, B1 fails | the preset stays, the docs say so |
| passed | all hold | |

```bash
python3 scripts/run_smartpnt_phase_fit_holdout.py --raw-root <raw> --counting-build-dir <patched build>
```

The script was tried on Data16 only, one of the 29 runs, and gave the known 2876 and 3183
correct FIX epochs.

**Changed before any solver ran:** the first start stopped in the conversion, which wants the
reference at the antenna it was computed for. For `ROVE_02` it was computed at the `ROVE_01`
antenna and exported 1 m to the side, at the lever arm the dataset's README gives for `ROVE_02`.
The script now checks that lever arm instead. Data, scoring and gates are unchanged.

## Result (2026-12-23): undecided

The check spared a hold **once** in five recordings, where the contract asks for 5 events.
The preset stays as it is.

| Gate | Result | |
|---|---|---|
| G0 events, at least 5 | 1 | **fails** |
| S1 unexplained wrong FIX, +5 at most | 83 to 83 | holds |
| S2 wrong FIX above 2 m | 1 to 1 | holds |
| S3 every recording keeps 99 % | lowest 100 % | holds |
| B1 correct FIX, +0.1 % | 35661 to 35663 (+0.006 %) | fails |

| Recording | events | correct FIX epochs | wrong | unexplained |
|---|---|---|---|---|
| Data11 `ROVE_01` | 0 | 3813 | 8 | 8 |
| Data11 `ROVE_02` | 0 | 3783 | 2 | 2 |
| Data11 `ROVE_04` | 0 | 3003 | 0 | 0 |
| Data12 `ROVE_01` | 1 | 12797 to 12799 | 53 | 50 |
| Data12 `ROVE_02` | 0 | 12265 | 23 | 23 |

- S1 to S3 say little: with one event there was next to nothing the check could break.
- What it does show: on these drives the check hardly ever acts, for good or bad. Its
  gain on the 29 runs stays without confirmation on unused data.

Record: [JSON](smartpnt_phase_fit_holdout.json).
