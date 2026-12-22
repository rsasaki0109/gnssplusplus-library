# Frozen holdout: the carrier-track FIX check on SmartPNT-POS

This contract is committed before any estimator of this repository runs on
these data for this purpose. The result is added below it, whatever it is.

## What is tested

`--max-fixed-carrier-track 0.3` of `gnss solve` and `gnss live`, as of
`fce3b9b`, with every constant unchanged ([City RTK
integrity](city_rtk_integrity.md)). Its limits and rules were chosen on the six
PPC and the four UrbanNav Tokyo runs, all 5 or 10 Hz.

## Data

SmartPNT-POS (Zhu et al., doi:10.1109/TIM.2024.3488156; Kaggle
`fengzhusgg/smartpnt-pos`): all 11 vehicle runs whose folder is named
`Complex`: Data01, 02, 04, 11, 12, 13, 14, 15, 16, 17 and 18, converted by
`scripts/convert_smartpnt_pos_to_ppc_layout.py`.

- No position output, FIX or error of the carrier track, its Doppler bridge or
  its first version has been computed on these runs.
- The project has used them before for other options
  (`--hold-fix-min-matched-pairs`, `--min-fix-satellites`, `gnss fuse`), so they
  are a holdout for this check only, not for the setups around it.
- The rovers are 1 Hz. **Known risk:** at 1 Hz a carrier step spans 1 s
  instead of 0.1-0.2 s, so more cycle slips fall into each step, and the 3 s mean
  holds about three FIX.

## Scoring

- Wrong FIX: FIXED with a 3D error above 0.5 m against the dataset's reference
  at the rover antenna. Correct FIX: the other FIXED epochs.
- Epochs whose reference has a 3D sigma above 0.10 m are not scored (the rule of
  the earlier survey on these data, [Interfaces](interfaces.md)).

## Arms and gates

Each setup runs without and with `--max-fixed-carrier-track 0.3`:

1. `gnss solve --preset odaiba --min-fix-satellites 5`
2. 1 + `--hold-fix-max-update-nis-per-obs 5 --hold-fix-update-nis-min-epochs 5`
3. `gnss live --preset low-cost --min-fix-satellites 5`, RTCM3 replay from files
   with `--nav-rinex`

Gates, for each setup, pooled over the 11 runs:

- **G0** evidence: at least 20 wrong FIX epochs without the check.
- **G1** the wrong FIX rate falls by at least a third.
- **G2** correct FIX falls by at most 3 points of the scored epochs.
- **G3** every run with at least 100 correct FIX epochs keeps 90 % of them.

A setup passes with all four. The first version of the rule (`b69e823`) is run
too, for description only.

```bash
python3 scripts/run_smartpnt_carrier_track_holdout.py --raw-root <raw> --converted-root <converted>
```
