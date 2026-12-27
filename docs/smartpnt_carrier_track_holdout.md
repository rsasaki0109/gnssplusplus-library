# Frozen holdout: the carrier-track FIX check on SmartPNT-POS

This contract is committed before any estimator of this repository runs on
these data for this purpose. The result is added below it, whatever it is.

> **Note (2026-12-23).** The `gnss live` figures on this page were measured on replay streams
> that lacked many BeiDou epochs of the base on Data01, 04, 11, 12, 13 and 16, a fault of our
> encoder. The record is left as it was. [What the fix changes](realtime_stress.md#epochs-with-more-than-64-msm-cells).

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

## Result (2026-12-22): not passed

Contract committed in `789de35`; one run of the script, nothing changed after it.
All three setups fail G1 and pass G0, G2 and G3.

| Setup | wrong FIX epochs (rate) | + track 0.3 m | rate change (gate: -33 %) | correct FIX | lowest share kept |
|---|---|---|---|---|---|
| 1. `gnss solve`, 5 satellites | 347 (0.75 %) | 272 (0.59 %) | -21 % | 59.3 to 59.2 % | 98.9 % |
| 2. 1 + NIS hold | 325 (0.72 %) | 272 (0.61 %) | -16 % | 57.6 to 57.5 % | 98.9 % |
| 3. `gnss live`, 5 satellites | 356 (0.85 %) | 291 (0.70 %) | -18 % | 50.7 to 50.7 % | 99.4 % |

Misleading epochs H / V: 20 / 232 to 13 / 165, 20 / 210 to 13 / 165 and
89 / 246 to 42 / 189. No run has more wrong FIX with the check than without.
So the check costs almost nothing here, and removes less than a quarter of the
wrong FIX, against 34-87 % on the runs it was chosen on.

**The first version of the rule did as well or better.** It left 280, 280 and 264
wrong FIX epochs. The revision gains 8 epochs in `gnss solve` and loses 27 in
`gnss live`, on Data12: a FIX 5.6 m off held from TOW 288109 to 288136 and took
the track over (the 20 s rule). `gnss live` FIX epochs more than 2 m off: 71
without the check, 6 with the first version, 33 with this one.

### After the result: what is left

This part was not in the contract and does not change the verdict.

More than half of the wrong FIX epochs left in setup 1 (151 of 272) are four
stretches. In each, the carrier phase is unbroken, so the rover's motion is known
without a base station or any integers (`CarrierDisplacement`). It agrees with
the FIX and not with the reference:

| Stretch (TOW) | FIX epochs | FIX moved off the carrier by | reference moved off it by |
|---|---|---|---|
| Data13 367085-367116 | 32 | 0.07 m | 0.26 m |
| Data13 367123-367149 | 26 | 0.03 m | 0.36 m |
| Data14 440675-440718 | 44 | 0.06 m | 0.25 m |
| Data18 373325-373373 | 49 | 0.12 m | 0.92 m |

So the reference drifts there by more than its stated sigma (0.03-0.09 m). This
shows an error of the reference, not that the FIX is right: a constant offset of
the FIX would not show. No check of the motion can remove these epochs. Without
the four stretches the rates are 0.42 to 0.26 % (-39 %), 0.39 to 0.27 % (-30 %)
and 0.50 to 0.34 % (-32 %).

### Later change: the 0.2 m cap

The limit's growth with age was capped at 0.2 m after this result, with these runs
in view. Wrong FIX epochs with the check are then 257 (0.56 %), 257 (0.57 %) and
290 (0.70 %) in the three setups, correct FIX 59.1, 57.5 and 50.6 %. The rates
fall by 26, 21 and 18 %: G1 would still fail, and these runs can no longer test it.

Record of the holdout, before the cap: [JSON](smartpnt_carrier_track_holdout.json).
