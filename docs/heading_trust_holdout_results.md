# Yaw sigma scaling and yaw mounting angle: first holdout result

**Decision: undecided for both options.** The [frozen contract](heading_trust_holdout.md) was applied once on
2026-12-23, after its addendum was pushed (`2919d87`). None of the 28 inputs is usable: the heading
never latched, in any arm. Nothing was learned about either option.

| Quantity | Result |
| --- | --- |
| Usable main inputs (needed: 8) | 0 of 14 |
| Usable angle inputs (needed: 6) | 0 of 14 |
| Epochs with a latched heading | 0 |
| RTK streams, positions and angles across the arms | identical |

## Cause: the rover files have no Doppler

- The contract named the rover `ROVE_01` (Trimble Alloy). Its RINEX files list code, phase and signal strength,
  but no Doppler. This was not checked when the contract was written, nor before the run.
- The output filter of `--navi776-tc` takes its velocity from the Doppler solution of each epoch and does not
  start its alignment without it. The program does not warn about this.
- **Confirmed on a development run:** with the Doppler fields of Data17 blanked, 0 of 5,521 epochs have a latched
  heading, against 5,143 with them.
- **RTK itself worked.** The fixed positions have a median error of 0.06-0.10 m on seven of the 14
  drives and 0.67-0.73 m on the other seven; that offset is unexplained. All
  drives on the `WUH2` base are in the second group, but so are four on `SGG`.

## What follows

The decision stands and these files are not scored again. The other receivers of the same 14 drives do record
Doppler, according to the headers of their files. Using one of them needs a new contract, which has to say that
positions, but no heading, of these drives have been seen.
