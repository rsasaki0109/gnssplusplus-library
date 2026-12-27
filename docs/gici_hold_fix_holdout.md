# Frozen holdout: hold-fix and carrier-track options on GICI (Shanghai)

This contract is committed before any estimator of this repository runs on the
eight urban runs below. The result is added below it, whatever it is.

> **Note (2026-12-23).** The `gnss live` figures on this page were measured on replay streams
> that lacked many BeiDou epochs of the base on 3.3 and 4.2, a fault of our
> encoder. The record is left as it was. [What the fix changes](realtime_stress.md#epochs-with-more-than-64-msm-cells).

## What is tested

The opt-in RTK options chosen on six PPC, four UrbanNav Tokyo and eleven
SmartPNT-POS runs, as of `045307c`, with every constant unchanged:

- track: `--max-fixed-carrier-track 0.3`, with the 0.2 m cap
- NIS: `--hold-fix-max-update-nis-per-obs 5 --hold-fix-update-nis-min-epochs 5`
- new pair: `--hold-fix-new-pair-tolerance 0.15`

## Data

[GICI open dataset](https://github.com/chichengcn/gici-open-dataset) (Chi et al.,
doi:10.1109/LRA.2023.3324825), a car in Shanghai, March and May 2023. Tersus David30
rover at 10 Hz; base = a network's virtual station at 1 Hz.

- Scored: all runs the dataset calls typical urban (3.1, 3.2, 3.3), dense urban (4.1,
  4.2, 4.3) and long-term (5.1, 5.2). About 67000 epochs, 1.9 h.
- **Not used before by this project.** Only the raw files' message types, rates and
  times were looked at.
- Run 1.1 (open sky) is not scored. It was solved before this commit to check the
  conversion and the scripts: the median offset of the FIX from the reference is
  within 0.01 m on every axis, in `gnss solve` and `gnss live`.

**Known risks.** The reference is an Inertial Explorer solution of the same receiver
and base with a fibre-optic IMU; it comes without a sigma, so no epoch can be dropped
for a poor reference, and in dense urban parts it can itself be off. A virtual base is
modelled for the area, not measured at one place. The base has no GLONASS carrier.

### Conversion

`scripts/convert_gici_to_ppc_layout.py`. Rover: NovAtel OEM `RANGE` messages to RINEX
3.04 (phase only with phase lock, LLI from the lock time and the parity flag). Base and
navigation: `gnss_convert`. Reference: every row at a rover epoch, moved from the IMU to
the antenna with the lever arm and attitude of the file.

## Arms, claims and gates

Two setups: `gnss solve --preset odaiba --min-fix-satellites 5` and `gnss live --preset
low-cost --min-fix-satellites 5` (RTCM3 replay from files with `--nav-rinex`). Wrong FIX:
FIXED with a 3D error above 0.5 m. Counts are pooled over the eight runs.

| Claim | without | with |
|---|---|---|
| C1 full setup | nothing added | track + NIS + new pair |
| C2 carrier track | nothing added | track |
| C3 new-pair rule | track + NIS | track + NIS + new pair |

Each claim is judged for each setup and passes with all its gates:

- **G0** at least 20 wrong FIX epochs without.
- **G1** C1 and C2: the wrong FIX rate falls by at least a third. C3: correct FIX rise by
  at least 1 %.
- **G2** C1 and C2: correct FIX fall by at most 1 %. C3: the wrong FIX rate does not rise.
- **G3** every run with at least 100 correct FIX epochs keeps 90 % of them.

```bash
python3 scripts/convert_gici_to_ppc_layout.py --raw-root <raw> --output-root <converted>
python3 scripts/run_gici_hold_fix_holdout.py --converted-root <converted>
```

## Result (2026-12-22): passed for the full setup in `gnss live`, not in `gnss solve`

| Claim | `gnss solve` | `gnss live` |
|---|---|---|
| C1 full setup | not passed (G3) | **passed** |
| C2 carrier track alone | not passed (G1, G2, G3) | not passed (G1, G2) |
| C3 new-pair rule | not passed (G3) | **passed** |

| Setup | wrong FIX epochs (rate) | correct FIX epochs | lowest share kept, against nothing added |
|---|---|---|---|
| `gnss solve`, 5 satellites | 2408 (4.97 %) | 46033 | |
| + track | 1889 (4.01 %) | 45271 (-1.7 %) | 81.8 % (4.2) |
| + track + NIS | 1447 (3.34 %) | 41913 (-9.0 %) | |
| + track + NIS + new pair | 1584 (3.27 %) | 46848 (+1.8 %) | 84.8 % (4.2) |
| `gnss live`, 5 satellites | 1604 (3.23 %) | 48047 | |
| + track | 1243 (2.56 %) | 47341 (-1.5 %) | 95.7 % (3.3) |
| + track + NIS | 1104 (2.34 %) | 46171 (-3.9 %) | |
| + track + NIS + new pair | 985 (1.95 %) | 49572 (+3.2 %) | 94.1 % (3.3) |

- **The three options belong together.** The track removes wrong FIX in every setup but
  by a fifth, not a third, as on [SmartPNT-POS](smartpnt_carrier_track_holdout.md). The
  NIS check removes more at a high price in correct FIX, and the new-pair rule wins that
  back (+11.8 % and +7.4 %) at no higher wrong FIX rate.
- **In `gnss solve` single runs lose.** 4.2 keeps 85 % of its correct FIX. On 4.3 the
  new-pair rule turns 2 wrong FIX epochs into 222, one stretch 0.6 m off.
- The wrong FIX rates are several times those of the earlier data (0.6-0.9 %).

### The first run failed on three runs, and they were run again

The contract asks for one run. In the first one 4.1, 5.1 and 5.2, all of 2023-05-21, had
no FIX in any arm. The network sends their BeiDou ephemerides, on a Sunday morning, with
the week before and a toe above 604800 s; our RTCM decoder kept that toe, which turned the
orbits by 6.9 degrees. The decoder was fixed (`BeiDou1042ToeCountedOnFromTheWeekBefore`)
and those three runs converted and solved again: same solver binaries, options and gates.
The other five runs' navigation files are unchanged by the fix, and their results were
kept.

The five were known by then. On them alone, only C3 in `gnss live` passes: **the pass
of C1 comes from the three runs that were repeated.** Pooled over the five, `gnss live`
goes from 4.89 to 4.65 % wrong FIX and `gnss solve` from 10.22 to 8.85 %.

### After the result: the reference is wrong in most of what is left

This part was not in the contract and does not change the verdict.

At the right position the rover-base carrier phases of all satellites agree modulo whole
cycles. How well they do at a given position (0 to 1, the ambiguity function; GPS,
Galileo, BeiDou and QZSS above 15 degrees, one value a second) needs no integers and no
solver. Where a FIX is within 0.2 m of the reference, the median at the reference is
0.85-0.94. In the long stretches counted as wrong:

| Run, TOW (s) | FIX to reference | phases agree at the FIX | at the reference |
|---|---|---|---|
| 3.2, 111929-111957 (`solve`, 5 satellites) | 1.48 m | 0.55 | 0.70 |
| 4.1, 25237-25255 and 25261-25272 (`solve`, 5 satellites) | 0.58 and 0.57 m | 0.56 and 0.61 | **0.89 and 0.88** |
| 3.3, 107650-107692 (`solve`, all options) | 0.82 m | **0.95** | 0.52 |
| 4.2, 115611-115671 (`solve`, all options) | 1.52 m | **0.85** | 0.41 |
| 4.3, 104252-104282 (`live`, all options) | 0.63 m | **0.89** | 0.64 |
| 5.1, 19864-19873 and 19925-19944 (`solve`, all options) | 0.56 and 0.63 m | **0.85 and 0.90** | 0.39 and 0.38 |

The first two are wrong FIX, and the options remove them. In the others the reference is
off by 0.5-1.5 m. A FIX fits its own phases to some degree even when it is wrong, so the
best position was also searched for without it, in equal cubes of +-1.5 m around the FIX
and around the reference. It is the FIX, to within 0.15 m, in 42 of 42 seconds on 3.3, 40
of 59 on 4.2, 24 of 30 on 4.3 and 21 of 30 on 5.1, and never the reference. In the first
two rows it is the reference in 15 of 29 and 23 of 25 seconds, and never the FIX. On 4.2
the reference left the carrier phase during 20 s with few signals before the stretch. From
TOW 115655 on, the FIX there is less certain too.

[`gnss phase-check`](reference_phase_check.md) does this. Counting as explained only the
stretches where both the values and the search speak against the reference, and leaving
every unclear one as a wrong FIX:

| Setup | wrong FIX rate | not explained by the reference |
|---|---|---|
| `gnss solve`, 5 satellites | 4.97 % | 2.31 % |
| + track + NIS + new pair | 3.27 % | **0.16 %** |
| `gnss live`, 5 satellites | 3.23 % | 1.52 % |
| + track + NIS + new pair | 1.95 % | **0.21 %** |

The rules for "explained" were set after these runs had been seen. (An earlier version of
this page left out all time with a low value at the reference instead. That is too coarse:
0.1 m of reference error already lowers the value, and a really wrong FIX can fall into
such time.)

**It does not explain the gate that `gnss solve` missed.** 4.2 still keeps only 85 % of its
correct FIX: 150 of the epochs lost are one stretch of 15 s (TOW 115763-115778), right
after a gap with hardly any signals. One FIX in it, at 115761.9 and 1.38 m off, becomes the
track of the carrier track check, which then rejects the right ones, 0.02 m off. The check now
lets agreeing FIX replace such a track after 2 s, and 4.2 has 825 correct FIX epochs, 823
without the options. That was fixed on this very run, so it does not turn the verdict.

Record: [JSON](gici_hold_fix_holdout.json).
