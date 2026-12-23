# Is the FIX wrong, or the reference? (`gnss phase-check`)

A wrong FIX is counted against a reference trajectory. In a street canyon the reference
can be off too, and then a right FIX counts as wrong. `gnss phase-check` tells the two
apart from the recorded carrier phases, without integers and without a solver.

```bash
python3 apps/gnss.py phase-check --rover rover.obs --base base.obs --nav base.nav \
    --reference reference.csv --pos solution.pos --out phase_check.csv
```

The base position is the RINEX header's `APPROX POSITION XYZ`, or `--base-ecef x y z`. It
must be exact. The reference is a CSV with a header line, the GPS time of week in column 1
and ECEF X Y Z in columns 6 to 8.

## How it works

At the true position the rover - base carrier phases of all satellites of a signal agree
modulo whole cycles. The coherence is the mean over the signals of
|sum of exp(2 pi i (phase - range / wavelength))|, from 0 to 1 (the ambiguity function;
GPS, Galileo, BeiDou and QZSS above 15 degrees, once a second).

- **It is sharp.** 0.1 m of error already lowers it. A low value says that a position is
  not exact, not how wrong it is.
- **It favours the FIX.** Integers were fitted to the same phases, so a wrong FIX has some
  coherence too. For each second with a wrong FIX the best position is therefore also
  searched for, in equal cubes (+-1.5 m) around the FIX and around the reference.

Wrong FIX less than 5.5 s apart form a stretch. It is put down to the reference (or the
FIX) only if it has at least 3 seconds, the median coherence of the other one is higher by
0.10 or more, and the search ends within 0.15 m of the other one in at least a third of
the seconds, and three times as often as at this one. Anything else is `unclear`.
The last line counts all FIX epochs and forgives only the stretches put down to the
reference: unclear ones, and seconds with fewer than `--min-phases` (16), stay wrong.

These rules were set on the GICI runs, before the other data were looked at.

## Results

All runs with every option of `--preset low-cost-urban` (`gnss solve`: the same options on
`--preset odaiba`), wrong = 3D error > 0.5 m:

| Data | | wrong FIX epochs | not explained by the reference |
|---|---|---|---|
| GICI, 8 runs | `gnss live` | 1358 (2.59 %) | **106 (0.20 %)** |
| | `gnss solve` | 1584 (3.20 %) | **77 (0.16 %)** |
| UrbanNav Tokyo, 4 runs | `gnss live` | 227 (0.83 %) | 150 (0.55 %) |
| | `gnss solve` | 243 (0.83 %) | 163 (0.55 %) |
| PPC, 6 runs | `gnss live` | 16 (0.04 %) | 16 (0.04 %) |
| | `gnss solve` | 158 (0.45 %) | 158 (0.45 %) |
| SmartPNT-POS, 11 runs, 1 Hz | `gnss live` | 246 (0.52 %) | **102 (0.22 %)** |
| | `gnss solve` | 257 (0.56 %) | **101 (0.22 %)** |

- **GICI:** see the [holdout](gici_hold_fix_holdout.md). `gnss live` had 986 and 105 there; the
  replay streams have since [got back lost BeiDou epochs](realtime_stress.md#epochs-with-more-than-64-msm-cells).
- **UrbanNav:** the reference is wrong by 0.6-0.8 m in Shinjuku from TOW 283256 to 283289.
  Most of that has fewer than 16 phases. With `--min-phases 8`, chosen after seeing this,
  Shinjuku with the Trimble goes from 209 to 44 epochs in `gnss live` and from 171 to 40 in
  `gnss solve`.
- **SmartPNT-POS:** more than half is put down to the reference: Data13 (TOW 367085-367149),
  Data14 (440651-440750) and parts of Data17 and 18, by 0.6-1.4 m. What is left is mostly
  `unclear`. The only stretch put down to the FIX is 4 s on Data11 in `gnss live`, 3.5 m off.
  Only reference rows that claim a 3D sigma up to 0.10 m were used.
- **PPC:** nothing is put down to the reference. The largest piece is a FIX 14 m off for
  22 s in `gnss solve` on Nagoya run 3 (TOW 554761-554782). It is `unclear`, because the
  search ends at the reference in only 1 of the 22 s, and never at the FIX.
- **PPC Nagoya reference:** where FIX and reference agree within 0.2 m, they still differ by
  a median of 0.10-0.14 m, against 0.04 m in Tokyo. The coherence is 0.87-0.90 at the FIX
  and 0.59-0.73 at the reference, so it is the reference that is off by some 0.1 m.

## Limits

- Short baselines only: troposphere and ionosphere are taken as common to both receivers.
- GLONASS is not used.
- With few satellites many positions agree by chance.
- Rover and solution share the phases, so a common error such as a wrong base position
  would not show.
