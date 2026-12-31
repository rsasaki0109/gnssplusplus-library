# Holdout: leaving out reflections (`gnss multi-antenna --reflections drop`)

Written and committed before any flight in the three other cities was simulated.

**Tuned on** `nishishinjuku` flights 0-99 and `towers` flights 0-19 of `scripts/analysis/study_city_flights.py`.

**Holdout**: `marunouchi`, `shibuya` and `umeda`, flights 0-59 each, once, with nothing changed afterwards. Sets: `default`, `--min-cn0 38`,
`--reflections drop`, `--reflections drop --min-cn0 38`.

**Pass**, judged for `--reflections drop`, if in every city

1. no more flights go more than 10° wrong than with the default, and over all three together at most half as many as with the default and as with `--min-cn0 38`;
2. the median over the flights of the 95 % error is smaller than with the default;
3. an attitude is there at least 90 % as often as with the default.

## Result: not passed, by one flight

| City | Options | Flights over 10° | over 60° | Median of the 95 % errors | Largest error | Time with an attitude |
|---|---|---|---|---|---|---|
| marunouchi | default | 4 | 0 | 2.09° | 36° | 97.6 % |
| marunouchi | `--min-cn0 38` | 3 | 0 | 2.16° | 14° | 98.8 % |
| marunouchi | `--reflections drop` | 2 | 0 | 0.77° | 12° | 96.4 % |
| marunouchi | both | 1 | 0 | 0.91° | 13° | 97.3 % |
| shibuya | default | 0 | 0 | 1.11° | 10° | 99.1 % |
| shibuya | `--min-cn0 38` | 0 | 0 | 1.09° | 6° | 99.2 % |
| shibuya | `--reflections drop` | 0 | 0 | 0.63° | 5° | 97.8 % |
| shibuya | both | 0 | 0 | 0.65° | 2° | 98.0 % |
| umeda | default | 10 | 3 | 4.71° | 164° | 97.5 % |
| umeda | `--min-cn0 38` | 5 | 0 | 2.80° | 18° | 98.5 % |
| umeda | `--reflections drop` | 3 | 0 | 1.06° | 31° | 96.0 % |
| umeda | both | 5 | 0 | 1.25° | 18° | 96.8 % |

60 flights each. Over 10° went 14 flights of 180 with the default, 8 with `--min-cn0 38` and 5 with `--reflections drop`. The rule allowed 4 (half of 8), so
condition 1 is not met; conditions 2 and 3 are. The option stays off by default and experimental.

Looked at afterwards: in the two worst flights (Umeda 10 and 6, 31° and 29°) the attitude was good until most satellites went behind walls or came off them. Then
the tilt drifted while the heading held, with a standard deviation of only 2 to 4° reported. The Doppler that was left is the suspect, not yet shown.

Tuning set, for comparison (flights over 10°): `nishishinjuku` 8, 2 and 0 of 100; `towers` 14, 3 and 2 of 20 (its nose turned a little at rest when this was tuned: 13, 2 and 1). In `towers` the vehicle already moves
during the 2 s it is taken to be at rest.

# Second holdout, after a repair

Written and committed before any flight in the four cities below was simulated.

**What was wrong**: after 2 s without a satellite that fits, the filter took the next attitude of the antennas alone, although its own was good to 0.3°; that lost the
velocity too, so that the Doppler of reflections went in. And the first velocity was taken from all satellites, reflected or not. Now only an attitude that the
uncertainty of the filter cannot explain, found five times in a row, replaces it, and a velocity without a prediction needs six satellites that agree.

**Tuned on** the cities above, which are no holdout any more: `nishishinjuku` 0-99, `umeda` and `marunouchi` 0-159, `shibuya` 0-59, `towers` 0-19 (1 of 500 flights over 10°).

**Holdout**: `central` (Hong Kong) and `rafflesplace` (Singapore), flights 0-99 each, once, nothing changed afterwards; the same four sets of options.

**Pass**, judged for `--reflections drop`: conditions 1 to 3 as above (over both cities together), and

4. the error is above both 1° and three times the reported standard deviation (root of the sum of squares of the three angles) at no more than 1 % of the epochs.

**Not judged, but reported**: `midtown` (New York) and `cityoflondon`, flights 0-59. The orbits at hand are those seen from Tokyo, so that even an open sky has only
6 to 8 satellites there, and 9 to 12, where 18 or so would be real.
