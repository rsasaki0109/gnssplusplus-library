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

## Result: not passed, by condition 4

| City | Options | Flights | over 10° | over 60° | Median of the 95 % errors | Largest error | Time with an attitude | Epochs of condition 4 |
|---|---|---|---|---|---|---|---|---|
| central | default | 100 | 29 | 10 | 4.41° | 180° | 95.0 % | 23.0 % |
| central | `--min-cn0 38` | 100 | 7 | 3 | 2.16° | 159° | 97.2 % | 10.8 % |
| central | `--reflections drop` | 100 | 2 | 1 | 0.96° | 92° | 92.3 % | 1.3 % |
| central | both | 100 | 1 | 0 | 0.98° | 11° | 94.5 % | 0.2 % |
| rafflesplace | default | 100 | 45 | 17 | 7.26° | 179° | 93.1 % | 29.4 % |
| rafflesplace | `--min-cn0 38` | 100 | 16 | 3 | 3.24° | 142° | 94.5 % | 15.8 % |
| rafflesplace | `--reflections drop` | 100 | 1 | 0 | 1.21° | 15° | 88.0 % | 0.9 % |
| rafflesplace | both | 100 | 1 | 0 | 1.20° | 15° | 91.4 % | 0.1 % |

- Condition 1 is met: 3 flights of 200 over 10°, where the default has 74 and `--min-cn0 38` 23.
- Conditions 2 and 3 are met.
- Condition 4 is missed: 1.07 % of the epochs of both cities (1.3 and 0.9 % as the mean of the flights), 1 % was allowed.

`--reflections drop --min-cn0 38` would have met all four, but was not the set to be judged.

A weakness found while the flights were computed, and left as it is: when no satellite has fitted for 2 s the attitude from the antennas alone is looked at in every
epoch and not once a second, so that "five times in a row" is only half a second at 10 Hz.

The two cities that are not judged told nothing. In `midtown` no set of options gave an attitude in any flight, in `cityoflondon` none in 18 of 60 (too few of
the satellites are in the orbits at hand); in the other 42 no flight went over 10° with any set.

# Third holdout, for a hurried start

Written and committed before any flight of it was simulated.

**What was wrong**: the gyro bias and the level come from the first 2 s. A vehicle that already moved then got a wrong bias that the filter was sure of: with `--reflections drop`
18 of 180 flights that lift off up to 3.5 s earlier (`study_city_flights.py --hurried`, `nishishinjuku` 0-99 and `umeda` 0-79) went over 10°. Now a window of 0.25 s whose mean gyro or accelerometer
is not that of the rest before ends the rest: 1 of 180. And while more than 70 % of the satellites do not fit, the reported standard deviation grows (the attitude is
computed as before), because then the attitude itself is more likely wrong.

The weakness noted above, five times in a row within half a second, made no difference: asking for 1 or 3 s instead changed neither the number of flights over 10° nor the errors of the
620 recorded flights. It is left as it is.

**Tuned on** those flights, all flights of the two holdouts above, and `towers` 0-19.

**Holdout**, once, nothing changed afterwards: *hurried*, `marunouchi` 200-279 and `shibuya` 200-279; *ordinary*, `central` 200-279 and `rafflesplace` 200-279. New flights, times and
noise, in streets that were flown before. Sets: default, `--reflections drop` before this change, `--reflections drop`.

**Pass**, for `--reflections drop`, in each of the two groups:

1. at most 3 % of the flights (4 of 160) go over 10°, and at most half as many as with the default,
2. the median of the 95 % errors is at most 1.5° in each city,
3. an attitude is there for at least 85 % of the time in each city,
4. the error is above both 1° and three times the reported standard deviation at no more than 1 % of the epochs, and
5. that is not bought with an empty warning: the median over the flights of the median reported standard deviation is at most 4° in each city.
