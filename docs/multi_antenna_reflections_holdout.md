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

## Result: hurried passed, ordinary not

| Flights | Options | over 10° | Median of the 95 % errors | Largest error | Time with an attitude | Epochs of condition 4 | Median reported deviation |
|---|---|---|---|---|---|---|---|
| hurried, marunouchi | default | 17 of 80 | 3.24° | 80° | 98.5 % | 13.13 % | 1.0° |
| hurried, marunouchi | `drop`, before | 7 of 80 | 0.99° | 137° | 96.4 % | 5.68 % | 0.8° |
| hurried, marunouchi | `drop` | 1 of 80 | 0.88° | 23° | 97.8 % | 0.63 % | 1.1° |
| hurried, shibuya | default | 2 of 80 | 1.67° | 19° | 99.0 % | 4.83 % | 0.6° |
| hurried, shibuya | `drop`, before | 4 of 80 | 0.77° | 46° | 97.0 % | 2.62 % | 0.6° |
| hurried, shibuya | `drop` | 0 of 80 | 0.70° | 4° | 98.4 % | 0.03 % | 0.6° |
| ordinary, central | default | 26 of 80 | 5.76° | 175° | 94.7 % | 22.66 % | 1.4° |
| ordinary, central | `drop`, before | 4 of 80 | 1.01° | 46° | 93.8 % | 1.95 % | 1.0° |
| ordinary, central | `drop` | 4 of 80 | 1.01° | 46° | 93.8 % | 0.66 % | 2.3° |
| ordinary, rafflesplace | default | 33 of 80 | 6.01° | 174° | 93.7 % | 23.71 % | 1.6° |
| ordinary, rafflesplace | `drop`, before | 3 of 80 | 1.15° | 52° | 90.5 % | 2.68 % | 1.2° |
| ordinary, rafflesplace | `drop` | 3 of 80 | 1.15° | 52° | 90.5 % | 2.22 % | 3.2° |
| hurried, both | default | 19 of 160 | 2.28° | 80° | 98.7 % | 8.96 % | 0.9° |
| hurried, both | `drop`, before | 11 of 160 | 0.89° | 137° | 96.7 % | 4.14 % | 0.7° |
| hurried, both | `drop` | 1 of 160 | 0.79° | 23° | 98.1 % | 0.33 % | 0.7° |
| ordinary, both | default | 59 of 160 | 5.77° | 175° | 94.2 % | 23.18 % | 1.5° |
| ordinary, both | `drop`, before | 7 of 160 | 1.07° | 52° | 92.1 % | 2.31 % | 1.1° |
| ordinary, both | `drop` | 7 of 160 | 1.07° | 52° | 92.1 % | 1.42 % | 2.9° |

- *Hurried*: all five conditions are met; 1 flight of 160 over 10°, before the change 11.
- *Ordinary*: conditions 1 and 4 are missed: 7 flights of 160 over 10° (4 were allowed; the default has 59), and 1.42 % of the epochs (1 % was allowed; 2.31 % before the change). The change was not
  meant to lower the first number and did not: the same flights fail as before it.

With the second holdout, 10 of 360 ordinary flights in these two cities went over 10° with `--reflections drop`, 133 with the default.

In all 7 the first or an early attitude, found within 6 s of the first one, was already off by 9 to 49°, and most satellites did not fit afterwards.

# Fourth holdout, for the first attitude

Written and committed before any flight of it was simulated.

**What was wrong**: of 1140 recorded flights the first attitude was more than 5° off in 9. In the 7 that were off by 19° or more only 5 or 6 satellites agreed on it, and the next best set of integers cost only 62 to 136 more (the median of the
right ones is 675). Now the first attitude needs a margin of 150 instead of 25. Two other remedies, to give a first attitude up or to look for another one when most satellites do not
fit after it, did not help and were not kept.

**Tuned on** flights of all holdouts above: over 10° in 9 of 680 instead of 13, 20° at most instead of 92°, with an attitude for 91.7 % of the time instead of 93.5 %.

**Holdout**, once, nothing changed afterwards: *hurried*, `marunouchi` and `shibuya` 300-379; *ordinary*, `central` and `rafflesplace` 300-379. Sets and conditions as for the third
holdout, but condition 3 asks for 80 % of the time instead of 85 %, as this change gives time away on purpose.

## Result: passed

| Flights | Options | over 10° | Median of the 95 % errors | Largest error | Time with an attitude | Epochs of condition 4 | Median reported deviation |
|---|---|---|---|---|---|---|---|
| hurried, marunouchi | default | 19 of 80 | 3.59° | 143° | 98.6 % | 16.48 % | 1.0° |
| hurried, marunouchi | `drop`, before | 0 of 80 | 0.89° | 4° | 96.2 % | 0.00 % | 1.1° |
| hurried, marunouchi | `drop` | 0 of 80 | 0.92° | 7° | 95.8 % | 0.05 % | 1.1° |
| hurried, shibuya | default | 2 of 80 | 1.58° | 24° | 99.3 % | 3.63 % | 0.6° |
| hurried, shibuya | `drop`, before | 0 of 80 | 0.66° | 2° | 98.9 % | 0.00 % | 0.6° |
| hurried, shibuya | `drop` | 0 of 80 | 0.66° | 2° | 98.9 % | 0.00 % | 0.6° |
| ordinary, central | default | 35 of 80 | 7.04° | 174° | 93.5 % | 25.18 % | 1.4° |
| ordinary, central | `drop`, before | 3 of 80 | 1.01° | 54° | 91.7 % | 1.01 % | 2.5° |
| ordinary, central | `drop` | 2 of 80 | 1.04° | 17° | 88.6 % | 0.30 % | 2.4° |
| ordinary, rafflesplace | default | 36 of 80 | 7.89° | 161° | 95.0 % | 29.87 % | 1.7° |
| ordinary, rafflesplace | `drop`, before | 1 of 80 | 1.10° | 12° | 91.1 % | 0.12 % | 2.9° |
| ordinary, rafflesplace | `drop` | 1 of 80 | 1.10° | 16° | 88.0 % | 0.30 % | 2.8° |
| hurried, both | default | 21 of 160 | 2.38° | 143° | 99.0 % | 9.96 % | 0.8° |
| hurried, both | `drop`, before | 0 of 160 | 0.77° | 4° | 97.5 % | 0.00 % | 0.7° |
| hurried, both | `drop` | 0 of 160 | 0.77° | 7° | 97.3 % | 0.02 % | 0.7° |
| ordinary, both | default | 71 of 160 | 7.50° | 174° | 94.2 % | 27.56 % | 1.6° |
| ordinary, both | `drop`, before | 4 of 160 | 1.06° | 54° | 91.4 % | 0.57 % | 2.7° |
| ordinary, both | `drop` | 3 of 160 | 1.06° | 17° | 88.3 % | 0.30 % | 2.6° |

All five conditions are met in both groups. The version before the change would have met them on these flights too, with 4 instead of 3 ordinary flights over 10°: what the change
clearly does is to keep the largest error down, 17° instead of 54°.
