# Holdout: leaving out reflections (`gnss multi-antenna --reflections drop`)

Written and committed before any flight in the three other cities was simulated.

**Tuned on** `nishishinjuku` flights 0-99 and `towers` flights 0-19 of `scripts/analysis/study_city_flights.py`.

**Holdout**: `marunouchi`, `shibuya` and `umeda`, flights 0-59 each, once, with nothing changed afterwards. Sets: `default`, `--min-cn0 38`,
`--reflections drop`, `--reflections drop --min-cn0 38`.

**Pass**, judged for `--reflections drop`, if in every city

1. no more flights go more than 10° wrong than with the default, and over all three together at most half as many as with the default and as with `--min-cn0 38`;
2. the median over the flights of the 95 % error is smaller than with the default;
3. an attitude is there at least 90 % as often as with the default.
