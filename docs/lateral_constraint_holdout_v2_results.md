# Frozen holdout v2 results: the sideways constraint of the output filter

The [contract](lateral_constraint_holdout_v2.md) was pushed as `c71b938` before
the ten runs (finished 2026-12-23 00:25 UTC, one per arm, all exit 0, with the binary it names).

**Decision: pass.** All five runs are usable, all five are better in heading,
none is worse in position, and the RTK stream is byte-identical on every run.

| Run | Heading p50 (deg) | Heading p95 (deg) | Roll std (deg) | Pitch std (deg) | 3D p50 (m) | 3D p90 (m) | Heading / position |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Data04 | 0.22 → 0.30 | 1.55 → 0.59 | 0.06 → 0.04 | 0.05 → 0.04 | 0.026 → 0.027 | 1.44 → 1.35 | better / equal |
| Data17 | 0.27 → 0.24 | 2.33 → 0.48 | 0.10 → 0.06 | 0.09 → 0.06 | 0.123 → 0.106 | 1.28 → 1.20 | better / equal |
| Data18 | 0.50 → 0.31 | 3.67 → 0.91 | 0.13 → 0.08 | 0.20 → 0.10 | 0.219 → 0.182 | 3.20 → 2.64 | better / equal |
| Odaiba | 1.66 → 0.55 | 4.77 → 2.25 | 0.22 → 0.20 | 0.33 → 0.26 | 0.807 → 0.793 | 14.41 → 14.14 | better / equal |
| Shinjuku | 1.48 → 0.87 | 4.18 → 3.16 | 0.29 → 0.20 | 0.30 → 0.29 | 0.879 → 0.860 | 14.11 → 11.52 | better / equal |

Control → candidate, no boresight removed.

As the contract says, this does not change the default. The option is
recommended for road vehicles. A default-on would have to accept
[Data16](lateral_constraint_holdout_v2.md#development-evidence), where long
stretches of wrong FLOAT positions leave the heading worse than without it.

Limits: five runs, two data sets, cars only. The runs are development data for
this option from here on.
