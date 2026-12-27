# Frozen check results: the reverse-start option on every start of 22 runs

The [contract](reverse_start_replay_holdout.md) was pushed as `7dc026b` before
the runs (2026-12-23 00:46-00:53 UTC, 916 runs, all exit 0).

**Decision: fail**, on both counts.
`--heading-latch-direction-regression` stays off by default and is not
recommended.

| Windows | Latched | Turned by 180 deg | Limit |
| --- | --- | --- | --- |
| Plain, moving forward | 450 | **4 (0.9 %)** | at most 0.5 % |
| Mirrored, a reverse start for the filter | 450 | **302 (67 %)** | at least 90 % |
| Real reverse start (Data12) | 1 | 1 | reported only |

Seven more windows of each kind never latch. Windows of short stops overlap: the 450 hold 415 different
latches (4 wrong turns, and 288 of 415 right ones).

| Data | Mirrored, turned right | Plain, turned wrong |
| --- | --- | --- |
| PPC | 33 of 105 | 1 |
| UrbanNav Tokyo | 18 of 30 | 0 |
| SmartPNT-POS | 251 of 315 | 3 |

The option was then removed; its replacement is described under
[reverse starts](imu_fusion.md#reverse-starts).

## What went wrong

Read off after the decision; the windows are development data from here on.

- **Most misses are weak slopes.** Of the 148 missed windows, 97 have the right
  sign but a slope between -0.5 and 0, 30 have the wrong sign, 14 are below
  -2 and 7 have no slope. The likely reason, not tested: the regressor is the change of the
  GNSS speed, and noise in a regressor pulls the slope towards zero. PPC, where
  the misses are most frequent, is dense urban.
- **The fixed limits on the slope are therefore the wrong test.** They reject
  noisy but correctly signed evidence and accept noisy wrong evidence (the four
  wrong turns have slopes of -0.52 to -0.90).
- **A late decision works on a disturbed filter.** Most decisions come up to
  20 s after the latch. The mirrored windows, which run with a wrong heading
  until then, have the wrong sign 30 times, the plain ones 11 times.

The earlier evidence (2 of 2 reverse starts, 0 of 20 wrong turns) looked only at
the first start of each run.
