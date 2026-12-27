# Holdout results: the reverse-start check on UrbanNav Hong Kong

The [contract](reverse_start_replay_holdout_v2.md) was pushed as `374ae9a` before
the runs (2026-12-23 01:39 UTC, 108 runs, all exit 0).

**Decision: fail.** No start was turned the wrong way, but too few reverse
starts were found. `--heading-latch-direction-check` stays off by default and is
not recommended as a fix.

| Windows | Latched | Turned by 180 deg | Limit |
| --- | --- | --- | --- |
| Plain, moving forward | 46 | **0** | at most 0.5 % |
| Mirrored, a reverse start for the filter | 46 | **37 (80 %)** | at least 90 % |

- **Every decision was right.** The check made one on 37 of the 46 mirrored
  windows. On the other nine it made none, and the latch kept the course.
- **Not latched:** 8 of the 54 windows, in both kinds.
- **No real reverse start**, and none below 0.1 m/s at the latch. The 46 windows
  hold 44 different latches.
- **Delay:** half of the right turns come at the latch, 90 % within 4 s, the last
  after 21 s.

## The nine without a decision

Read off after the decision; these runs are development data from here on.

| Reason | Windows |
| --- | --- |
| No GNSS velocity during the stand-still, so no start point for the comparison | 5 |
| Evidence still building when the window or its GNSS data ended | 3 |
| Idle vibration (0.51 m/s²) just above the stand-still limit of 0.5 m/s² | 1 |

The first two come partly from the method, which cuts every start out as a cold
start with at most 30 s before it. They still count: a receiver switched on in a
street canyon is in the same position. The third is a weakness of a fixed limit.
