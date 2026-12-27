# Heading hold at rest: holdout result

**Decision: pass.** The [frozen contract](heading_hold_holdout.md) was applied once
on 2026-12-23, after its addendum was pushed (`1a3c6e3`). All five runs are usable,
none is worse, three of the four with stops are better over all epochs, and the
RTK stream is byte-identical between the arms.

Without → with `--output-heading-hold`:

| Run | Rest since latch (s) | Heading p95, all epochs (deg) | Heading p95, moving (deg) | 3D p50 (m) | 3D p90 (m) | All epochs | Moving | Position |
| --- | ---: | --- | --- | --- | --- | --- | --- | --- |
| MSF_20201027_campus01 | 176 | 4.12 → 1.65 | 1.74 → 1.74 | 0.73 → 0.72 | 2.15 → 2.15 | better | equal | equal |
| MSF_20201027_campus02 | 153 | 1.71 → 1.71 | 1.80 → 1.80 | 0.32 → 0.32 | 1.41 → 1.41 | equal | equal | equal |
| MSF_20201029 | 349 | 2.82 → 1.64 | 2.06 → 1.81 | 1.08 → 1.10 | 11.00 → 11.45 | better | better | equal |
| MSF_20211012 | 0 | 1.31 → 1.21 | 1.30 → 1.19 | 1.14 → 1.14 | 9.92 → 9.92 | equal (no stop) | equal | equal |
| MSF_20211013 | 696 | 3.80 → 1.56 | 1.80 → 1.56 | 1.20 → 1.19 | 8.47 → 8.33 | better | better | equal |

Geometric mean of the ratio with / without: 0.62 for the heading over all
epochs, 0.93 while moving, 1.00 for the 3D p50 and 1.01 for the p90.

## What it does and does not show

- **Recommended for road vehicles**, with `--output-lateral-constraint` and
  `--heading-latch-direction-check`, as tested. The default stays off.
- **Five runs, two of them segments of one drive, one research group, one
  IMU model, one city.** Five runs without harm still allow harm on up to 45 % of
  such runs (95 % one-sided).
- **Not tested:** runs whose position is unusable without the option. Hong Kong
  Medium-Urban-1 got clearly worse in [development](attitude_ppc_validation.md#heading-at-rest-gnss-fuse---output-heading-hold).
- **The heading sigma is too small, with and without the option.** Only 22-54 % of
  the moving epochs lie within 3 sigma. The median heading error is 0.4-1.1 deg,
  which includes a mounting angle nobody calibrated here.

## Run log

The first call wrote `--lever-arm=<x,y,z>`, which `gnss_fuse` does not accept; all
ten processes stopped at the argument check, before reading data. The same
commands with a space ran once. Binary and flags are those of the contract.
