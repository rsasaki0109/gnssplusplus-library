# Frozen holdout: heading hold at rest

Pushed before any of the data below is downloaded for this check. It tests
[`--output-heading-hold`](attitude_ppc_validation.md#heading-at-rest-gnss-fuse---output-heading-hold)
as of `6d2ba9b`. Decided once; the result is recorded whatever it is.

## Arms

`gnss_fuse` built from `6d2ba9b`, SHA256
`738b16ddd8c7e83dcb7d1a49bde33b6bdf81bf6a4ce028da017edace503056f7`. One run per
arm, with these flags on both:

```text
--preset low-cost --ratio 2.4 --max-subset-ar-drop-steps 18 --rtk-snr-weighting
--no-arfilter --navi776-tc --output-lateral-constraint --heading-latch-direction-check
```

The candidate adds `--output-heading-hold`. No boresight, no sigma floor.

## Data

Road-vehicle runs whose inertial data and attitude this repository has never used:

| Set | Runs | Size | Status |
| --- | --- | --- | --- |
| GREAT-MSF sample data (Wuhan University) | 2020-10-27, 2020-10-29, 2021-10-12, 2021-10-13 | 186 MB | main |
| GREAT-FGO sample data (same group) | 2025-09-28 | 89 MB | main |
| TEX-CUP (Austin) | 2019-05-09, 2019-05-12 | unknown | if reachable |

- **GREAT-FGO 2021-10-12** has the date of a GREAT-MSF run. It is used only if that
  one is excluded.
- **TEX-CUP** is included if its file server answers when the GREAT files are
  downloaded and the files needed (not images or raw IF) are at most 5 GB. On
  2026-12-23 it answered HTTP 503.
- **What is already known.** GREAT 2021-10-12 and 2021-10-13 and both TEX-CUP
  days were used for [RTK fix checks](interfaces.md#rtk-fixes-from-few-satellites),
  position only. 2021-10-13 never reached FIX, 1.6-19.7 km from its base, so it
  may not be usable here. The reference of 2021-10-12 does not say which point it
  describes. No `gnss fuse` result, IMU file or heading of any of these runs has
  been looked at.
- **Not verified:** the MSF manual lists base and rover observations, an IMU
  folder, a reference and XML files for each session. For GREAT-FGO only
  the file name is known.

Conversion rules, fixed now:

- **IMU:** the lowest-grade one a session has (ADIS-16470 for GREAT, LORD
  3DM-GX5-25 for TEX-CUP).
- **Lever arm and IMU axes:** from the session's own configuration files or paper.
- **Reference point:** as documented; the IMU where nothing is said. Both arms
  share the error of a wrong choice.
- **Excluded:** a run without base or rover observations, navigation data, IMU
  data or a reference heading; one shorter than 300 s; one that is not a road
  vehicle.

**Before the first estimator run** an addendum to this page is pushed with the
runs kept and excluded and why, the lever arms, and the SHA256 of the converted
files. Checks up to then use the reference, the IMU and the file headers only.

## Rule

`scripts/analysis/score_heading_hold_holdout.py` applies it.

- **Usable run:** as in the [lateral constraint holdout](lateral_constraint_holdout.md#rule):
  the control has a fused 3D p50 of at most 10 m and a heading within 5 deg on at
  least half of the moving epochs. Others are reported, not counted.
- **Resting run:** a usable run whose reference stands still for at least 60 s
  after the heading latch, counting stops of 10 s or more (below 0.05 m/s).
- **Heading p95, over all epochs since the latch and over the moving epochs:**
  *better* or *worse* if it changes by more than 10 % and more than 0.1 deg.
- **Position (fused 3D p50 and p90):** *worse* if either rises by more than 25 %
  and more than 0.1 m.
- **Fail:** any usable run worse in either heading or in position, or an RTK
  stream that differs between the arms on any run.
- **Undecided:** otherwise, fewer than four usable or three resting runs.
- **Pass:** otherwise, if at least half of the resting runs are better over all
  epochs; else fail.

On the 25 development runs, without the RTK comparison, the rule passes `6d2ba9b`
(23 usable, 19 better, none worse) and fails the first version `6af05ec` (four
usable runs worse).

A pass supports recommending the option for road vehicles; the default stays off.
It says nothing about runs that are not usable: Hong Kong Medium-Urban-1 got
clearly worse in development and is not counted by this rule. With so few runs, a
pass does not show that harm is rare.
