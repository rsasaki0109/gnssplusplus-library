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

## Addendum: the converted data

Pushed on 2026-12-23, before any estimator ran on these files.
`scripts/convert_great_to_ppc_layout.py` writes them from GREAT-MSF commit
`4366a53`. First 16 digits of the SHA256; stand-still is counted over the whole
reference here.

| Run | Lever arm FLU (m) | Length (s) | Stand-still (s) | Base (km) | rover.obs | base.obs | imu.csv | reference.csv |
| --- | --- | ---: | ---: | --- | --- | --- | --- | --- |
| MSF_20201027_campus01 | `-0.41,0.05,0.15` | 605 | 201 | 0.4-0.9 | `1a2821382cde4e76` | `a1b7e44b58a76c30` | `bf7485ef94cd45e8` | `92cbfb59251ae9a7` |
| MSF_20201027_campus02 | `-0.41,0.05,0.15` | 806 | 267 | 0.6-1.3 | `0c2dc88dd162a488` | `30e4aa885afe8556` | `6ec1e7acdb52b399` | `042a7b117834a640` |
| MSF_20201029 | `-0.273,-0.01,0.009` | 1,859 | 475 | 14.2-19.5 | `2e14dbafcaebec8a` | `cb35341444160544` | `e4eea27ab649b92c` | `481de5c5e67814cb` |
| MSF_20211012 | `-0.273,-0.01,0.09` | 1,800 | 0 | 11.2-16.7 | `19a77ae81964b5e1` | `97712c3a61a80062` | `ceabda030a2bc11b` | `2ab2c1a842c32844` |
| MSF_20211013 | `-0.273,-0.01,0.09` | 3,728 | 778 | 0.5-19.7 | `d2aa8dcc0e52794a` | `33aa9a2c0635854f` | `e1546de43ff56309` | `e9bea4b1a07ad0b1` |

- **2020-10-27 is two runs.** The archive holds two segments, 151 s apart, each
  with its own IMU file, reference and configuration.
- **Excluded, not a road vehicle:** GREAT-FGO 2025-09-28. Its reference never
  exceeds 2.3 m/s and moves at 1.3 m/s, a walking pace.
- **Not used:** GREAT-FGO 2021-10-12, because the GREAT-MSF run of that date is kept.
- **Not reachable:** TEX-CUP. Its server answered HTTP 503 to one client and gave
  another a certificate whose issuer is in no trust store here.
- **Reference point:** 2021-10-13 has a reference at the antenna. The others do not
  say, so they are taken to be at the IMU and moved to the antenna.
- **Checks, without an estimator:** the gyro z correlates with the reference heading
  rate at 0.991-0.997 on every run, and both accelerometer axes have the right
  sign. On 2021-10-13 the reference given at the IMU, moved by the lever arm, meets
  the one at the antenna within 2 cm. Course minus heading above 5 m/s has a
  median of 0.3-0.9 deg.
- **2021-10-12 starts at 5.8 m/s and never stands still,** so it can count as usable
  but not as resting. A pass needs all but one of the runs to be usable, and three
  of the four that stand still.
