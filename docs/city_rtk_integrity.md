# Urban RTK integrity: 3D-map NLOS, false fixes, covariance

In a street canyon, RTK has three linked integrity problems:

1. **NLOS satellites.** A satellite behind a building reaches the antenna only
   by a wall reflection. Its code and carrier then carry the whole excess
   path, metres of bias, and the ambiguity filter absorbs it.
2. **Wrong fixes.** The float pulled off by those biases still wins the ratio
   test on some integer vector, and the result is a FIX that is decimetres or
   metres off.
3. **Dishonest covariance.** `gnss solve` reports every FIX with a constant
   0.1 m sigma, so a wrong FIX looks as good as a right one.

This page covers one tool or option for each problem, and a reproducible
benchmark that scores all three against the truth.

| Problem | Tool | Default |
|---|---|---|
| NLOS satellites | `gnss city-nlos`: LOS probability of every satellite through a PLATEAU / CityGML LOD1 model, around a first-pass solution **and its covariance**, as the `tow,sat,los_prob` CSV that `gnss solve --nlos-weights` reads | — |
| Wrong fixes | `gnss solve --max-fix-misfit <v>` (integer misfit) and `--max-fix-float-nis <v>` (float-to-fixed jump) | off |
| Covariance | `gnss solve --fixed-covariance` (each FIX's own covariance) | off |
| Evaluation | `gnss city-rtk-sim` (base/rover RINEX of a drive through a 3D city, ray-traced) and `scripts/run_city_rtk_integrity_benchmark.py` | — |

All solver options are off by default, and with them off the output is
byte-identical to the solver without them.

On the six real PPC drives ([Real data](#real-data-ppc)) the 3D-map NLOS
exclusion mostly holds up, the integer-misfit gate does not, and the FIX
covariance needed a 5 cm floor (now the default). The wrong-fix gate that
does work on real data is the existing `--min-fix-satellites 5`: wrong FIX
3.89 % to 1.43 % over six runs, misleading epochs 851/1040 to 248/267. Tracing up to three wall
bounces against the measured code excess shows that multi-bounce paths are
real but rare in an LOD1 model; most NLOS signals fit no specular path at
all, and their bias grows with the depth under the building edge. PLATEAU
LOD2 walls (`--lod2`) make the NLOS labels more precise, and with
`--min-fix-satellites 5` give the best RTK result here (wrong FIX 1.57 %,
correct FIX 71.5 % over six runs).

## 3D-map NLOS detection (`gnss city-nlos`)

```bash
python3 apps/gnss.py solve --rover rover.obs --base base.obs --nav base.nav \
    --preset odaiba --pos-uncertainty --out first.pos
python3 apps/gnss.py city-nlos --pos first.pos --nav base.nav \
    --city-model tests/fixtures/plateau/nishishinjuku_lod1.gml --center 35.69 139.694 \
    --out map_nlos.csv
python3 apps/gnss.py solve --rover rover.obs --base base.obs --nav base.nav \
    --preset odaiba --nlos-weights map_nlos.csv --nlos-weight-mode exclude \
    --nlos-min-los-sats 6 --out second.pos
```

Ray tracing from the solution itself trusts a position that, in a canyon, may
be a few metres off and on the wrong side of a building edge. So
`gnss city-nlos` treats the antenna position as uncertain. It traces from a
5 x 5 Gauss-Hermite sample set spread over the solution's horizontal
covariance: the `sdn/sde/sdne` columns of `--pos-uncertainty`, with each
principal axis floored at `--sigma-floor` (0.5 m) and capped at
`--sigma-max` (10 m). Samples inside a building get no weight, because the
vehicle is on the street. Each sample's antenna is placed on the ground under
it (`--antenna-height`). `los_prob` is the weighted fraction of samples with
line of sight. Use `--sigma <m>` to give every epoch the same uncertainty;
`--sigma 0` traces from the point only.

The model is the one `gnss city-visibility` uses (`models::CityModel`: LOD1
walls in a 2D grid, bridges as overhead surfaces). `--center` is the model's
ENU origin and has no effect on the result beyond the frame.

## False-fix detection (`--max-fix-misfit`, `--max-fix-float-nis`)

Both tests use the same LAMBDA quantities the fix itself is computed from
(`src/algorithms/rtk_fix_consistency.cpp`):

* **Integer misfit.** (a_float - a_fixed)' Qb^-1 (a_float - a_fixed) / nb is
  chi-square with nb degrees of freedom over nb, about 1 for a correct fix of
  an unbiased float. The ratio test only compares the best integer vector
  with the second best. A float pulled half a cycle off on several satellites
  fits no integer vector well, so the best one wins the ratio test and still
  misfits.
* **Position NIS.** The jump d from the float to the fixed position, against
  its covariance under a correct fix D = Qab Qb^-1 Qba (= P_float - P_fixed),
  is d' D^-1 d, chi-square with 3 degrees of freedom.

Both values are in the `--debug-epoch-log` CSV (`fix_ambiguity_misfit`,
`fix_float_position_nis`) for every LAMBDA fix, whether or not a gate is set.

## FIX covariance (`--fixed-covariance`)

With `--fixed-covariance` (and `--pos-uncertainty` to write it), a FIX epoch
reports

    P = max(1, misfit) * P_fixed  +  floor^2 I  +  [d d' if NIS > 16.3]  +  [P_float while the FIX run is < confirm s old]

* `P_fixed = P_float - Qab Qb^-1 Qba` is the conditional covariance of the fix.
* `floor` (`--fixed-covariance-floor`, 0.05 m) accounts for what the Kalman
  filter does not model: it treats carrier noise as white, so time-correlated
  multipath leaves a fixed solution centimetres off while `P_fixed` shrinks
  to millimetres.
* The jump term covers a fix that moved further than its own statistics
  allow.
* The confirmation term (`--fixed-covariance-confirm`, 2 s) reflects that a
  fresh fix is no more trustworthy than the float it came from. On the
  simulated drives below, 5-6 % of the FIX epochs in the first second of a
  FIX run are wrong, against about 0 % after two seconds.

Hold-fix epochs carry the last LAMBDA fix's covariance. FLOAT epochs are
unchanged (see `--reported-covariance-mode` for those). This is a reporting
change; the solution itself is the same.

## Simulated city drives (`gnss city-rtk-sim`)

PPC and UrbanNav have no per-satellite NLOS truth, and building a benchmark
on them needs data that cannot be redistributed here. `gnss city-rtk-sim`
drives a rover around a closed route (rounded corners, constant speed)
through a PLATEAU fixture and puts a base 60 m above the route start. At every
epoch it ray-traces every GPS / Galileo / QZSS satellite with
`CityModel::paths`:

* **Line of sight:** thermal noise (code 0.25 m, carrier 3 mm, both / sqrt(sin
  el)), plus the composite error of the shortest wall reflection at 0.3 of
  the direct amplitude.
* **Behind a wall with a reflection:** tracked on the echo. Code and carrier
  both carry the excess path, the Doppler follows the reflected path length,
  and C/N0 drops by about 10 dB.
* **Behind a wall without a reflection:** not tracked. The satellite gets a
  new ambiguity (LLI set) when it comes back.

It writes `rover.obs`, `base.obs` (RINEX 3, dual frequency), `reference.csv`
(truth in the PPC layout, so `gnss uncertainty-eval` and the PPC scripts read
it) and `nlos_truth.csv` (the true state of every tracked rover satellite, an
oracle `--nlos-weights` file).

```bash
python3 apps/gnss.py city-rtk-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav \
    --city-model tests/fixtures/plateau/nishishinjuku_lod1.gml --center 35.69 139.694 \
    --route "-30,90;-30,-100;95,-100;95,90" --start 2324 187200 --duration 600 \
    --out-dir output/city_rtk/nishishinjuku
```

`--trajectory track.csv` ("seconds,lat,lon" lines, optionally with the antenna's
ellipsoidal height) drives a recorded or planned track instead, stops included.
`--without nlos`, `--without lock-breaks` and `--without buildings` take one cause
of trouble away on the same drive.
`--lock-loss <a> <b> <c>` adds a receiver that loses each satellite `a` times a second,
gets it back `c` times a second, and has `b` carrier breaks a second without a gap.
[`scripts/report/rtk_plan.py`](https://github.com/rsasaki0109/gnssplusplus-library/blob/develop/scripts/report/README.md#4-before-the-drive-will-rtk-fix-on-this-route)
builds a route forecast on them.

## Benchmark

```bash
python3 scripts/run_city_rtk_integrity_benchmark.py --build-dir build \
    --out-dir output/city_rtk_integrity
```

Two 10-minute, 5 Hz drives: Nishi-Shinjuku (the development set) and
Marunouchi (held out: another district, another time of day, another noise
seed). The thresholds (`--max-fix-misfit 12`, confirmation time) were
chosen on Nishi-Shinjuku and only checked on Marunouchi. The 5 cm floor was
chosen on real data (below); the simulation was chosen with 2 cm and reran
with 5 cm (2 cm gave sigma_H 0.031 m and misleading 3/5, 1/1, 11/9, 9/10). Wrong FIX means a
FIX epoch with 3D error > 0.5 m (share of FIX epochs). Correct FIX is the
share of all epochs. sigma_H is the median reported horizontal sigma of FIX
epochs. "Misleading" counts FIX epochs whose error exceeds 5.33 sigma
(horizontal / vertical), as in `gnss uncertainty-eval`.

| Nishi-Shinjuku | FIX | wrong FIX | correct FIX | sigma_H | P(e_H > 3 sigma_H) | misleading H / V |
|---|---:|---:|---:|---:|---:|---:|
| `--preset odaiba` | 93.2 % | 3.11 % | 90.3 % | 0.141 m | 1.69 % | 14 / 54 |
| + `--max-fix-misfit 12` | 91.3 % | 1.16 % | 90.2 % | 0.141 m | 1.07 % | 12 / 17 |
| + 3D-map NLOS exclusion | 95.6 % | 2.00 % | 93.7 % | 0.141 m | 1.50 % | 13 / 36 |
| + 3D map + `--fixed-covariance` | 95.6 % | 2.00 % | 93.7 % | 0.072 m | 0.21 % | 2 / 4 |
| all three | 90.1 % | 0.67 % | 89.5 % | 0.072 m | 0.13 % | 1 / 0 |

| Marunouchi (held out) | FIX | wrong FIX | correct FIX | sigma_H | P(e_H > 3 sigma_H) | misleading H / V |
|---|---:|---:|---:|---:|---:|---:|
| `--preset odaiba` | 71.0 % | 2.30 % | 69.4 % | 0.141 m | 1.80 % | 19 / 27 |
| + `--max-fix-misfit 12` | 70.3 % | 1.83 % | 69.0 % | 0.141 m | 1.46 % | 14 / 21 |
| + 3D-map NLOS exclusion | 73.0 % | 1.49 % | 71.9 % | 0.141 m | 1.49 % | 20 / 22 |
| + 3D map + `--fixed-covariance` | 73.0 % | 1.49 % | 71.9 % | 0.071 m | 1.16 % | 11 / 9 |
| all three | 69.8 % | 1.14 % | 69.0 % | 0.071 m | 0.74 % | 9 / 9 |

NLOS is 22 % of the tracked satellite-epochs in both drives. Traced around
the first-pass RTK solution, `gnss city-nlos` labels them with 98.2 % recall
and 98.9 % precision (Nishi-Shinjuku), and 98.0 % recall and 93.5 % precision
(Marunouchi). From a code-differential SPP first pass (3-4 m median error, up
to 50 m), recall is 89-94 % and precision about 82 %. There, spreading the rays
over a 3 m sigma instead of tracing from the point lowers the Brier score of
`los_prob` from 0.061 to 0.052 (Nishi-Shinjuku) and from 0.067 to 0.058
(Marunouchi).

What the numbers say:

* The 3D map adds fixes **and** removes wrong ones; the misfit gate removes
  wrong fixes at a small cost in fixes. Together they cut wrong FIX by a
  factor of 2 to 5.
* `--fixed-covariance` makes the reported sigma about 2 times tighter
  (0.14 to 0.07 m; the floor sets it) while the number of misleading epochs
  falls.
* Not solved: Marunouchi keeps about 10 misleading epochs. These are short
  bursts of wrong fixes whose float was already wrong. The integers fit it
  perfectly, so no test inside one epoch can see them.

Caveats: the simulator and the detector use the same city model, so the map
arms show what a correct map buys, not the effect of missing or outdated
buildings, trees or vehicles. The simulated receiver has no diffraction, no
multipath on blocked-and-reflected mixtures and no carrier tracking loss in
the echo. The next section repeats the benchmark on real drives; two of the
three simulated conclusions do not survive it unchanged.

## Real data (PPC)

The six runs of the [PPC dataset](https://github.com/taroz/PPC-Dataset)
(Tokyo, Nagoya; rover 5 Hz, base 1 Hz, Applanix ground truth) with the arms of
the simulated benchmark, the settings unchanged (`--preset odaiba
--pos-uncertainty`, `--max-fix-misfit 12`, exclusion with
`--nlos-min-los-sats 6`). Two settings were picked after seeing this data:
the 5 cm covariance floor (in-sample, all six runs) and `--min-fix-satellites
5` (chosen on Tokyo from 5-8, then checked on Nagoya).

```bash
# PLATEAU LOD1 buildings and bridges within 300 m of the drives (range requests
# into the ward zips; Tokyo: Chuo, Koto, Minato, Chiyoda, Shinagawa, 2023)
python3 scripts/signal/fetch_plateau_area.py <ward zip URL>... output/ppc_plateau/tokyo.gml \
    --route PPC-Dataset/tokyo/run*/reference.csv --radius 300 --bridges
python3 scripts/signal/fetch_plateau_area.py <Nagoya 2022 zip URL> output/ppc_plateau/nagoya.gml \
    --route PPC-Dataset/nagoya/run*/reference.csv --radius 300 --bridges
python3 scripts/run_ppc_rtk_integrity_benchmark.py --dataset-root PPC-Dataset \
    --city-models output/ppc_plateau --out-dir output/ppc_rtk_integrity --jobs 6
```

The cut-outs hold 12,615 buildings and 278 bridges (Tokyo) and 7,408 buildings
(Nagoya; the 2022 release has no bridges). PLATEAU heights are Tokyo Bay mean
sea level. Along the drives the reference antenna is 38.0 m (Tokyo) and
39.75 m (Nagoya) above the PLATEAU ground in ellipsoidal height (median), so
`gnss city-nlos` gets `--geoid-height 36.7 --antenna-height 1.3` and
`--geoid-height 37.9 --antenna-height 1.85`. The first pass is the baseline
`.pos`.

**The 3D-map labels are real.** No per-satellite truth exists, but the
receiver's own C/N0 (L1) agrees with the map, which never sees it:

| Run | map-LOS C/N0 median (IQR) | map-NLOS C/N0 median (IQR) |
|---|---|---|
| tokyo/run1 | 42.8 (38.4-46.5) dB-Hz | 30.7 (25.2-37.2) dB-Hz |
| tokyo/run2 | 41.3 (36.2-45.9) | 32.6 (25.8-40.2) |
| tokyo/run3 | 42.4 (37.8-45.9) | 33.1 (26.2-40.3) |
| nagoya/run1 | 45.9 (42.0-48.1) | 33.4 (27.2-38.9) |
| nagoya/run2 | 45.4 (40.8-47.4) | 32.6 (27.0-38.6) |
| nagoya/run3 | 45.7 (40.8-48.1) | 31.9 (26.8-37.9) |

About 24 % of the tracked signals are labelled NLOS, 9-14 dB-Hz weaker.

**NLOS exclusion** (FIX % / wrong FIX % / correct FIX % of all epochs;
misleading epochs H/V, error > 5.33 sigma):

| Run | baseline | 3D-map exclusion |
|---|---|---|
| tokyo/run1 | 73.6 / 7.14 / 68.3 | 82.9 / 3.08 / 80.4 |
| tokyo/run2 | 82.6 / 1.17 / 81.6 | 75.6 / 0.35 / 75.3 |
| tokyo/run3 | 73.8 / 2.73 / 71.8 | 78.3 / 0.67 / 77.8 |
| nagoya/run1 | 72.4 / 4.72 / 69.0 | 79.3 / 1.14 / 78.4 |
| nagoya/run2 | 60.5 / 1.59 / 59.5 | 60.7 / 1.30 / 59.9 |
| nagoya/run3 | 65.1 / 9.75 / 58.7 | **54.1 / 31.34 / 37.2** |
| six runs | 72.6 / 3.89 / 69.8, misleading 851/1040 | 74.9 / 2.77 / 72.8, misleading 278/849 |

Five runs improve, four of them in both fixes and wrong fixes. nagoya/run3
fails: in an 80 s stop at a Sakae crossing (TOW 554160-554240, 31-33 m
buildings 8-12 m away) the map labels 18 of 33 satellites NLOS. The
remaining satellites lie along the street, and the solver fixes and holds a
wrong position there that the baseline, using every satellite, never takes.
The gentler modes do not save it (six-run FIX / wrong / correct: two-tier
74.8 / 4.26 / 71.6, continuous 75.5 / 5.13 / 71.6, exclusion with at least
10 LOS satellites 66.7 / 5.60 / 63.0), and exclusion with 6 stays the best
overall. Excluding NLOS trades bias for geometry. Nothing here detects when
the geometry left is too weak.

**The integer-misfit gate fails on real data.** Correct fixes misfit far more
than the simulation's white carrier noise allows (p90 24-57, against about 1
expected), and wrong fixes often misfit little (median 2.5-33). At `12` the
FIX rate falls from 72.6 % to 6.5 % and the fixes left are worse (26 %
wrong). At `30` / `100`: Tokyo FIX 31 % / 62 % (baseline 76 %), Nagoya 10 % /
36 % (66 %), wrong rate up in both. Do not use `--max-fix-misfit` on real
data. The misfit values are still logged for analysis.

**A wrong-fix gate that works: `--min-fix-satellites 5`.** In nagoya/run3
the wrong position is entered by AR fixes over only 4-8 distinct satellites
with a high ratio, which hold-fix then keeps. The existing
`--min-fix-satellites k` refuses an AR fix whose fixed set has fewer than k
non-reference satellites. Chosen on Tokyo with the map (k = none / 5 / 6 / 7 / 8: wrong FIX
1.37 / 0.35 / 0.82 / 0.83 / 0.32 %, correct FIX 77.9 / 74.3 / ... / 64.0 %),
then checked on Nagoya without changes:

| Nagoya (held out) | FIX / wrong / correct | misleading H / V |
|---|---|---|
| baseline | 66.2 / 4.52 / 63.2 | 360 / 304 |
| + `--min-fix-satellites 5` | 61.7 / 2.05 / 60.4 | 140 / 191 |
| 3D-map exclusion | 66.9 / 5.93 / 62.9 | 116 / 557 |
| 3D map + `--min-fix-satellites 5` | 63.5 / 4.66 / 60.5 | 45 / 461 |

| Six runs | FIX / wrong / correct | misleading H / V |
|---|---|---|
| baseline | 72.6 / 3.89 / 69.8 | 851 / 1040 |
| + `--min-fix-satellites 5` | 68.5 / 1.43 / 67.5 | **248 / 267** |
| 3D-map exclusion | 74.9 / 2.77 / 72.8 | 278 / 849 |
| 3D map + `--min-fix-satellites 5` | 70.8 / 1.66 / 69.7 | **53** / 524 |

Without the map, k = 5 lowers wrong FIX on every one of the six runs (e.g.
tokyo/run1 7.14 to 1.33 %, nagoya/run1 4.72 to 0.88 %) for 2-8 points of
correct FIX. It is the robust choice. With the map it gives the fewest
horizontal misleading epochs, but nagoya/run3 stays broken (46.0 / 26.00 /
34.0): the wrong basin there survives k = 5. A hold-fix limit on the jump
against the float motion was also tried and dropped (Tokyo with the map: wrong
FIX 1.37 to 3.43 %).

**The FIX covariance needs a realistic floor.** Correct fixes on PPC are
typically 1.3-10 cm off horizontally (median), and Nagoya's are 5-8 cm off on average
in a consistent direction. That is a bias the filter cannot know about (long
baseline, antenna models, reference definition). With the first 2 cm
floor the reported sigma is too small and misleading epochs double. With
5 cm, now the default, they fall on every run:

| Six runs | median sigma_H | misleading H / V |
|---|---|---|
| baseline (constant 0.1 m sigma) | 14.1 cm | 851 / 1040 |
| `--fixed-covariance-floor 0.02` | 3.0 cm | 1749 / 954 |
| `--fixed-covariance` (floor 5 cm) | 7.1 cm | 708 / 613 |
| 3D-map exclusion + `--fixed-covariance` | 7.1 cm | 147 / 477 |
| 3D map + `--min-fix-satellites 5` + `--fixed-covariance` | 7.1 cm | 128 / 719 |

The floor dominates the reported sigma (sigma_H about floor x sqrt 2). The gain
over a constant sigma comes from the misfit, jump and confirmation terms
widening the suspicious epochs. A 10 cm floor gives Tokyo 348/399 and Nagoya
302/146 misleading epochs, against 397/450 and 311/163 for 5 cm. Both
numbers are in-sample. On top of `--min-fix-satellites 5` the covariance no
longer pays: the floor is isotropic, the constant sigma it replaces is not,
and vertical misleading epochs rise (tokyo/run1 32 to 197). A larger
vertical floor is the obvious next step, not done here.

**What the NLOS signals actually carry: reflections, multi-bounce and
diffraction.** `CityModel::paths` traces specular paths off up to three walls
in a row (image method with 2D beam clipping, walls within 60 m), and
`gnss city-nlos --paths-out` writes, at each point of a trajectory, every
satellite's shortest path per bounce count and how far the ray runs under the
building edge (`clear_deg`, the elevation increase that clears it). With
`--rover` / `--base` it adds the measured code excess: the rover - base single
difference of the first-frequency pseudorange minus that of the geometric
ranges. Traced from the PPC reference trajectory every 5 s:

```bash
python3 apps/gnss.py city-nlos --pos reference.pos --nav base.nav --city-model tokyo.gml --center <lat> <lon> \
    --geoid-height 36.7 --antenna-height 1.3 --sigma 0 --order 1 --out los.csv \
    --paths-out paths.csv --max-bounces 3 --rover rover.obs --base base.obs
python3 scripts/signal/reflection_excess_check.py paths/*_paths.csv
```

After the receiver clock is removed (per epoch and system, the median over
map-LOS satellites above 30 deg with C/N0 >= 40 dB-Hz), map-LOS GPS / Galileo /
QZSS signals scatter by 0.22-0.33 m (IQR), so the excess is measured to well
under a metre. Six runs pooled, 23,777 tracked signals, 18.8 % map-NLOS:

| Shortest map path | share of map-NLOS | C/N0 | measured excess, median (IQR) | measured - predicted, median | within 2 m |
|---|---:|---:|---|---:|---:|
| 1 bounce | 25 % | 31.3 | 9.6 m (1.3-26.0) | -5.6 m | 18 % |
| 2 bounces (no single) | 3.2 % | 31.0 | 26.9 m (9.1-42.9) | -10.8 m | 26 % |
| 3 bounces (no 1, 2) | 0.5 % | 24.9 | 8.2 m (3.2-52.4) | -33.7 m | 0 % |
| none within 3 bounces | 72 % | 28.9 | 3.5 m (0.3-18.5) | - | - |

By depth under the edge:

| Ray below the edge by | signals | measured excess, median (IQR) | > 3 m |
|---|---:|---|---:|
| 0-1 deg | 234 | 0.3 m (-0.5-2.6) | 22 % |
| 1-3 deg | 460 | 0.5 m (-0.2-3.0) | 25 % |
| 3-6 deg | 499 | 0.9 m (-0.2-5.6) | 34 % |
| 6-10 deg | 631 | 3.2 m (0.3-13.2) | 51 % |
| 10-15 deg | 562 | 4.9 m (0.6-18.0) | 58 % |

* Multi-bounce paths are real but rare in an LOD1 model: only 3.7 % of the
  NLOS signals have nothing shorter. Where a 2-bounce path is the only one,
  the measured excess is large (27 m median), as the path predicts, and it
  matches within 2 m more often than single bounces do.
* Most NLOS signals (72 %) have no specular path within three walls. Their
  excess is mostly small, and it grows with the depth under the edge. That is
  diffraction over the roof edge, or walls that are not where LOD1 puts them
  (balconies, signs, trees, vehicles, a flat roof for a stepped building).
  A better wall state (LOD2 facades, roughness, edges) is what is missing,
  not more bounces.
* The specular prediction is not good enough to correct a range: even for
  single bounces, only 18 % fall within 2 m. Excluding stays the right use
  of the map.
* Shallow NLOS is close to unbiased in the median, but a quarter of it is
  more than 3 m off. Treating it as line of sight (`gnss city-nlos
  --edge-margin-deg`, a ray that clears 1.5 / 3 / 5 deg higher counts as
  LOS) makes RTK worse: six-run wrong FIX 6.07 / 4.96 / 4.95 % against 2.77 %
  for plain exclusion, misleading 1361 / 1068 / 715 horizontal against 278.
  Runs flip either way (nagoya/run3 9.06 % wrong at 5 deg, from 31.34 %;
  nagoya/run2 17.36 % at 3 deg, from 1.30 %). It is not recommended. With
  `--min-fix-satellites 5` the 3 deg margin gives 70.5 / 1.79 / 69.2 and 12 / 573
  misleading epochs, against 70.8 / 1.66 / 69.7 and 53 / 524 without it: no
  clear gain.

**LOD2 walls.** PLATEAU also has LOD2 for most of these buildings: the real
wall polygons (stepped facades, setbacks), sloped roofs and outer
installations (balconies, eaves, signs). `fetch_plateau_area.py --lod2` keeps
them (Tokyo: 10,471 of 12,615 buildings have LOD2 walls; Nagoya 2022: 3,734 of
7,408), and `gnss city-nlos --lod2` traces against them where they exist:
vertical walls and installation faces reflect, sloped roofs and the other
installation faces block, and the LOD1 solid still gives the footprint.
Non-convex wall polygons are ear-clipped.

```bash
python3 scripts/signal/fetch_plateau_area.py <ward zip URL>... output/ppc_plateau_lod2/tokyo.gml \
    --route PPC-Dataset/tokyo/run*/reference.csv --radius 300 --bridges --lod2
python3 scripts/run_ppc_rtk_integrity_benchmark.py --dataset-root PPC-Dataset \
    --city-models output/ppc_plateau --city-models-lod2 output/ppc_plateau_lod2 --out-dir output/ppc_rtk_integrity
```

Against the measured code excess (same check as above, six runs, up to two
bounces; three bounces over the LOD2 installations in Tokyo cost about 11 s
per epoch, two about 0.25 s):

| Model | NLOS labels that are biased > 3 m (precision) | biased signals labelled NLOS (recall) | LOS labels biased > 3 m | single bounce: measured - predicted, median | within 2 m | two bounces: measured - predicted, median | within 2 m |
|---|---:|---:|---:|---:|---:|---:|---:|
| LOD1 | 58.9 % | 83.0 % | 2.8 % | -5.6 m | 17.7 % | -10.8 m | 25.8 % |
| LOD2 | **64.8 %** | **84.7 %** | 2.6 % | -2.0 m | 19.5 % | -3.3 m | 27.4 % |

The LOS/NLOS labels do not depend on the bounce count, so the RTK arms below
are the same at any `--max-bounces`. With LOD2 the two-bounce paths are about
as frequent as with LOD1 (0.5 % of the signals, 0.6 % with LOD1), but their
predicted excess is less biased (median -3.3 m against -10.8 m); on
tokyo/run1, where they are most frequent (1.3 %), 48 % match within 2 m.
They remain too rare and too loose to correct ranges with.

The gain is mostly in Nagoya (precision 59 to 75 %, LOD1 extrusions there
are often taller than the building's lower parts); in Tokyo it is 1-4
points per run. In the RTK benchmark, with the settings unchanged (nothing
was tuned for LOD2):

| Six runs | FIX / wrong / correct | misleading H / V |
|---|---|---|
| LOD1 exclusion | 74.9 / 2.77 / 72.8 | 278 / 849 |
| LOD2 exclusion | 76.6 / 4.12 / 73.4 | 713 / 968 |
| LOD1 + `--min-fix-satellites 5` | 70.8 / 1.66 / 69.7 | 53 / 524 |
| **LOD2 + `--min-fix-satellites 5`** | **72.7 / 1.57 / 71.5** | **51 / 522** |

With `--min-fix-satellites 5`, LOD2 has more correct fixes than LOD1 on five
of the six runs and fewer wrong fixes on five. Without it, the extra
satellites LOD2 keeps let tokyo/run1 and tokyo/run3 into wrong fixes (4.5 %
each), so the pair is what to use. nagoya/run3 improves (correct FIX 34.0 to
43.5 %, wrong 26.0 to 20.4 %) and is still not solved.

**Map and C/N0 together.** The map's verdict and the receiver's C/N0 fail on
different signals. On the six runs with LOD2 (signals tracked at the
reference, |excess| > 3 m called biased):

| Map says | C/N0 dB-Hz | signals | biased |
|---|---|---:|---:|
| blocked | < 35 | 3675 | 69 % |
| blocked | 35-45 | 763 | 48 % |
| blocked | 45 + | 48 | 6 % |
| blocked by < 3 deg | 35 + | 204 | 11 % |
| line of sight | < 30 | 467 | 44 % |
| line of sight | 30-35 | 1008 | 9 % |
| line of sight | 35 + | 18585 | 1.2 % |

`gnss city-nlos --cn0-obs rover.obs` uses that: a blocked satellite at 45
dB-Hz or more is line of sight (`--cn0-keep`), so is one blocked by less than
3 deg at 35 dB-Hz or more (`--cn0-shallow 3 35`), and a line-of-sight
satellite under 30 dB-Hz is NLOS (`--cn0-los-min`). Satellites the rover does
not track keep the map's verdict. The NLOS labels then catch 89.9 % of the
biased signals instead of 84.7 %, at a precision of 65.4 %. The thresholds
come from this table, not from the RTK results. In RTK (arms `lod2_cn0`,
`lod2_cn0_k5`; `map_cn0` is the same on LOD1):

| Six runs | FIX / wrong / correct | misleading H / V |
|---|---|---|
| LOD2 exclusion | 76.6 / 4.12 / 73.4 | 713 / 968 |
| LOD2 + C/N0 | 79.7 / 2.80 / 77.5 | 306 / 905 |
| LOD2 + `--min-fix-satellites 5` | 72.7 / 1.57 / 71.5 | 51 / 522 |
| LOD2 + C/N0 + `--min-fix-satellites 5` | 76.6 / 1.66 / 75.3 | 5 / 554 |
| C/N0 < 35 alone (no map) + `--min-fix-satellites 5` | 75.0 / 0.99 / 74.3 | 142 / 318 |
| LOD1 + C/N0 + `--min-fix-satellites 5` | 75.8 / 1.66 / 74.5 | 8 / 576 |

With `--min-fix-satellites 5`, C/N0 adds correct fixes on four of the six
runs (+3.4 to +7.4 points), loses 0.5 and 1.0 on the other two, and cuts the
horizontal misleading epochs from 51 to 5. C/N0 alone has fewer wrong fixes
but 142 misleading epochs (124 of them on nagoya/run3); each rule alone does
less than the three together (`--cn0-los-min` alone: 73.1 % correct;
`--cn0-keep` alone: 73.3 %). The result moves with the thresholds: `--cn0-keep
42` gives 77.8 / 0.65 % (correct / wrong), but most of that is nagoya/run3
avoiding one long wrong-fix stretch (21 to 0.5 %), which `--cn0-keep 48` and
the defaults do not; we did not tune to it.

**The nagoya/run3 wrong fixes are one held fix.** With LOD2 + C/N0 +
`--min-fix-satellites 5`, 365 of its 370 wrong FIX epochs are one 74 s stretch
(TOW 554158.6-554232.4, about 0.2 m east and 0.6 m down). It starts from a
correct fix at 554154.8: 0.6 s later the float update's NIS per observation
jumps (3, 19, 6, 10, ...) and then stays at 5-7, while the hold-fix fallback
keeps the ambiguities (ratio pinned at the 3.0 threshold) and the position
slides to the wrong one. Over the six runs, NIS per observation above 5 marks
69 % of the wrong FIX epochs and 1.6 % of the correct ones.

`gnss solve --hold-fix-max-update-nis-per-obs` (see [the hold-fix NIS
note](rtk_hold_fix_nis.md)) rejects such a hold, but alone it also ends correct
holds on a single spike: on tokyo/run2 one epoch at NIS 5.07 drops a correct
hold, and the float stays 0.3 m off for 30 s. `--hold-fix-update-nis-min-epochs
<n>` (new, default 1 = unchanged) waits until the NIS has stayed above the
limit for n consecutive epochs:

| LOD2 + C/N0 + `--min-fix-satellites 5`, and | FIX / wrong / correct | misleading H / V | nagoya/run3 correct / wrong |
|---|---|---|---|
| nothing | 76.6 / 1.66 / 75.3 | 5 / 554 | 42.5 / 21.30 |
| NIS 5 on the first epoch | 75.2 / 0.44 / 74.9 | 6 / 101 | 57.1 / 0.44 |
| **NIS 5 for 5 epochs (1 s)** | **76.7 / 0.55 / 76.2** | **5 / 140** | **58.9 / 0.42** |
| NIS 5 for 3 / 10 epochs | 76.5 / 0.39 / 76.2, 76.9 / 0.54 / 76.4 | 11 / 85, 7 / 143 | 57.6 / 0.43, 58.9 / 0.42 |
| NIS 10 for 5 epochs | 76.9 / 0.70 / 76.4 | 5 / 197 | 59.0 / 0.42 |

Every limit from 3 to 10 and every run length from 1 to 10 epochs removes the
nagoya/run3 stretch, so this is not a threshold that happens to flip it; the run
length is what gives the correct fixes back (tokyo/run2 80.0 % correct, 77.0 %
with the first-epoch rule). Do not add `--hold-fix-update-nis-keeps-hold-run`:
with the run length it lets the wrong hold back (nagoya/run3 21.4 % wrong).
The benchmark arm is `lod2_cn0_k5_nis` (`--hold-fix-max-update-nis-per-obs 5
--hold-fix-update-nis-min-epochs 5`). The 5 and 5 come from the NIS of these
wrong fixes, so other data should confirm them.

**A wrong float basin, not solved.** Without the map (`k5`), nagoya/run3 has
a 24 s FIX stretch 14 m off (TOW 554759-554783, 10.6 m south and 9.6 m up,
ratio up to 65). It is the failure of [the Nagoya 3 root-cause
note](ppc_nagoya3_wrong_fix_root_cause.md): from TOW 554605 (prefit RMS 16 m)
the float filter settles 10-12 m south and 7-9 m up, suppresses about as many
rows as it keeps (prefit RMS 7-9 m, NIS per observation 0.1-0.6 on what is
left), and LAMBDA then certifies that position with a high ratio. The map
arms do not fix the float: with LOD2 + C/N0 it is just as far off there
(-12 to +6 m north), only no ambiguity set passes. The existing wrong-basin
reset (`--max-fixed-prefit-rms` / `--min-fixed-prefit-outliers`, with or
without `--fixed-prefit-quarantine-only` or a 5-epoch streak) makes it worse
on these runs (k5 nagoya/run3 wrong FIX 7.5 to 11-14 %; with the map
arms it costs 0.5-6 points of correct FIX for no gain). Telling this basin
from a correct state needs a source the float does not already share; the next
section measures the candidates.

**A carrier-phase motion track checks the FIX.** A FIX can be checked against
the previous one if the motion in between is known without the RTK float.
Error of the displacement over 10 s on the six runs (all epochs):

| Motion source (no base station) | median | p99 |
|---|---|---|
| `gnss fuse`: IMU + Doppler + SPP | 1.52 m | 22.5 m |
| Doppler velocity, consensus over satellites | 0.27 m | 5.3 m |
| time-differenced carrier, primary signals (`CarrierVelocity`), where available | 0.04 m | 2.1 m |
| time-differenced carrier, all signals, consensus (`CarrierDisplacement`), where available | 0.04 m | 0.36 m |

Coasting the IMU alone from the last FIX drifts by tens of metres within a
minute (tactical-grade defaults of `gnss fuse`, not tuned further).

`gnss solve --max-fixed-carrier-track <m>` (default 0 = off) carries a track of
the accepted FIX forward by the last row. A FIX farther from it than `<m>` +
0.03 m/s x age (`--max-fixed-carrier-track-drift`; at most 0.2 m) is reported as
FLOAT.

* **The track is a 3 s running mean of the accepted FIX.** Restarted at every
  FIX, as in the first version, it follows a FIX that slides away in steps
  below the limit: 0.1 to 1.4 m in about 3 s on nagoya/run1 (`gnss live`).
* **Doppler bridges a break of the carrier phase.** The mean of the Doppler
  velocities before and after, by the same consensus, is 0.04-0.11 m off at the
  median over a whole break (0.2 m on Odaiba u-blox, with breaks of 1.7 s at the
  median); 90 % of the breaks are within about 0.3-0.6 m per second. The limit
  grows by 0.5 m per bridged second until the next accepted FIX.
* **FIX that agree with each other but not with the track take it over** after
  20 s, or after 2 s when the track was bridged since its last FIX or (added later)
  has less than 2 s of FIX behind it.
* **The age term stops at 0.2 m.** Without that cap the limit let wrong FIX in
  that it had already refused: 0.9 m off for 19 s on Shinjuku (Trimble, TOW
  282353 to 282372), then written as FIX.

| Six runs | FIX / wrong / correct | misleading H / V |
|---|---|---|
| `--min-fix-satellites 5` (`k5`) | 68.5 / 1.43 / 67.5 | 248 / 267 |
| `k5` + track 0.3 m (`k5_track`) | 66.2 / 0.49 / 65.9 | 118 / 136 |
| LOD2 + C/N0 + NIS hold (`lod2_cn0_k5_nis`) | 76.7 / 0.55 / 76.2 | 5 / 140 |
| **the same + track 0.3 m (`lod2_cn0_k5_nis_track`)** | **75.6 / 0.05 / 75.6** | **0 / 7** |

The first version (track restarted at every FIX, ended at every break, no
takeover) gave 65.4 / 0.84 / 64.9 and 75.2 / 0.15 / 75.1; without the cap it is
66.4 / 0.64 / 66.0 and 75.6 / 0.09 / 75.5.

It costs 0.7 points of correct FIX with the map and 1.6 without: a wrong FIX
that starts the track makes the correct ones after it look wrong until they
take it over. In `gnss solve` the check runs on the finished output, after the
other guards. Rejecting the candidate inside the solver also drops the held
integers and loses whole stretches, and demoting at the solver's output lets a
FIX that a later guard removes start the track (first version: correct FIX
71.1 and 72.3 % instead of 75.1 %).

It shortens the 14 m stretch above but does not remove it (`k5` nagoya/run3:
7.5 to 6.0 % wrong): the carrier solution is missing for 15.6 s before it, and
a wrong FIX that holds for 24 s takes the track over. Waiting after a break
until the FIX agree for some seconds does not pay: 2 s cost 0.7-1.8 points of
correct FIX here and 3-7 points on the runs below.

**UrbanNav Tokyo.** Odaiba and Shinjuku, Trimble (10 Hz) and u-blox (5 Hz)
rovers, the same settings:

| Four runs | FIX / wrong / correct | + track 0.3 m | misleading H / V |
|---|---|---|---|
| baseline (`--preset odaiba`) | 79.3 / 4.86 / 75.5 | 74.0 / 2.38 / 72.2 | 419 / 659 to 89 / 286 |
| `k5` | 73.5 / 2.56 / 71.6 | 71.3 / 1.07 / 70.6 | 91 / 350 to 69 / 28 |
| `k5` + NIS hold | 72.2 / 1.48 / 71.1 | 70.9 / 0.85 / 70.3 | 81 / 152 to 69 / 24 |
| `--preset urban` | 61.3 / 1.02 / 60.6 | 60.9 / 0.67 / 60.5 | 51 / 31 to 48 / 6 |
| LOD2 + C/N0 + `k5` + NIS hold | 74.5 / 1.13 / 73.6 | 72.9 / 0.95 / 72.2 | 138 / 67 to 124 / 33 |

The 0.3 m, 0.03 m/s and the first version were chosen on the PPC runs only, and
these runs were a holdout for them, with the expectation written down before
the first run (wrong FIX rate down by at least a third on `k5` and `k5_nis`, at
most 3 points of correct FIX lost). It gave 1.25 % on `k5` (-51 %, 0.8 points)
and 0.99 % on `k5` + NIS hold (-33 %: 32.8 %, just short). The mean, the bridge
and the takeover were then chosen with both data sets in view, and the cap with
these and the 11 runs below.

**A frozen holdout on 11 other urban runs did not pass**
([SmartPNT-POS, 1 Hz](smartpnt_carrier_track_holdout.md)): the wrong FIX rate
falls by 16-21 %, not by a third, for 0.1 points of correct FIX. More than half
of what is left there is in stretches where the reference itself drifts.

**A second one, on 8 runs in Shanghai, passed only for the full setup in `gnss live`**
([GICI, 10 Hz](gici_hold_fix_holdout.md)): the check alone again cuts the wrong FIX
rate by a fifth; with the NIS hold check and `--hold-fix-new-pair-tolerance 0.15` it
falls by 40 % and correct FIX rise by 3.2 %. In `gnss solve` one run lost too many FIX.

**What the cap adds** on all 21 runs, `k5` + track: wrong FIX epochs 807 to 709
(PPC 207 to 156, UrbanNav 328 to 296, SmartPNT 272 to 257) for 0.15 % of the
correct ones; fewer wrong FIX at 18 places, more at none. In an offline replay
any cap from 0.05 to 0.3 m gave fewer in total and more at no place. All these
runs were in view, so this is not a holdout result.

With the map the wrong FIX rate falls by only 16 %, far from the PPC result,
and the map setup is not better than `k5` + NIS hold in wrong FIX here (the
Shinjuku model is PLATEAU 2025, the drive 2018). On the baseline the check costs
3.3 points of correct FIX, so use it with `--min-fix-satellites 5`.

Part of what is left is probably the reference. At 108 of the 232 wrong FIX
epochs of `k5` + NIS hold + track (113 of 266 with the map), all in Shinjuku,
the other receiver has a FIX with the same error vector within 0.1 m. From TOW
283235 to 283285 both agree within 1-3 cm while their offset from the
reference grows from 0.41 to 0.8 m, crossing the 0.5 m limit on the way.
Wrong integers would not do that on two receivers. The rates above still count
these epochs as wrong; without them the two setups are at 0.45 and 0.55 %. The
two rovers use the same base, so a shared error is not strictly excluded.
[`gnss phase-check`](reference_phase_check.md), which uses the carrier phases alone,
confirms it for TOW 283256 to 283289: they agree at the FIX and not at the reference.

```bash
python3 scripts/run_urbannav_carrier_track_holdout.py --data-root <Tokyo_Data> \
    --city-models <dir with Odaiba.gml and Shinjuku.gml>
```

Record: [JSON](urbannav_carrier_track_holdout.json).

`gnss live` has the same option; its results on RTCM replays are in
[Interfaces](interfaces.md#carrier-track-fix-check-for-gnss-live-max-fixed-carrier-track).

Implementation: `apps/native/gnss_city_rtk_sim.cpp`,
`apps/native/gnss_city_nlos.cpp`, `src/models/city_model.cpp` (`CityModel::paths`), `src/algorithms/carrier_track.cpp`, `src/algorithms/rtk_fix_consistency.cpp`
(`include/libgnss++/algorithms/rtk_fix_consistency.hpp`). Tests:
`tests/test_rtk_fix_consistency.cpp`, `tests/test_city_rtk_cli.py`. Real-data
benchmark: `scripts/run_ppc_rtk_integrity_benchmark.py`; code-excess check:
`scripts/signal/reflection_excess_check.py`.

A 48-second video of these results (3D rays, wrong fixes, covariance) is
drawn from the benchmark output, so every number on screen comes from
`summary.json`:

```bash
python3 scripts/run_city_rtk_integrity_benchmark.py --out-dir output/city_rtk_integrity
python3 scripts/promo/render_city_integrity.py --bench-dir output/city_rtk_integrity --lang ja  # or en
```
