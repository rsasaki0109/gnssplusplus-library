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
* `floor` (`--fixed-covariance-floor`, 0.02 m) accounts for what the Kalman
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

## Benchmark

```bash
python3 scripts/run_city_rtk_integrity_benchmark.py --build-dir build \
    --out-dir output/city_rtk_integrity
```

Two 10-minute, 5 Hz drives: Nishi-Shinjuku (the development set) and
Marunouchi (held out: another district, another time of day, another noise
seed). The thresholds (`--max-fix-misfit 12`, floor, confirmation time) were
chosen on Nishi-Shinjuku and only checked on Marunouchi. Wrong FIX means a
FIX epoch with 3D error > 0.5 m (share of FIX epochs). Correct FIX is the
share of all epochs. sigma_H is the median reported horizontal sigma of FIX
epochs. "Misleading" counts FIX epochs whose error exceeds 5.33 sigma
(horizontal / vertical), as in `gnss uncertainty-eval`.

| Nishi-Shinjuku | FIX | wrong FIX | correct FIX | sigma_H | P(e_H > 3 sigma_H) | misleading H / V |
|---|---:|---:|---:|---:|---:|---:|
| `--preset odaiba` | 93.2 % | 3.11 % | 90.3 % | 0.141 m | 1.69 % | 14 / 54 |
| + `--max-fix-misfit 12` | 91.3 % | 1.16 % | 90.2 % | 0.141 m | 1.07 % | 12 / 17 |
| + 3D-map NLOS exclusion | 95.6 % | 2.00 % | 93.7 % | 0.141 m | 1.50 % | 13 / 36 |
| + 3D map + `--fixed-covariance` | 95.6 % | 2.00 % | 93.7 % | 0.031 m | 0.21 % | 3 / 5 |
| all three | 90.1 % | 0.67 % | 89.5 % | 0.031 m | 0.13 % | 1 / 1 |

| Marunouchi (held out) | FIX | wrong FIX | correct FIX | sigma_H | P(e_H > 3 sigma_H) | misleading H / V |
|---|---:|---:|---:|---:|---:|---:|
| `--preset odaiba` | 71.0 % | 2.30 % | 69.4 % | 0.141 m | 1.80 % | 19 / 27 |
| + `--max-fix-misfit 12` | 70.3 % | 1.83 % | 69.0 % | 0.141 m | 1.46 % | 14 / 21 |
| + 3D-map NLOS exclusion | 73.0 % | 1.49 % | 71.9 % | 0.141 m | 1.49 % | 20 / 22 |
| + 3D map + `--fixed-covariance` | 73.0 % | 1.49 % | 71.9 % | 0.030 m | 1.16 % | 11 / 9 |
| all three | 69.8 % | 1.14 % | 69.0 % | 0.030 m | 0.74 % | 9 / 10 |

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
* `--fixed-covariance` makes the reported sigma about 5 times tighter
  (0.14 to 0.03 m) while the number of misleading epochs falls.
* Not solved: Marunouchi keeps about 10 misleading epochs. These are short
  bursts of wrong fixes whose float was already wrong. The integers fit it
  perfectly, so no test inside one epoch can see them.

Caveats: the simulator and the detector use the same city model, so the map
arms show what a correct map buys, not the effect of missing or outdated
buildings, trees or vehicles. The simulated receiver has no diffraction, no
multipath on blocked-and-reflected mixtures and no carrier tracking loss in
the echo. None of this has been run on PPC or UrbanNav yet: the PPC routes
need the PLATEAU tiles they pass through, and `--max-fix-misfit` /
`--fixed-covariance` need checking on real drives before they can become
defaults.

Implementation: `apps/native/gnss_city_rtk_sim.cpp`,
`apps/native/gnss_city_nlos.cpp`, `src/algorithms/rtk_fix_consistency.cpp`
(`include/libgnss++/algorithms/rtk_fix_consistency.hpp`). Tests:
`tests/test_rtk_fix_consistency.cpp`, `tests/test_city_rtk_cli.py`.

A 48-second video of these results (3D rays, wrong fixes, covariance) is
drawn from the benchmark output, so every number on screen comes from
`summary.json`:

```bash
python3 scripts/run_city_rtk_integrity_benchmark.py --out-dir output/city_rtk_integrity
python3 scripts/promo/render_city_integrity.py --bench-dir output/city_rtk_integrity --lang ja  # or en
```
