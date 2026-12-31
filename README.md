# libgnss++

Modern C++20 GNSS toolkit: command-line tools, a browser GUI and a library.

Native `SPP`, `RTK`, `PPP`, `CLAS/MADOCA`, `RTCM`, `UBX`, and direct `QZSS L6`
handling without an external RTKLIB runtime.

![Ground Truth, libgnss++, and RTKLIB trajectories in one 3D scene, with a Ground Truth-anchored zenith inset showing satellite IDs and model-predicted LOS/NLOS](docs/odaiba_hero.gif)

Selected UrbanNav Odaiba showcase: Ground Truth, libgnss++, and RTKLIB demo5
in one scene. Median horizontal error on 172 common epochs: **0.38 m vs 7.41 m**
(libgnss++ default settings vs RTKLIB demo5, both with GPS, GLONASS, Galileo, QZSS
and BeiDou; a favorable selected segment, not a full-run benchmark: over the whole
drive demo5 fixes more epochs than the default settings, while `--preset urban`
fixes more than demo5 with fewer wrong fixes, see the Urban RTK row below).
Zenith inset: satellite IDs and LOS/NLOS predictions from PLATEAU buildings and bridges, not measured labels.
[Data, attribution, and rendering details](docs/odaiba_hero.md).

## What You Get

- Solvers: `gnss spp`, `gnss solve`, `gnss ppp`
- Inputs/tools: RINEX, RTCM, UBX, SBF, NMEA, BINEX, QZSS L6
- Products: `SP3`, `CLK`, `IONEX`, `DCB`
- Extras: benchmarks, web dashboard, Python bindings, Docker, ROS 2 playback
- Signal level: GPS/QZSS L1 C/A, Galileo E1 and BeiDou B1C I/Q simulator (static or moving receiver, with urban-canyon NLOS; the open-source GNSS-SDR positions with its samples alone) and software receiver, `gnss signal-sim` → `gnss signal-rx` → `gnss spp`, plus map-aided ranging `gnss spp --urban-canyon-map` / `--city-model` (PLATEAU 3D city model) ([guide](docs/signal_simulation.md)), spoofing checks (`gnss signal-sim --spoof-llh`, [guide](docs/spoofing.md)), jammers and a notch against them (`gnss signal-sim --jam`, `gnss signal-rx --notch`, [guide](docs/signal_simulation.md#jamming)) and a street-level visibility map `gnss city-visibility` ([guide](docs/city_visibility.md))
- Urban RTK integrity: 3D-map NLOS detection `gnss city-nlos`, false-fix detection `gnss solve --max-fix-misfit` and an honest FIX covariance `--fixed-covariance`, benchmarked on PLATEAU city drives simulated by `gnss city-rtk-sim` and on the six PPC runs (`--min-fix-satellites 5`: wrong FIX 3.89 to 1.43 %; with 3D-map NLOS exclusion on PLATEAU LOD2 walls corrected by C/N0 and a sustained-NIS hold check, correct FIX 76.2 %, wrong 0.55 %, misleading epochs 851 / 1040 to 5 / 140; also checking each FIX against a carrier-phase motion track, `--max-fixed-carrier-track 0.3`, 75.6 %, 0.05 %, 0 / 7) ([guide](docs/city_rtk_integrity.md))

[Choose a use case](docs/use_cases.md): [urban RTK + IMU continuity](docs/use_cases/urban_rtk_fgo.md),
[urban canyon RTK options](docs/use_cases/urban_canyon_rtk_options.md),
[real-time RTK with `gnss live`](docs/use_cases/realtime_rtk_gnss_live.md),
[RTKLIB migration](docs/use_cases/rtklib_migration.md),
[ROS2 receiver/bag replay](docs/use_cases/ros2.md),
[picking the usable positions of a driving log](scripts/report/README.md) for training data and maps, or [QZSS L6 / CLAS / MADOCA](docs/use_cases/qzss_l6.md).

![Feature overview](docs/libgnsspp_feature_overview.png)

## Try it

No install at all: the [browser GUI](https://rsasaki0109.github.io/gnssplusplus-library/app/)
runs `gnss convert`, `gnss solve`, `gnss fuse`, `gnss fgo`, `gnss spp` and
`gnss ppp` compiled to WebAssembly, RTKLIB-style (post-process, convert, plot,
observations), on your files or a bundled RTCM3 sample, without uploading
anything ([guide](docs/web_app.md)).

Five demos in the browser:
[a GPS signal simulator](https://rsasaki0109.github.io/gnssplusplus-library/app/simulator.html)
(draw a route through a city, download its I/Q samples, RINEX and true track, with jamming or spoofing;
[guide](docs/signal_simulation.md#in-the-browser)),
[street-level GNSS visibility map](https://rsasaki0109.github.io/gnssplusplus-library/app/sky.html)
(satellites in view past the buildings of Shibuya, Shinjuku, Marunouchi
and Umeda from PLATEAU, and of New York, London, Hong Kong and Singapore
from OpenStreetMap, hour by hour; [guide](docs/city_visibility.md)),
[GNSS radio propagation in the city](https://rsasaki0109.github.io/gnssplusplus-library/app/prop.html)
(every satellite's signal ray-traced through the buildings in 3D: direct,
reflected or blocked, and how far the reflections move your fix;
[guide](docs/city_propagation.md)),
[GPS spoofing attack and detection](https://rsasaki0109.github.io/gnssplusplus-library/app/spoof.html)
(fake signals move your fix to Tokyo Tower, away from where you are, or out of a street in New York or Hong Kong; [guide](docs/spoofing.md)) and
[a jamming and spoofing check of your own log](https://rsasaki0109.github.io/gnssplusplus-library/app/logcheck.html)
(from an Android phone or a receiver, read only in your browser; [guide](docs/spoofing.md#checking-your-own-log)).

![Browser GUI: the demo pipeline decodes 40 s of PPC Tokyo run1 RTCM3 to RINEX, runs RTK, and plots the track over GSI aerial photos coloured by error vs the reference, then the skyplot and the positioning modes](docs/web_app_demo.gif)

The fastest command-line run uses the published runtime image; no local build is
needed:

```bash
mkdir -p output
docker run --rm \
  -v "$PWD/output:/workspace/output" \
  ghcr.io/rsasaki0109/gnssplusplus-library:v0.7.0 \
  demo --output-dir /workspace/output/self-contained-demo
```

The command runs the tracked, project-authored synthetic PPP fixture entirely
offline after the image is available. It should report 8 processed and 8 valid
PPP solutions and write `demo_solution.pos`, `demo_solution.kml`, and
`demo_summary.json` under `output/self-contained-demo/`. This validates
CLI/build/artifact plumbing, not field accuracy, real-world satellite
geometry, or RTK fix performance. See the [full demo guide](docs/self_contained_demo.md)
for provenance and native-build instructions.

Prefer a native source checkout? Build the PPP executable and run the same
tracked demo:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target gnss_ppp --parallel 2
python3 apps/gnss.py demo
```

After the native demo, run `python3 apps/gnss.py next`. It validates the local
demo result and gives one copy-paste next command for SPP, RTK, PPP, ROS2,
QZSS, or C++ integration. The check is local; it does not transmit or store
usage data. After a standard SPP, RTK, or PPP output is created, the same
command validates that it contains solution epochs and advances to a KML
inspection step. Installed builds expose the command as `gnss next`.

## Roll, pitch and heading of a vehicle

`gnss fuse` combines RTK and an IMU into position and attitude, each with its
uncertainty (newer than release v0.7.0; build from source):

```bash
python3 apps/gnss.py fuse --data-dir <run-dir> --lever-arm x,y,z \
  --preset vehicle-attitude --out fused.pos --attitude-csv attitude.csv
python3 apps/gnss.py attitude-eval --attitude attitude.csv --reference-csv reference.csv
```

`<run-dir>` holds `rover.obs`, `base.obs`, `base.nav` and `imu.csv`; `--lever-arm`
is the way from the IMU to the antenna (forward, left, up, in metres).

![Model of a car in a tunnel without GNSS. With --preset vehicle-attitude the estimated position falls behind, 159 m after 41 s; with --preset vehicle-attitude-outage it is 4 m ahead after 47 s](docs/attitude_tunnel.gif)

PPC-Dataset (MIT, Taro Suzuki) `tokyo/run1` with GNSS taken out for 60 s; the tunnel is only drawn.
Orange is `--preset vehicle-attitude`, green `--preset vehicle-attitude-outage`. Distances in the picture are
horizontal, and it stops after 47 s; by then orange, out of view, is 264 m off and green 4.2 m. At the end of the
60 s, height included, they are 465 m and 8.6 m off. Picked because the effect is large.

| Preset | For | Evidence |
|---|---|---|
| `vehicle-attitude` | road vehicles | [Passed a holdout](docs/output_options_holdout_v2.md#result-pass) on 11 unused car drives at 1 Hz: heading P95 1.1 to 7.9° per drive, position median 1.4 to 6.4 m, P95 5.6 to 24 m (140 m through a tunnel) |
| `vehicle-attitude-outage` | the same, with tunnels | **Experimental**, development data only: after 399 simulated outages of 60 and 180 s, position P95 above 50 m on 8 instead of 85, but at least 25 % worse on 39 |

Not for boats, aircraft or robots that slide or turn in place. A drive that starts in reverse can keep a heading 180° off.
[Use and limits](docs/imu_fusion.md#one-preset-for-road-vehicles---preset-vehicle-attitude). For a drone with several antennas there is
`gnss multi-antenna`, checked on [simulated flights and one real recording](docs/multi_antenna_attitude.md) of a turntable, not in real flight.

### Have three or four receivers? Please try it

<a href="https://rsasaki0109.github.io/gnssplusplus-library/docs/multi_antenna_attitude/#between-towers"><img src="docs/city_flight.jpg" width="240" alt="Simulated: a drone with four antennas flies between towers at dusk; blue lines are signals that arrive straight, yellow ones are reflections, which put the computed attitude (pink frame) 64 degrees off. Opens the page with the film"></a>

The attitude from several antennas has never been tried on somebody's own receivers. With three or four that give raw carrier phase
(such as the u-blox ZED-F9P), a board and an open sky, half an hour and one command tell how large its error is, with no reference instrument:

- [One-page instructions](https://rsasaki0109.github.io/gnssplusplus-library/docs/antenna_field_test/)
- [Film of a simulated flight between towers](https://rsasaki0109.github.io/gnssplusplus-library/docs/multi_antenna_attitude/#between-towers) (the picture above)

## Use the C++20 library

The install exports a standard CMake package and the `libgnsspp::gnss_lib`
target for downstream C++20 applications:

```cmake
cmake_minimum_required(VERSION 3.14)
project(my_gnss_app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(libgnsspp CONFIG REQUIRED)
add_executable(my_gnss_app main.cpp)
target_link_libraries(my_gnss_app PRIVATE libgnsspp::gnss_lib)
```

Build the complete exported library set before installing it:
`cmake --build build --parallel 2`, followed by
`cmake --install build --prefix <prefix>`. Configure the consumer with
`-DCMAKE_PREFIX_PATH=<prefix>`. Start with the
[simple SPP example](examples/simple_spp.cpp), the
[RTK positioning example](examples/rtk_positioning.cpp), the
[public API header](include/libgnss++/gnss.hpp), and the
[interface notes](docs/interfaces.md).

See the [v0.7.0 release highlights](docs/releases/v0.7.0.md) and
[maintainer release runbook](docs/release_runbook.md) for distribution details.

## Results And Validation Status

| Area | Public comparison | Evidence / status |
|---|---|---|
| RTK | PPC Tokyo/Nagoya vs RTKLIB `demo5` b34k | +56.9 pp fix rate, +44.9 pp official score, -11.33 m P95 H delta (six-run average; demo5 publishes mostly FLOAT/SINGLE on more epochs, so Positioning is -9.7 pp) |
| GNSS/IMU FGO | PPC Tokyo vs `tightly-coupled-gnss-imu-fgo` (its earlier published values) | Higher fix rate on all 3 runs (avg +10.7 pp); <50 cm fraction higher on 2 of 3 runs (avg +7.9 pp, run1 -1.8 pp); fixed-only RMS wins 2 of 3 runs. The reference's current README (2026-12-07) reports far higher numbers; see the section below |
| CLAS PPP | Six PPC Tokyo/Nagoya runs vs MRTKLIB CLAS | 27.232% aggregate FIX, 0.361 m FIX RMS2D, and zero FIX epochs above 3 m across 58,259 scored epochs; every run passes the MRTKLIB v0.4.2 FIX-rate and FIX-RMS2D hard gates |
| Urban RTK | UrbanNav Tokyo Odaiba vs RTKLIB `demo5` b34k, both multi-GNSS | `--preset urban` 7467 vs 5839 fixes with fewer wrong fixes (9/0/0 vs 19/4/4 beyond 0.5/2/3 m) and lower Hmed/Hp95/Vp95 (0.046/4.86/10.77 vs 0.190/7.86/15.72 m); default profile 1298 fixes with lower Hp95/Vp95 (4.78/11.54 m); both solvers use the surveyed base position |
| SPP | PPC SPP adaptive robust + policy gate (Tokyo run1, Nagoya run1-3) | No P95 H regression with <=1 pp positioning drop on the 4 checked runs |
| Smartphone GNSS/IMU | GSDC 2023-2024 official submission | **Private 0.714 m / Public 0.732 m** (late, no Kaggle feedback), ahead of the 0.883 m final-leaderboard first place and of the 0.782 / 0.796 m taroz post-deadline code |

Reproduce: `python3 apps/gnss.py reproduce list` shows one command per row; see [docs/reproduce.md](docs/reproduce.md) for datasets, tool pins, and the latest local results.

### Smartphone GNSS/IMU

Google Smartphone Decimeter Challenge 2023-2024, score = mean over drives of
(P50 + P95) / 2 horizontal error:

| Submission | Private | Public |
|---|---:|---:|
| **libgnss++ 57742915** (late, not ranked) | **0.714 m** | **0.732 m** |
| taroz/gsdc2023 released code (after the deadline) | 0.782 m | 0.796 m |
| Final private leaderboard, first place | 0.883 m | – |

This is the best libgnss++ score, and it is not tuned on the test set: no
Kaggle score chose any setting in it.

- **Inputs:** raw GNSS/IMU, broadcast navigation and base observations, plus
  train ground truth for the height and road maps. No test truth.
- **Solver:** the native GNSS/IMU factor graph (`gnss_fgo_imu_no_base`).
- **Road prior:** on 32 drives a cross-track road prior from a road map built
  from train ground truth (`--native-road-map`).
- **Per-drive variant:** on 22 of the 40 drives a rule fixed on train picks a
  native variant. It uses the height-map spread, the phone model and the
  pseudorange residual.

Two facts about how it was reached: the variant types were chosen after
earlier per-drive Kaggle probes, and 57742915 is the sixth submission made
that way (from 0.792 m). To rebuild it bit for bit, see `gsdc-official` in
[docs/reproduce.md](docs/reproduce.md). Scores and the experiment log are in
the
[score record](docs/use_cases/records/gsdc2023_official_readback_20261024.json)
and the [log](docs/gsdc2023_native_taroz_goal.md).

Base-surveyed correction on the GSDC dev routes (Pixel5, `(P50+P95)/2` m):

| route | H | U | A | LAX-T |
|---|---:|---:|---:|---:|
| base-surveyed | **0.576** | **0.740** | **0.303** | **0.716** |

![GSDC base-surveyed dev routes on OpenStreetMap](docs/gsdc_base_surveyed_osm.png)

Raw GNSS + IMU + broadcast nav only. Dev routes, not a Kaggle leaderboard
score. Reproduce with `gnss reproduce gsdc-dev-routes` (about 23 min); details
in the [record](docs/use_cases/records/smartphone_base_surveyed_route_results_v1.md).

### PPC 2024 goal matrix vs Kaiyodai and gici-open

The audited KF/FGO selected profile clears the distance-weighted PPC public
target at **78.8455%** (published target: **78.7%**). It also exceeds the
Tokyo 1 public FIX rate (**80.861%** vs **80.8%**). A separate FIX-target
profile clears Nagoya 1 by the narrow measured margin **85.100974%** vs
**85.1%**, with 0.913% Wrong FIX/FIX and 1.460 m P95 horizontal error. The
public FIX targets come from the [Kaiyodai RTK paper](https://www.denshi.e.kaiyodai.ac.jp/wp-content/uploads/pdf/content/2024okada,sasaki,ando.pdf),
and the PPC score target from the [Turing tight-coupling slides](https://www.denshi.e.kaiyodai.ac.jp/wp-content/uploads/2025/01/Turing-Inc.-Tight-coupling-Factor-Graph-%E4%BA%95%E4%B8%8A%E6%A7%98-%E5%9C%A7%E7%B8%AE.pdf).

| Run | libgnss++ FIX | gici-open FIX | Wrong FIX/FIX | libgnss++ correct FIX/ref | gici-open correct FIX/ref | 50 cm/ref | libgnss++ official | gici-open official | P95 H |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Tokyo 1 | **80.861%** | 46.472% | 2.855% | **71.467%** | 43.528% | 80.286% | 79.458% | **80.263%** | 2.082 m |
| Tokyo 2 | **82.340%** | 76.938% | 0.463% | **79.827%** | 74.462% | 88.395% | 88.696% | **90.652%** | 1.604 m |
| Tokyo 3 | **78.461%** | 73.347% | 1.366% | **75.962%** | 71.923% | 86.295% | **85.969%** | 83.787% | 1.671 m |
| Nagoya 1 | **83.659%** | 67.812% | 0.547% | **78.460%** | 60.005% | 85.845% | 65.201% | **70.851%** | 1.332 m |
| Nagoya 2 | **55.553%** | 39.988% | 0.541% | **48.587%** | 35.330% | 60.787% | **55.529%** | 39.847% | 18.144 m |
| Nagoya 3 | **44.761%** | 21.399% | 3.007% | **43.415%** | 18.285% | 61.354% | **72.336%** | 33.495% | 1.908 m |
| **Macro mean** | **70.939%** | 54.326% | **1.463%** | **66.287%** | 50.589% | 77.160% | **74.532%** | 66.483% | 4.457 m |

![PPC libgnss++ and gici-open comparison](docs/ppc_libgnss_gici_comparison.png)

![PPC public targets](docs/ppc_public_targets.png)

The audited runtime profile uses candidate telemetry only; reference truth is
used after output generation for scoring. It reaches an official score of
**78.845491%** while reducing aggregate wrong FIX from 869 to **574**, errors
above 5 m from 96 to **42**, and errors above 10 m from 59 to **5**.

![PPC selected XY trajectories by FIX status](docs/ppc_kf_fgo_fix_status_xy.png)

`gici-open` was reproduced from commit
`e7666110a88d22e08aad24345a253564af9b8024` on its `forppc2024` branch and
evaluated with the same six references and metric code. The libgnss++ FIX macro
is **+16.613 pp** higher and Wrong FIX/FIX is **1.025 pp** lower. These are
in-sample benchmark results, not a held-out generalization claim.

See the [goal audit](docs/ppc_goal_completion_audit.md),
[FIX integrity audit](docs/ppc_fix_integrity_audit.md),
[kinematic integrity LOO report](docs/ppc_kinematic_integrity_loo.md), and
[external residual-integrity holdout](docs/ppc_residual_integrity_external_audit.md).
The [Nagoya 3 root-cause analysis](docs/ppc_nagoya3_wrong_fix_root_cause.md)
documents the catastrophic float-KF wrong basin. See the
[reproduction commands](docs/ppc_reproduction.md) for the gate design,
external replay, event ledger, machine-readable metrics, and licensing details.
`gnss reproduce ppc-goal` rescores this section (about 1 min) from 26
SHA-256-pinned tier inputs that are not published; see
[reproduce](docs/reproduce.md#ppc-goal-frozen-inputs). This is a score-only
reproduction: the upstream solver tiers behind those inputs were produced with
unrecorded commands and earlier solver revisions, so they cannot be
regenerated from scratch.

### GNSS/IMU Tightly-Coupled FGO vs tightly-coupled-gnss-imu-fgo

PPC Tokyo replays (rover/base/IMU) versus
[inuex35/tightly-coupled-gnss-imu-fgo](https://github.com/inuex35/tightly-coupled-gnss-imu-fgo)
at `310f448`. All rows are scored the same way: 3D error against
`reference.csv` over every reference epoch, with missing epochs counted as
failures.

| Pipeline | Tokyo run1 <50cm | run2 | run3 | Runtime (run1) |
|---|---:|---:|---:|---:|
| upstream sequential (local run) | 91.1% | 95.4% | 98.1% | ~1.5 h |
| upstream batch (local CPU run) | 93.7% | 92.3% | 92.2% | 46 min |
| upstream batch (published, `gtsam.cuda`) | 97.4% | 97.8% | **99.5%** | - |
| libgnss++ `gnss_fgo_parity` preset | 46.1% | 83.0% | 72.7% | **106 s** |
| libgnss++ `gnss_fgo_tc` (C++ port of the sequential pipeline) | 91.1% | 95.4% | 98.1% | ~16 min |
| libgnss++ `gnss_fgo_tc --hybrid --zupt` | 95.6% | 97.2% | 99.3% | sequential + batch |

`gnss_fgo_tc` ports upstream's sequential fixed-lag smoother and its batch
smoother (`--batch`). Each matches upstream run locally on the same data,
and runs faster: the sequential port about 6x, the batch port 7-16x on CPU.
`--hybrid` (not upstream) seeds the batch with the sequential run's fixed
integers, and `--zupt` adds zero-velocity factors at stops detected from the
sequential speed. That is the recommended setting. It is ahead of both
upstream pipelines run on CPU, but short of the published `gtsam.cuda`
batch on all three runs. The other options tried
(source-epoch screen, PLATEAU NLOS down-weighting, road-surface height
prior) stay off. The remaining run1 error sits in one stop with corrupted
carrier phase. On PPC Nagoya, which was not used for tuning, it gives
<50 cm 98.6 / 66.9 / 94.6% against 91.6 / 66.0 / 97.1% for the sequential
pass (preset: 51.3 / 52.8 / 26.0%). It has the lower RMS on every run but
is worse on run3; see [the port notes](docs/fgo_tc_port.md).

The earlier preset (`gnss_fgo_parity`: fixed-lag backend with
multi-frequency DD RTK, partial LAMBDA, fix-and-hold, CMC screening,
CP-hold recovery, DDPR-anchored resets, FDE, varerr, surplus-satellite
validation) is the fastest but trails on every run. Its comparison as
originally published, scored by the `fgo-tokyo` reproduce lane (horizontal
error, 0.11 s matching), and with the reference columns the reference
published at the time:

| Run | libgnss++ <50cm | Reference <50cm | libgnss++ fix | Reference fix | libgnss++ fixed RMS | Reference fixed RMS |
|---|---:|---:|---:|---:|---:|---:|
| Tokyo run1 | 54.9% | **56.7%** | **53.8%** | 49.5% | 1.180 m | **0.815 m** |
| Tokyo run2 | **85.7%** | 69.9% | **78.6%** | 60.8% | **0.109 m** | 0.277 m |
| Tokyo run3 | **77.5%** | 67.9% | **69.3%** | 59.4% | **0.125 m** | 0.211 m |

> These values were measured on develop `46c9af27` (Windows). A Linux
> GTSAM 4.3.0 run of the same lane on a later tree gives <50 cm
> 61.7 / 85.9 / 76.2%, fix 55.3 / 79.1 / 68.4% and fixed RMS
> 1.412 / 0.101 / 0.275 m, so `reproduce fgo-tokyo --check` currently
> reports drift. The reference's own numbers are far higher at `310f448`
> (see the table above).

![Tokyo run1 GNSS/IMU FGO](docs/gnss_imu_fgo_tokyo_run1.png)
![Tokyo run2 GNSS/IMU FGO](docs/gnss_imu_fgo_tokyo_run2.png)
![Tokyo run3 GNSS/IMU FGO](docs/gnss_imu_fgo_tokyo_run3.png)

The figures are rendered by
[`scripts/plot_fgo_parity_runs.py`](scripts/plot_fgo_parity_runs.py) from the
per-run `gnss_fgo_parity --dump-csv` outputs.

With the geometry-free reset, libgnss++ exceeds the reference on raw FIX rate
(all runs) and on <50 cm / fixed RMS (two of three), and improves the PPC
official score:

| Run | Correct FIX, baseline -> GF reset | Wrong FIX, baseline -> GF reset | Official score, baseline -> GF reset | GF guard demotions |
|---|---:|---:|---:|---:|
| Tokyo run1 | 25.656% -> **33.322%** | 23.765% -> **21.221%** | 30.823% -> **39.375%** | 14 |
| Tokyo run2 | 60.304% -> **74.599%** | 12.573% -> **1.386%** | 65.264% -> **81.615%** | 0 |
| Tokyo run3 | 59.712% -> **65.099%** | 7.726% -> **1.818%** | 65.446% -> **71.207%** | 17 |
| Aggregate | 49.440% -> **57.409%** | 13.649% -> **7.650%** | 54.837% -> **63.692%** | 31 |

Wrong FIX/FIX falls 21.634% -> 11.759%; matched distance is unchanged (99.682%);
fixed-only RMS/P95 and vertical P95 improve on all runs. Reproduce both tables
with `gnss reproduce fgo-tokyo` ("baseline" is the preset below without
`--gf-slip-reset`; about 35 min for all six replays on a Windows MSVC build).

Every new behavior is opt-in; non-GTSAM builds are unchanged. Reproduce with
`gnss_fgo_parity` (GTSAM build) and this preset:

```
--imu <run>/imu.csv --fixed-lag 5 --multi-freq --partial-ar --hold \
--elev-mask 25 --snr-mask 30 --cmc --cmc-level 0.75 --cp-hold \
--exc-recovery --ddpr-anchor --fde --varerr --fix-demote \
--fix-demote-res 25 --fix-demote-posthold 5 \
--fix-demote-surplus-crosscheck --fix-demote-surplus-anchor-reprieve \
--fix-demote-spp-model-reprieve --surplus-validation \
--surplus-validation-min-n 3 \
--surplus-validation-aperture-lt1 0.15 --surplus-validation-aperture-1to2 0.3 \
--surplus-validation-aperture-gt2 0.45 --anchor-gated-unfix-reset \
--imu-ratio-relaxed 1.5 --gf-slip-reset
```

A default-off Doppler-only DR witness failed the run1 zero-wrong gate (112
correct / 112 wrong), so it stays monitor-only. See the
[external Doppler-DR witness audit](docs/fgo_external_doppler_dr_witness_audit.md).

`--dump-csv` writes the ambiguity-candidate funnel (`amb_*`), the last LAMBDA
candidate (`lambda_candidate_*`), and a satellite trace
(`<path>.ar_candidates.csv`); its `disposition` codes (0-10) label each row's
funnel exit. The same dump adds default-off, monitor-only diagnostics --
receiver-clock-free temporal carrier, causal DD-PR Doppler/IMU and pair-bias,
geometry-free slip (`--gf-slip-reset` restarts both bands and guards
low-redundancy FIX), integer consensus, counterfactual partial-AR
(`--ratio-impact-monitor`), disjoint-partition AR, fresh-SPP (`spp_seed_fresh`),
and FFRT covariance -- each documented under `docs/`.

#### Surplus-satellite rescue integrity

Ratio-rejected candidates can be rescued by an independent surplus-satellite
test (excluded DD carrier rows re-differenced against an alternate reference,
PDOP-scaled nearest-integer aperture, GQEBR->GQ fallback; requires >=10 sats,
DD-code RMS <=5 m, carrier RMS <=0.05 m). The fixed-lag-5 preset replayed over
all three Tokyo runs ("Correct"/"wrong" = FIXED 3D error < / >= 0.5 m). This
table is a historical record from an earlier preset and solver revision and is
not regenerated by `gnss reproduce`:

| Run | Correct FIX | Wrong FIX | Fixed horizontal RMS | All epochs 3D <50 cm |
|---|---:|---:|---:|---:|
| Tokyo run1 | 4759 -> **4955** | 1088 -> **978** | 0.6866 -> **0.6616 m** | 5722 -> **5932** |
| Tokyo run2 | 6336 -> **6339** | **314 -> 314** | 0.21668 -> **0.21663 m** | **7130 -> 7130** |
| Tokyo run3 | 9961 -> **9963** | **1002 -> 1002** | 0.25744 -> **0.25742 m** | **10407 -> 10407** |

Three opt-in, fail-closed guards add only correct fixes:
`--fix-demote-surplus-anchor-reprieve` (surplus + >=12 sats + DD-code anchor
within 8 m), `--anchor-gated-unfix-reset` (reacquisition only after a
current-epoch anchor agrees with the IMU prediction and differs from the
antenna by >=1 m), and `--fix-demote-spp-model-reprieve` (fresh candidate,
<=2 cm IMU separation, <=8 m SPP separation). Full replays added correct fixes
with zero wrong; correct-FIX distance reached ~58.28% (+1.2 pp).
`--surplus-validation-veto` is false-alarm dominated - leave it off;
`--problem-cache` speeds repeated validation. The tables above use the
fixed-lag-5 preset shown earlier (`--fix-demote-res 25`). Separately, a
counterfactual audit of a different fixed-lag-1 `--fixed-lag-qr`
configuration used `--fix-demote-res 40` (tokyo fix 67.23/77.71/75.14%, fixed
RMS 0.797/0.742/1.054 m); that setting is not part of the preset or tables
here.

### Moving CLAS PPP vs MRTKLIB

The current moving-data gate replays all six public PPC Tokyo/Nagoya runs at
5 Hz from QZSS L6 corrections with kinematic dynamics enabled. Scoring matches
solutions to the PPC reference, discards the first 60 matched epochs per run,
and defines TTFF as the first run of at least 30 consecutive FIX epochs.

MRTKLIB columns are the published v0.4.2 results from the
[CLAS benchmark article](https://zenn.dev/hatognss/articles/7a54dd82606faf).
The native results below use the bounded held-DD continuation policy: the
ordinary direct state-DD floor remains six rows, while a valid uninterrupted
hold may publish at four rows for at most five consecutive reduced-row epochs.
Each run has 100% interval coverage and at least 99.94% epoch coverage.

| Run | libgnss++ FIX | MRTKLIB FIX | FIX RMS2D* | MRTKLIB RMS2D† | All RMS2D* | FLOAT RMS2D* | SINGLE RMS2D* | max FIX* | >3 m FIX* |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Tokyo 1 | **11.916%** | 4.900% | **0.345 m** | 0.747 m | 41.674 m | 16.725 m | 80.772 m | 1.961 m | 0 |
| Tokyo 2 | **25.358%** | 21.700% | **0.333 m** | 0.514 m | 22.587 m | 12.182 m | 42.532 m | 1.333 m | 0 |
| Tokyo 3 | **38.765%** | 7.400% | **0.193 m** | 0.801 m | 35.471 m | 19.996 m | 89.603 m | 2.986 m | 0 |
| Nagoya 1 | **44.854%** | 17.000% | **0.447 m** | 1.105 m | 57.770 m | 4.706 m | 123.770 m | 1.043 m | 0 |
| Nagoya 2 | **24.941%** | 23.400% | **0.547 m** | 1.119 m | 27.959 m | 17.031 m | 43.082 m | 0.767 m | 0 |
| Nagoya 3 | **10.041%** | 6.300% | **0.304 m** | 0.318 m | 15.775 m | 15.784 m | 17.691 m | 0.580 m | 0 |
| **Six-run aggregate** | **27.232%** | — | **0.361 m** | — | **36.637 m** | **16.278 m** | **70.927 m** | **2.986 m** | **0** |

\* libgnss++ precision uses the raw PPC reference point (already
antenna-positioned; no lever-arm transform is applied — an earlier revision
of this table double-applied a vehicle→antenna lever arm on top of an
already-antenna-positioned reference, inflating FIX RMS2D by ~0.3–0.9 m and
incidentally masking the Nagoya 2 tail below the 3 m line). † The published
MRTKLIB precision uses the same raw PPC reference, so the FIX RMS2D and p68
columns are directly comparable, not merely contextual — libgnss++ FIX
RMS2D is now lower than MRTKLIB's on all six runs (bolded above).

![PPC six-run moving CLAS metric comparison](docs/ppc_clas_full_comparison.png)

Across 58,259 scored epochs, native CLAS produced 15,865 FIX epochs. Every run
meets or exceeds the published MRTKLIB v0.4.2 FIX rate, beats its FIX RMS2D,
and has zero FIX epochs above 3 m. The six-run all-solution RMS2D is 36.637 m;
FLOAT and SINGLE RMS2D are 16.278 m and 70.927 m respectively. p68 is a soft
miss on Tokyo 2, Tokyo 3, Nagoya 1, and Nagoya 2; TTFF is a soft miss only on
Nagoya 3.

The SPP seed applies claslib's pseudorange large-residual exclusion (20 m,
more than 7 rows), as MRTKLIB v0.7.4 does for its CLAS seed. Against the previous
release this adds 1,297 FIX epochs and loses 65, and FIX epochs within 0.3 m
rise from 9,186 to 10,055; see the
[seed note](docs/ppc_clas_seed_residual_exclusion.md). Set
`GNSS_PPP_CLAS_SEED_RESIDUAL_EXCLUSION_M=0` for the previous seed.

Opt-in `GNSS_PPP_CLAS_GALILEO=1` adds Galileo E1/E5a rows (CLAS Galileo
biases are matched on the same frequency band). Over the six runs FIX rises
to 35.87% and FIX within 0.3 m from 17.26% to 24.53% of epochs, but 76 FIX
epochs land above 3 m, so the default stays GPS+QZSS; see the
[Galileo note](docs/ppc_clas_galileo_opt_in.md). Adding
`GNSS_PPP_CLAS_FIRST_FIX_AR_ALPHA=1` makes a fix that starts a FIX segment
pass MRTKLIB's 1% F-test instead of 10%. This removes every FIX above 3 m
and raises FIX within 0.3 m from 17.26% to 19.28% of epochs, at a six-run
FIX rate of 25.70%.
tokyo/run2 drops below its MRTKLIB v0.4.2 target, so this stays opt-in too.

An opt-in code-consistency profile adds Galileo and uses the code residuals at
the float position to decide when the SPP seed is the outlier (NLOS) rather
than the float. Against MRTKLIB v0.7.19 on the same six runs and the same
scoring (Nagoya datum-aligned), it wins on every run on each of these:

- FIX rate: 47.12% against 41.16% over the six runs;
- FIX within 0.3 m: 42.57% of epochs against 34.31%;
- FIX RMS2D and FIX p68: lower.

It also has 68 FIX epochs above 3 m against 870. It has more wrong fixes
than the default, which has none, so it stays opt-in. See the
[profile note](docs/ppc_clas_code_consistency_profile.md).

The production defaults are held floor 4 and maximum reduced-publication
streak 5. Set `GNSS_PPP_CLAS_AR_HELD_MIN_DD_ROWS=6` and
`GNSS_PPP_CLAS_AR_HELD_MAX_PUBLICATION_STREAK=1` to reproduce the previous
one-epoch/six-row behavior explicitly.

MRTKLIB's own benchmark (`docs/reference/benchmark.md` in MRTKLIB) now records
v0.7.7 on the same six runs. It fixes more epochs than libgnss++ (for example
Tokyo 2 48.3%, with 80.5% of its FIX within 30 cm) and carries a heavier
misfix tail (Tokyo 2 FIX p95 7.8 m). Its v0.4.2 Tokyo 3, Nagoya 1 and Nagoya 3
values used only the first hourly L6 file (MRTKLIB #316). The comparison is in
the seed note.

| Complete trajectories | Horizontal error and FIX epochs |
|---|---|
| ![PPC six-run CLAS trajectories](docs/ppc_clas_full_trajectories.png) | ![PPC six-run CLAS errors](docs/ppc_clas_full_errors.png) |

See the [complete table](docs/ppc_clas_full_table.md),
[machine-readable metrics](docs/ppc_clas_full_metrics.json), and
[PPC CLAS validation note](docs/ppc_clas_validation.md) for definitions and
reproduction details.

## Quick Start

Choose the entrypoint that matches your job:

- [Robotics quick start](docs/robotics_quickstart.md): RTK replay, local web
  inspection, ROS2 receiver launch, and rosbag capture.
- [Research quick start](docs/research_quickstart.md): repeatable sign-off
  runs, profile comparisons, Python inspection, and artifact layout.
- [Self-contained offline demo](docs/self_contained_demo.md): one tracked
  fixture, one command, and `.pos`/KML/JSON artifacts without a download.
- [Position, velocity and attitude evaluation](docs/online_pva.md): received-event
  public-log replay, scene scoring and an included hardware-free scoring demo.
  The online PVA pipeline is experimental; its default attitude is not reliable
  (see the status section there).
- [Dataset gallery](docs/dataset_gallery.md): current public dataset lanes and
  the adapter contract for adding more.

For repository orientation, see [application structure](apps/README.md),
[script layout](scripts/README.md), and [standalone tools](tools/README.md).

Build:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
python3 apps/gnss.py doctor
python3 apps/gnss.py demo
python3 apps/gnss.py ros2-doctor --device /dev/ttyUSB0
python3 apps/gnss.py ros2-bag-doctor --bag /path/to/rosbag --summary-json output/ros2_bag_doctor_summary.json
python3 apps/gnss.py field-report --out output/field_report.md
python3 apps/gnss.py robotics-smoke --profile realtime
```

`ros2-bag-doctor` reads sqlite ROS2 bags for message-level rates/gaps. For MCAP
bags it uses the optional Python `mcap` package when available, and otherwise
falls back to MCAP `metadata.yaml` for topic presence, counts, and duration.
`gnss web` auto-discovers `output/field_report*.json` and shows the report
links, Markdown preview, setup/ROS2/bag/smoke status, and next debug commands.

Run a solution:

```bash
python3 apps/gnss.py spp \
  --obs data/rover_static.obs \
  --nav data/navigation_static.nav \
  --out output/spp_solution.pos
```

RTK example:

```bash
python3 apps/gnss.py solve \
  --rover data/rover_kinematic.obs \
  --base data/base_kinematic.obs \
  --nav data/navigation_kinematic.nav \
  --mode kinematic \
  --out output/rtk_solution.pos
```

Run the web UI:

```bash
python3 apps/gnss.py web --port 8085
```

Then open `http://127.0.0.1:8085`.

List commands:

```bash
python3 apps/gnss.py commands
python3 apps/gnss.py commands --json
python3 apps/gnss.py commands --query ppp --limit 10
```

## Docker

```bash
docker build -t libgnsspp:latest .
docker run --rm -it -p 8085:8085 -v "$PWD:/workspace" \
  libgnsspp:latest web --host 0.0.0.0 --port 8085 --root /workspace
```

## Benchmarks

- [Benchmarks](docs/benchmarks.md)
- [Validation](docs/validation.md)
- [PPC reproduction commands](docs/ppc_reproduction.md)
- [SPP accuracy notes](docs/references/spp-accuracy-improvement.md)

## Docs

- [Project site](https://rsasaki0109.github.io/gnssplusplus-library/) (demos) and [documentation](https://rsasaki0109.github.io/gnssplusplus-library/docs/)
- [Browser GUI](https://rsasaki0109.github.io/gnssplusplus-library/app/) ([guide](docs/web_app.md))
- [Documentation index](docs/index.md)
- [Quick start](docs/quickstart.md)
- [Robotics quick start](docs/robotics_quickstart.md)
- [Research quick start](docs/research_quickstart.md)
- [Dataset gallery](docs/dataset_gallery.md)
- [Interfaces](docs/interfaces.md)
- [Architecture](docs/architecture.md)
- [GPS L1 C/A signal simulator and software receiver](docs/signal_simulation.md)
- [Attitude from several antennas on a drone](docs/multi_antenna_attitude.md)
- [Reference analyses](docs/references/index.md)
- [Community onboarding](docs/community.md)
- [Contributing](CONTRIBUTING.md)

## Install

With pip (Linux x86_64/aarch64 wheels for CPython 3.10 to 3.14 from the
first PyPI release on; other platforms compile from the sdist with a C++20
compiler):

```bash
pip install gnsspp
gnss --help
gnss demo --output-dir output/self-contained-demo
```

The current development tree installs the same way with
`pip install "git+https://github.com/rsasaki0109/gnssplusplus-library.git"`.

This installs the `gnss` command suite and the `libgnsspp` Python module
(`import libgnsspp`). From a checkout, `pip install .` does the same. Eigen is
used from the system when found, otherwise its headers are downloaded during
the build. See [docs/python_package.md](docs/python_package.md).

From a CMake build:

```bash
cmake --install build --prefix /opt/libgnsspp
/opt/libgnsspp/bin/gnss --help
```

## Tests

```bash
ctest --test-dir build --output-on-failure
```

## License

MIT License. See [LICENSE](LICENSE). The Galileo E1 codes in
`third_party/galileo-e1-codes/` are under the European Union's own terms, not MIT.
Permissive third-party attributions and
the separate GPL-only competitor-benchmark boundary are documented in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
