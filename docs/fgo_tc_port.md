# Sequential IMU/GNSS TC pipeline (`gnss_fgo_tc`)

`libgnss::fgo_tc` is a C++ port of the sequential fixed-lag pipeline of
[inuex35/tightly-coupled-gnss-imu-fgo](https://github.com/inuex35/tightly-coupled-gnss-imu-fgo)
at commit `310f448` (`gnss_fgo.runner.ImuGnssTc` with its factors, slip
detectors and ambiguity resolver), together with the
[inuex35/cssrlib](https://github.com/inuex35/cssrlib) front end it uses
(`6f7a56c`). Function names follow upstream so both can be read side by side.

| Source | Upstream counterpart |
|---|---|
| `src/algorithms/fgo_tc_frontend.cpp` | cssrlib `rinex.rnxdec`, `auto_detect_signals`, `sync_obs_hold`, `ephemeris.satposs`, `pntpos.qcedit`, DD setup in `gnss_fgo.runner` |
| `src/algorithms/fgo_tc_ambiguity.cpp` | cssrlib `mlambda`, `gnss_fgo.ar.AmbiguityResolver` (FFRT ratio, partial AR) |
| `src/algorithms/fgo_tc.cpp` | `gnss_fgo.runner` / `factors` / `slip` (fixed-lag ISAM2 smoother, slip and post-fit integer-jump resets, `fixed_state`, fix-and-hold) |
| `src/algorithms/fgo_tc_factors.hpp` | `src/gnss_fgo/cpp` factors (SD Doppler with lever arm, GLONASS IFB DD) and GTSAM develop `NhcFactor` |

The front end and LAMBDA build without GTSAM; the runner and the
`gnss_fgo_tc` CLI need the GTSAM 4.3 backend (see `AGENTS.md`).

## Usage

```
gnss_fgo_tc <rover.obs> <base.obs> <nav> <imu.csv> [reference.csv]
            [--lever x,y,z] [--max-epochs N] [--base-maxage S]
            [--armode 0|1|2] [--elmin DEG] [--cnr-min DBHZ]
            [--out epochs.csv] [--quiet]
```

Defaults are upstream's (lever arm 0.31, 0, 0.55 m; elevation mask 15 deg;
C/N0 25 dB-Hz, 15 for GPS P(Y); AR mask 20 deg; 1 s lag). With a PPC
`reference.csv` it prints upstream's per-epoch `Ep` lines and the same
summary block. `--out` writes one CSV row per epoch.

### Streaming input (`--rtcm`)

```
gnss_fgo_tc tcp://rover:2101 ntrip://user:pass@caster:2101/BASE rtcm - \
            --rtcm [--gps-week W] [--warmup-epochs N] --out epochs.csv < imu.csv
```

With `--rtcm` the rover and base are RTCM 3 sources (a file, `tcp://`,
`serial://` or `ntrip://`, as `libgnss::io::RTCMReader` opens them) and the
sequential pass solves each epoch as it arrives. `--batch` and `--hybrid`
need the whole run and are refused.

- `<nav>` is a RINEX navigation file, or `rtcm` for the ephemerides in the
  streams (added to the solver as they are received).
- The IMU CSV is read only up to the first sample past each epoch, so a pipe
  works; `-` reads standard input.
- MSM epochs carry only the TOW. `--gps-week` dates them; without it the week
  comes from the first GPS ephemeris in the base stream (a rover stream
  without ephemerides uses the base's week).
- The observation types are taken from the first `--warmup-epochs` epochs of
  each stream (default 10); signals that appear only later are ignored.
- `--out`, `--dump-fixed` and the log lines are flushed after every epoch.

`RtcmObsReader` presents the stream exactly as `RinexObsReader` reads the
`gnss_convert` RINEX of it: the same tracking codes, column order, F14.3
value rounding, LLI bits, epoch-time arithmetic and F14.4 station position.
On the 40 s Tokyo excerpt in `tests/fixtures/realtime_stress`, `--rtcm` with
the same navigation file writes a byte-identical `--out` CSV to the RINEX
input; with the stream ephemerides the summary is the same and positions
differ by about 1e-9 m (RINEX navigation rounding).

#### Live operation and latency

- **Base pairing.** cssrlib's `sync_obs_hold` pairs each rover epoch with
  the *nearest* base epoch, which can be the next one. A live run would
  then wait for that base epoch before every rover epoch: with a 1 Hz base
  and a 5 Hz rover, 0.2-0.8 s on top of the update for four epochs in
  five. `--base-sync causal` takes the latest base epoch at or before the
  rover epoch instead. It waits only for a base epoch that is due by then
  (the base interval is learnt from the stream), and at most `--base-wait`
  seconds (default 0.3); after that the older base epoch is used, within
  `--base-maxage`. Causal pairing is the default when the base is a
  `tcp://`, `ntrip://` or serial stream. Files keep nearest pairing, so
  `--rtcm` files still match the RINEX input.

  Causal pairing uses base epochs up to 0.8 s older than the rover epoch,
  with no extrapolation. On PPC with the same RINEX files, <50 cm and the
  fix rate change as follows (restarts stay at 0):

  | Run | Nearest <50 cm / RMS / fix | Causal <50 cm / RMS / fix |
  |---|---|---|
  | Tokyo run1 | 91.1% / 0.409 m / 79.9% | 90.8% / 0.429 m / 80.5% |
  | Tokyo run2 | 95.4% / 0.658 m / 87.1% | 94.7% / 0.651 m / 87.1% |
  | Tokyo run3 | 98.1% / 0.367 m / 91.2% | 98.0% / 0.382 m / 91.2% |
  | Nagoya run1 | 91.6% / 0.574 m / 82.6% | 91.7% / 0.549 m / 82.7% |
  | Nagoya run2 | 66.0% / 1.028 m / 72.1% | 65.9% / 1.035 m / 72.1% |
  | Nagoya run3 | 97.1% / 0.258 m / 73.5% | 97.0% / 0.257 m / 73.3% |

  The <50 cm rate changes by -0.7 to +0.1 points. In exchange, no rover epoch
  waits for the next base epoch. The difference does not depend on the base
  age: it is the same at rover epochs on the second, where both pairings
  take the same base epoch. It comes from the two runs following slightly
  different paths, not from the stale base. The base satellite states are
  computed at the base epoch's own time, so the offset is already modelled
  geometrically. Extrapolating the base observations would add error (range
  acceleration) rather than remove it, so it is not done.
- **Background decoding.** Live sources are decoded on their own threads,
  so a quiet base does not hold up the rover and a slow update does not
  leave the sockets unread. A `tcp://` replay gives the same output as the
  file input with `--base-sync causal` (tested).
- **Reconnect.** With `--reconnect`, a dropped `tcp://` or `ntrip://`
  connection, or one silent for 5 s, is opened again and the run continues
  until interrupted. Without it the run ends with the stream. Ctrl-C
  (SIGINT) or SIGTERM ends a live run cleanly and prints the summary with
  the reconnect and stall counts. In the test, the base connection is
  dropped mid-run; the message cut off is lost, and the run stays within
  3 mm of the file run.
- **Catch-up.** If the solver falls more than `--max-lag` seconds (default
  1; 0 = never) behind a live rover stream, it skips the queued rover epochs
  older than that and goes on from the newest. The skipped stretch is not
  filled with IMU-only epochs: that would spend the updates the skip saved.
  The run counts the skipped epochs in the summary. A recorded stream
  replayed over `tcp://` faster than real time therefore needs
  `--max-lag 0`.
- **`--timing`.** Adds `proc_ms` (the solver update) and `base_wait_ms`
  (time spent waiting for the base epoch) to `--out`. It also prints their
  percentiles against the epoch interval.

Solver update time per epoch on PPC (5 Hz, a 200 ms budget). Measured on a
4-core machine with four runs at a time, so the numbers are pessimistic.

| Run | Epochs | Mean | p99 | Max | Over 200 ms |
|---|---:|---:|---:|---:|---:|
| Tokyo run1 | 11951 | 17.7 ms | 42.9 ms | 65 ms | 0 |
| Tokyo run2 | 9151 | 26.4 ms | 62.5 ms | 95 ms | 0 |
| Tokyo run3 | 15301 | 33.3 ms | 76.3 ms | 109 ms | 0 |
| Nagoya run1 | 7651 | 20.7 ms | 43.0 ms | 63 ms | 0 |
| Nagoya run2 | 9451 | 20.2 ms | 50.2 ms | 77 ms | 0 |
| Nagoya run3 | 5201 | 15.7 ms | 36.8 ms | 59 ms | 0 |

The cost follows the number of DD rows (about 0.35 ms per row, up to 100
rows in open sky) and stays flat over a run. Before
`ISAM2Params::findUnusedFactorSlots` was set, ISAM2 kept every marginalised
factor as an empty slot and walked all of them on each update. After 2500
epochs that was 312k slots for 570 live factors, and the cost grew with the
run time: Tokyo run3 averaged 93 ms (max 250 ms, 152 epochs over budget)
and Nagoya run1 peaked at 605 ms. The solutions are the same to 1e-5 m.


### Failure detection and recovery (not upstream, on by default)

Upstream's sequential pass never recovers from some events. After an IMU
gap or an update that throws, the next epoch finds no previous pose, and
every later epoch fails the same way (`prev_pose_missing`). A diverged state
is never noticed. `TcConfig::recover` (on; `--no-recover` gives upstream's
behaviour) handles these cases as follows.

- **Restarts.** The smoother restarts after any of these:
  - an update that throws;
  - an IMU gap over `--max-imu-gap` (0.5 s);
  - a non-finite or implausible state (speed over 80 m/s, accelerometer
    bias over 3 m/s², gyro bias over 0.35 rad/s);
  - one of the two monitors below tripping.
- **Monitors.** Both run on non-fixed epochs only, because a fixed epoch
  is anchored by the carrier phase:
  - *Velocity.* The solution velocity is compared with a robust Doppler
    velocity. The test trips after 5 epochs in a row over max(5 m/s,
    5 × max(rms, 0.3 m/s) × velocity DOP).
  - *Position.* The solution is compared with a single-difference code
    position with RAIM-style exclusion. The test trips after 25 epochs over
    max(100 m, 5σ), or 3 epochs over 300 m.
- **What a restart keeps.** A restart keeps the attitude and biases of the
  last healthy epoch. It waits for a code position from at least 6
  satellites and uses it as a position prior (σ 3 × max(10 m, σ)).
- **Long outages.** When DD rows return after more than 5 s of IMU-only dead
  reckoning, the pass restarts from the dead-reckoned position and velocity,
  with a position σ of 1 m + 1 m/s × outage. The carrier arcs have been
  reset anyway, but after a long outage the smoother is overconfident in its
  position, and its robust kernels reject the returning ranges.
- **Epochs without an update.** Epochs without IMU data are positioned from
  the last solution and its velocity, for up to 2 s. Repeated or
  out-of-order epochs are skipped.
- **Moving start.** When the receiver starts while moving faster than 2 m/s
  (Doppler velocity), the pass starts with that velocity (σ 0.3 m/s) and its
  heading (σ 10°). Upstream uses zero velocity and a free heading.

`--out` adds `status` (FIX, FLOAT, DR = IMU only, WAIT, SKIP, FAIL),
`code_dist`, `vel_dist` and `reinit` (the reason for a restart).

**Why the thresholds are this loose.** They come from PPC Tokyo and Nagoya.
There, code positions are off by up to 100 m for several seconds even with
25 satellites (NLOS while stopped in a canyon), and Doppler velocities are
off by up to 15 m/s for 3 epochs. Tighter first attempts (30 m and 5 epochs,
3 m/s and 3 epochs, a 2 s reacquisition anchored on the code position) made
1-4 false restarts per run. A restart in a canyon is expensive: on Tokyo
run1, 91.1% within 50 cm fell to 88.5%, and Nagoya run3's RMS went from 0.26
m to 3.8 m.

**Fault injection** on the 40 s Tokyo excerpt (`tests/test_gnss_fgo_tc_cli.py`):

| Fault | Upstream (`--no-recover`) | Default |
|---|---|---|
| IMU samples missing for 1 s | never updates again: 6.5% within 50 cm, 39.6 m at the end | positioned at 0.05 m through the gap, restarts, 55.7% (clean run: 55.7%) |
| IMU samples corrupted for 1 s (+30/-20/+50 m/s²) | diverges: 1216 m at the end | velocity test restarts 1.0 s after the fault; 20 m max; under 0.5 m at the end |
| No rover epochs for 10 s | 15 m dead-reckoning error; 2.4 m on return, still 1.1 m 6 s later | restarts on return: 1.0 m, then under 0.4 m from the next epoch |
| Start at TOW 187490 while moving at 4 m/s | 98.0% within 50 cm | 100% |

**Moving starts on PPC.** There were 18 starts at random epochs where the
reference speed is over 3 m/s, on Tokyo run2 and run3 and Nagoya run1, with
60 s solved from each. "Converged" means the error stays under 0.5 m for 5 s.

| Initialisation | Converged within 0.2 s | Median time to converge | Median max error after 5 s | Starts with max error over 1 m after 5 s |
|---|---|---|---|---|
| upstream (zero velocity, free heading) | 2 / 18 | 0.9 s | 1.35 m | 9 |
| default (Doppler velocity and heading) | 13 / 18 | 0.2 s | 0.20 m | 4 |

The one restart in these 18 windows was a true positive. The solution was
42 m off with a 15 m/s velocity error; after the restart it was fixed at
0.1 m within 0.4 s.

**Full runs.** On all six PPC runs from their start (static), the defaults
made no restart. The within-50 cm figures are 91.1 / 95.4 / 98.1% on Tokyo
run1-3 and 91.6 / 66.0 / 97.1% on Nagoya run1-3. The solutions are identical
to `--no-recover` (checked column by column on Tokyo run1 and Nagoya run3),
so the `--hybrid` figures, which seed from the sequential pass, do not
change.

## Parity with upstream (PPC Tokyo)

Upstream was run unmodified at `310f448`. The same rover/base/nav/IMU files
were fed to `gnss_fgo_tc`.

| Run | Epochs | FIX upstream / C++ | <50 cm upstream / C++ | 3D RMS upstream / C++ | Fix RMS upstream / C++ |
|---|---:|---:|---:|---:|---:|
| Tokyo run1 | 11951 | 79.8% / 79.9% | 91.1% / 91.2% | 0.417 / 0.411 m | 0.113 / 0.114 m |
| Tokyo run2 | 9151 | 87.1% / 87.1% | 95.4% / 95.4% | 0.653 / 0.657 m | 0.073 / 0.073 m |
| Tokyo run3 | 15301 | 91.2% / 91.2% | 98.1% / 98.1% | 0.366 / 0.366 m | 0.072 / 0.072 m |

Per-epoch agreement (C++ vs upstream `sol_xyz` and `nb`):

| Run | Same `nb` | Median position difference | Within 1 cm | Within 10 cm |
|---|---:|---:|---:|---:|
| Tokyo run1 | 99.5% | 0.25 mm | 90.0% | 99.3% |
| Tokyo run2 | 99.6% | 0.01 mm | 95.2% | 99.0% |
| Tokyo run3 | 99.9% | 0.01 mm | 97.9% | 99.5% |

The first epochs match to 0.1 mm. The rest is floating-point drift (GTSAM
and NumPy order operations differently), which occasionally flips a
marginal ratio test and then settles back.
Upstream needs about 1.5 h per run; the C++ port takes about 16 min for
run1 on one core.

The port reproduces upstream but does not exceed it; this has been measured
on PPC Tokyo only.

## Batch smoother (`gnss_fgo_tc --batch`)

`--batch` runs the port of upstream's batch pipeline
(`examples/run_batch_tc.py` with `gnss_fgo.batch` at `310f448`):

| Source | Upstream counterpart |
|---|---|
| `src/algorithms/fgo_tc_batch_frontend.cpp` | `prepare` (raw P/L on the `qcedit` satellite set, epoch-indexed GF and Doppler slip arcs, SD Doppler rows) |
| `src/algorithms/fgo_tc_batch.cpp` | GNSS-only WNOA graph, TC graph (CombinedImuFactor, mount, NHC, Huber then Cauchy), selected inversion for per-epoch arc covariances, LAMBDA with partial AR, union-find of integer relations, `add_fix` and `validate_fix` |

**Recommended:** `gnss_fgo_tc ... --hybrid --zupt` (sequential pass, then
the seeded batch with zero-velocity factors). On PPC Tokyo it gives <50 cm
95.6 / 97.2 / 99.3% (3D RMS 0.173 / 0.157 / 0.120 m). These figures were
re-measured on develop after v0.7.0 (see the zero-velocity section); the
tables of the opt-in options below were measured on the earlier development
build and compare against its 95.4 / 97.8 / 99.3%. The other opt-in options
below were mixed and stay off.

It solves the whole run in one Levenberg-Marquardt problem, so peak memory
is 3-6 GB per Tokyo run; run one at a time on a 16 GB machine.

```
gnss_fgo_tc <rover.obs> <base.obs> <nav> <imu.csv> [reference.csv] --batch
            [--batch-screen CYC] [--dump-frontend prefix] [--out epochs.csv]
```

### Parity with upstream (CPU)

Upstream was run unmodified on CPU (`gtsam` develop 4.3.2.dev; this repo
builds against GTSAM 4.3.0). The front ends produce identical rows, arcs
and observations on run1 and run2 (satellite positions within 0.6 mm).

| Run | FIX upstream / C++ | <50 cm upstream / C++ | 3D RMS upstream / C++ | Runtime upstream / C++ |
|---|---:|---:|---:|---:|
| Tokyo run1 | 63.2% / 63.3% | 93.7% / 94.3% | 0.285 / 0.279 m | 2785 / 370 s |
| Tokyo run2 | 67.8% / 68.1% | 92.3% / 92.6% | 0.313 / 0.299 m | 4243 / 266 s |
| Tokyo run3 | 68.2% / 68.1% | 92.2% / 92.2% | 0.302 / 0.302 m | 4791 / 664 s |

Per epoch, the GNSS-only stage agrees to a median of 7-9 µm and the TC fix
to about 10 µm (run3: 15 µm and 6 µm); the TC float differs by a median of 1-2 mm (up to 3.4 cm)
because the two GTSAM versions take different LM paths. FIX flags agree on
99.7-99.9% of epochs.

Upstream's README reports batch <50 cm of 97.4 / 97.8 / 99.5%; those were
produced with `gtsam.cuda`. Neither upstream's own CPU run nor this port
reaches them, and on CPU the batch trails the sequential pipeline on run2
and run3.

### Source-epoch relation screen (not upstream, opt-in)

About 1-2% of the DD rows the batch AR resolves carry a wrong integer
(checked against the PPC reference trajectory), and they touch 17-20% of
epochs. Each integer relation is fixed by LAMBDA at one source epoch.
`--batch-screen CYC` drops a relation when the fixed DD carrier residual of
that same row exceeds `CYC` cycles, re-solves the fix from the float
solution and repeats (at most three times). The default 0 keeps upstream
behaviour.

The threshold 0.25 cycle was chosen from a run1/run2 diagnosis
before any screened run; run3 was not used to choose it.

| Run | FIX off / 0.25 | <50 cm off / 0.25 | 3D RMS off / 0.25 | Fix RMS off / 0.25 | Relations off / 0.25 |
|---|---:|---:|---:|---:|---:|
| Tokyo run1 | 63.3% / 73.0% | 94.3% / 91.5% | 0.279 / 0.308 m | 0.115 / 0.189 m | 2927 / 2602 |
| Tokyo run2 | 68.1% / 75.0% | 92.6% / 92.9% | 0.299 / 0.293 m | 0.185 / 0.175 m | 3088 / 2947 |
| Tokyo run3 | 68.1% / 74.6% | 92.2% / 94.0% | 0.302 / 0.218 m | 0.073 / 0.092 m | 4652 / 4405 |

The result is mixed, so the screen stays off by default. It raises the fix
rate on all three runs and improves run2 and run3 (on run2, epochs with any
wrong resolved row fall from 17.3% to 13.8%). On run1 it is worse: one
stretch of about 870 epochs (epochs 9780-10652) becomes wrong once the
screen has removed the relations that contradicted it, and the fixed-epoch
RMS rises from 0.115 to 0.189 m. Fixed-epoch RMS also rises on run3
(0.073 to 0.092 m), although the overall run3 RMS falls. With or without the screen, the sequential pipeline is better
than the batch on <50 cm for run2 and run3.

### Sequential-seeded batch (not upstream, opt-in)

The sequential pipeline fixes far fewer wrong integers than the batch LAMBDA:
0.55% of the DD integers it fixes on run2 are wrong, against 1.2-2.1% of the
batch rows. Its positions are worse only where it has no fix. The
two can be chained: `--dump-fixed` writes every DD integer the sequential
run fixes, and `--batch-seed` enters them in the batch, one epoch at a
time and before the batch LAMBDA candidates. An epoch whose integers
conflict with those already held is skipped. The batch then smooths the
whole run with those integers.

```
gnss_fgo_tc rover.obs base.obs base.nav imu.csv reference.csv --hybrid --quiet --out batch.csv
```

`--hybrid` runs the sequential pass and then the seeded batch in one call
(`--out` receives the batch CSV). The same result in two steps, keeping the
integers on disk:

```
gnss_fgo_tc rover.obs base.obs base.nav imu.csv reference.csv --quiet \
    --out seq.csv --dump-fixed fixed.csv
gnss_fgo_tc rover.obs base.obs base.nav imu.csv reference.csv --batch \
    --batch-seed fixed.csv --out batch.csv
```

The method was chosen on run2 before run1 and run3 were tried. Adding
`--batch-screen 0.25` on run2 changed nothing (95.8% <50 cm), so it is not
used.

| Run | <50 cm sequential / batch / seeded | 3D RMS sequential / batch / seeded |
|---|---:|---:|
| Tokyo run1 | 91.2% / 94.3% / **95.4%** | 0.411 / 0.279 / **0.177 m** |
| Tokyo run2 | 95.4% / 92.6% / **95.9%** | 0.657 / 0.299 / **0.226 m** |
| Tokyo run3 | 98.1% / 92.2% / **99.3%** | 0.366 / 0.302 / **0.120 m** |

On every run this beats both upstream pipelines run locally on CPU. It does
not reach the README's `gtsam.cuda` batch figures on run1 or run2
(97.4 / 97.8%); run3 is 0.2 pp short of 99.5%.

The batch FIX flag falls to 52.6-64.6% because `validate_fix` checks every
held relation at every epoch, and there are more of them. Use the position
error rather than that flag to compare these runs. Seeded runs take the
sequential runtime plus the batch runtime.

The epochs still above 50 cm (552 / 374 / 110 on run1/2/3) fall in 9 / 7 / 3
stretches, and in most of them neither pipeline has a correct fix (run1
epochs 9899-10239, run2 4657-5107, run3 11562-11671). Those stretches need a
better float solution rather than better ambiguity resolution.

### PLATEAU NLOS down-weighting (not upstream, opt-in, no clear gain)

`--hybrid --city-model <gml> <lat> <lon> <h>` ray-traces each DD row's
target satellite through PLATEAU LOD1 walls from the sequential position of
its epoch. Rows without line of sight get their sigma scaled by
`--city-nlos-scale` (default 10). `--dump-frontend` adds `<prefix>_los.csv`.
No truth is used.

The flag finds bad measurements. On run1, checked against the reference
trajectory:

| DD rows | Median \|PR residual\| | PR p90 | Carrier \|frac\| > 0.25 cyc |
|---|---:|---:|---:|
| both satellites in view | 0.39 m | 1.26 m | 3.2% |
| target without line of sight | 1.08 m | 33.28 m | 28.8% |
| reference without line of sight | 0.41 m | 1.40 m | 8.8% |

Positioning hardly improves, because the robust losses already handle the
gross errors.

The first version also scaled every row whose reference satellite was
flagged. It made both run1 (95.4% to 93.3% <50 cm) and run2 (95.9% to
95.0%) worse. The run1 diagnosis above then led to scaling the target only:

| Run | <50 cm seeded / + city | 3D RMS seeded / + city |
|---|---:|---:|
| Tokyo run1 | 95.4% / 96.1% | 0.177 / 0.167 m |
| Tokyo run2 | 95.9% / 95.1% | 0.226 / 0.213 m |
| Tokyo run3 | 99.3% / 99.2% | 0.120 / 0.123 m |

RMS improves on two runs and <50 cm on one, and run1 informed the design.
The option therefore stays off. run1/run2 used a model cut to
35.651-35.687 N, 139.759-139.800 E, and run3 one cut to 35.614-35.672 N,
139.766-139.802 E (Project PLATEAU, MLIT, CC BY 4.0).

### Zero-velocity factors (not upstream, opt-in)

`--hybrid --zupt` marks epochs at which the sequential speed stays below
0.05 m/s for ±1 s. In the batch TC graph it adds a zero-velocity prior at
each marked epoch (0.01 m/s) and a zero-motion pose factor between
consecutive marked epochs (5 mm, 0.01 rad). A stop is then tied to where the
vehicle arrived and left. With `--dump-frontend` the marked epochs are
written to `<prefix>_zupt.csv`. The thresholds were set once, before any run,
and not tuned. Many of the remaining >50 cm epochs (run1/run2) fall during
stops.

Detection against the reference speed:

| Run | Marked epochs | True speed of marked epochs (max) | Still epochs (<0.05 m/s) marked |
|---|---:|---:|---:|
| Tokyo run1 | 3621 | 0.033 m/s | 91.7% |
| Tokyo run2 | 2956 | 0.029 m/s | 92.8% |
| Tokyo run3 | 5123 | 0.028 m/s | 93.1% |

| Run | <50 cm seeded / + zupt | 3D RMS seeded / + zupt |
|---|---:|---:|
| Tokyo run1 | 95.4% / 95.4% | 0.177 / 0.175 m |
| Tokyo run2 | 95.9% / **97.8%** | 0.226 / **0.154 m** |
| Tokyo run3 | 99.3% / 99.3% | 0.120 / 0.120 m |

Re-measured on develop after v0.7.0 (same data and options), the seeded
batch gives 95.7 / 95.9 / 99.3% (0.174 / 0.226 / 0.120 m) and `--zupt`
95.6 / **97.2** / 99.3% (0.173 / 0.157 / 0.120 m). The run2 gain is smaller
than first measured: the sequential pass now marks 2945 epochs instead of
2956, and the seeds differ slightly (264,899 relations instead of 265,380).
A local build from the day before #798 was merged, a run with
`--no-recover`, and one without ISAM2 slot reuse all give the same 97.2%, so
the 97.8% came from an earlier development build that was never merged.
The difference is in the seeds, not in the stop marks (see
[Stop-mark gaps and short-arc seeds](#stop-mark-gaps-and-short-arc-seeds-tried-not-kept)).

No run gets worse. On run2 the stop-and-go stretch at epochs 4657-5107
drops from 0.71 to 0.46 m median, and 171 epochs come under 50 cm against 2
going over. On run1 the 68 s stop at epochs 9899-10239 stays at 0.6 m: the
vehicle arrived there already 0.3-0.5 m off and left without a fix, so there
was no good position to tie the stop to. All three runs remain short of
the README's `gtsam.cuda` batch figures (97.4 / 97.8 / 99.5%).

### Road-surface height prior (not upstream, opt-in, mixed)

`--hybrid --road-height-map <csv>` takes road-surface heights (lat, lon,
ellipsoidal height, slope) and adds a Huber-weighted factor that pulls the
antenna height (pose plus lever arm, along the local up) to road surface +
offset at every epoch on the map. The offset and sigma come from the
sequential FIX epochs, not from truth: the median and max(1.4826·MAD, 0.10 m)
of antenna height minus road height. Slope × 0.5 m of horizontal uncertainty
is added to each sigma. `--road-height-offset-m` / `--road-height-sigma-m`
override them. The map was built once from PLATEAU road (TRAN) LOD3 meshes
(1.5 m search radius). The design was fixed before the runs; run1's large up
errors during stops motivated it.

| Run | Epochs on map | Offset / sigma | <50 cm zupt / + road | 3D RMS zupt / + road |
|---|---:|---:|---:|---:|
| Tokyo run1 | 9074 / 11951 | 1.534 / 0.100 m | 95.4% / **96.1%** | 0.175 / **0.163 m** |
| Tokyo run2 | 7573 / 9151 | 1.498 / 0.125 m | 97.8% / 96.9% | 0.154 / 0.162 m |
| Tokyo run3 | 9149 / 15301 | 1.533 / 0.155 m | 99.3% / 99.2% | 0.120 / 0.126 m |

(Both columns include `--zupt`.) run1 gains 90 epochs under 50 cm against 7
lost. run2 loses 146 against 67 gained, almost all in the stop-and-go stretch
at epochs 4563-5193, where the prior leaves the up error at a median of
+0.29 m: the mapped surface there does not match the road actually driven.
run3 changes little. The run1 stop at epochs 9899-10239 stays at 0.59 m, so
its error is not mainly vertical once the stop is tied together. The option
therefore stays off.

### run1 stop at epochs 9899-10302 (analysis)

The 0.5-0.6 m error that ZUPT and the road prior leave on run1 is a
measurement problem. Checked against the reference:

- The reference is still for the whole stop (0.02 m spread, <0.12 m/s).
- At the reference position the DD carriers are far from integer: only 25%
  of rows fall within 0.1 cycle, against 84% in the 60 s before the stop
  and about 20% for random fractions. The batch solution fits them only
  somewhat better (43%).
- The fixed relations are wrong for most satellite pairs. Their metric
  error is the same on all three frequencies, so the integers settle on a
  geometrically consistent position about 0.5 m off.
- The PLATEAU LOD1 line-of-sight flag does not separate the bad rows here
  (51.8% of rows with |frac| > 0.25 cycle in view, against 43.7% without
  line of sight).
- Both the sequential pass (FLOAT, 9-10 satellites) and the batch already
  drift from 0.1 to 0.5 m on the approach (epochs 9825-9900). Upstream's
  batch is at 1.07 m in the same stop.

Neither ZUPT, the height prior nor the LOD1 building model can correct this.
A structure missing from the model, such as an elevated road, would explain
it, but that is not verified.

The stop is visible without truth. The batch's own DD carrier residuals
have a median of 0.10 cycle there, against 0.02 cycle over the run. A
10 s rolling median of the per-epoch median above 0.06 cycle flags 583 run1
epochs: this stop, one at 11457-11489, and three shorter stretches. It flags
nothing on run2, and the threshold was chosen on run1. In a one-off test
with an uncommitted change, the carrier rows of the flagged epochs were
turned into pseudorange-only rows (run1, `--hybrid --zupt`, flags taken from
an earlier run's residuals). The stop got worse (median 0.60 to 0.81 m),
because pseudorange and IMU are worse there than the corrupted carriers.
Elsewhere it helped: 175 to 136 epochs over 50 cm outside the flagged
epochs, and 0.59 to 0.12 m at 11457-11489. Overall: 95.4% to 95.7% <50 cm,
0.175 to 0.190 m RMS. Not adopted.

## Against the libgnss++ FGO preset (`gnss_fgo_parity`)

The README's earlier GNSS/IMU FGO comparison used `gnss_fgo_parity` with the
`fgo-tokyo` reproduce preset (`--gf-slip-reset` arm). It was re-run on this
tree (Linux, GTSAM 4.3.0) and scored the way upstream and `gnss_fgo_tc` are:
3D error against `reference.csv` over every reference epoch, with missing
epochs counted as failures.

| Run | FIX preset / `gnss_fgo_tc` / `--hybrid --zupt` | 3D <50 cm preset / `gnss_fgo_tc` / `--hybrid --zupt` | Preset runtime |
|---|---:|---:|---:|
| Tokyo run1 | 55.1% / 79.9% / - | 46.1% / 91.2% / 95.6% | 106 s |
| Tokyo run2 | 79.0% / 87.1% / - | 83.0% / 95.4% / 97.2% | 100 s |
| Tokyo run3 | 68.4% / 91.2% / - | 72.7% / 98.1% / 99.3% | 162 s |

The preset is the fastest of the three (`gnss_fgo_tc` takes about 16 min
for run1, and `--hybrid` adds the batch on top). It trails both
`gnss_fgo_tc` pipelines on every run. The lane's own scorer (horizontal error,
0.11 s matching) gives <50 cm 61.7 / 85.9 / 76.2%, FIX 55.3 / 79.1 / 68.4%
and fixed RMS 1.412 / 0.101 / 0.275 m on this tree. Those figures differ
from the README table (54.9 / 85.7 / 77.5%), which was measured on an
earlier tree (develop `46c9af27`, Windows).

## Out-of-sample check: PPC Nagoya

The `--hybrid` and `--zupt` design and thresholds were set on Tokyo only.
Nagoya run1-3 were run once, unchanged, with the same lever arm. Scoring is
3D error against `reference.csv` over every reference epoch. The baseline is
about 9.4 km, against a few km in Tokyo, so even the fixed epochs have a
median error of about 0.1 m (Tokyo: 0.03 m).

| Run | `gnss_fgo_parity` preset | `gnss_fgo_tc` sequential | `--hybrid` | `--hybrid --zupt` |
|---|---:|---:|---:|---:|
| Nagoya run1 | 51.3% | 91.6% (0.573 m) | 98.5% (0.392 m) | **98.6% (0.376 m)** |
| Nagoya run2 | 52.8% | 66.0% (1.028 m) | 66.9% (1.014 m) | **66.9% (1.013 m)** |
| Nagoya run3 | 26.0% | **97.1%** (0.258 m) | 94.6% (0.234 m) | 94.6% (**0.232 m**) |

Values are <50 cm (3D RMS). `--zupt` again never hurts but adds little
here. The seeded batch lowers RMS on all three runs and lifts run1 by 7 pp,
but loses 2.5 pp of <50 cm on run3. The 259 epochs it loses there (against
131 gained) sit in four stretches where the batch has few fixes (6-43%) and
its float is 0.7-0.9 m off in height, while the sequential float stays within
0.14-0.39 m. Neither pipeline models the troposphere (as upstream), but the
rover heights match Tokyo, so that is not the cause. Nagoya run2 stays at
about 67% for every pipeline. The preset trails all of them.

So the recommendation holds for RMS and on average (<50 cm +1.8 pp over
the sequential pass on Nagoya, +2.6 pp on Tokyo), but not for every run.

### GNSS-only relation seeds (`--batch-gnss-seed`, off by default)

On Nagoya run3 the TC float drifts in height (median +0.60 m, up to +2 m;
+0.31 m on run2, about ±0.1 m in Tokyo), while the GNSS-only batch graph
stays unbiased. The TC ambiguity resolution does not reuse the GNSS-only
integer relations, so those epochs end up float. `--batch-gnss-seed`
(with `--batch` or `--hybrid`) adds the accepted GNSS-only relations as
extra seed groups after the sequential seeds. An epoch that conflicts
with a seed already entered is skipped whole.

The option was designed after looking at Nagoya run3, so that run is
in-sample. The other five runs were run once, unchanged:

| Run | `--hybrid --zupt` | `+ --batch-gnss-seed` |
|---|---:|---:|
| Tokyo run1 | 95.4% (0.175 m) | **96.2% (0.166 m)** |
| Tokyo run2 | 97.8% (**0.154 m**) | **98.0%** (0.160 m) |
| Tokyo run3 | **99.3% (0.120 m)** | 99.1% (0.123 m) |
| Nagoya run1 | 98.6% (0.376 m) | 98.6% (0.375 m) |
| Nagoya run2 | **66.9% (1.013 m)** | 66.1% (1.017 m) |
| Nagoya run3 (in-sample) | 94.6% (0.232 m) | **98.1% (0.166 m)** |

Values are <50 cm (3D RMS). On the five out-of-sample runs the average
change is 0.0 pp (+0.8, +0.2, -0.2, 0.0, -0.8). It fixes the case it was
built for, but it is not a general gain, so it stays off and the
recommendation stays `--hybrid --zupt`.

### Why Nagoya run2 stays at about 67%

Every pipeline scores about 67% <50 cm on Nagoya run2. With
`--hybrid --zupt`, 3092 of the 3129 failing epochs fall in two stretches:

| Stretch (TOW) | Epochs | Fix | Wrong fixes (>0.5 m) | Median 3D error |
|---|---:|---:|---:|---:|
| 555960-556380 | 1956 | 22% | 95% | 1.95 m |
| 556620-556870 | 1136 | 35% | 87% | 0.79 m |

Both are slow or stopped driving in a deep urban canyon near the start of
the run. The front end is not dropping satellites there: about 15 satellites
have carrier on both receivers, and the GF and Doppler slip detectors stay
quiet while the car is stopped. The sky is simply narrow:

- **Few DD rows:** 3-7 L1 DD rows per epoch while moving, against 50-60 in
  the open.
- **Short carrier arcs:** around TOW 556100-556120 only one carrier arc spans
  ±15 s.
- **Large pseudorange errors:** at the reference antenna position the DD
  pseudorange residuals have a median of 1.6 m and a 90th percentile of
  30-50 m (0.4 m and 1.1 m in the open part of the same run).

The error jumps by about 2 m east and 1.2 m up during a slow turn at TOW
556100-556120, when nearly every arc restarts. The zero-motion factors then
hold that offset through the following stops.

Two changes were tried on the first 3500 epochs. Neither is adopted:

- **Down-weighting the pseudoranges:** with the pseudorange sigma tripled,
  the stretch gets worse (median 1.97 m → 2.75 m). The pseudoranges are the
  only absolute information there, and the IMU cannot bridge 20-30 s of slow
  turning on its own.
- **Keeping arcs across short gaps** (as RTKLIB does): carrying arcs across
  data gaps of up to 1 s or 5 s barely adds arcs that span the turn (1 → 1
  and 1 → 3 at TOW 556100). Most restarts there are real slips, not gaps.

Nagoya run2 is limited by the data in these two stretches, not by a
front-end or tuning issue we found.

### Residual atmosphere estimation (tried, reverted)

On Nagoya (baseline about 9.4 km, July 2024 near solar maximum), the DD
carrier residuals at the reference antenna position during a static open-sky
stretch reach 0.3-0.46 cycles (6-11 cm). They are stable over two minutes.
Split over L1/L2/L5, they hold both a dispersive part (L1 ionosphere about
4-8 cm for some pairs) and a non-dispersive part (about 4-8 cm).

To use them, the batch graphs were given:

- a rover-minus-base zenith troposphere delay (mapping 1/sin(el));
- one rover-minus-base slant ionosphere delay per satellite (opposite signs on
  code and carrier, scaled by (lambda / lambda_L1)^2).

Both were piecewise constant over 30 s and joined by a random walk, with
RTKLIB-style sigmas (ionosphere 0.03 m and 1e-3 m/sqrt(s) per 10 km). They
were added through one wrapper factor around every DD factor. It did not
help, so the change was reverted (a04b631, reverted by 6fc0162):

| Nagoya run2, first 3500 epochs, `--batch` | <50 cm | Fix, open-sky stretch | Fixed median (U), open sky |
|---|---:|---:|---:|
| no atmosphere | 41.9% | 76% | 0.083 m (-0.04 m) |
| ionosphere + troposphere (0.3 m) | 34.8% | 88% | 0.175 m (+0.12 m) |
| ionosphere + troposphere (0.03 m) | 34.9% | 87% | 0.163 m (+0.10 m) |
| ionosphere only | 34.9% | 15% | 0.082 m (+0.04 m) |

On full Nagoya run3 with `--hybrid --zupt`, adding the ionosphere and the
troposphere (0.03 m) dropped <50 cm from 94.6% to 92.3% and raised the RMS
from 0.232 m to 0.894 m. The relations resolved in the GNSS-only stage fell
from 1151 to 51.

The free ionosphere states weaken the float ambiguities far more than they
remove bias. The troposphere state trades against the antenna height and
biases it upward. At this baseline the unmodelled atmosphere costs a few cm
on fixed epochs, which is less than what estimating it costs in ambiguity
resolution.

### Seed order by support (tried, not kept)

The seeded batch enters the sequential integers one epoch at a time in time
order and skips an epoch if any of its relations conflicts with those already
held. Between 6% and 26% of the seed epochs are skipped this way
(618 of 3821 on Nagoya run3, 3597 of 13952 on Tokyo run3).

Early wrong fixes can win the union. For example, the sequential pass reports
FIX at Nagoya run3 epoch 1 with a 4.6 m error. To avoid that, the seed epochs
were entered in a different order: by the smallest number of seed epochs that
repeat each of their relations, highest first. Skipped epochs then fall to
1.6-6.5% of all seed epochs.

The idea came from Nagoya run3; all six runs used `--batch --batch-seed` with
the same seeds:

| Run | <50 cm time order / support order | 3D RMS time order / support order |
|---|---:|---:|
| Tokyo run1 | 95.7% / 95.7% | 0.174 / 0.174 m |
| Tokyo run2 | 95.9% / 95.9% | 0.226 / 0.226 m |
| Tokyo run3 | 99.3% / 99.3% | 0.120 / 0.120 m |
| Nagoya run1 | 98.5% / 96.9% | 0.392 / 0.400 m |
| Nagoya run2 | 66.9% / 65.9% | 1.014 / 1.007 m |
| Nagoya run3 | 94.6% / **96.8%** | 0.234 / **0.208 m** |

Tokyo does not change, and Nagoya gains on one run and loses on two. The
average is -0.1 pp, so the time order stays.

The sequential pass's armode-2 hold keeps a wrong integer for many epochs, so
a long-held wrong value collects as much support as a correct one. Support
therefore does not tell the two apart.

### Two more seed filters (tried after v0.7.0, not kept)

On Nagoya run3 with `--hybrid --zupt`, most of the 2.5 pp lost against the
sequential pass falls in two stretches of about 20 s (TOW 554316-554340 and
554562-554586). There the batch holds DD relations whose fixed carrier
residual sits at -1.00 and +1.02 cycles over 100-200 epochs, and the height
is 0.7-1.3 m off. The fixed solve needs 80 Levenberg-Marquardt iterations
on this run, against 8-11 elsewhere. Two filters were tried on top of the
time-order seeds, both designed after looking at run3:

- **Whole-span screen.** After the fixed solve, drop every held relation
  whose median residual over all its rows exceeds 0.5 cycle, then re-solve.
  Run3 stays at 94.6% (33 relations dropped). The wrong integer is still
  implied through other held relations, so dropping the direct one does not
  remove it.
- **Drop pairs fixed to more than one value.** Leave out of the seeds every
  arc pair to which the sequential pass assigned more than one integer.
  Conflicting seed epochs fall to 0-4, and LAMBDA then decides those pairs.

| Run | `--hybrid --zupt` | drop multi-valued pairs |
|---|---:|---:|
| Tokyo run1 | 95.6% (0.173 m) | 95.4% (0.180 m) |
| Tokyo run2 | 97.2% (0.157 m) | 97.2% (0.157 m) |
| Tokyo run3 | 99.3% (0.120 m) | 99.3% (0.120 m) |
| Nagoya run1 | 98.6% (0.376 m) | 98.6% (0.376 m) |
| Nagoya run2 | 66.9% (1.013 m) | 66.2% (0.996 m) |
| Nagoya run3 (in-sample) | 94.6% (0.232 m) | **96.7% (0.208 m)** |

Over the six runs this gains about 20 epochs under 50 cm. Most of that is
in-sample run3, and two runs lose, so the seeds stay as they are. Like the
support order, the filter cannot tell whether the sequential pass's first or
later integer is right. Telling them apart needs evidence the seeds do not
carry, such as the GNSS-only relations (`--batch-gnss-seed`, 98.1% on run3,
but 0.0 pp on average over the other five).

### Stop-mark gaps and short-arc seeds (tried, not kept)

Tokyo run2 with `--hybrid --zupt` gave 97.8% on the earlier development
build and gives 97.2% on develop. All 57 epochs that moved across 50 cm sit
in one stop, from TOW 177993.4 on (true speed below 0.03 m/s throughout).
Two things differ between the builds there:

- **Stop marks.** Develop leaves 11 epochs unmarked inside the stop
  (TOW 177981.8-177983.8), because the sequential speed crosses 0.05 m/s,
  so the zero-motion chain breaks in two. Filling such gaps (at most 3 s
  between two marked epochs, every sequential speed in the gap below
  0.2 m/s) restores the earlier build's marks exactly. Run2 then gives
  97.1% (0.155 m), and the other five runs do not change. The gap is not
  the cause.
- **Seeds.** The batch rows are byte-identical between the builds, but the
  seeds are not. Develop seeds one short satellite pair on two
  frequencies (TOW 177992.2-178001.2) that the earlier build left to
  LAMBDA, and from there the error grows from about 0.45 to 0.56 m. Their carrier
  residuals stay below 0.1 cycle, because in a stop the position can absorb
  a wrong integer.

Dropping every seed on an arc shorter than T seconds costs more than it
gains:

| Run | `--hybrid --zupt` | T = 15 s | T = 30 s |
|---|---:|---:|---:|
| Tokyo run1 | 95.6% (0.173 m) | 94.9% (0.199 m) | 94.5% (0.209 m) |
| Tokyo run2 | 97.2% (0.157 m) | 94.7% (0.223 m) | 93.4% (0.229 m) |
| Tokyo run3 | 99.3% (0.120 m) | 98.5% (0.136 m) | 98.5% (0.135 m) |
| Nagoya run1 | 98.6% (0.376 m) | 98.6% (0.376 m) | 98.6% (0.376 m) |
| Nagoya run2 | 66.9% (1.013 m) | 66.1% (1.027 m) | 66.1% (1.027 m) |
| Nagoya run3 | 94.6% (0.232 m) | 94.2% (0.238 m) | 92.8% (0.341 m) |

Neither change is kept. An IMU-only stop detector (gyro below 0.5 deg/s
and accelerometer-norm spread below 0.05 m/s² over 1 s) was also checked
against the reference speed. It finds 4-64% of the true stops; looser
thresholds mark epochs moving at up to 1.6 m/s. The sequential-speed rule
stays.

## Checking the published figures

The within-50 cm and RMS figures this page and the README quote for the
sequential pass and `--hybrid --zupt` are kept in
[`fgo_tc_release_baseline.json`](fgo_tc_release_baseline.json).
`scripts/release/check_fgo_tc_figures.py` keeps the code, the baseline and
the docs in step:

```bash
# run all six PPC runs (one --hybrid --zupt call each) and compare
python3 scripts/release/check_fgo_tc_figures.py run \
    --binary build/apps/gnss_fgo_tc --dataset-root PPC-Dataset --jobs 3
# after an intended change: write the new figures, then update the docs
python3 scripts/release/check_fgo_tc_figures.py run ... --update-baseline
# check that README.md and this page quote the baseline (ctest runs this)
python3 scripts/release/check_fgo_tc_figures.py docs
```

The comparison is at the printed precision (0.1 % and 1 mm), so any change
that moves a published figure fails until the baseline and the docs are
updated with it. A run takes about 30 minutes with `--jobs 3`. PPC-Dataset
is not in CI, so run it before a release and after changes to the
`gnss_fgo_tc` solvers.

## Run time

Measured on 4 cores, PPC Tokyo run3 (15301 epochs). Three changes leave the
results the same and cut the run time:

| Stage | Before | After | Change |
|---|---:|---:|---|
| Sequential pass | 2528 s | 1862 s | The armode-2 hold factors of a fixed epoch go in with the next epoch's ISAM2 update instead of a separate update |
| Sequential pass | 1862 s | 504 s | `ISAM2Params::findUnusedFactorSlots`: removed factor slots are reused, so the update cost no longer grows with the run time (positions within 1e-5 m) |
| `--batch` | 684 s | 433 s | The GNSS-only graph starts from per-epoch DD pseudorange least squares instead of putting every epoch at pos0 (LM iterations 85 → 20) |

- **Sequential pass:** <50 cm stays at 98.1% and the 3D RMS goes from
  0.3664 m to 0.3665 m. Fixed epochs go from 13954 to 13952. On the first
  3000 epochs the positions differ by at most 2.6 cm and the FIX/FLT tags
  are identical. This is a small departure from upstream, which runs a
  separate update.
- **`--batch`:** positions differ by at most 0.4 mm and the FIX flags are
  identical.

The arc-covariance setup now releases each intermediate (linearised graph,
triplets, Jacobian) as soon as the next one is built. The output is
byte-identical, and on 5000 epochs the batch peak drops from 1491 MB to
1312 MB.

The recommended `--hybrid --zupt` took 2276 s on the full run3 before the
slot reuse, which saves another ~1360 s of its sequential pass (peak
3.7 GB, before about 4.2 GB), with <50 cm 99.3% and RMS 0.120 m. The batch
time is spread over the TC float (Huber and Cauchy, 126 s), the TC fix
(104 s), the GNSS-only stage (142 s) and AR (51 s).

Tried and not kept:

- **ISAM2 Cholesky factorization:** it diverges (km errors); the QR that
  upstream uses is needed.
- **COLAMD ordering:** 35% slower than METIS for the same result.
- **Running the GNSS-only stage of `--hybrid` alongside the sequential pass
  on a second thread:** the output is byte-identical, but the run took no
  less time (2364 s; the sequential pass slows down) and peaked at 6.8 GB.

### Where the sequential pass spends its time

The rest of the sequential pass is ISAM2 itself. A stack sample of the first
3000 epochs of run3 (60 samples) splits it as follows:

| Part | Share |
|---|---:|
| `ISAM2::update` | 72% |
| — batch elimination (QR) | 35% |
| — constrained COLAMD ordering | 22% |
| `jointMarginalCovariance` for LAMBDA | 23% |

ISAM2 re-eliminates the whole window on every epoch. It does this whenever an
update touches 65% or more of the variables, a fixed threshold in GTSAM.

Upstream gives every satellite and frequency a new ambiguity variable each
epoch, tied to the previous one by a 0.001 random walk. The 1 s window
therefore holds 300-480 variables, of which about 400 are ambiguities, and
each epoch's factors reach nearly all of them.

Keeping one ambiguity variable per carrier arc (its timestamp refreshed while
it is observed) shrinks the window to about 110 variables and the run time on
those 3000 epochs from 236 s to 130 s. The results get worse, though:

- <50 cm falls from 99.9% to 99.3%.
- The 3D RMS rises from 0.045 m to 0.083 m.

So the per-epoch random walk is doing real work, and it was not kept. The
remaining cost is inside GTSAM's ordering and elimination, which this tree
does not change.
