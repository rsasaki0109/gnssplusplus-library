# CPU and memory on small devices

What the positioning tools need, for choosing a board or sharing one with
other work. Measured on an x86-64 cloud machine (one core, GCC, Release build);
no ARM board was measured, so take the CPU times as relative and time your own.
Only the attitude from several antennas was timed on an ARM server (below).

The six PPC drives (3.3 h at 5 Hz, GPS + GLONASS + Galileo + BeiDou + QZSS),
mean per drive, before -> after the changes below:

| Run | CPU time | Peak memory (RSS) |
|---|---:|---:|
| `gnss_solve --preset low-cost` | 53.1 -> 10.3 s | 286 -> 24 MB |
| `gnss_fuse --navi776-tc` (RTK + IMU) | 69.2 -> 14.2 s | 215 -> 42 MB |
| `gnss_spp` | 15.6 -> 2.7 s | 103 -> 30 MB |

RTK took 0.5 % of one core of that machine in real time. `gnss_live` on
`tests/fixtures/realtime_stress` (201 rover epochs of RTCM3) peaked at 7.2 MB,
27.6 MB before the first two changes.

## Attitude from several antennas

`gnss multi-antenna-live` on GitHub's ARM64 runner (Neoverse N2, a server processor), simulated u-blox data of
four antennas at the corners of a square, GPS + Galileo, 10 satellites, 10 epochs a second for 20 s over local TCP:

| Side of the square | Share of one core | Delay: median | Largest | Epochs skipped | Memory |
|---|---:|---:|---:|---:|---:|
| 0.4 m | 2.8 % | 2.6 ms | 5.4 ms | 0 of 200 | 4.7 MB |
| 0.4 m, with `--status` (connection check) | 11.7 % | 2.7 ms | 3.0 ms | 0 | 4.9 MB |
| 0.4 m, with IMU | 1.7 % | 1.4 ms | 5.4 ms | 0 | 4.8 MB |
| 1 m | 12.4 % | 12 ms | 13 ms | 0 | 6.5 MB |
| 2 m | 47.5 % | 47 ms | 51 ms | 0 | 11.8 MB |
| 2 m, `--max-tilt 20` | 22.3 % | 22 ms | 24 ms | 0 | 4.8 MB |
| 2 m, with IMU | 5.4 % | 5.3 ms | 49 ms | 0 | 11.7 MB |

The delay is from the first data of an epoch to its row, without the serial line or radio. A Raspberry Pi or a
flight computer is probably slower than this processor, by how much was not measured: at 2 m without an IMU there is room for a
factor of two only. Without an IMU the search grows fast with the distance between the antennas; `--max-tilt` for
vehicles that stay level, an IMU, or fewer epochs a second make it lighter.

Before a table of lower bounds by direction was added to the search, the 2 m square took 143 ms per epoch, more than the
100 ms there are, and 53 of 200 epochs were skipped; now it takes 46 ms, and 1 m 11 instead of 21 ms. The solutions are the same.

To time your own board: `python3 scripts/ci/attitude_speed.py` (needs numpy; build `gnss_multi_antenna_live` and
`gnss_signal_sim`).

## Running for weeks

`gnss_live` fed over TCP with a new ephemeris of every satellite in each pass
(`scripts/ci/live_memory_soak.py`), before -> after it began to drop
ephemerides 6 h past their reference time, none of which it could still use:

| Run | Memory at the end |
|---|---:|
| 50 days of data time, 600 passes of 3 s | 22.8 -> 6.6 MB, flat |
| 6 days of data time, 180,900 epochs | 8.3 MB, flat |

Before, every ephemeris received stayed in memory twice. The solutions
of a 200 h run are the same to the byte. `tests/test_live_memory.py` guards both the peak and
the growth. Limits of the check: GPS-only RTCM3, not a `--rover-ubx` or
serial source, and data time passes faster than on a receiver.

The solution file keeps growing: at 5 Hz some 75 MB per day, which
counts on a small disk.

## What changed

- **RTK state.** The filter holds the tracked satellites only: 5 + 4 per
  satellite states, not 1541. Its covariance was 19 MB on its own.
- **Satellite-state memo.** The epoch-by-epoch tools keep at most 2048 entries
  (0.3 MB) instead of one per satellite and epoch. A C++ program that runs for
  long sets this itself with
  `NavigationData::setSatelliteStateCacheLimit(NavigationData::kSequentialStateCacheLimit)`;
  the library default is still unlimited.
- **Repeated work.** The receiver's geodetic frame and standard atmosphere are
  computed once per position, not once per satellite, and the innovation
  variances only when the Student-t front end uses them.
- **One SPP per RTK epoch.** The re-seed of the kinematic filter takes the SPP
  already solved for the epoch instead of solving it again.
- **RAIM/FDE candidates.** SPP solved the position again without each satellite
  in turn in every epoch. It now solves only the candidates that the
  improvement thresholds could accept.
- **Kalman update.** Products use the non-zeros of the design matrix, about
  seven per row, and the covariance update a Cholesky factor.
- **RTCM files.** They are read block by block, not whole: `gnss_live` on a
  30-minute five-constellation recording needs 8 MB, not 22 MB. A named pipe
  is now solved while it is written, not after it closes.
- **Text input.** RINEX and IMU CSV numbers that are plain decimals skip
  `strtod()`.

## Effect on the solutions

- `gnss_spp`: none, the output of the six drives is byte-identical.
- `gnss_solve` (low-cost, coverage, urban and `--combined` settings): the fix
  rate, correct and wrong FIX, official score and error percentiles are
  unchanged. The Kalman update differs in rounding only: every epoch kept its
  status and positions moved by at most 0.1 mm.
- `gnss_fuse --navi776-tc`: within the run-to-run spread. This setting amplifies
  tiny differences on Tokyo run1 and run3, so it needs the nine members of
  `scripts/analysis/ppc_fuse_spread.py`. Correct FIX / wrong FIX, mean ± SD:

| Run | Two SPP per epoch | One SPP | One SPP, new RAIM/FDE and Kalman update |
|---|---:|---:|---:|
| tokyo/run1 | 73.14 ± 2.27 / 7.15 ± 2.33 | 71.19 ± 2.12 / 7.54 ± 2.76 | 73.60 ± 1.83 / 6.81 ± 2.41 |
| tokyo/run2 | 81.39 ± 1.24 / 2.89 ± 1.15 | 81.37 ± 1.16 / 2.84 ± 0.99 | 81.52 ± 0.85 / 2.80 ± 1.00 |
| tokyo/run3 | 76.06 ± 2.47 / 5.60 ± 1.18 | 76.53 ± 3.30 / 5.27 ± 1.62 | 77.90 ± 1.69 / 4.84 ± 1.44 |

The Nagoya runs score the same in all three; the last column was checked there
with the nominal lever arm only.

## Settings

- Configure with `-DCMAKE_BUILD_TYPE=Release`. CMake's default build type is
  empty, which leaves everything but the RTK / SPP core unoptimized.
- Build only the tools you run, without the Python module:
  `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DGNSSPP_BUILD_PYTHON_BINDINGS=OFF`,
  then `cmake --build build --target gnss_live`. Stripped, `gnss_live` is 2.6 MB.
- `gnss_solve` collects its solutions until the end, so its memory still grows
  slowly with the length of the recording. `gnss_live` is the tool for
  open-ended runs.
