# CPU and memory on small devices

What the positioning tools need, for choosing a board or sharing one with
other work. Measured on an x86-64 cloud machine (one core, GCC, Release build);
no ARM board was measured, so take the CPU times as relative and time your own.

| Run | CPU time | Peak memory (RSS) |
|---|---:|---:|
| `gnss_live`, 201 rover epochs, GPS, RTCM3 | 0.24 -> 0.12 s | 27.6 -> 7.2 MB |
| `gnss_fuse` RTK + IMU, the same drive | 0.29 -> 0.14 s | 27.9 -> 8.0 MB |
| `gnss_solve` RTK, 3001 epochs, GPS + Galileo + QZSS | 5.7 -> 2.3 s | 69 -> 13 MB |
| `gnss_spp`, 3001 epochs | 1.0 -> 0.5 s | 22 -> 11 MB |
| `gnss_ppp --kinematic`, 3001 epochs | 2.2 -> 2.0 s | 35 -> 12 MB |

Before -> after the changes below, which leave the solutions byte-identical.
The first two rows are `tests/fixtures/realtime_stress`; the others a 600 s,
5 Hz `gnss city-rtk-sim` drive (the Nishi-Shinjuku command in
[City RTK integrity](city_rtk_integrity.md)). RTK rows use `--preset low-cost`.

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

## Settings

- Configure with `-DCMAKE_BUILD_TYPE=Release`. CMake's default build type is
  empty, which leaves everything but the RTK / SPP core unoptimized.
- Build only the tools you run, without the Python module:
  `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DGNSSPP_BUILD_PYTHON_BINDINGS=OFF`,
  then `cmake --build build --target gnss_live`. Stripped, `gnss_live` is 2.6 MB.
- `gnss_solve` collects its solutions until the end, so its memory still grows
  slowly with the length of the recording. `gnss_live` is the tool for
  open-ended runs.
