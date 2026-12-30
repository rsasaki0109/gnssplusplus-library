# Five real antennas on a turning platform

40 s of a real recording, Moscow, 2 August 2023, GPS time 20:06:28 to 20:07:08: a wooden platform turned through
90° with five antennas on it. GPS week 2273, time of week 331588 to 331628.

- **Source**: supplement of F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761, <https://doi.org/10.3390/s25216761>,
  licensed [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
- **Changes**: cut to 40 s, one epoch every 0.5 s, only C1C L1C D1C S1C of GPS and Galileo, header shortened. No
  measurement was altered. Made by `scripts/analysis/cut_turntable_sample.py` (`--start 331588 --end 331628 --step 0.5`)
  from the files after `crx2rnx`.
- `igs.nav`: broadcast ephemerides of the International GNSS Service (IGS) for these satellites, within two hours.

| File | Antenna | Forward, left, up (m) |
|---|---|---|
| `ant1.obs` | A1 | 0, 0, 0 |
| `ant2.obs` | A2 | 0.8754, 0, 0.004 |
| `ant3.obs` | A3 | 0.8777, -0.315, 0.0023 |
| `ant4.obs` | A4 | 0.0007, -0.315, 0.0063 |
| `ant5.obs` | A5 | 0.2892, -0.157, 0.0985 |

There is no true attitude with it. `gnss multi-antenna` gives 80 of the 81 epochs and a change of heading of 89.7° between
the medians of the first and the last 8 s (89.9° between those of the five minutes before and after the turn). `web/drone.html` shows it as its second sample, and the WebAssembly smoke test
runs it.
