# A simulated drone flight with four antennas

40 s, tilts to 54 degrees, no real drone. GPS week 2324, time of week 187199.5 to 187239.5, near Tokyo; satellites from
`tests/fixtures/signal_sim/base.nav`. Made as described in `docs/multi_antenna_attitude.md` ("Simulating the radio signals"):
`scripts/analysis/simulate_drone_flight.py --seed 106 --agility 2 --seconds 40`, then GPS L1 C/A samples of every antenna with
`gnss signal-sim` (reflection off the body included) and the software receiver `gnss signal-rx`.

| File | Contents |
|---|---|
| `ant1.obs` to `ant4.obs` | RINEX 3.04 of the receiver at each antenna, 10 Hz: front left, front right, rear right, rear left, 0.2 m forward or back and 0.2 m to the side |
| `imu.csv` | Simulated IMU, 200 Hz, with bias and rotor vibration (x forward, y left, z up) |
| `truth.csv` | Attitude of the simulation at 10 Hz: roll, pitch, heading (forward-right-down in north-east-down) |

`web/drone.html` opens with it, and the WebAssembly smoke test compares its result with the native tool.
