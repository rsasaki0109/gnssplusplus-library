# Attitude from several antennas on a small vehicle

`gnss multi-antenna` finds roll, pitch and heading of a drone (or any rigid
vehicle) from the L1 carrier phase of several GNSS antennas on it, alone or
with an IMU. No base station and no magnetometer are needed.

```bash
gnss multi-antenna --nav nav.rnx --imu imu.csv --out attitude.csv \
    --obs 0.obs --antenna  0.2,0.2,0  --obs 1.obs --antenna  0.2,-0.2,0 \
    --obs 2.obs --antenna -0.2,-0.2,0 --obs 3.obs --antenna -0.2,0.2,0
```

`--antenna` is the place on the vehicle in metres, x forward, y left, z up. The
output has roll, pitch, heading (forward-right-down in north-east-down), their
standard deviations, and whether the carrier phase was used at that epoch.

**Everything measured on this page is simulated.** No public recording of a
drone with several raw GNSS antennas and an independent attitude was found.

## How it works

- **The shape fixes the integers.** Antennas 0.4 m apart are two wavelengths
  apart, and the pseudorange (about a metre) says nothing about the integer
  ambiguities. But an attitude predicts every carrier phase difference, so the
  integers follow by rounding. The search therefore runs over attitudes, three
  numbers, with every antenna and satellite at once, instead of over integers.
- **Every epoch on its own.** Integers are found again at every epoch, so a
  cycle slip or a satellite lost behind a tilt does no harm afterwards.
- **It refuses.** An attitude is given only if the next best integers fit much
  worse (`--min-margin`) and the best fit is good. A satellite that does not fit
  is left out.
- **The IMU narrows the search**, often to one set of integers, so that three
  satellites still help. The filter has attitude, velocity and the two IMU
  biases; Doppler gives the velocity. Reflections last longer than an epoch, so
  epochs within `--multipath-time` (5 s) count for less.
- Every second the attitude is also found without the IMU; if that disagrees
  three times by more than 10°, the filter starts again.

## Simulating the radio signals

`scripts/analysis/simulate_drone_flight.py` makes a flight: a random smooth
path, the tilt a multirotor needs for it, an IMU with bias and rotor vibration,
and the path of each antenna. [`gnss signal-sim`](signal_simulation.md) turns
each antenna's path into GPS L1 C/A signals:

```bash
python3 scripts/analysis/simulate_drone_flight.py --out flight --seconds 40
gnss signal-sim --nav nav.rnx --motion flight/ant0.csv --gps-week 2324 --tow 187199.5 \
    --duration 40 --antenna-edge-loss 6 --body-reflector 0.05,16 --out 0.iq
gnss signal-rx --iq 0.iq --gps-week 2324 --start-tow 187199.5 --min-phase-lock 0.6 --obs-out 0.obs
```

- `--motion` moves the antenna. With the direction it points to, satellites
  below its own horizon disappear when the vehicle tilts.
- `--body-reflector <m>,<dB>` adds the reflection off the vehicle itself. Each
  antenna gets its own, or the error would cancel between them.
- `--min-phase-lock` makes the software receiver drop satellites that are not in
  lock, and settle the half cycle again from the data bits after every loss.
- `--obs-out` of `signal-sim` writes what the receiver would measure, without
  the samples. It is thousands of times faster and is used for the many flights
  below.

Two 40 s flights with four antennas went through the full chain, samples and
software receiver included. All ten satellites were tracked, through tilts of
29° and 54°. Double differences of the tracked carrier phase agreed with
`--obs-out` to 3.5–5.2 mm RMS for each satellite, 24 mm at most, and no integer
was off (17,000 epochs of satellites and antenna pairs).

| Flight through samples and receiver | Method | Tilt p50 / p95 | Heading p50 / p95 | Angle p95 |
|---|---|---|---|---|
| tilts to 29° | antennas + IMU | 0.28° / 0.52° | 0.18° / 0.39° | 0.59° |
| | antennas | 1.10° / 1.79° | 0.18° / 0.53° | 1.82° |
| | pairs | 1.12° / 1.80° | 0.20° / 0.55° | 1.85° |
| | 2 antennas + IMU | 0.28° / 0.57° | 0.21° / 0.50° | 0.67° |
| | 1 antenna + IMU | 0.25° / 0.57° | 0.46° / 1.48° | 1.58° |
| tilts to 54° | antennas + IMU | 0.29° / 0.57° | 0.34° / 0.99° | 1.11° |
| | antennas | 1.16° / 2.07° | 0.31° / 1.05° | 2.18° |
| | pairs | 1.21° / 2.19° | 0.34° / 1.21° | 2.54° |
| | 2 antennas + IMU | 0.32° / 0.77° | 0.32° / 1.04° | 1.24° |
| | 1 antenna + IMU | 0.30° / 0.77° | 0.23° / 1.35° | 1.53° |

## Comparison

`scripts/analysis/compare_drone_attitude.py` flies the same flights with:

- **antennas + IMU**, **antennas**: this method, with and without IMU.
- **pairs** (`--method baselines`): the integers of every pair of antennas on
  its own, with the known length as constraint; then the largest set of pairs
  that agrees with the shape, and Wahba's problem. This follows the outline of
  [Suzuki et al.](https://arxiv.org/abs/2312.02485); it is not their code.
- **2 antennas + IMU**: the two farthest apart, same filter.
- **1 antenna + IMU**: Doppler and IMU, same filter. It is started at the true
  heading, which a real one does not know.

Ten flights for each condition, seeds 101–110. Settings were chosen on seeds
1–5 only.

The results of these flights are being computed.
