# Attitude from several antennas on a small vehicle

`gnss multi-antenna` finds roll, pitch and heading of a drone (or any rigid
vehicle) from the L1 carrier phase of several GNSS antennas on it, alone or
with an IMU. No base station and no magnetometer are needed.

<video src="../attitude_overview.mp4" poster="../attitude_overview.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas above a town, a green frame showing its computed attitude. Time stops, and the attitudes that fit the signals fall from endlessly many to five, two and one as satellites are added. Its antennas are switched off one after another and the frame stays on the drone. On a workbench two swapped antenna cables are named and put right. Five antennas on a stand turn by 90 degrees, computed from a real recording as 89.7 degrees"></video>

[Film](attitude_overview.mp4) (32 s, no sound): an overview of this page. Flight and cables are simulated, the turn at the end is
[a real recording](#one-real-recording) on the ground (F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761, CC BY 4.0, thinned out; the stand is made up); no real drone
has been tried yet. The number of attitudes that fit was counted as in the
[browser page](https://rsasaki0109.github.io/gnssplusplus-library/app/antennas.html), it is not an output of the command. Building shapes:
MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0; the rest of the town is made up. Made with `scripts/promo/overview/`.

```bash
gnss multi-antenna --nav nav.rnx --imu imu.csv --out attitude.csv \
    --obs 0.obs --antenna  0.2,0.2,0  --obs 1.obs --antenna  0.2,-0.2,0 \
    --obs 2.obs --antenna -0.2,-0.2,0 --obs 3.obs --antenna -0.2,0.2,0
```

`--antenna` is the place on the vehicle in metres, x forward, y left, z up. The
output has roll, pitch, heading (forward-right-down in north-east-down), their
standard deviations, and whether the carrier phase was used at that epoch.

<video src="../drone_waves.mp4" poster="../drone_waves.jpg" controls muted playsinline preload="metadata" width="100%" aria-label="A drone with four antennas above a town of towers: wave fronts 19 cm apart pass its antennas one after the other, the attitudes that fit fall from endlessly many to five, three and one as satellites are added, then the computed attitude follows the drone in flight"></video>

[Film](drone_waves.mp4) (33 s, no sound): the simulated flight with tilts to 54° [below](#simulating-the-radio-signals),
solved by the four antennas without IMU. Wave spacing and drone are to the same scale, the waves are far slower than real. The town has no part in the computation:
building outlines and heights are from Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0, the rest is made up.
The number of attitudes that fit was counted for the film, it is not an output of the command. Made with
`scripts/promo/drone_waves/`.
[Try it yourself](https://rsasaki0109.github.io/gnssplusplus-library/app/antennas.html): tilt the drone and choose the satellites, or
[compute an attitude in the browser](https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html) from this flight, a
piece of the real recording or your own files.

**The flights on this page are simulated.** No public recording of a drone with
several raw GNSS antennas and an independent attitude was found. The method
without IMU was tried on [one real recording](#one-real-recording), a turntable
on the ground, which has no independent attitude either.

To try it yourself: [what to buy, where to put it, how to check it](multi_antenna_hardware.md).

## How it works

- **The shape fixes the integers.** Antennas 0.4 m apart are two wavelengths
  apart, and the pseudorange (about a metre) says nothing about the integer
  ambiguities. But an attitude predicts every carrier phase difference, so the
  integers follow by rounding. The search therefore runs over attitudes, three
  numbers, with every antenna and satellite at once, instead of over integers.
- **The search is short enough for real time.** The attitudes tried lie so close that no antenna moves by more than about 4.5 cm
  from one to the next: some 40 000 for a 0.4 m frame, 190 000 for the 0.9 m platform below. A rough cost in
  single precision rules out nearly all of them. Without IMU, on one core of the machine used here, an epoch of four antennas on the
  frame takes about 2 ms and an epoch of five on the platform 7 ms.
- **Every epoch on its own.** Integers are found again at every epoch, so a
  cycle slip or a satellite lost behind a tilt does no harm afterwards.
- **It refuses.** An attitude is given only if the next best integers fit much
  worse (`--min-margin`) and the best fit is good. A satellite that does not fit
  is left out. Without an IMU it is also refused when the antennas with
  measurements lie on a line, for example because only two are left.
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

Angle error, 95th percentile over all epochs of the ten flights:

| Condition | antennas + IMU | 2 antennas + IMU | 1 antenna + IMU | antennas | pairs |
|---|---|---|---|---|---|
| open sky | **0.47°** | 0.56° | 0.95° | 1.76° | 1.74° |
| open sky, aggressive | **0.42°** | 0.46° | 0.70° | 1.82° | 1.82° |
| open sky, hovering | 0.93° | **0.88°** | 2.09° | 1.78° | 1.78° |
| strong reflections | **0.45°** | 0.48° | 0.69° | 3.19° | 3.17° |
| 5 satellites | **0.47°** | 0.51° | 0.71° | 2.14° (72 % of epochs), 1 wrong | 2.38° (96 % of epochs), 5 wrong |
| 4 satellites | **0.52°** | 0.79° (94 % of epochs) | 0.83° | 2.37° (15 % of epochs) | 3.26° (81 % of epochs), 39 wrong |
| small frame (0.2 m) | **0.63°** | 0.72° | 0.96° | 3.51° | 3.48° |
| 6 antennas | **0.43°** | 0.49° | 0.96° | 1.31° | 1.30° |

*wrong*: epochs more than 10° off. Full table with tilt and heading: run the script.

What this says:

- **Antennas + IMU had the lowest p95 in seven of the eight conditions.** It was
  better than one antenna + IMU in 73 of 80 flights, and than both methods
  without IMU in all 80.
- **The lead over two antennas + IMU is small** with many satellites: 0.42–0.63°
  against 0.46–0.72°, better in 63 of 80 flights. It grows with four satellites
  (0.52° against 0.79°, which had an attitude at only 94 % of the epochs).
- **Hovering is a tie** with two antennas + IMU (0.93° and 0.88°). Reflections stay
  the same for minutes there and tilt the attitude; one antenna + IMU has the
  better tilt (p95 0.55° against 0.93°) but loses the heading (2.06° against 0.14°).
- **Without IMU this method is not more accurate than pairs.** Both are limited by
  the reflections. It is safer with few satellites: 1 wrong epoch against 44 with
  five and four satellites, by refusing more (72 % against 96 %, and 15 % against
  81 % of the epochs).

`scripts/promo/render_drone_attitude.py` draws the flight with tilts to 54° and
one with four satellites as a video: the satellites the tilted antennas lose, the
phases at each antenna and the error of all five methods.

### Against a magnetometer

Most drones find their heading with a magnetometer. `scripts/analysis/compare_magnetometer.py` flies 60 new flights of 120 s
(seeds 301–320, three kinds) with one: an error-state filter of IMU, magnetometer and the velocity of one receiver, with the
Earth's field and the offset of the magnetometer among its states. It is written for this comparison, it is not the filter of an
autopilot. Two settings were chosen on seeds 1–5: *trusting*, the best in a clean field, and *cautious*, the best on average over all fields.
The antennas run in `gnss multi-antenna-live`. Angle error, 95th percentile:

| Method | Magnetic field | hovering | calm | aggressive |
|---|---|---|---|---|
| 4 antennas + IMU | any | **0.74°** | **0.47°** | 0.41° |
| 2 antennas + IMU | any | **0.72°** | 0.53° | 0.43° |
| 1 antenna + IMU | any | 2.38° | 0.79° | 0.53° |
| magnetometer, trusting | clean | 1.07° | 0.55° | **0.39°** |
| | motors 5 % | 3.25° | 0.73° | 0.73° |
| | motors 30 % | 94° | 34° | 70° |
| | steel | 13.0° | 0.98° | 0.53° |
| magnetometer, cautious | clean | 2.19° | 0.70° | 0.43° |
| | motors 5 % | 2.72° | 0.75° | 0.45° |
| | motors 30 % | 8.77° | 1.54° | 0.83° |
| | steel | 2.23° | 0.70° | 0.43° |

The same flights without any satellite from 40 s to 100 s, rows of those 60 s:

| Method | Magnetic field | hovering | calm | aggressive |
|---|---|---|---|---|
| 4 antennas + IMU | any | 5.23° | 3.18° | 3.00° |
| magnetometer, trusting | clean | **2.85°** | **0.79°** | **0.70°** |
| | motors 5 % | 3.30° | 0.91° | 1.16° |

- **In a clean field and in motion a magnetometer is as good**: 0.39–0.55° against 0.41–0.47°, and it needs one receiver, not four.
- **Antennas win while hovering** (better in all 20 flights in every field) and **wherever the field is disturbed**. They do not feel it at all.
- **Without satellites the magnetometer wins** in a clean or slightly disturbed field. The antennas leave the IMU on its own.
- The two fail for different reasons, so a drone gains from having both. `gnss multi-antenna` does not take a magnetometer.

*Motors*: a field of the motor currents, fixed to the body, 5 % or 30 % of the Earth's while hovering and growing with thrust; ArduPilot
calls [less than 30 % acceptable](https://ardupilot.org/copter/docs/common-compass-setup-advanced.html) (measured at 50–75 % throttle). No
compensation for the current is applied, which autopilots offer. *Steel*: a dipole 5 m beside the middle of the path, at most 10 µT, a value chosen here and not measured.
After calibration 0.3 µT of offset and 0.5 % of scale are left, and a sample has 0.3 µT of noise. The magnetometer's filter gets the exact
Earth's field to start with and a velocity with white noise only, which favours it. The errors above 30° come from a filter that goes on
trusting a bad compass; autopilots have checks to reject one. IMU, magnetometer and radio signals are simulated.

### Between towers

<video src="../city_flight.mp4" poster="../city_flight.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas flies between towers. Blue lines are signals that arrive straight, yellow ones come off a wall. A pink frame, the computed attitude, jumps 64 degrees away from the drone. Then the same flight again without the reflections, now red: a green frame stays on the drone, never more than 1.3 degrees off. At the end: of 200 flights in two other cities 74 went over 10 degrees wrong with all signals, 3 without the reflections."></video>

[Try it in the browser](https://rsasaki0109.github.io/gnssplusplus-library/app/echo.html): the same flight with and without the reflections.

[Film](city_flight.mp4) (24 s, no sound), all simulated: a made-up flight, picked because it goes wrong, between the buildings of Nishi-Shinjuku, GPS and Galileo L1, four antennas 0.4 m apart and an IMU.
`signal-sim --city-model` lets walls block and reflect the signals of each antenna; `multi-antenna --imu` computes the attitude. Ten flights with other weaving and noise,
largest error of each:

| Flight | 0 (film) | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|---|
| all signals | 63.8° | 42.2° | 3.1° | 63.6° | 63.0° | 70.4° | 1.7° | 2.4° | 2.8° | 72.4° |
| `--min-cn0 38` | 1.9° | 2.4° | 1.6° | 2.9° | 1.6° | 2.2° | 1.9° | 2.0° | 3.8° | 3.8° |
| `--reflections drop` | 1.2° | 1.2° | 1.1° | 1.0° | 1.6° | 1.0° | 1.3° | 0.8° | 1.1° | 1.5° |
| reflections 80 dB down | 1.2° | 1.1° | 1.2° | 1.0° | 1.7° | 1.0° | 1.2° | 0.8° | 1.1° | 1.4° |

So the reflections are the cause. Both remedies were tuned on these flights; the 38 dB-Hz depend on the antenna and receiver. The vehicle stands still for the whole
time the gyro bias is taken from. Where it lifts off 3.5 s earlier and already moves in that time, `--min-cn0 38` went
64.8° wrong in one flight of the ten; `--reflections drop` sees the vehicle move, and all were within 2.1°. Same streets and satellites every time, one bounce, flat walls; not tried in a real city.

**Experimental: `--reflections drop`** (with `--imu`, also in `multi-antenna-live`) leaves out each satellite whose Doppler or carrier phase does not fit the prediction,
and takes a first or a different attitude only after it was found five times in a row, and the first one only if it is far better than the next best, so that it comes a little later. On 160 simulated flights in Hong Kong
and Singapore that were not used to build it, 3 went more than 10° wrong (17° at most) instead of 71, and the usual (median) 95 % error fell from 7.5 to 1.1°. An attitude is
there for 88 % of the time instead of 94 %. If the vehicle moves before the 2 s of rest are over, only the rest until
then counts, and while most satellites do not fit, the reported deviation grows. `--reflections-out left.csv` (not in the live tool) lists which satellites were left out at each epoch; in the film 95 % of those received only off a wall,
but also 29 % of those received straight. It is off by default: it
[passed its fourth holdout](multi_antenna_reflections_holdout.md) after missing two and passing one in part, still about 2 ordinary flights in 100 go wrong, and no real flight among buildings was tried.

With real signals, but in the open and with a **simulated IMU**, it does no harm: see [below](#leaving-reflections-out-of-it). With two antennas the first attitude is asked for less, as one baseline
rarely gives more; of 80 of the simulated flights 6 then went over 10° wrong, 11 if it is not asked for more at all.

Made with `scripts/promo/city_flight/`, the other flights with `scripts/analysis/study_city_flights.py`. Buildings: Project PLATEAU (Shinjuku), MLIT, modified, CC BY 4.0; their windows, the streets, cars and trees and the town around them are made up.

## One real recording

Kapralov and Kozlov published the observations of
[their paper](https://doi.org/10.3390/s25216761) (Sensors 2025, 25(21):6761, CC BY 4.0):
five antennas on a wooden platform 0.9 m by 0.3 m, Moscow, 2 August 2023. It stands still
seven times, for up to 28 min, with three turns of 90° one way and three back. A1 and A2 share a NovAtel
receiver, A5 has another, A3 and A4 a Javad each, whose clocks were 0.3 ms off at
the start. Ephemerides: IGS broadcast file of that day. Used here: GPS and Galileo L1/E1,
one epoch per second, all options at their defaults, no IMU.

<video src="../real_antennas.mp4" poster="../real_antennas.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A wooden board with five antennas turns on a stand above a compass rose while its computed heading counts from 63 to 153 degrees. Then waves from one satellite sweep over the antennas, and six quarter turns in two hours appear as steps in a chart."></video>

[Film](real_antennas.mp4) (21 s, no sound): the turns as they were computed. Stand, board and antennas are drawn, only the places of the
antennas are given. The recording is that of Kapralov and Kozlov, thinned out. Made with `scripts/promo/real_antennas/`.

There is **no true attitude** with it, so this shows whether the integers are
right and how much the result scatters, not its error. Over 7732 s of standstill:

| Antennas | Method | Attitude given | More than 10° off the median of its standstill | Deviation p95, roll / pitch / heading |
|---|---|---|---|---|
| all five | antennas | 99.9 % | 0 | 1.7° / 0.6° / 0.3° |
| | pairs | 99.8 % | 0 | 1.9° / 0.7° / 0.4° |
| A1 A2 A3 A4 | antennas | 99.7 % | 0 | 2.1° / 0.7° / 0.3° |
| A1 A2 A5 | antennas | 96.1 % | 11 | 2.3° / 0.8° / 0.4° |
| | pairs | 94.6 % | 5 | 2.3° / 0.8° / 0.4° |
| A3 A4 A5 | antennas | 93.7 % | 3 | 2.6° / 1.0° / 0.6° |

A5 was switched on 5 min after the start, which costs the groups of three about 4 %.
The table was computed again after satellites whose half cycle is still open are left out, which gave an attitude more often.

- **The turns come out as 90°**: 89.7° to 90.2° with all five antennas. How exact the
  turns of the platform were is not known. The first heading, 333.0°, agrees with the -27.1° of the paper.
  Before the first turn the board was turned by 90° and straight back; the solution shows that too.
  During the turns up to 6 s pass without an answer.
- **Two groups of antennas that share only one** (A1 A2 A5 and A3 A4 A5) were
  more than 10° apart at one of 7231 common epochs. The median difference was 0.7° in pitch and 0.2° in heading, but
  2.1° in roll, and up to 4° for a whole standstill: reflections and the phase centres of
  three antenna types stay the same while the platform stands. Across 0.3 m, 1 cm is 2°.
- **The stated uncertainty is for the scatter, not for that.** Within a standstill 83 to
  90 % of the epochs were inside one sigma, 98 % or more inside two. The constant part comes on top.
- **Pairs did as well with five antennas**: no wrong epoch and an attitude as often. With
  three antennas they gave one slightly less often.
- **A fault was found.** Whenever only two of the antennas had data, the search still
  gave an attitude, with any roll: 272 wrong epochs with A1 A2 A5, most of them before A5 was
  switched on. The simulated flights never had that. Such epochs are refused now, also in the check
  that restarts the filter with IMU. The table is with the correction.

`scripts/promo/render_real_antennas.py` draws the turns, and the two antennas before and after the correction, as a video.

### Leaving reflections out of it

`--reflections drop` needs an IMU and this recording has none, so one is simulated from the attitude that the five antennas give. That cannot show that it helps, and the turns are followed partly because
the IMU knows them; it does show what `drop` makes of real signals, and whether it starts. The IMU of this table keeps the same tilt all the time, although reflections make the antennas
say up to 4° more or less from one standstill to the next: the harder of two cases tried. Errors are against the five antennas without IMU; heading is the largest, turns included. The 86 starts are 100 s apart.

| Antennas | `--reflections` | Attitude given | Deviation p95, roll / pitch / heading | Heading, largest | Left out per epoch | Starts, median and longest wait |
|---|---|---|---|---|---|---|
| all five | keep | 100.0 % | 1.4° / 0.9° / 0.3° | 1.0° | - | 86 of 86, 3 s, 3 s |
| | drop | 99.9 % | 1.5° / 0.9° / 0.3° | 1.1° | 0.27 of 15.7 | 86 of 86, 7 s, 11 s |
| A1 A2 A5 | keep | 100.0 % | 2.2° / 0.9° / 0.4° | 8.6° | - | 86 of 86, 3 s, 7 s |
| | drop | 99.9 % | 2.2° / 1.0° / 0.4° | 1.1° | 0.27 of 15.6 | 86 of 86, 7 s, 13 s |
| A1 A2 | keep | 99.9 % | 2.3° / 1.1° / 0.4° | 1.9° | - | 86 of 86, 3 s, 7 s |
| | drop | 99.8 % | 2.3° / 1.1° / 0.4° | 1.0° | 0.25 of 15.5 | 86 of 86, 7 s, 11 s |

No start was more than 10° wrong. Made with `scripts/analysis/study_reflections_turntable.py`. It also found a mistake, now repaired: two antennas had often not started within 90 s.

## A map of what the vehicle adds

Signals reflected off the vehicle itself, the phase centres of the antennas and errors of their places shift the carrier phase by some
millimetres that depend only on where in the vehicle's frame the signal comes from. More satellites do not average that out, but one recording can
find it:

```bash
gnss multi-antenna ... --imu imu.csv --antenna-map-out map.csv --out first.csv   # a flight that turns and tilts, 40 s or more
gnss multi-antenna ... --antenna-map map.csv --out later.csv                     # the same vehicle, with or without the IMU
```

<video src="../antenna_map.mp4" poster="../antenna_map.jpg" controls muted playsinline preload="metadata" width="360" aria-label="Above a town, signals reach the antennas of a drone directly and off reflecting faces below them. Then a coloured dome grows above each antenna while two minutes of flight are recorded. In another flight a beam aimed at a target 50 m away by the computed attitude scatters less with the map than without."></video>

[Film](antenna_map.mp4) (20 s, no sound), all simulated: the domes are the map from ever longer parts of one recording, each computed anew, with their
relief exaggerated. The vehicle shown is the one of the twelve below that is nearest to their common figures. The town is only a
background. Building outlines and heights: Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0; the rest of it is made up. Made with
`scripts/promo/antenna_map/`.

The map has spherical harmonics up to degree 8 for every antenna. How fine it is decides what best foretells parts of the recording that were
left out; if nothing does, there is no map. It holds for the same antennas at the same places, until something on the vehicle is moved.
Make it with an IMU where you can: from the antennas alone it leaves a constant lean of the vehicle open, 0.4 to 1.6° on simulated boards of 0.4 m. The
[field test](antenna_field_test.md) finds that lean without an IMU.

**Simulated**, 12 vehicles with four antennas on 0.5 m by 0.4 m, GPS only, the reflecting plane leaning by 25° another way below every antenna,
the map from a flight of 2 min an hour earlier (`scripts/analysis/study_antenna_phase_map.py --lean-deg 25`):

| Angle error, 95 % (median) | Without a map | With the map | Nothing to correct in the simulation |
|---|---|---|---|
| Antennas only | 1.80° (0.97°) | 0.64° (0.33°) | 0.56° (0.27°) |
| With IMU | 0.58° (0.25°) | 0.46° (0.21°) | 0.45° (0.20°) |

**Real**, the recording above: for each of the seven standstills the map came from the other six
(`scripts/analysis/study_antenna_map_turntable.py`). There is no true attitude, so this is how far two groups of three antennas that share only one, A1 A2 A5 and
A3 A4 A5, are apart:

| Apart, median (95 %) | Roll | Pitch | Heading |
|---|---|---|---|
| Without a map | 2.16° (5.1°) | 0.63° (1.8°) | 0.24° (0.7°) |
| With the map | 1.41° (4.6°) | 0.52° (1.6°) | 0.29° (0.7°) |

So on real signals it helped far less: a third less in roll, nothing in heading, and one standstill stayed 3.6° apart. A map of degree 1,
which only moves the antennas by some millimetres, did as well there. The board never tilted and stood in four headings only, and
reflections off the ground stay with the ground, not with the board. Whether a real drone gains what the simulated one does is open.

`gnss multi-antenna-live --antenna-map map.csv` takes the same file and gives what `gnss multi-antenna` gives from a recording. The
epoch is solved again near its first answer, which adds some 1 to 2 ms (Intel Xeon, 2.3 GHz; `scripts/ci/attitude_speed.py`).

`--antenna-map-out map.csv` works live too: the map is written when the run is ended with Ctrl-C. It takes about 1 ms more per epoch and some
30 MB with four antennas.

### Arms that bend, antennas whose phase centre wanders

<video src="../flexible_frame.mp4" poster="../flexible_frame.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas above a town. One of its arms bends up and a line frame, the computed attitude, leaves the drone by two to three degrees. All four arms bend alike and the frame lies on the drone. Then the points where the antennas receive wander and the frame is off by some four degrees, until a map from another flight brings it back"></video>

[Film](flexible_frame.mp4) (23 s, no sound), all simulated: one of the vehicles below, computed from the four antennas alone. Bends, wandering centres and the
lean of the computed frame are drawn four times as large, the figures are as computed. The film leaves out the reflections off the vehicle, so its figures
differ from the table's: 95 % within 0.57° as designed, 3.13° with one arm, 0.58° with all arms, 5.38° with wandering centres and 0.64° with the map too.
Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0; the rest of the town is made up. Made with `scripts/promo/flexible_frame/`.

**Simulated**, 12 vehicles with four antennas on 0.4 m by 0.4 m, GPS only, reflections off the vehicle as [above](#comparison), flights with tilts to
some 50°, the map from a calmer flight of 2 min an hour earlier (`scripts/analysis/study_flexible_frame.py`). Angle error, 95 %:

| | Antennas | Antennas, map | With IMU | With IMU, map |
|---|---|---|---|---|
| As designed | 1.88° | 0.63° | 0.45° | 0.42° |
| All four arms bend up by 20 mm in the hover | 1.90° | 0.63° | 0.45° | 0.42° |
| One arm bends, 5 mm | 2.30° | 0.68° | 0.46° | 0.43° |
| One arm bends, 20 mm | 4.12° | 1.16° | 0.52° | 0.45° |
| Phase centres wander by 2 mm RMS | 2.31° | 0.63° | 0.47° | 0.42° |
| 4 mm | 3.14° | 0.65° | 0.51° | 0.42° |
| 8 mm | 5.52° (98 % of epochs, 6 wrong) | 0.68° (98 %, 1 wrong) | 0.65° | 0.43° |

- **Arms that all bend alike do no harm**: only differences of height between the antennas matter. One soft arm does.
- **A map does not take all of a bend away**, for it grows with the thrust and the map is fixed.
- **Hovering, the IMU helps less**: 2.01° with it at 8 mm, 0.52° with the map too.
- The maker of the u-blox ANN-MB gives less than 5 mm for the variation of its L1 phase centre
  ([Wielgocka et al. 2021](https://pmc.ncbi.nlm.nih.gov/articles/PMC8001986)). How much the arms of a drone bend was not found, so the amounts are a choice.
- Left out: vibration, which has [its own section](#rotors-that-shake-the-imu), and arms that swing instead of following the load at once.

Where the map moves the attitude by more than a degree it is read again at the new one. Before, it was read once, and the 8 mm gave 0.96° instead of 0.68°; on
12 other vehicles, looked at only afterwards, 0.88° and 0.69°.

### Rotors that shake the IMU

<video src="../rotor_shake.mp4" poster="../rotor_shake.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas above a town, shaking in slow motion. A chart shows its turning go up and down while the samples of the IMU all fall on the peaks, as if it turned steadily. Then a flight three times with the computed attitude as a line frame: it drifts off the drone by up to six degrees, goes off by four degrees and comes back, and with an IMU that averages stays on the drone. The last picture compares the errors."></video>

[Film](rotor_shake.mp4) (23 s, no sound), all simulated: one of 12 other vehicles at 30 m/s², with `--imu-check` as it was before it also measured the bias again. The shaking is drawn 200 times larger and 40 times slower,
the computed attitude as it is. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0; the rest of the town is made up. Made with `scripts/promo/rotor_shake/`.

[Try it in the browser](https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html#imu=1&shake=30&t=20): one flight, with the vibration and the IMU as you set them.

<video src="../imu_warning.mp4" poster="../imu_warning.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas flies above a town while the line frame of its computed attitude goes off by 8 degrees. The program warns that the IMU does not fit the antennas and time stands still. The flight is rewound, and with the IMU doubted a blue frame stays on the drone"></video>

[Film](imu_warning.mp4) (22 s, no sound): the flight of that page at 30 m/s², all simulated. The program warns 12.5 s after the start, by the rule it had then (now after 8.0 s); computed again with `--imu-check on`, the 95 % error is 1.9° instead of 9.9°
(antennas only: 2.2°). One flight; the table below has twelve. Building shapes as above. Made with `scripts/promo/imu_warning/`.

**Set the IMU to give the mean between its samples, or to filter below half its sample rate.** If it gives its state at one moment, vibration
faster than that comes out as slow turns that are not there, and four antennas with such an IMU are worse than without.

**Simulated**, 12 vehicles, flights and reflections as in the section above, IMU at 200 Hz, two-bladed 10 inch propellers at 85 turns a second in the hover,
so that the blades pass some 200 times a second in the faster parts (`scripts/analysis/study_vibration.py --first 301`). Angle error, 95 %:

| | Antennas | With IMU | With IMU, `--imu-check on` | Warned |
|---|---|---|---|---|
| No vibration | 1.50° | 0.43° | 0.44° | 0 of 12 |
| 15 m/s², IMU gives moments | 1.50° | 4.17° | 2.17° | 10 of 12 |
| 30 m/s² | 1.50° | 8.05° | 1.58° | 12 of 12 |
| 60 m/s² | 1.51° | 12.38° | 1.56° | 12 of 12 |
| 30 m/s², IMU gives means | 1.50° | 0.42° | 0.43° | 0 of 12 |
| Gyro 1 deg/s off once the rotors run | 1.50° | 0.74° | 0.96° | 0 of 12 |
| 3 deg/s | 1.50° | 2.14° | 1.29° | 4 of 12 |
| 13 deg/s | 1.50° | 14.44° | 1.46° | 12 of 12 |

- The samples of this IMU fall exactly on the GNSS epochs. With 12 other vehicles and samples 1 ms after them, as an IMU on its own clock has them, means at 30 m/s² give 0.44°,
  like no vibration (0.42°): the IMU is interpolated to the epoch. Until 2027 it was not, and this gave 5.76°. On six real drives (PPC-Dataset, one antenna, each with six
  choices of every 2nd to 4th IMU sample) that changed little: heading better in 23 of 36, worse in 13, 5.7° on average. How to set up a real one: [Setting up the IMU](multi_antenna_hardware.md#setting-up-the-imu).
- **The antennas hardly notice.** Arms that swing by 3 mm at some 47 Hz cost them 0.3° (with IMU nothing, with the option 0.2°).
- `--imu-check on` (also in `multi-antenna-live`, off by default) compares the IMU with the antennas over the last 8 s and trusts it as much less as they differ.
  If another bias of the gyro explains the difference, it takes that one and trusts the IMU again: with 3 deg/s the error from 20 s on is within 0.81°.
- **It is a safety net, not a cure.** At 15 m/s² the result is still worse than without the IMU, for the turns that are not there change their
  speed all the time and are no bias. With a gyro that is only 1 deg/s off it is a little worse than without the option.
- **Without any option the program warns of an IMU that does not fit** (`multi-antenna` and `multi-antenna-live`, three antennas or more): once the attitude of the antennas
  alone has been too far from the one predicted with the IMU, for 3 s on average. The attitude stays the same. How many of 48 other vehicles it warned of, 40 s each (`--first 901`),
  after the rule had been fixed on 96 more and on other parts of the drives below:

    | | Warned | Until 2027-01-02 |
    |---|---|---|
    | Sound IMU | 0 of 48 | 3 |
    | 8 m/s², IMU gives moments | 16 | 12 |
    | 10 m/s² | 31 | 18 |
    | 15 m/s² | 41 | 34 |
    | 30 m/s² | 46 | 46 |
    | 3 deg/s | 26 | 6 |
    | Axes of the IMU turned by 2 deg | 34 | 34 |

    Mostly 10 to 15 s after the start. **No warning is no proof**, least of all in weak vibration: [check it on the ground](multi_antenna_hardware.md#did-it-work).
    It cannot say which of the reasons it is. Before, the rule compared how far both had turned in 8 s; with `--imu-check on` it still does, as there the attitude keeps to the antennas,
    and may then warn of a sound IMU (2 of 48).
- **The real IMU of a car** raised no false alarm in 22 parts of 3 minutes that had not served to choose the rule (PPC-Dataset; the four antennas that move with it are simulated), nor
  between simulated walls of 30 m. With a false turn of 3 deg/s back and forth added it warned of 17, and of 10 between the walls. **That is fewer than before (22 and 20)**: the slow
  swing stays within the noise of these antennas, and with `--imu-check on` the old rule is there (`scripts/analysis/study_imu_misfit_car.py --later`).
- The warning needs three antennas and does not go with `--reflections drop`: between walls the antennas may be the ones that are wrong.
- The option was tuned on 36 other vehicles: there 1.95° at 15 m/s² (antennas 1.92°), 0.92° at 1 deg/s and 1.59° at 3 deg/s.
- The levels are standard deviations of the accelerometer: [ArduPilot](https://ardupilot.org/copter/docs/common-measuring-vibration.html) calls less than
  30 m/s² normally acceptable and more than 60 m/s² nearly always a problem. The first bending of an [F450 arm](https://dergipark.org.tr/en/download/article-file/4811441)
  was computed at about 47 Hz. How far arms swing, the balance of the rotors, 1.5 kg and the shifts of the gyro are a choice.
- With 60 turns a second the blades stay clear of 200 Hz, and 15 m/s² gives 0.48° with the IMU as it comes (vehicles 1 to 12). Left out: receivers that
  lose signals from vibration.

### Has the vehicle turned and tilted enough?

<img src="../antenna_coverage.jpg" width="720" alt="Under the connection check the page says how much of the sky is covered. For each of four antennas a disc of 92 cells shows from where signals have come; some cells are still empty">

`gnss attitude-view --ubx ...` shows from which directions in the vehicle every antenna has received signals since the start, and whether to
turn or to tilt next. The upper half of the sphere has 92 cells of about the same size; on the page the antenna with the fewest counts, in the table the mean of the four. How that share goes with
the error of another flight, for 216 recordings of 8 to 70 s of 12 simulated vehicles (95 %, antennas only; without a map 1.54° in the median vehicle):

| Cells with signals | Recordings | Error with the map: median | Worst |
|---|---:|---:|---:|
| below 30 % | 35 | 1.16° | 1.64° |
| 30 to 50 % | 43 | 0.99° | 1.81° |
| 50 to 70 % | 32 | 0.91° | 1.50° |
| 70 to 85 % | 34 | 0.83° | 1.19° |
| 85 % and more | 72 | 0.69° | 0.96° |

So the page says "enough" from 85 % on. That took 20 s of brisk flight or 45 s of calm flight; turning with next to no tilt did not get there in 70 s. It is a rule from
simulated reflections: on a real vehicle compare with and without the map. `scripts/analysis/study_antenna_map_coverage.py` makes the table
(`--vehicles 12 --seconds 8 12 20 30 45 70 --out coverage.csv`).

## While the data arrive

`gnss multi-antenna-live` takes the receivers' RTCM 3 streams (`--obs`: MSM and ephemerides, over TCP, NTRIP or serial) or
u-blox data (`--ubx`: RXM-RAWX and RXM-SFRBX, over serial or TCP) and writes a row as soon as an epoch is solved. Three antennas or more, or fewer [with an IMU](#with-an-imu):

```bash
gnss multi-antenna-live --out attitude.csv --reconnect \
    --obs tcp://192.168.1.11:5000 --antenna 0.2,0.2,0 \
    --obs tcp://192.168.1.12:5000 --antenna 0.2,-0.2,0 \
    --obs serial:///dev/ttyACM0?baud=460800 --antenna -0.2,-0.2,0
```

- **Ephemerides** come from the streams or `--nav`. With `--ubx` all receivers together collect them from what the satellites send, which takes
  18 to 48 s from the start for GPS; until then there is no attitude. In RTCM the u-blox ZED-F9P sends none; use `--ubx` ([steps](multi_antenna_hardware.md#step-4-live)).
- **Epochs are put together by their time tag**, which may be off by some milliseconds from one receiver to the next. One is solved when every antenna has sent it, or 0.1 s after the
  first did (`--max-wait-ms`), then with the antennas that came. A receiver that falls silent delays each
  row by that much; one whose connection drops is left out until it is back (`--reconnect`).
- **It does not fall behind.** An epoch more than 1 s late (`--max-lag-ms`) is skipped when a newer one is ready.
  How much of an ARM processor it needs is in [CPU and memory on small devices](edge_devices.md#attitude-from-several-antennas).
- The columns are those of `gnss multi-antenna`, then `antennas` (that had data), `latency_ms`, from the arrival of
  the first antenna's data to the row, and `epoch_age_s` (0 unless `--rate` is used).

No receivers were connected to it yet. It was tried on the two recordings in `tests/fixtures`, converted to RTCM and sent
over TCP on one machine at the pace they were recorded; so the latency has no radio or serial line in it:

| Sent | Epochs solved | Median latency | 95 % |
|---|---|---|---|
| Simulated flight, 4 antennas, 10 Hz | 396 of 396 | 2.1 ms | 3.0 ms |
| The same, antennas up to 90 ms late | 396 of 396 | 48 ms | 78 ms |
| The same, one antenna silent for 10 s | 396 of 396 | 2.2 ms | 102 ms |
| Real recording, 5 antennas, 2 Hz | 80 of 81 | 6.2 ms | 12 ms |

The same epochs are solved as from the files, and with all antennas there the angles are within 0.05° of those: RTCM
rounds the carrier phase to 0.14 mm. To repeat it, for every antenna `k`:

```bash
gnss rtcm-encode --obs ant$k.obs --nav base.nav --out ant$k.rtcm --index ant$k.idx
python3 scripts/analysis/replay_rtcm_streams.py ant1.rtcm ant2.rtcm ant3.rtcm ant4.rtcm --port 5001
gnss multi-antenna-live --nav base.nav --obs tcp://127.0.0.1:5001 --antenna 0.2,0.2,0 ...
```

`scripts/analysis/rinex_to_ubx.py` makes u-blox data from RINEX files in the same way, with receiver clocks off by milliseconds if wanted. The simulated
flight through four simulated serial ports at 460800 baud, without `--nav`: first attitude after 18 s, median latency 3.6 ms with the time
on the line. Only the orbits of five satellites came in one piece, for some are hidden while the drone tilts; so 95 % of the epochs were within 2.9° instead of 2.0° with
all orbits. Collect them before the start.

RTCM has the time of the week only. For a recording give `--nav` or `--gps-week`.

### Watch it in 3D

```bash
gnss attitude-view --demo --open
```

flies the simulated flight again and again: the four receivers and the IMU send over TCP, `gnss multi-antenna-live`
computes, and a page on your own machine (`http://127.0.0.1:8088/`) shows the drone with the computed attitude as a green frame. Switch
antennas and the IMU off there while it flies: with two antennas it goes on, without any on the IMU alone, and with neither the green frame is
gone. The town behind it is scenery. Without a graphics card, or when the picture falls behind, it is drawn with less detail so that the
attitude keeps up.

<video src="../attitude_live.mp4" poster="../attitude_live.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone flies above a town of towers with a green frame, the computed attitude, on top of it. Its four antennas are struck out one after the other and the frame stays; it disappears when the IMU is struck out too and returns with the signals"></video>

[Film](attitude_live.mp4) (21 s, no sound): one simulated flight at real speed, computed by `gnss multi-antenna-live` while the
antennas were switched off one by one. On the IMU alone the attitude stays within 0.6° for 5 s; without the IMU, too, there is none; 0.1 s after
the signals are back it is found again, at first with errors up to 2.2°. That fewer antennas do no worse here is chance: it is a
single flight. The town has no part in it: building shapes from Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0, the rest is
made up. Made with `scripts/promo/attitude_live/`.

For your own receivers, let it read the output:

```bash
gnss multi-antenna-live ... --out - | gnss attitude-view - --antenna 0.2,0.2,0 --antenna -0.2,-0.2,0 --open
```

Or let it run `gnss multi-antenna-live` itself: with `--ubx` or `--obs` it takes the options of that command, and the page then
also has the [connection check](#connection-check). `--save attitude.csv` keeps the rows.

```bash
gnss attitude-view --ubx tcp://192.168.1.11:5000 --antenna 0.2,0.2,0 --ubx ... --antenna ... --open
```

A CSV that is being written works in place of `-`. The picture stays behind the data by one row and the unevenness of their
arrival, 0.1 s at most as a rule. Only this machine can open the page, unless `--host` says otherwise. It needs the source tree (`web/`); an
installed libgnss++ does not have it.

### Connection check

<img src="../connection_check.jpg" width="720" alt="The page says that antennas 1 and 2 seem to be swapped. Below it is a box for each of four antennas with a bar per satellite; the boxes of antennas 1 and 2 are marked in red">

Shown: the simulated flight with the places of two antennas exchanged on purpose, `gnss attitude-view --demo --swapped --open`.

<video src="../attitude_check.mp4" poster="../attitude_check.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A model drone on a stand on a wooden workbench with tools, a cable from each of its four antennas to a receiver. The check tries 24 orders of the antennas, one fits, and it says that 1 and 2 are swapped. The two plugs change places, a green frame, the computed attitude, appears on the drone and follows as it is tilted"></video>

[Film](attitude_check.mp4) (22 s, no sound): one run of 38 s with simulated signals and the real check. It named the two cables 9 s after connecting and
said that all was good 4 s after they were put right; the attitude was then within 1.2° while the drone was tilted. The waiting is shortened, the
tilting is at real speed. Made with `scripts/promo/attitude_check/`.

Once a second the page shows for every antenna its satellites, their strength and whether their orbits are there, and what to
do when something is wrong:

| It says | When |
|---|---|
| nothing arrives, or data stopped | no bytes at all, or none for 2.5 s |
| no measurements | bytes, but no RXM-RAWX or MSM |
| few satellites | fewer than 5 |
| other times | the time tag does not match those of the other antennas |
| weaker than the others | by 6 dB or more in the middle of the satellites they share |
| collecting orbits | known for fewer than 5 satellites |
| swapped, or in another order | another order fits at 80 % of the epochs or more, and clearly better than the places given |
| the IMU does not fit | the [warning](#rotors-that-shake-the-imu) above, until the IMU has fitted for 20 s |
| only one antenna does not fit | the places given fit at 40 % of the epochs at most, and without that antenna at 80 % or more (four or more antennas) |

Swapped antennas and a single one that does not fit take 8 to 10 s to find. The check also looks when there is an attitude, for it can be a wrong one: a square at rest with
opposite corners swapped gave a steady attitude, tilted by 10 to 65°, at about half of the headings tried. In two minutes of a [real recording](#one-real-recording) four
ways of swapping cables were named correctly, and in 24 minutes of it with the right places, for four choices of antennas, nobody was blamed. **What it cannot see:** an order that is the same shape turned, such as all four cables of a square moved on by one. That
gives a good attitude with a wrong heading. With opposite corners of a square swapped it names both pairs, for either fits. Of five antennas or more only pairs are tried.
Compare the heading with a map once.

`gnss multi-antenna-live --status <file>` writes the same as a line of JSON a second (of recordings, one per epoch).

### With an IMU

`--imu` takes the inertial data as lines of text over TCP, a serial port or stdin (`-`): the columns of the IMU file by
their names, or without names GPS time of week (s), GPS week, acceleration x y z (m/s²) and angular rate x y z (deg/s).
**The samples need GPS time**, for example from the pulse per second of a receiver, and have to be [filtered against vibration](#rotors-that-shake-the-imu). As with files, the vehicle stands still for the first 2 s.

```bash
gnss multi-antenna-live --imu serial:///dev/ttyUSB0?baud=460800 --rate 100 --out attitude.csv \
    --obs tcp://192.168.1.11:5000 --antenna 0.2,0.2,0 \
    --obs tcp://192.168.1.12:5000 --antenna -0.2,-0.2,0
```

- **One row per epoch, or with `--rate` rows at the time of the IMU samples.** Those do not wait for the antennas: the
  filter goes back to the time of an epoch when it arrives and forward again over the samples since. They go on while the
  antennas are silent, with growing standard deviations.
- **A gap in the IMU of 0.1 s or more** makes the attitude uncertain, for nobody saw how the vehicle turned. Until it is known
  again there are no rows from the filter; three antennas do without the IMU meanwhile. After 0.5 s or more, three antennas
  give the attitude at once. With one or two it is found from Doppler velocity and accelerometer of the seconds since, whatever
  it was before the gap, and used once its standard deviation is 3° or 1.5 times that from before; then a second antenna joins in.

The simulated flight sent as above, with its IMU at 200 Hz; error against the true attitude from 5 s after the start:

| Sent | Rows | Error median | 95 % | Largest | Latency median |
|---|---|---|---|---|---|
| 4 antennas + IMU, a row per epoch | 379 | 0.47° | 1.11° | 1.6° | 0.4 ms |
| 2 antennas + IMU | 379 | 0.51° | 1.24° | 1.5° | 0.2 ms |
| 4 antennas 150 ms late, `--rate 100` | 3776 | 0.47° | 1.14° | 1.7° | under 0.1 ms |
| 4 antennas, all silent for 5 s, `--rate 100` | 3791 | 0.55° | 1.12° | 1.7° | 0.1 ms |
| 4 antennas, IMU silent for 10 s | 379 | 0.62° | 1.75° | 2.7° | 0.6 ms |
| 2 antennas, IMU silent for 1 s | 357 | 0.58° | 1.31° | 4.1° | 0.3 ms |

The first two are what the files give. The IMU is made up, with noise and constant biases (see the limits below).

### When antennas or the IMU fail

160 simulated runs of 120 s with four antennas on the 0.4 m frame: 40 flights with tilts to about 30° (calm) and 40 to about 55°
(aggressive), each once with constant IMU biases and once with biases that drift (0.01 deg/s and 0.002 m/s² after 1 s, growing with the
square root of time). After 30 s some of the antennas go silent for good. Error from 5 s later to the end, 95 % of the rows,
in brackets its 95 % interval over the flights:

| Goes on with | Calm, constant bias | Calm, drifting bias | Aggressive, constant bias | Aggressive, drifting bias |
|---|---|---|---|---|
| 4 antennas + IMU | 0.35° (0.34–0.36) | 0.47° (0.44–0.50) | 0.32° (0.31–0.33) | 0.41° (0.39–0.42) |
| 3 antennas + IMU | 0.37° (0.36–0.38) | 0.50° (0.47–0.54) | 0.33° (0.32–0.34) | 0.42° (0.40–0.44) |
| 2 antennas + IMU | 0.37° (0.36–0.39) | 0.53° (0.50–0.56) | 0.33° (0.32–0.34) | 0.43° (0.41–0.46) |
| 1 antenna + IMU | 0.47° (0.45–0.50) | 0.70° (0.65–0.75) | 0.36° (0.35–0.37) | 0.49° (0.46–0.53) |
| 4 antennas, no IMU | 1.74° (1.55–1.91) | | 1.80° (1.63–1.94) | |

Losing antennas costs little as long as the IMU is there; losing the IMU costs more. No row was off by more than 10°.

All antennas silent for 60 s, the IMU alone. Error at that moment, median / 95 % of the flights:

| Flights | 1 s | 10 s | 30 s | 60 s | 5 s after the antennas are back |
|---|---|---|---|---|---|
| calm, constant bias | 0.24° / 0.38° | 0.25° / 0.42° | 0.36° / 0.75° | 0.53° / 1.22° | 0.23° / 0.39° |
| calm, drifting bias | 0.30° / 0.52° | 0.48° / 1.08° | 1.01° / 3.61° | 2.39° / 8.03° | 0.28° / 0.58° |
| aggressive, constant bias | 0.20° / 0.39° | 0.29° / 0.48° | 0.39° / 0.83° | 0.63° / 1.51° | 0.20° / 0.36° |
| aggressive, drifting bias | 0.22° / 0.43° | 0.45° / 0.94° | 0.86° / 2.70° | 1.74° / 6.24° | 0.24° / 0.47° |

The IMU silent for 3 s, all 160 runs:

| Antennas meanwhile | Rows again after, at most | Largest error in the 10 s after | Runs off by > 10° then |
|---|---|---|---|
| all four silent as well | at once | 2.5° | 0 |
| 2 | 2.5 s | 5.2° | 0 |
| 1 | 2.8 s | 5.2° | 0 |

These are seeds 201–240, not used for tuning; the last table is from a second run of them, after the way back with one or two
antennas had been changed on seeds 1–16. Seeds 241–280 were then flown once with that filter before and after the change: 80
flights of 120 s with drifting biases, the IMU silent five times in each. Rows from the return to the next gap:

| Antennas, IMU silent for | Rows again after, 95 % | Error 95 % / largest | Gaps with > 5° | Error above 3 sigma |
|---|---|---|---|---|
| 1, 3 s: before | 4.5 s | 1.60° / 14.1° | 33 of 400 | 3.0 % of rows |
| now | 2.5 s | 0.95° / 5.1° | 2 | under 0.01 % |
| 1, 8 s: before | 6.8 s | 3.09° / 12.5° | 50 | 8.0 % |
| now | 2.6 s | 1.09° / 5.6° | 2 | 0.01 % |
| 2, 3 s: before | 3.1 s | 1.23° / 11.6° | 30 | 1.2 % |
| now | 2.3 s | 0.68° / 5.1° | 2 | under 0.01 % |
| 2, 8 s: before | 5.6 s | 2.01° / 17.4° | 41 | 2.4 % |
| now | 2.3 s | 0.76° / 4.7° | 0 | under 0.01 % |

<video src="../attitude_gap.mp4" poster="../attitude_gap.jpg" controls muted playsinline preload="metadata" width="360" aria-label="Two pictures of the same drone with one antenna flying above a town, each with a line frame for the computed attitude. After the IMU was silent for three seconds the frame before the change comes back 14 degrees off and takes seconds to settle; the frame after the change comes back sooner and lies on the drone."></video>

[Film](attitude_gap.mp4) (19 s, no sound): one of these gaps with one antenna, computed before and after the change. It is the one of the
400 that was worst before (14.1°); most differ far less. Flight and signals are simulated.
The town is only a background; building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Made with `scripts/promo/attitude_gap/`.

Before, the filter was linearized about whatever attitude it had after the gap, and grew too sure of a wrong one.
A drone that hardly moves takes longer, up to 10 s with tilts of a few degrees: without sideways acceleration nothing shows the heading.

`scripts/analysis/study_antenna_loss.py --bin build/apps --nav tests/fixtures/signal_sim/base.nav --work <dir>` (4 min on 4 cores).

## Limits

- The real recording stands still or turns slowly on the ground, without IMU.
- The flights, reflections and IMU are made up. The IMU biases are constant except
  [where antennas fail](#when-antennas-or-the-imu-fail), and the frame is rigid: both
  favour every method with an IMU.
- The filter and the simulator use the same model of the signals. Real antennas
  have phase centres that move by millimetres; on a 0.4 m frame 3 mm is 0.4°.
- GPS L1 C/A only in the simulation. Galileo E1 was used in the real recording; QZSS L1 is
  read but not tried.
- The receivers must be set to sample at the same time. Clocks off by milliseconds are found from the pseudoranges (time tags up to
  9 ms apart), and what the vehicle moves in the millisecond at most that is left is taken out with the Doppler. Tried on
  simulated data only: at 15 m/s with receivers up to 1 ms apart, 95 % of the epochs are within 0.56° as with none, and were within 1.09° before.
- With four satellites, one antenna + IMU gets no velocity (the filter wants
  five), so there it is the IMU alone.
- The filter needs the vehicle to stand still for `--rest` seconds at the start.
- The comparison [with a magnetometer](#against-a-magnetometer) is simulated.
