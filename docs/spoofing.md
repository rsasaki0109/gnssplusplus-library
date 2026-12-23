# GPS spoofing: attack and detection demo

A spoofer broadcasts fake GPS signals, stronger than the real ones from
space, that make a receiver compute a position of the attacker's choosing.
This demo builds the whole chain at the signal level with the GPS L1 C/A
simulator and software receiver of [signal simulation](signal_simulation.md):

1. `gnss signal-sim` writes I/Q samples for a receiver at Tokyo Station
   (the open-sky scene of the canyon demo) and, with `--spoof-llh`, a second
   set of signals for every visible satellite, made for a fake receiver
   position.
2. `gnss signal-rx` acquires and tracks them, writes RINEX and runs two
   spoofing checks on the acquisition results.
3. `gnss spp` computes the position from the tracked code phases.

The browser page [`/app/spoof.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/spoof.html)
runs these three tools, compiled to WebAssembly, in about 10 s: choose a
destination (Tokyo Tower, Haneda Airport, Tokyo Bay, the summit of Mt Fuji),
and it shows where GPS puts you, which checks raised an alarm, the
correlation of one satellite with its two peaks and the C/N0 of every
channel.

*Try jamming* turns the spoofer off and a jammer on, which takes the position
away instead of moving it; a notch filter in the receiver brings it back
([Jamming](signal_simulation.md#jamming)).

*Try it where you are* puts the receiver at your own position (the
browser's geolocation) and offers offsets from it instead: 300 m north,
3 km east, 30 km south or 300 km west (`--spoof-offset <e> <n> <u>`). The
satellites are those of the bundled multi-GNSS ephemerides of 2024-07-23
(`sky_2024205.nav`) at the current UTC hour of day (from 01:00; the first
hour of the file leaves too few GPS satellites in some places). The
position is used only inside the page: it is not sent anywhere and not
written to the share link or the post text; only picking a map background
fetches tiles around it. The same run on the command line, for London at
15:00 UTC:

```bash
gnss signal-sim --nav sky_2024205.nav --out spoof.bin --receiver-llh 51.5007 -0.1246 20 \
    --gps-week 2324 --tow 226817.5 --duration 3 --cn0 45 --cn0-elevation-loss 10 \
    --spoof-offset 3000 0 0 --summary-json spoof_sim.json
gnss signal-rx --iq spoof.bin --gps-week 2324 --obs-out spoof.obs --interval 0.5 --summary-json spoof_rx.json
gnss spp --obs spoof.obs --nav sky_2024205.nav --out spoof_spp.pos --elevation-mask-deg 5
```

Far-away fixed destinations are not offered there: the spoofer sends only
the satellites the fake place sees, and from the other side of the Earth
those overlap the real sky so little that the fix often does not converge.

### In a city street

*Place* also offers a street of each bundled city of the
[visibility map](city_visibility.md) (PLATEAU in Tokyo and Osaka,
OpenStreetMap buildings in New York, London, Hong Kong and Singapore), at
13:00 local time on 2024-07-23. The page first ray-traces the street
(`gnss city-visibility --point ... --paths`, as on the
[radio propagation page](city_propagation.md)), then simulates the real
GPS signals through the buildings (`gnss signal-sim --city-model`: blocked,
or arriving only as wall reflections) while the spoofer sends every
satellite, all equally strong, from one transmitter in line of sight. A 3D
view shows the real signals and the spoofer's beam.

Between the buildings the fake GPS looks better than the real one: in
Hong Kong Central the real signals alone give 3 channels and no fix, and
with the spoofer on the receiver tracks 7 and puts itself 300 m north.
The two-peak check only sees the few satellites whose real signal still
gets through (1 to 4 here, against 6 under the open sky at Tokyo Station),
so a weaker spoofer that also passes the power check is caught on one or
two satellites, and one that jams the real signals as well leaves no
second peak at all. Native runs at the demo points, 300 m north, spoofer
C/N0 50 dB-Hz:

| Street | Real signals only | With the spoofer |
|---|---|---|
| New York, Midtown | 4 channels, fix 45 m off | 8 channels, 3 with two peaks, fix 298 m north |
| Hong Kong, Central | 3 channels, no fix | 7 channels, 1 with two peaks, fix 300 m north |
| Tokyo, Marunouchi | 6 channels, fix 11 m off | 10 channels, 4 with two peaks, fix 299 m north |


## The spoofer model

- One spoofed signal per visible satellite, with the code phase, Doppler
  and navigation data the satellite would produce at the fake position
  (`SignalSimulator::Config::spoofer.fake_receiver_ecef`), plus a common
  extra path `--spoof-delay-m` (3000 m by default) that a real spoofer has
  between its antenna and the victim. A common delay goes into the receiver
  clock, so the fix lands on the fake position.
- Every spoofed signal has the same C/N0 (`--spoof-cn0`, 50 dB-Hz): it comes
  from one transmitter, not from satellites at different elevations.
- `--spoof-only` leaves out the real signals (a spoofer with jamming).
- With `--cn0-elevation-loss <dB>` the real signals lose up to that much at
  the horizon (C/N0 = cn0 − loss·(1 − sin el)), as with a real antenna; the
  demo uses 10 dB.

```bash
gnss signal-sim --nav tests/fixtures/signal_sim/base.nav --out spoof.bin \
  --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 3 \
  --cn0 45 --cn0-elevation-loss 10 --spoof-llh 35.6586 139.7454 40 --spoof-cn0 50 \
  --summary-json spoof_sim.json
gnss signal-rx --iq spoof.bin --gps-week 2324 --obs-out spoof.obs --interval 0.5 \
  --summary-json spoof_rx.json --acq-profile-json spoof_acq.json
gnss spp --obs spoof.obs --nav tests/fixtures/signal_sim/base.nav --out spoof_spp.pos \
  --elevation-mask-deg 5
```

## The checks (`libgnss::signal::assessSpoofing`)

- **Two peaks per satellite.** With the real signal still present the
  acquisition search finds the same PRN twice, at different code phases.
  A channel counts when its second peak (outside ±1 chip of the first, any
  Doppler) is at least 5 times the noise floor and at least 1/60 of the
  main peak (above the C/A cross-correlation side lobes). The alarm needs
  two or more PRNs.
- **Flat, strong power.** Real satellites arrive at different strengths, the
  low ones weaker; one transmitter gives every channel the same C/N0. The
  alarm needs at least 5 channels with a C/N0 spread of at most 1.0 dB and a
  mean of at least 45 dB-Hz.

`gnss signal-rx` prints `Spoofing checks: ALARM` or `no alarm`, and writes
per channel `peak_to_noise`, `second_peak_to_noise`, `second_code_phase_samples`
and `second_doppler_hz` and a top-level `spoofing` object to `--summary-json`.
`--acq-profile-json` writes each channel's correlation over code phase (the
maximum over Doppler) for plotting.

## Results

| Run | Two-peak check | C/N0 spread | Alarm | Fix |
| --- | --- | ---: | --- | --- |
| Clean sky | 0 PRNs | 2.4 dB | no | 3.7 m from Tokyo Station |
| Spoofer → Tokyo Tower | 6 of 10 PRNs | 0.4 dB | yes | 1.5 m from Tokyo Tower (3.2 km away) |

(WebAssembly run of `wasm/test/smoke.mjs`; the gtest
`SpoofingTest.SpooferMovesTheFixAndTheChecksSeeIt` checks the same, also
with `--spoof-only`, where only the power check can fire.) The other
destinations, Haneda (15 km), Tokyo Bay and Mt Fuji (3776 m up), raise the
alarm the same way.

## Checking your own log

[`logcheck.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/logcheck.html)
looks for signs of jamming and false signals in a log you already have: a text
log of Google's GnssLogger app (Android), RINEX 3/4 observations, a u-blox
`.ubx` or an RTCM3 file. The file is read in the browser and not sent. A map
needs positions: the phone's own fixes, or a navigation file next to the
observations. The same check on the command line:

```bash
python3 scripts/report/interference_check.py --rover-obs gnss_log.txt
```

| Result | Sign |
| --- | --- |
| False signals | receiver: ranges jump by over 3 km, or the clock by 10 ms or more. Phone: ranges of five or more satellites jump by over 200 m within 15 s, and the signals are 8 dB or more stronger afterwards |
| Interference | receiver only: over 30 % of the ranges change by 10 m or more differently from their Doppler |
| Weak signals | every satellite loses 6 dB or more together; tunnels and buildings do this too |

What the phone rule gives on public logs. These logs were also used to choose
its thresholds, so this is not an independent test:

- 24 laboratory logs without an attack (eight Android models): nothing reported.
- 18 logs of the six models that the false signals took over: all reported as
  false signals, within seconds of the takeover.
- Three logs of a Pixel 6, which was not taken over: weak signals only.
- Three logs of a Samsung phone, which mostly stop at the attack: weak signals
  in one, nothing in two.
- Six everyday trips (car, bus, bicycle, ferry, walk, flight; about 5 hours):
  no false signals; weak signals for 54 s in the flight.

Data: Argo and Closas (doi:10.5281/zenodo.22289148) and Medina and Lohan
(doi:10.5281/zenodo.14712684), both CC BY 4.0. No public log of a phone being
jammed was found, so that case is untested. The scores for receivers are in
`scripts/report/README.md`.

## Limits

- The spoofer here is crude on purpose: it does not align itself with the
  real signals first and then drag the receiver away slowly, which is how a
  careful attack hides the second peak. The checks are the classic ones;
  real receivers add more (clock and position jumps, AGC level, angle of
  arrival, cryptographic authentication such as Galileo OSNMA).
- GPS L1 C/A only, a 3 s capture.
- The simulator writes samples to a file; nothing is transmitted. Broadcasting
  GNSS signals is illegal without a licence.
