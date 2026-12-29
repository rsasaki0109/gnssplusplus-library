# GPS L1 C/A signal simulator and software receiver

Two CLI tools and a library module (`libgnss++/signal/`) that close the loop
from signal to position on the CPU:

1. **`gnss signal-sim`** writes complex baseband I/Q samples of GPS L1 C/A
   (with `--qzss` QZSS L1 C/A, with `--galileo` Galileo E1, with
   `--beidou` BeiDou B1C) for a static or
   moving receiver, from a RINEX navigation file.
2. **`gnss signal-rx`** acquires and tracks those samples (or any other
   capture in the same format), decodes the time of week, and writes
   RINEX 3 observations. From 36 s on it can also read the satellite orbits
   from the signals (`--nav-out`).
3. **`gnss spp`** solves those observations with the same navigation file, or
   with the decoded one.

The samples carry the orbits, so other receiver software can use them too:
see [Receiving with GNSS-SDR](#receiving-with-gnss-sdr).

```bash
gnss signal-sim --nav tests/fixtures/signal_sim/base.nav --out capture.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 3
gnss signal-rx --iq capture.bin --gps-week 2324 --obs-out capture.obs
gnss spp --obs capture.obs --nav tests/fixtures/signal_sim/base.nav --out capture.pos \
    --elevation-mask-deg 5
```

## What the simulator models

- **Code and data.**
  - The C/A Gold code of each PRN (IS-GPS-200 G2 taps).
  - 50 bit/s LNAV data. Each subframe has the TLM preamble and a HOW with the
    true time of week and subframe ID, both with IS-GPS-200 parity.
  - Subframes 1–3 carry the clock and the orbit of the RINEX record that the
    signal is made from.
  - Subframe 4 is always page 18: the Klobuchar coefficients of the nav header
    and the leap seconds. Real satellites send it once in 12.5 minutes.
    Without coefficients, and for QZSS, it is a dummy page.
  - Subframe 5 is a dummy page. There is no almanac.
  - `--no-ephemeris` sends only the time (zero data with valid parity).
- **Signal path.**
  - The satellite position comes from the broadcast ephemeris at transmit
    time, iterated with Earth rotation (Sagnac).
  - The satellite clock is the broadcast polynomial minus TGD, which is what
    an L1-only receiver sees.
  - The Saastamoinen troposphere is always applied.
  - The Klobuchar ionosphere is applied when the nav header has its
    coefficients. It delays the code and advances the carrier.
  - The geometry is evaluated every millisecond and interpolated linearly
    in between.
- **Receiver side.**
  - The receiver is static, or follows a track (`--track`, see
    [Moving receiver](#moving-receiver)) or the exact motion of one antenna
    (`--motion`, see [several antennas on a drone](multi_antenna_attitude.md)).
    Its clock is ideal, so the first sample is at `--tow`.
  - Complex white noise has unit variance per component. Every satellite's
    amplitude is set from `--cn0`, less `--cn0-elevation-loss` dB × (1 − sin el)
    when given.
  - Output is interleaved `int8` (sc8) or `int16` (sc16) I/Q, at any IF.
- **Satellites.** Every GPS satellite with an ephemeris that is above
  `--elevation-mask-deg` at the start time is simulated, and with `--qzss`
  every QZSS satellite too (see [QZSS](#qzss)), with `--galileo` every Galileo
  one (see [Galileo E1](#galileo-e1)) and with `--beidou` the BDS-3 ones (see
  [BeiDou B1C](#beidou-b1c)).
- **Urban propagation** (optional, see [Urban canyon](#urban-canyon)):
  - wall blocking and wall reflections (`--urban-canyon`);
  - extra echoes per PRN (`--echo`);
  - a removed direct path (`--block-los`).
- **Spoofer** (optional, see [GPS spoofing](spoofing.md)): a second signal per
  satellite made for a fake position (`--spoof-llh` / `--spoof-offset`,
  `--spoof-cn0`, `--spoof-delay-m`, `--spoof-only`). `gnss signal-rx` reports
  the second acquisition peak per channel and the spoofing checks.
- **Jammer** (optional, see [Jamming](#jamming)): noise, a carrier or a swept
  carrier (`--jam`), and the front end's gain control (`--agc`).

## What the receiver does

- **Acquisition.**
  - Parallel code-phase search: FFT circular correlation.
  - Doppler search over ±5 kHz in 250 Hz steps.
  - 20 ms noncoherent integration. Detection needs a peak at least 2.0 times
    the second peak.
  - The carrier wipe-off and forward FFT of each Doppler bin are shared by
    all 32 PRNs.
  - The code phase is refined with a parabola through the peak.
- **Tracking**, one update per code period:
  - Early/prompt/late correlators at ±0.5 chip.
  - A carrier-aided first-order DLL: 10 Hz during pull-in, then 1 Hz.
  - An FLL (`atan(cross/dot)`, insensitive to data bits) for the first
    0.25 s.
  - Then a Costas PLL at 20 Hz.
- **Synchronisation.**
  - Bit sync from the histogram of prompt sign changes modulo 20 ms.
  - Frame sync needs three checks to pass: the preamble, TLM parity and HOW
    parity. The HOW subframe ID must also agree with its TOW count.
  - The Costas half-cycle ambiguity is resolved from D30* of the preceding
    word, which is always 0.
- **Observations.**
  - Measurement epochs fall on whole multiples of `--interval` of receiver
    time.
  - **C1C** is c·(receiver time − transmit time), from code epochs
    interpolated to the measurement time.
  - **L1C** is the NCO carrier phase. It is offset to whole cycles near
    C1C/λ at the first epoch.
  - **D1C** is the carrier phase rate over the last 20 ms.
  - **S1C** is the C/N0, estimated from prompt I and Q.
- **Receiver clock.**
  - Without `--start-tow`, the clock is set so that the latest decoded
    transmit time plus 68 ms falls on a whole millisecond (the usual cold
    start).
  - SPP then solves the remaining offset as its clock bias.

## Results

All runs: Tokyo station, week 2324 TOW 187199.5, the fixture nav
(10 satellites above 10°), cold-start receiver clock. SPP uses a 5° mask.

| Capture | Synced | SPP 2D RMS | SPP up RMS |
| --- | --- | --- | --- |
| 45 dB-Hz, 3 s, 2.048 MHz sc8, IF 0 | 10 / 10 | 1.88 m | 2.63 m |
| 45 dB-Hz, 3 s, 4.096 MHz sc16, IF 1 MHz, start 0.7 ms off a whole millisecond | 10 / 10 | 1.63 m | 2.77 m |
| 38 dB-Hz, 8 s, 2.048 MHz sc8, 1 s interval | 9 / 10 | 3.00 m | 10.4 m |

- **Rows.** The 3 s captures give 26–27 epochs at 0.1 s. The 8 s capture
  gives 8 epochs at 1 s.
- **Pseudoranges.** With the true start time, each satellite's C1C is within
  1–3 m RMS of the simulated range.
- **Speed.** On this 4-core machine, a 3 s capture with 10 satellites takes
  about 1 s to simulate and 4 s to receive (single thread).

`tests/test_signal_sim.cpp` covers the following:

- the C/A code table;
- LNAV parity, including polarity invariance;
- the subframe TOW;
- the FFT against a DFT;
- acquisition;
- the full loop in two tests:
  - C1C against the simulated range;
  - RINEX write and read, then SPP within a few metres of the truth.

## QZSS

`--qzss` adds the QZSS (Michibiki) satellites of the navigation file. Their L1
C/A signal has the structure of the GPS one, with the codes of PRN 193–201
(IS-QZSS-PNT, Table 3.2.2-1). They stand high over Japan, where buildings
block less.

```bash
gnss signal-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out qzss.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 4 --qzss
gnss signal-rx --iq qzss.bin --gps-week 2324 --obs-out qzss.obs --qzss
gnss spp --obs qzss.obs --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out qzss.pos
```

- **Names.** `--prns`, `--echo` and `--block-los` take `J02` or `194`, `G05` or
  `5`. The JSON files give the PRN (194); RINEX has J02.
- **Left out.** PRN 198 and 202 are non-standard codes, not for positioning.
  Newer satellites can send L1 C/B in place of C/A; here every one sends C/A.
- **Without the option** nothing changes: the samples are those of GPS alone.
- **City model.** `gnss spp --city-model` uses QZSS with `--city-multi-gnss`.

## Galileo E1

`--galileo` adds the Galileo satellites of the navigation file, on the Open
Service signals E1-B and E1-C at the frequency of GPS L1.

```bash
gnss signal-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out galileo.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 4 --galileo
gnss signal-rx --iq galileo.bin --gps-week 2324 --obs-out galileo.obs --galileo
gnss spp --obs galileo.obs --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out galileo.pos
```

- **Signal** (OS SIS ICD).
  - E1-B carries the I/NAV data and E1-C, the pilot, its 25-chip secondary
    code. Each has half the power and a 4092-chip code of 4 ms, on a BOC(1,1)
    sub-carrier.
  - The real signal is CBOC: 1/11 of its power is on BOC(6,1). At 2.048 MHz
    that part is outside the band, so it is left out. `--cn0` counts what is
    sent, E1-B and E1-C together.
- **Data.** I/NAV pages with the convolutional code, the interleaver, the CRC
  and the synchronisation patterns, in the order of the ICD (30 s).
  - Words 1–5 carry the clock, the orbit, the group delays and the health, and
    word 6 the leap seconds.
  - The pages for the almanac, the reduced ephemeris and FEC2 are spare words
    (type 0) with the time. The ionosphere coefficients, the authentication
    (OSNMA) and the SAR fields are zero.
- **Acquisition.** The BOC(1,1) correlation has side peaks half a chip (147 m)
  from the main one. The search adds the power on a sine and a cosine
  sub-carrier, which has one broad peak, and then picks the main peak in steps
  of 0.05 chip. It integrates 4 ms at a time, with Doppler steps of 125 Hz.
- **Tracking.** The same loops as for C/A, on E1-B plus E1-C, with early and
  late at ±0.2 chip. The sign of the sum is chosen every millisecond.
- **Time.** Words 0 and 5 give the time of week. Other pages (2 s each) give
  it modulo 6 s, by their secondary synchronisation pattern; the rest then
  comes from any other satellite with the time. So a capture with GPS needs up
  to about 8 s, and Galileo alone up to about 11 s. The Viterbi decoder is in
  `src/signal/galileo_e1.cpp`.
- **Observations.** C1X, L1X, D1X and S1X. In the test
  (`tests/test_signal_sim.cpp`) the pseudoranges of three satellites are 0.1 to
  0.4 m off on average and at most 1.2 m, at 45 dB-Hz.
- **Names.** Options take `E11`. The JSON files give 311, the extended NMEA
  number (E01 is 301); RINEX has E11.
- **City model.** `gnss spp --city-model` uses Galileo with `--city-multi-gnss`.
- **The codes** are data of the European Union, with terms of their own, not
  under the MIT License: see `third_party/galileo-e1-codes/`. The European Union
  has not approved or endorsed this software.

## BeiDou B1C

`--beidou` adds the BeiDou satellites that send B1C, the open signal at the
frequency of GPS L1: the MEO and IGSO satellites of BDS-3 (C19 to C50). The
older BDS-2 and the geostationary ones do not send it, and B1I, which they all
send, is 14 MHz away.

```bash
gnss signal-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out beidou.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 4 --beidou
gnss signal-rx --iq beidou.bin --gps-week 2324 --obs-out beidou.obs --beidou
gnss spp --obs beidou.obs --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out beidou.pos
```

- **Signal** (BDS-SIS-ICD-B1C-1.0).
  - A data and a pilot component in quadrature, 11 to 29 in power, each with a
    10230-chip code of 10 ms on a BOC(1,1) sub-carrier. The pilot also has a
    secondary code of 1800 chips, 18 s long. The codes are made from the ICD's
    parameters; all 189 were compared with its first and last 24 chips.
  - The BOC(6,1) part of the pilot (1/11 of the power) is left out, as for
    Galileo.
- **Data.** B-CNAV1 frames of 18 s with the BCH and LDPC codes, the CRCs and the
  interleaver. **They carry the time only, no orbit**, and mark the satellite as
  in test. So `--nav-out` has no BeiDou, and a receiver needs the nav file.
- **Group delay.** The nav file has none for B1C. The simulator takes that of B1I
  (TGD1), and `gnss spp` does the same, so the pseudoranges of real B1C would not
  fit it exactly.
- **Acquisition.** On the pilot: the first 6 ms of the code against 16 ms of
  samples, eight times 10 ms apart, with Doppler steps of 83 Hz. Three of the
  eight are enough to choose the 20 Doppler bins that get all of them. At
  36 dB-Hz it finds about as many satellites as the C/A search.
- **Tracking.** The loops of Galileo, on the pilot plus the data component. The
  carrier phase is that of the data component.
- **Time.** 0.64 s of the pilot's secondary code give the time modulo 18 s; the
  rest comes from any other satellite with the time. BeiDou alone needs one whole
  frame, so up to about 36 s. The frame is read without correcting errors: the
  LDPC check symbols are not used.
- **Observations.** C1X, L1X, D1X and S1X. In the test the pseudoranges of three
  satellites are 0.1 to 0.3 m off on average and at most 1.3 m, at 45 dB-Hz.
- **Names.** Options take `C24`. The JSON files give 424; RINEX has C24.
- **City model.** `gnss spp --city-model` uses BeiDou with `--city-multi-gnss`.
- **Checked with this receiver only.** No other receiver has tried these signals.
  The codes and the LDPC encoder agree with the values printed in the ICD.

## Receiving with GNSS-SDR

[GNSS-SDR](https://gnss-sdr.org) is an open-source receiver that shares no code
with this repository. It finds the position with the samples alone: no RINEX
file, no assistance.

```bash
gnss signal-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --out gps.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187196.5 --duration 50 --galileo
gnss-sdr --config_file=gnss-sdr.conf      # e.g. from apt-get install gnss-sdr
```

The configuration comes from the
[simulator page](https://rsasaki0109.github.io/gnssplusplus-library/app/simulator.html)
(*No buildings*, 36 s or more), where only `SignalSource.filename` has to be
changed: `File_Signal_Source` with `ibyte` samples at 2.048 MHz, then
GNSS-SDR's own GPS L1 C/A and Galileo E1 blocks.

GNSS-SDR 0.0.19 on that capture (with `--qzss` too, which it does not receive),
once with its GPS channels only and once with its Galileo channels
only:

| | First fix after | Horizontal error | Satellites |
|---|---|---|---|
| GPS L1 C/A | 47 s | 1.2 to 2.5 m (4 fixes) | 9 |
| Galileo E1 | 40 s | 0.7 to 7.5 m (10 fixes) | 5 |

It read the right date and time (2024-07-23 04:00:28 UTC at the end) from the
signals. The GPS fix is late because GNSS-SDR began to track most satellites
too late for their first subframe 1.

- **Length.** All of an orbit is sent every 30 s, and a message can be cut at
  the start of the capture: use 36 s or more, better 45 s.
- **Buildings.** A 37 s drive through Marunouchi gave no fix: the signals broke
  off before the orbits were received. `gnss spp` gets around that with the
  RINEX nav file.
- **The same with this receiver.** `gnss signal-rx --nav-out decoded.nav` writes
  the received ephemerides as RINEX, with the clock and orbit values of the
  original records (`tests/test_signal_sim.cpp`).

## Moving receiver

`--track` moves the receiver while the samples are made. The Doppler, the
code phases, the blocking and the echoes follow from its position at each
millisecond.

```bash
cat > route.csv <<EOF
35.681804,139.762637
35.681438,139.765477
35.682479,139.765134
EOF
gnss signal-sim --nav tests/fixtures/signal_sim/base.nav --out drive.bin \
    --track route.csv --track-speed 10 --track-height 40 --duration 20 \
    --gps-week 2324 --tow 187199.5 --truth-csv truth.csv \
    --city-model tests/fixtures/plateau/marunouchi_lod1.gml
gnss signal-rx --iq drive.bin --gps-week 2324 --obs-out drive.obs --interval 0.5 \
    --reacquire
gnss spp --obs drive.obs --nav tests/fixtures/signal_sim/base.nav --out drive.pos \
    --elevation-mask-deg 5
```

- **Route.** With `--track-speed` (m/s) each line is `lat,lon` or
  `lat,lon,height`, driven at that speed. Corners are rounded over about two
  seconds. `--track-height` is the ellipsoidal height of points without one.
- **Timed track.** Without `--track-speed` each line is
  `time,lat,lon,height`, for example from a recorded drive. The first line is
  at the first sample. A smooth curve with a continuous velocity joins the
  points.
- **Duration.** The whole track, unless `--duration` is shorter.
- **Truth.** `--truth-csv` writes the true position every 0.1 s, in the
  reference CSV format of the PPC dataset.
- **City.** A track that enters a building of the model is an error.
- **Receiver.** `gnss signal-rx --reacquire` suits a drive.
  - A channel ends when its C/N0 stays below 32 dB-Hz for 0.2 s, so that no
    noise is written as a measurement. The satellites without a channel are
    searched again every second.
  - A stretch of lock without a subframe start takes its time of week from
    another stretch of the same satellite. Its half-cycle is unknown, so it
    has no L1C.
  - The first epoch after a gap carries the loss-of-lock flag, and S1C
    follows the signal.
  - Without the option the receiver acquires once and tracks to the end.
- **Not modelled.** The visible satellites are chosen at the start. A spoofer
  (`--spoof-llh`, `--spoof-offset`) keeps one fixed fake position.
  `--urban-canyon` is for a static receiver.

The drive above (200 m, 45 dB-Hz, 39 epochs), solved with `gnss spp`,
against the true track:

| Surroundings, receiver | 2D RMS | 2D 95% | 2D max |
| --- | ---: | ---: | ---: |
| Open sky (without `--city-model`) | 1.3 m | 2.5 m | 2.7 m |
| Marunouchi buildings, without `--reacquire` | 8.2 m | 13.4 m | 15.0 m |
| Marunouchi buildings, `--reacquire` | 13.3 m | 10.8 m | 76.3 m |

The 76 m is one epoch: five satellites, one of them G13, which arrives only
as a reflection with some 146 m of extra path. Five are too few for `gnss spp`
to tell which one is wrong.

### In the browser

[`simulator.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/simulator.html)
runs this in the page: pick a city, tap a route on the map, choose the
speed and a jammer or a spoofer, and download the result.

- **In seconds.** The observations are [computed without samples](#observations-on-several-frequencies),
  unless you ask for the signal file or add interference. The tables below are
  from the samples; computed observations give about the same: `gnss spp` 18.5 m
  off with GPS and 7.9 m with all systems (15.5 and 6.1 m in the
  [last table](#in-the-browser)), and 5.3 and 2.3 m with the city model
  (7.1 and 2.4 m).
- **I/Q samples** (*Make the signal file too*) as a [SigMF](https://sigmf.org) pair: `.sigmf-data` is the
  sc8 file of `gnss signal-sim`, `.sigmf-meta` its sample rate, centre
  frequency and start time.
- **The rest:** true track, RINEX observations, the RINEX navigation file,
  positions, the per-satellite conditions and the route of the command line.
- **Heights** come from the city model, 1.5 m above the ground
  (`gnss city-visibility --track-csv`).
- **Other receivers.** With *No buildings* and 36 s or more of I/Q there is also a
  configuration for [GNSS-SDR](#receiving-with-gnss-sdr).
- **RTK.** *Try RTK too* shows where RTK would fix on one, two and three
  frequencies, and where it would fix wrongly ([below](#will-rtk-fix-there)).
- **Limits.** Up to 45 s, because the receiver holds the capture in memory.
  The ephemerides are those of 2024-07-23. Where few satellites are in
  view there may be no position; the data are valid all the same.

The page also positions the same observations with the city model
(`gnss spp --city-model ... --city-filter --city-terrain 1.5`), which corrects
the reflections the model predicts. Where only four or five satellites are
received and one or two of them arrive as reflections, `gnss spp` alone cannot
tell which are wrong. Both runs use `--joint-fde 4` (see
[Several reflections at once](#several-reflections-at-once)). The example drives (13:00, 20 s at 36 km/h, no
interference), horizontal error in metres:

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 39 | 3.7 / 9.9 | 1.9 / 4.7 |
| Nishi-Shinjuku | 37 | 22.0 / 157.2 | 4.6 / 30.4 |
| Shibuya | 33 | 46.1 / 179.3 | 34.8 / 135.6 |
| Umeda | 33 | 14.8 / 43.6 | 4.8 / 8.2 |
| New York, Midtown | 30 | 14.1 / 55.6 | 4.1 / 13.8 |
| London, the City | 31 | 4.8 / 33.4 | 2.8 / 9.2 |
| Hong Kong, Central | 40 | 12.6 / 105.1 | 1.3 / 4.8 |
| Singapore, Raffles Place | 35 | 5.8 / 19.2 | 2.7 / 8.4 |

*Add QZSS* puts the QZSS satellites into the signals (`--qzss`). The same
drives where QZSS is in view:

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 39 | 3.6 / 9.7 | 1.2 / 2.9 |
| Nishi-Shinjuku | 39 | 5.7 / 26.2 | 2.1 / 3.6 |
| Shibuya | 39 | 7.4 / 69.2 | 3.0 / 9.5 |
| Umeda | 39 | 4.1 / 20.7 | 4.0 / 9.7 |
| Hong Kong, Central | 40 | 7.7 / 94.1 | 1.7 / 2.9 |
| Singapore, Raffles Place | 39 | 5.2 / 28.5 | 1.8 / 10.7 |

There is a fix almost all the time, and the mean error of `gnss spp` is smaller
at every place.

*Add Galileo* does the same with `--galileo`. GPS and Galileo:

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 40 | 2.8 / 8.4 | 1.5 / 3.4 |
| Nishi-Shinjuku | 39 | 7.8 / 127.1 | 3.2 / 12.9 |
| Shibuya | 39 | 4.0 / 36.1 | 2.8 / 10.1 |
| Umeda | 38 | 20.6 / 189.4 | 16.2 / 208.3 |
| New York, Midtown | 39 | 18.1 / 112.3 | 4.4 / 20.4 |
| London, the City | 32 | 3.0 / 29.0 | 1.6 / 4.6 |
| Hong Kong, Central | 40 | 12.5 / 105.6 | 1.0 / 3.0 |
| Singapore, Raffles Place | 39 | 6.3 / 51.2 | 1.9 / 6.7 |

GPS, QZSS and Galileo:

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 39 | 5.9 / 118.4 | 1.4 / 4.5 |
| Nishi-Shinjuku | 39 | 6.3 / 30.2 | 4.0 / 12.2 |
| Shibuya | 39 | 2.8 / 10.1 | 2.7 / 4.7 |
| Umeda | 40 | 5.7 / 50.8 | 3.7 / 8.6 |
| Hong Kong, Central | 40 | 5.5 / 100.7 | 0.9 / 2.6 |
| Singapore, Raffles Place | 39 | 4.0 / 31.9 | 1.6 / 8.0 |

More satellites give a fix almost all the time, but not always a better one:
the added satellites arrive as reflections too. Umeda and Midtown get worse with
Galileo as the only addition. With all three systems, every place but
Marunouchi (one position there is 118 m off) has a smaller mean error than with
GPS alone. As I/Q, Galileo makes a run take about 1.7 times as long.

*Add BeiDou* does the same with `--beidou`. GPS and BeiDou:

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 39 | 5.3 / 14.0 | 2.7 / 6.7 |
| Nishi-Shinjuku | 39 | 3.4 / 20.8 | 1.9 / 5.3 |
| Shibuya | 39 | 10.6 / 205.4 | 2.7 / 6.9 |
| Umeda | 37 | 2.7 / 12.9 | 2.6 / 5.7 |
| New York, Midtown | 38 | 10.8 / 74.7 | 1.7 / 6.6 |
| London, the City | 32 | 1.3 / 4.5 | 1.8 / 3.7 |
| Hong Kong, Central | 40 | 9.0 / 60.4 | 2.2 / 5.9 |
| Singapore, Raffles Place | 39 | 4.3 / 32.4 | 2.3 / 10.5 |

All systems (without QZSS in New York and London, where it is not in view):

| Place | Fixes | `gnss spp` mean / max | With the city model mean / max |
|---|---|---|---|
| Marunouchi | 39 | 16.7 / 124.5 | 2.6 / 4.6 |
| Nishi-Shinjuku | 39 | 4.4 / 15.2 | 2.9 / 6.0 |
| Shibuya | 39 | 2.2 / 6.0 | 2.7 / 4.9 |
| Umeda | 40 | 3.4 / 14.2 | 3.1 / 5.4 |
| New York, Midtown | 39 | 12.7 / 106.1 | 3.3 / 8.6 |
| London, the City | 32 | 1.0 / 3.4 | 1.3 / 3.1 |
| Hong Kong, Central | 40 | 5.4 / 51.4 | 2.3 / 6.4 |
| Singapore, Raffles Place | 39 | 3.2 / 10.5 | 0.9 / 3.5 |

BeiDou has the most satellites over East Asia, and adds more than Galileo or QZSS
does. The mean over the eight places, `gnss spp` and with the city model:

| Systems | `gnss spp` | With the city model |
|---|---|---|
| GPS | 15.5 | 7.1 |
| GPS, BeiDou | 5.9 | 2.2 |
| GPS, QZSS, Galileo | 6.4 | 2.5 |
| All | 6.1 | 2.4 |

It is not better everywhere: in Marunouchi the error grows from 3.7 to 5.3 m,
and to 16.7 m with all systems. As I/Q, BeiDou makes a run take about three times as long
as GPS alone, most of it to search for satellites behind buildings again every
second.

#### Will RTK fix there?

*Try RTK too* adds a base station and runs `gnss solve` on one, two and three
frequencies ([how those observations are made](#observations-on-several-frequencies)).
The true track is known, so the page can tell a right fix from a wrong one (30 cm
or more off).

- **Frequencies.** One: L1. Two: L1 and L2. Three: L1, L2 and L5.
- **Base station.** 1 km north of the start and 30 m higher, with an open sky,
  50 dB-Hz, other noise and no interference.
- **Solver.** `--mode kinematic --preset robot --elevation-mask-deg 10`, from a
  cold start at the beginning of the drive.
- **16 runs.** Whether one run fixes is mostly luck: it fixes nearly the whole
  drive or none of it. So RTK runs 16 times, every time with other noise at both
  receivers (`--obs-runs 16`).
- **Fix rate.** The part of all epochs of all runs with a right fix. With 16 runs
  it can still move by some 10 points from one set of noise to the next. 64 runs
  of the Shibuya drive (all systems, three frequencies) gave 69 ± 4 %, and
  another 64 with the WebAssembly build 73 ± 3 %.
- **With a jammer** there is one frequency only: the jammers are on L1, and only
  the I/Q samples have them. Eight runs then start 0.5 s apart
  (`--skip-epochs`) on the same samples. Not with the spoofer.

Fix rate in % on the example drives (13:00, 20 s at 36 km/h), on 1 / 2 / 3
frequencies:

| Place | GPS | GPS, Galileo | All |
|---|---|---|---|
| Marunouchi | 0 / 2 / 5 | 21 / 49 / 58 | 10 / 15 / 16 |
| Nishi-Shinjuku | 0 / 2 / 8 | 7 / 3 / 7 | 48 / 67 / 78 |
| Shibuya | 0 / 0 / 0 | 0 / 15 / 41 | 36 / 54 / 59 |
| Umeda | 0 / 0 / 0 | 8 / 46 / 63 | 49 / 59 / 67 |
| New York, Midtown | 0 / 0 / 0 | 0 / 0 / 2 | 0 / 2 / 2 |
| London, the City | 0 / 7 / 18 | 14 / 67 / 83 | 73 / 87 / 88 |
| Hong Kong, Central | 0 / 13 / 22 | 0 / 3 / 3 | 37 / 58 / 53 |
| Singapore, Raffles Place | 0 / 0 / 1 | 12 / 65 / 72 | 84 / 89 / 90 |
| Mean | 0 / 3 / 7 | 8 / 31 / 41 | 42 / 54 / 57 |

Without the buildings, Marunouchi gets 50 / 80 / 87 with GPS and 93 / 93 / 93 with GPS
and Galileo.

- **A second frequency helps most**, above all with GPS and Galileo. Differences
  of some 5 points between two and three frequencies are within the luck of the noise.
- **More satellites do not always help.** Marunouchi does better without QZSS and
  BeiDou, some of whose satellites arrive only as reflections there.
- **Accuracy.** Right fixes are 0.3 to 3 cm off.
- **What it is not.** Reflections are single and the walls plain, and there is one
  solver. Another receiver fixes more or less.
- **Earlier numbers.** Until December 2026 the page received the I/Q of the rover
  and the base station on one frequency, and showed less (Shibuya with all
  systems: 43 %). The software receiver was the cause: its carrier loop slips by
  half a cycle in weak signals without noticing.

#### Several reflections at once

In Marunouchi G13 and J07 stand in the same direction (azimuth 207° and 201°),
and both arrive only as reflections, with 146 m and 124 m of extra path. The
tests that `gnss spp` runs by default either leave out one satellite at a time
or judge the residuals of all satellites together, and cannot find two that
agree with each other. `--joint-fde 4` searches for the smallest set of up to
four satellites whose removal makes the rest consistent
(`spp_utils::findFaultyRows()`):

- **Test.** The weighted square sum of the residuals against a chi-square limit.
  The noise it expects is 0.3 times the sigma of the weights, which allow for
  reflections themselves and would let 100 m pass.
- **Choice between sets of the same size.** It prefers to remove weak signals,
  and ranges that are too long rather than too short.
- **Limit.** With few satellites a wrong set can pass too. That is why the option
  is off by default.

Mean horizontal error in metres. The first two rows are the 28 runs of the
tables above, which the settings were chosen on; the next two are 8 new runs at
09:00 with all three systems (GPS and Galileo in New York and London):

| Data | Fixes | Default | `--joint-fde 4` |
|---|---|---|---|
| 13:00, `gnss spp` | 1055 | 14.7 | 9.2 |
| 13:00, with the city model | 1055 | 5.3 | 4.0 |
| 09:00, `gnss spp` | 304 | 14.9 | 7.7 |
| 09:00, with the city model | 304 | 7.4 | 2.6 |

At single places it can lose: Hong Kong with GPS goes from 11.4 to 12.6 m, and
Midtown with Galileo from 14.7 to 18.1 m.

Real drives gain less, because gross reflections are rarer there: UrbanNav Tokyo,
whole runs, `gnss spp` with its other defaults. The settings were chosen on the
first 3000 epochs of each run.

| Run, receiver | Fixes | Mean, default → `--joint-fde 4` | 95 % |
|---|---|---|---|
| Shinjuku, u-blox | 10475 | 5.42 → 5.01 | 19.8 → 18.9 |
| Shinjuku, Trimble | 20055 | 3.85 → 3.64 | 17.5 → 16.2 |
| Odaiba, u-blox | 6204 | 3.52 → 3.16 | 9.9 → 8.1 |
| Odaiba, Trimble | 12199 | 5.01 → 5.02 | 9.9 → 9.3 |

This is a best case: the correction uses the very model that made the signals.
A real street has buildings and vehicles that no model has. The page leaves the
correction out with a spoofer, and when `gnss spp` finds no position. (The page
runs the WebAssembly build, whose noise differs, so its numbers differ a little.)

Do not transmit the samples. Transmitting on the GPS frequencies is illegal in
many countries: use the files as they are, over a cable, or in a shielded
enclosure.

## Observations on several frequencies

`--obs-out` with `--obs-bands` writes the RINEX observations of a receiver
without making samples:

```bash
gnss signal-sim --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav --obs-out drive.obs \
    --obs-bands L1,L2,L5 --obs-interval 0.5 --galileo --qzss --beidou \
    --track route.csv --track-speed 10 --track-height 40 --duration 20 \
    --gps-week 2324 --tow 187199.5 --city-model tests/fixtures/plateau/marunouchi_lod1.gml
```

A 1176.45 MHz signal has a ten times faster code than L1 C/A. As I/Q samples it
would need some 20 MHz, 800 MB for 20 s. So the samples are left out, and what a
receiver makes of them is computed instead (`libgnss++/signal/receiver_model.hpp`).

- **Correlators.** For every satellite, band and millisecond, the early, prompt
  and late correlator outputs follow from the paths of the signal (direct and
  reflected, as in the samples) and the correlation peak of the code. Thermal
  noise is added, correlated between the three as in a receiver.
- **Loops.** The loops of `gnss signal-rx` run on them: FLL pull-in, PLL, DLL,
  the lock test at 32 dB-Hz and the search every second. Multipath errors,
  fading, loss of lock and cycle slips come out of the loops.
- **Bands.**

  | Band | GPS, QZSS | Galileo | BeiDou |
  |---|---|---|---|
  | L1 | L1 C/A | E1 | B1C |
  | L2 | L2C | E5b | B3I |
  | L5 | L5 | E5a | B2a |

  GPS Block IIR has neither L2C nor L5, and Block IIR-M no L5 (by PRN, as in 2024
  and 2025). L2 and L5 start from L1 in lock.
- **Between the bands.** The ionosphere and the group delay scale with 1/f². L2C
  and B3I are 3 dB weaker than L1. An echo that comes more than a chip late leaves
  the code alone: that is 293 m for L1 and L2C, 29 m for the others.
- **Half cycles.** A stretch of L1 C/A has a carrier phase when a subframe starts
  in it, as with `gnss signal-rx`, and the half cycle is then right throughout.
  Phases out of lock are left out.
- **Several runs.** `--obs-runs 8` writes `drive_1.obs` to `drive_8.obs`, with
  the noise seeds `--seed`, `--seed` + 1 and so on. The paths, most of the work,
  are computed once.
- **Not in it.** Jammers and spoofers, the bandwidth of the front end, the
  receiver clock (it is exact), and biases between the bands other than TGD and
  BGD.

**Check against the samples.** The eight example drives of the
[page](#in-the-browser) with all systems on L1, both ways:

| | |
|---|---|
| Satellites received, of all epochs | 5156 both ways, 74 only from the samples, 436 only computed |
| Pseudorange difference | 0.8 m median, 2.7 m at 90 %: the noise of both |
| Carrier phase difference | 0.01 cycles median, apart from half cycles |
| C/N0 difference | under 0.3 dB on average |

- **Only computed:** mostly whole satellites whose time of week `gnss signal-rx`
  does not get, or with more Doppler than it searches.
- **Half cycles:** the software receiver slips by half a cycle in weak signals
  without noticing, up to a quarter of the phases of a drive.
- **C/N0:** 0.8 dB is taken off for what sampling at 2.048 MHz costs.

The other bands have nothing to be checked against but the model itself: there is
no L2 or L5 signal generator here, and nothing was compared with a hardware
receiver.

A 20 s drive with 32 satellites takes about 1.2 s on one band and 1.3 s on three,
where making and receiving the L1 samples takes about a minute.

## Jamming

`--jam <noise|cw|chirp>` adds interference to the samples, and
`gnss signal-rx --notch` removes what can be removed. It all happens in the
sample file: no SDR is needed and nothing is transmitted.

```bash
gnss signal-sim --nav tests/fixtures/signal_sim/base.nav --out jam.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 3 \
    --jam chirp --jam-js 40 --agc
gnss signal-rx --iq jam.bin --gps-week 2324 --obs-out jam.obs           # no satellites
gnss signal-rx --iq jam.bin --gps-week 2324 --obs-out jam.obs --notch   # all of them
```

- **Jammers.** `noise` is white over the whole sampled band. `cw` is one
  carrier. `chirp` sweeps a carrier over `--jam-bandwidth` (1 MHz) every
  `--jam-sweep-us` (100 µs) and jumps back. `--jam-offset-hz` moves the
  carrier, or the centre of the sweep, away from L1. The whole sweep has to
  fit in the sampled band.
- **Power.** `--jam-js` is J/S: the jammer's power over that of a satellite
  at `--cn0`. At 45 dB-Hz and 2.048 MHz, J/S 40 dB is 21.9 dB over the
  thermal noise.
- **Gain control.** Samples have a fixed scale by default, and a strong
  jammer saturates them. `--agc` holds the RMS per component at `--scale`
  (10 ms time constant), as a real front end does. The summary JSON has the
  `saturated_fraction` and the `agc_gain_drop_db`.
- **Notch** (`libgnss++/signal/interference_filter.hpp`).
  - Hann-windowed blocks with 75 % overlap. Every frequency bin above 10
    times the median bin is zeroed, and the blocks are added back together.
  - Satellite signals are far below the noise in each bin, so they lose only
    the zeroed bins. The filter has zero phase, so it does not bias the
    pseudoranges.
  - The block length (16 to 1024 samples) is chosen from the capture: long
    for a carrier, short for a fast sweep.
- **Detection.** `gnss signal-rx` always looks at the spectrum and reports
  what stands out (`interference` in `--summary-json`). Noise over the whole
  band has no such line: it is neither reported nor removed.
  `--spectrum-json` writes the mean spectrum before and after the notch.
- **In the browser.** The [spoofing page](https://rsasaki0109.github.io/gnssplusplus-library/app/spoof.html)
  has the three jammers and the notch as controls.

### Results

The same capture as in [Results](#results) (45 dB-Hz, 3 s, 2.048 MHz sc8),
with `--agc`. Each cell has the synced satellites, the mean C/N0 the receiver
reports (dB-Hz) and the 3D RMS of `gnss spp`. Without a jammer it is
10 / 43.6 / 3.2 m.

| Jammer | J/S | Without `--notch` | With `--notch` |
| --- | ---: | --- | --- |
| noise | 25 dB | 9 / 36.4 / 7.4 m | 10 / 36.3 / 6.8 m |
| noise | 30 dB | no fix | no fix |
| cw, 100 kHz off L1 | 30 dB | no fix | 10 / 43.5 / 3.3 m |
| cw, 100 kHz off L1 | 40 dB | no fix | 10 / 43.4 / 3.7 m |
| cw, 100 kHz off L1 | 50 dB | no fix | 10 / 42.0 / 4.7 m |
| cw, 100 kHz off L1 | 60 dB | no fix | 5 / 36.7 / 7.1 m |
| chirp | 30 dB | no fix | 10 / 41.7 / 4.6 m |
| chirp | 40 dB | no fix | 10 / 41.2 / 5.1 m |
| chirp | 50 dB | no fix | 10 / 38.7 / 7.8 m |
| chirp | 60 dB | no fix | no fix |

- **Noise** acts as theory says: J/S 25 dB should leave 37.3 dB-Hz of the
  45, and the receiver's estimate drops by 7.2 dB. At 30 dB the 20 ms
  acquisition no longer finds the satellites.
- **8 bits set the limit at J/S 60 dB.** With the gain set by the jammer, the
  thermal noise is an eighth of a quantisation step. `--scale 40` instead of
  16 brings the `cw` case back to 10 / 41.3 / 2.8 m.
- **Without `--agc`** the `cw` jammer saturates every sample. The notch still
  gives 10 / 38.5 / 4.9 m at 40 dB, but no fix at 50 dB.

### Limits

- The receiver acquires once, at the start, and has no lock detector. The
  jammer therefore runs through the whole capture.
- Real sweep jammers often cover 10 MHz or more. In a 2 MHz capture they are
  short pulses, which this model does not make and the notch does not blank.
- The gain control and the quantiser are ideal: no amplifier compression,
  filter shape or mixing products. Not checked against recordings of real
  jammers.

## Urban canyon

`--urban-canyon <az> <w> <h>` puts the antenna in a street that runs along
azimuth `az`. Building walls stand `w` m either side and rise `h` m above
the antenna. For each satellite, with `Δaz` its azimuth minus the street's:

- **Line of sight.** The direct path is kept if the ray clears the wall top
  on the satellite's side: `w / |sin Δaz| · tan el ≥ h`.
- **Reflection.** A blocked satellite can still arrive by specular
  reflection off the far wall. This needs the reflection point to lie below
  the wall top, and the incoming ray to clear the near wall.
  - The reflection is `--reflection-loss-db` weaker (default 6 dB).
  - It has half a cycle of extra carrier phase.
  - Its excess path is `2 w |sin Δaz| cos el`.
  - Such a satellite is **NLOS**: tracked, but its pseudorange is long by the
    excess path.
- **Blocked.** Otherwise the satellite is not received at all.
- **Geometry.** Paths are re-evaluated every millisecond.
- **Walls.** With symmetric walls, a satellite either has line of sight or
  is reflected, never both. Use `--echo <prn>,<excess m>,<dB>[,<phase deg>]`
  for LOS plus multipath.

```bash
gnss signal-sim --nav tests/fixtures/signal_sim/base.nav --out canyon.bin \
    --receiver-llh 35.6812 139.7671 40 --gps-week 2324 --tow 187199.5 --duration 6 \
    --urban-canyon 135 10 25
```

### Results

Same time and place as above, with a street 20 m wide and walls 25 m high.
Each capture is 6 s at 45 dB-Hz, and SPP runs every 0.5 s (11 epochs) on all
tracked satellites.

| Street azimuth | LOS | NLOS | Blocked | SPP 2D RMS | SPP up RMS |
| --- | ---: | ---: | ---: | ---: | ---: |
| open sky (3 s run) | 10 | 0 | 0 | 1.88 m | 2.63 m |
| 0° | 2 | 4 | 4 | 7.52 m | 29.9 m |
| 45° | 2 | 5 | 3 | 22.6 m | 30.8 m |
| 90° | 2 | 4 | 4 | 22.1 m | 21.6 m |
| 135° | 4 | 2 | 4 | 40.4 m | 4.29 m |

- **The receiver tracks every LOS and NLOS satellite.** NLOS ones report
  C/N0 about 6 dB lower: 38 against 44 dB-Hz.
- **SNR mask at 41 dB-Hz.** It removes exactly the NLOS satellites, which
  leaves the usual urban dilemma:
  - At 0°, 45° and 90°, only 2 satellites remain and there is no fix.
  - At 135°, the 4 LOS satellites lie along the street or near the zenith,
    with GDOP about 95. `gnss spp` rejects that (`--max-gdop 50`). With the
    gate off, the error is 10–650 m, all across the street.

So the simulator reproduces the effect that city positioning has to handle.
NLOS satellites bias the fix by tens of metres. Dropping them destroys the
geometry across the street.

**`gnss spp`'s statistical defences do not fix it.**

- Robust and adaptive robust weighting change nothing.
- Outlier rejection and RAIM FDE make it worse: with NLOS satellites in the
  majority, they exclude the LOS ones. With both disabled, the 45° street
  improves from 22.6 m to 7.2 m.

### Map-aided ranging

`gnss spp --urban-canyon-map <lat> <lon> <h> <az> <w> <bh>` uses the
street's map instead (3D-mapping-aided ranging,
`libgnss++/algorithms/canyon_positioning.hpp`):

- **Inputs.**
  - a centre-line point at antenna height;
  - the street azimuth;
  - the half width;
  - the building height above the antenna.
- **Search.** The antenna is searched over a 0.5 m grid along the street
  (±60 m around the SPP fix) and across it (wall to wall), then refined to
  0.1 m.
- **At each candidate**, the same canyon geometry as the simulator
  (`models/urban_canyon.hpp`) predicts, for every satellite:
  - **LOS:** used as is.
  - **NLOS:** the pseudorange is shortened by the predicted reflection
    excess.
  - **Cannot be received:** costs a capped 20 m residual.
- **Clock and score.** The clock is the median residual. The candidate with
  the smallest capped squared-residual sum wins.
- **Height.** It is taken from the map, so only the horizontal error is
  meaningful.

Same captures as above (receiver on the centre line), and four more with
the antenna off the centre line while the map still gives the centre line:

| Street azimuth | Antenna offset | SPP 2D RMS | Map-aided 2D RMS |
| --- | ---: | ---: | ---: |
| 0° | 0 m | 7.52 m | **2.54 m** |
| 45° | 0 m | 22.6 m | **3.32 m** |
| 90° | 0 m | 22.1 m | **4.77 m** |
| 135° | 0 m | 40.4 m | **1.94 m** |
| 45° | +4 m | no fix | **3.88 m** |
| 45° | −6 m | 10.9 m | **3.83 m** |
| 135° | +4 m | no fix | **3.53 m** |
| 135° | −6 m | 20.1 m | **4.61 m** |

With the open-sky run at 1.88 m, map-aided ranging brings the canyon back
to within about 3 m of open-sky accuracy.

- **"No fix".** SPP itself found no solution. The `gnss_signal_sim` option
  `--canyon-cross-offset` sets the antenna offset.
- **Where the gain comes from.** It works because the map predicts which
  satellites are NLOS and by how much. The next section checks what a
  wrong map does.
- **Test.** `CanyonPositioningTest` checks a 45° street with the antenna
  4 m left of the centre line, from exact pseudoranges with a 25 m
  along-street seed error:
  - the position is recovered within 0.5 m;
  - the offset within 0.3 m;
  - every NLOS satellite is identified;
  - ordinary SPP is more than 5 m off.

The browser GUI's *Canyon demo* tab runs these captures in WebAssembly,
with a street azimuth slider and map errors to try
([web_app.md](web_app.md#canyon-demo)).

### Map errors

The same four captures (45° and 135° streets, antenna on the centre line or
6 m left of it), solved with a deliberately wrong map. Each row changes one
map parameter; values are map-aided 2D RMS:

| Map error | 45° / 0 m | 45° / −6 m | 135° / 0 m | 135° / −6 m |
| --- | ---: | ---: | ---: | ---: |
| exact map | 3.32 | 3.83 | 1.94 | 4.61 |
| street width −20 % | 4.71 | 3.53 | 3.34 | 3.78 |
| street width −10 % | 2.82 | 3.77 | 2.51 | 4.22 |
| street width +10 % | 3.70 | 4.21 | 1.79 | 5.03 |
| street width +20 % | 4.14 | 4.10 | 1.12 | 5.59 |
| building height −20 % | 4.15 | 4.14 | 2.56 | 5.92 |
| building height −10 % | 3.77 | 3.74 | 1.59 | 5.18 |
| building height +10 % | 2.73 | 3.54 | 2.61 | 3.90 |
| building height +20 % | 3.95 | 4.06 | 3.47 | 3.78 |
| street azimuth −10° | 4.46 | 3.39 | 3.28 | 9.25 |
| street azimuth −5° | 4.35 | 3.62 | 3.78 | 6.17 |
| street azimuth +5° | 2.52 | 3.32 | 3.72 | 3.76 |
| street azimuth +10° | 2.84 | 6.27 | 2.90 | 5.81 |
| centre line −2 m | 4.84 | 2.78 | 1.90 | 3.83 |
| centre line −1 m | 3.96 | 2.72 | 1.59 | 4.28 |
| centre line +1 m | 3.08 | 4.94 | 2.62 | 4.99 |
| centre line +2 m | 3.15 | 6.15 | 3.46 | 5.55 |

SPP on the same captures is 10.9–40.4 m or finds no fix.

- **Width, height and centre-line errors** of 10–20 % or 1–2 m change the
  result by at most 2.3 m, and it stays within 6.2 m.
- **Street direction** matters most: a 10° azimuth error takes the
  off-centre 135° street to 9.25 m. Even that is half the SPP error.
- **Not monotonic.** A wrong map moves the predicted NLOS/LOS boundary in
  elevation, and whether that flips a satellite depends on where the few
  satellites near the boundary are. A slightly wrong map can score better
  than the exact one by chance.

## 3D city model (PLATEAU)

The simulator and map-aided ranging also take a real 3D city model:
building solids from [Project PLATEAU](https://www.mlit.go.jp/plateau/)
CityGML (`libgnss++/models/city_model.hpp`).

- **Loading.**
  - LOD1 solids (`bldg:lod1Solid`) in EPSG:6697 (latitude, longitude, height
    above mean sea level).
  - `--geoid-height` (default 36.7 m, Tokyo) converts heights to
    ellipsoidal.
  - Only vertical walls are kept, as triangles in a local ENU frame, with a
    10 m 2D grid so a ray visits only the cells along its track. Building
    footprints give an indoor test.
- **Propagation.**
  - **Line of sight:** a ray-triangle test along the satellite direction.
  - **Reflections:** a specular reflection off each wall within 150 m, by
    the image method. Both legs, satellite to wall and wall to antenna,
    must be clear. The excess path is `2 d cos θ`, with `d` the antenna's
    distance to the wall plane.
  - A query costs about 70 µs for the 1 848 wall triangles of a 300 m
    radius around Tokyo Station.
- **Simulator.** `gnss signal-sim --city-model <gml>` puts the model's
  origin at the receiver and loads buildings within 500 m (of any point of
  the track, for a [moving receiver](#moving-receiver)).
  - LOS satellites can carry up to two wall echoes.
  - Non-LOS satellites keep only their reflections.
  - The reflection loss is `--reflection-loss-db`.
- **Map-aided ranging.** `gnss spp --city-model <gml> <lat> <lon> <h>`
  searches the horizontal plane at the origin's ellipsoidal height
  (antenna height):
  - a 4 m grid, ±100 m around the SPP fix (or the origin without one),
    skipping indoor points;
  - refined to 1 m, then 0.25 m;
  - at each candidate, every satellite is ray-traced: LOS, the shortest
    wall reflection, or no signal;
  - scoring as for the street model.

  The search size is `--city-search <half m> <step m>`. A 6 s run at 2 Hz
  takes about 8 s.

`scripts/signal/extract_plateau_lod1.py` cuts the LOD1 solids around a
point out of a PLATEAU `bldg` file (the full mesh file is 166 MB):

```bash
python3 scripts/signal/extract_plateau_lod1.py 53394611_bldg_6697_op.gml \
    marunouchi.gml --center 35.6812 139.7650 --radius 300
```

PLATEAU `brid` files (bridges and elevated roads) can be added as sources;
see *Bridges and elevated roads* below.

`tests/fixtures/plateau/marunouchi_lod1.gml` is that cut at 250 m: 81
buildings around Tokyo Station's Marunouchi side (CC BY 4.0, see its
README).

### Results

Two street points 135 m apart near Tokyo Station, simulated at 45 dB-Hz for
6 s and received (2 Hz epochs). The model origin is 35.6812 N 139.7650 E,
41.5 m ellipsoidal.

- **Point A** at ENU (90, −100) m, between office blocks:
  - LOS: G11, G19, G20;
  - LOS + multipath: G06;
  - NLOS: G05 +14.1 m, G07 +35.8 m, G09 +3.1 m, G30 +18.5 m;
  - blocked: G13, G29.
- **Point B** at ENU (70, 100) m:
  - LOS: G06, G09, G11, G20;
  - NLOS: G07 +168.8 m, G13 +141.6 m, G19 +8.0 m, G29 +7.0 m;
  - blocked: G05, G30.

| Point | SPP | SPP, no RAIM / outlier rejection | City-model map-aided |
| --- | ---: | ---: | ---: |
| A | 25.0 m | 12.0 m | **1.69 m** |
| B | 79.5 m | 48.6 m | **1.82 m** |

All values are 2D RMS over 11 epochs. The SPP fix at B is 80 m off, so a
±50 m search seeded there misses the street (80 m error); this is why the
default search is ±100 m.

`tests/test_signal_sim.cpp` checks:

- `CityModelTest.SyntheticStreetMatchesCanyonFormula`: the ray tracer on two
  synthetic blocks matches the closed-form canyon (line of sight,
  reflection and excess path), on and off the centre line;
- `CityModelTest.LoadsPlateauLod1Fixture`: building count, indoor and
  blocking tests on the fixture;
- `CityPositioningTest.PlateauMapAidedRangingRecoversStreetPosition`: at
  point A, from exact pseudoranges with a 40 m seed error:
  - the position is recovered within 0.5 m;
  - every NLOS satellite is identified.

### Canyon checks

`tests/test_signal_sim.cpp` also checks:

- the blocking rule and the reflection excess;
- the tracked bias of a reflection-only satellite: 15.8 m for a 15 m excess,
  with C/N0 6 dB lower;
- that a 30 m echo moves the LOS pseudorange by less than its delay.

**C/A cross-correlation is simulated too.** Two satellites whose Dopplers
differ by close to a multiple of 1 kHz beat slowly through the C/A
cross-correlation, and the weaker one's DLL wanders by metres. At the test
epoch, G05 and G20 are 999.7 Hz apart. With G05 6 dB down as NLOS, its
pseudorange swings ±7 m with a period of about 1.5 s, even without thermal
noise. This also happens in real receivers.

## Real data: PPC Tokyo with PLATEAU

The same city-model ranging, run on real drives: the
[PPC dataset](https://github.com/taroz/PPC-Dataset) Tokyo runs (Septentrio
mosaic-X5, 5 Hz, Applanix POS LV reference), decimated to 1 Hz, against
PLATEAU LOD1 buildings.

- **One epoch at a time it does not work.** The snapshot search loses to
  SPP; the numbers are recorded so this is not re-run blind.
- **Over time it works where it matters most.** A particle filter
  (`--city-filter`) cuts the error of the worst canyon segment by two to
  three times (see [Over time](#over-time-particle-filter)).

### Setup

- **Segments.** The three stretches where `gnss spp` is worst and the road
  is flat enough for a fixed search height:

  | Segment | Run, GPS TOW | Area | Reference height |
  | --- | --- | --- | --- |
  | A | run1, 188010–188430 s | Otemachi / Tokyo Station north | 40.5–42.4 m |
  | B | run1, 189030–189270 s | Marunouchi / Yurakucho | 40.7–41.3 m |
  | C | run3, 180660–181080 s | waterfront, Shinagawa / Koto | 42.5–46.5 m |

- **City model.** The PLATEAU 2025 Tokyo `bldg` meshes 53394610/11/20/21
  (A, B) and 53393641/42/51/52 (C), cut with
  `scripts/signal/extract_plateau_lod1.py --box` (1 810 and 672 buildings).
- **Search height.** Fixed per segment at the mean reference height (41.3,
  41.0 and 43.8 m). This stands in for a ground model and favours the map.
- **Command.**

  ```bash
  gnss spp --obs seg.obs --nav base.nav --out city.pos \
      --city-model area.gml <lat> <lon> <h> --city-multi-gnss [--city-nlos late]
  ```

  `--city-multi-gnss` uses GPS, QZSS, Galileo and BeiDou, with one clock
  each. GPS alone leaves too few satellites in these streets.

### Results

2D error against the reference; the median is p50, the 95th percentile
p95.

| Segment | `gnss spp` RMS / p50 / p95 | City, reflection excess | City, `--city-nlos late` |
| --- | --- | --- | --- |
| A (419 epochs) | 17.7 / 5.3 / 37.5 m | 24.1 / 9.2 / 31.4 m | 34.0 / **3.3** / 85.6 m |
| B (239 epochs) | **8.1 / 4.1 / 15.4 m** | 11.7 / 6.9 / 20.7 m | 26.9 / 4.9 / 85.6 m |
| C (421 epochs) | 9.1 / **5.3** / 15.9 m | **8.6** / 6.8 / **14.9** m | 28.5 / 9.3 / 74.1 m |

Neither variant beats the library's robust multi-GNSS SPP overall.
`--city-seed-sigma` 10 or 20 m changes these numbers by less than 1 m.

### Why

Diagnosed by evaluating the cost at the reference position, every 30th
epoch of segment A:

- **The predicted reflection delay is wrong.**
  - Satellites the model calls NLOS have residuals of −34 m on average
    after the predicted excess is subtracted: the model over-corrects.
  - Satellites it calls blocked (no single-bounce path within 150 m) are
    still tracked, 20–270 m late.
  - The signals arrive by paths an LOD1 block model does not hold: multiple
    bounces, building detail and far reflectors.
- **Line-of-sight satellites carry metres of error.** Their mean absolute
  residual is 3.7 m, against about 1 m in the simulation.
- **The late model fixes the bias but not the search.**
  - Requiring only that non-LOS satellites are late
    (`--city-nlos late`, 5 m penalty) gives the best median in A (3.3 m).
  - With the search seeded at the reference instead of SPP, the A median
    drops from 8.7 m (excess) to 2.8 m (every 10th epoch, 4 m penalty).
  - Seeded at SPP, though, a ±100 m snapshot search finds lower-cost
    positions 70–85 m away, where most satellites are predicted to be
    shadowed and cost only the penalty.
  - One epoch cannot tell these positions from the right one.

### Over time: particle filter

`gnss spp --city-filter` (`libgnss++/algorithms/city_particle_filter.hpp`)
carries the position across epochs instead of searching each one afresh.

- **State.** 1 000 particles on the model's horizontal plane.
- **Prediction.** Each epoch the particles move by the SPP Doppler
  velocity, with 0.5 m/s of noise, or by a 3 m/s random walk without one.
- **Recovery.** 2 % of the particles are redrawn around the SPP fix, so the
  filter can leave a wrong place.
- **Weighting.** Each particle is weighted by `exp(-cost / (2 · 5²))`. The
  cost is the city-model ranging cost of the previous sections
  (`CityRangingEpoch`), ray-traced through a 0.5 m cache.
- **Resampling.** When fewer than half the particles are effective.

At 0.1–0.2 s per epoch, it is five to ten times faster than the snapshot
search.

```bash
gnss spp --obs seg.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> --city-multi-gnss --city-nlos late --city-filter
```

Same segments and metrics.

- **Columns.**
  - The *no buildings* columns run the same filter against an empty city
    model (every satellite line of sight), to separate the map from the
    time filtering.
  - *Weighted* adds `--city-weighting`: line-of-sight and early residuals
    weighted as SPP's code variance (sigma ∝ 1 / sin(elevation), up to 4×
    below 45 dB-Hz), normalised to a mean weight of one per epoch.

| Segment | `gnss spp` | Filter, late | Filter, late, weighted | Weighted, no buildings |
| --- | --- | --- | --- | --- |
| A | 17.7 / 5.3 / 37.5 m | **5.6 / 2.4** / 13.9 m | 5.8 / 2.8 / 14.7 m | 6.4 / 4.2 / **11.8** m |
| B | 8.1 / 4.1 / 15.4 m | 7.8 / 4.8 / 17.0 m | **5.2 / 2.8 / 9.9 m** | 7.0 / 3.9 / 14.0 m |
| C | 9.1 / **5.3** / 15.9 m | 10.0 / 7.6 / 19.8 m | 9.1 / 6.1 / **14.8** m | **8.6** / 5.8 / 16.8 m |

Without weighting, the filter's median against an empty city model is
5.7 m (A), 6.6 m (B) and 6.9 m (C).

Recommended for real data:

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> \
    --city-multi-gnss --city-nlos late --city-weighting --city-filter
```

- **A, the canyon by Otemachi.**
  - SPP is 17.7 m RMS with 163 epochs over 10 m. The filter brings that to
    5.6–5.8 m with 37–47.
  - The median falls from 5.3 m to 2.4–2.8 m.
  - The map is what does it: against an empty model the median is
    4.2–5.7 m.
- **B, Marunouchi.**
  - With weighting, the filter beats SPP on every measure: 5.2 against
    8.1 m RMS, and 11 epochs over 10 m against 43.
  - The map is worth about 1 m of median here (2.8 against 3.9 m).
- **C, waterfront.**
  - Open sky: the weighted filter only ties SPP, and the map adds nothing.
  - The fixed height is not the cause (see *Ground height* below). The
    error is a +4 m east bias that SPP and the filter without buildings
    share, so it is in the pseudoranges, not in the map.
- **Tuning.** The filter settings were chosen before these runs; the
  weighting copies SPP's variance model. Neither was tuned on these
  segments.
- **SPP fix as a measurement.** `--city-seed-sigma` with `--city-filter`
  makes the SPP fix a measurement. Without weighting, it trades A against
  B: with a 5 m sigma, A 11.0 / 3.8 / 23.5 m and B 5.7 / 4.0 / 9.0 m. It is
  left off.
- **Tests.**
  - `CityParticleFilterTest` checks a static receiver at the PLATEAU
    fixture's point A, with SPP fixes wandering 25–40 m off: the filter
    ends within 1 m of the truth.
  - It also checks that the weighting keeps exact pseudoranges exact.

### Ground height

`--city-terrain <m>` puts the antenna that high above the ground instead of
on the origin's plane.

- **Where the ground comes from.** A LOD1 solid stands on the terrain, so
  its lowest vertex is the ground there. `CityModel::groundUp` takes an
  inverse-distance weighted mean of the bases of the buildings within 60 m,
  on a 5 m raster, so no extra data is needed.
- **Check against the reference.** The reference antenna stands this high
  above that ground:

  | Segment | Mean | Standard deviation |
  | --- | --- | --- |
  | A | 2.0 m | 0.5 m |
  | B | 2.0 m | 0.9 m |
  | C | 1.3 m | 0.7 m |

- **Results.** With `--city-terrain 2` (the weighted filter otherwise), the
  vertical error of segment C falls from 0.96 m to 0.66 m (standard
  deviation). The horizontal error does not improve:

  | Segment | Weighted filter | + `--city-terrain 2` |
  | --- | --- | --- |
  | A | 5.8 / 2.8 / 14.7 m | 6.0 / 2.5 / 14.5 m |
  | B | 5.2 / 2.8 / 9.9 m | 5.3 / 3.1 / 11.1 m |
  | C | 9.1 / 6.1 / 14.8 m | 9.1 / 6.3 / 17.0 m |

- **Why.** These segments are a few minutes long, and the origin height
  was picked from their middle, so a fixed plane is never more than about
  2 m off. Terrain following matters on a longer drive, where one plane
  cannot fit; on these segments it changes nothing, so it is left off.

### Base station (DGNSS)

`--dgnss <base.obs>` corrects the rover's pseudoranges with a base
station's (`algorithms/code_differential.hpp`).

- **How it works.**
  - Each base epoch gives, per satellite and signal, the measured
    pseudorange minus the broadcast model at the known base position.
  - The rover subtracts that, interpolated to its own time.
  - The base position comes from `APPROX POSITION XYZ`, or from
    `--dgnss-base-position`.
  - GPS, QZSS, Galileo and BeiDou code is corrected. Anything without a base
    correction, GLONASS included, is dropped.
- **Check on open sky.** On the first two static minutes of run3, 140 m from
  the PPC base, SPP goes from 1.37 m to 0.31 m RMS.
- **The segments.** The PPC base is 3.1 km from A and B, and 4.7 km from
  C.

| Segment | `gnss spp` | `gnss spp --dgnss` | Weighted filter | + `--dgnss` | + `--dgnss`, no buildings |
| --- | --- | --- | --- | --- | --- |
| A | 17.7 / 5.3 / 37.5 m | 15.2 / 3.9 / 33.8 m | **5.8** / 2.8 / **14.7** m | 6.2 / **2.7** / 15.6 m | 7.4 / 5.0 / 13.4 m |
| B | 8.1 / 4.1 / 15.4 m | 6.3 / **1.8** / 13.6 m | 5.2 / 2.8 / **9.9** m | **5.2** / 3.1 / 10.2 m | 7.9 / 3.5 / 15.4 m |
| C | 9.1 / **5.3** / 15.9 m | 9.9 / 6.1 / 17.4 m | 9.1 / 6.1 / 14.8 m | 9.1 / 5.7 / **14.5** m | **8.6** / 5.7 / 16.4 m |

- **SPP.**
  - DGNSS helps SPP in the city: B's median halves to 1.8 m.
  - It does not help on segment C, which loses GLONASS.
- **The filter.**
  - DGNSS barely changes the map-aided filter.
  - What is left in these streets is the receiver's own multipath and
    NLOS. A base station cannot remove those.
- **Segment C.** Its east bias stays. It is local to the rover, not
  atmospheric.

### Shadow matching

`--city-shadow <w>` (with `--city-filter`) also weighs each particle by how
well the satellites' C/N0 fits the line of sight the model predicts there.

- **C/N0 at the reference trajectory.** With the reference trajectory, every
  five seconds of A, B and C, line-of-sight satellites (as PLATEAU predicts
  them) and blocked ones separate:

  | Elevation | Line of sight, median | Blocked, median |
  | --- | --- | --- |
  | 5–20° | 32–34 dB-Hz | 23–26 dB-Hz |
  | 20–40° | 34–39 dB-Hz | 24–29 dB-Hz |
  | 40–90° | 42–44 dB-Hz | 28–31 dB-Hz |

- **The model.**
  - `cityLineOfSightProbability`: a logistic in C/N0, centred at
    28 + 9 sin(elevation) dB-Hz with a 3 dB scale, clamped to 0.1–0.9.
  - The particle's log weight gains w × Σ log p (a predicted
    line-of-sight satellite) or log(1 − p) (a blocked one).
- **Held-out check.** The threshold and the two weights below were looked
  at on A, B and C. Segment D was kept out of both: run3, 181680–181920 s,
  Shinonome to Ariake, 696 PLATEAU buildings (Koto meshes 53393673/74 added),
  origin 35.6440 139.7920 44.0.

| Segment | `gnss spp` | Weighted filter | `--city-shadow 0.25` | `--city-shadow 0.5` | No buildings |
| --- | --- | --- | --- | --- | --- |
| A | 17.7 / 5.3 / 37.5 m | 5.8 / 2.8 / 14.7 m | **5.3 / 2.4** / 12.5 m | 5.5 / 2.7 / 12.8 m | 6.4 / 4.2 / **11.8** m |
| B | 8.1 / 4.1 / 15.4 m | 5.2 / **2.8** / **9.9** m | 5.0 / 3.1 / 10.3 m | **4.9** / 3.3 / 10.0 m | 7.0 / 3.9 / 14.0 m |
| C | 9.1 / 5.3 / 15.9 m | 9.1 / 6.1 / 14.8 m | **8.2** / 6.0 / **13.5** m | 8.3 / **5.8** / 15.1 m | 8.6 / 5.8 / 16.8 m |
| D (held out) | 12.3 / 10.9 / 17.9 m | 11.0 / 10.4 / 16.7 m | 10.0 / 7.7 / 16.4 m | **9.6 / 5.1 / 16.3** m | 9.9 / 7.8 / 16.4 m |

The weighted filter, *no buildings* and shadow columns all use
`--city-multi-gnss --city-nlos late --city-weighting --city-filter`.

- **Effect.**
  - Shadow matching improves RMS on every segment.
  - On D the map-aided ranging alone is worse than no map, and shadow
    matching turns that around: the median goes from 10.4 m to 5.1 m,
    against 7.8 m without buildings.
  - Larger weights hurt: at w = 2, A is 7.4 m RMS and C has a 26.8 m p95.
    The C/N0 classes overlap (a blocked satellite can still come in strong
    off a wall), and with too much weight that wins over the ranging.
- **DGNSS on D.** `--dgnss` alone does not help D (12.8 m RMS), as on C.
- **Recommended.**

  ```bash
  gnss spp --obs rover.obs --nav base.nav --out city.pos \
      --city-model area.gml <lat> <lon> <h> \
      --city-multi-gnss --city-nlos late --city-weighting --city-filter \
      --city-shadow 0.5
  ```

- **Tests.** `CityShadowMatchingTest` uses the PLATEAU fixture with strong
  signals in line of sight and weak ones behind blocks: the true point
  explains them better than most points around it, 20–60 m away.

### Bridges and elevated roads

Elevated expressways, railways and bridges hang over many Tokyo roads, and
LOD1 buildings do not hold them.

- **What was missing.** At the reference trajectory, satellites PLATEAU
  buildings call line of sight but that arrive below 25 + 9 sin(elevation)
  dB-Hz:

  | Segment | Buildings only | Buildings + bridges |
  | --- | --- | --- |
  | A | 21% | 21% |
  | B | 6% | 6% |
  | C | 23% | 3% |
  | D | 20% | 10% |

  On C the shadow model's mean log-likelihood goes from −0.63 to −0.30.
- **Loading them.**
  - PLATEAU publishes bridges per ward as `brid` files with LOD2
    surfaces. Each ward's file holds its own bridges, so take every ward's.
  - `extract_plateau_lod1.py` keeps every surface of a bridge in the
    selection.
  - `CityModel` loads them as overhead structures (`addOverhead`). They
    block a ray only where it is more than 1 m above the antenna, so a car
    on the deck still sees the sky.
  - They do not reflect, and they do not count as indoors.

  ```bash
  python3 scripts/signal/extract_plateau_lod1.py \
      53393652_bldg_6697_op.gml 13108_koto-ku_*_53393652_brid_6697_op.gml \
      13103_minato-ku_*_53393652_brid_6697_op.gml area.gml --box S W N E
  ```

- **Models.** Same boxes, with the `brid` files of the same meshes: 28
  bridges (A, B), 74 (C) and 42 (D).

| Segment | `gnss spp` | Shadow 0.5, buildings | Bridges, no shadow | Bridges, shadow 0.25 | Bridges, shadow 0.5 |
| --- | --- | --- | --- | --- | --- |
| A | 17.7 / 5.3 / 37.5 m | **5.5** / 2.7 / 12.8 m | 7.5 / 2.7 / 14.2 m | 6.3 / **2.5** / 13.1 m | 7.1 / 4.0 / **12.6** m |
| B | 8.1 / 4.1 / 15.4 m | 4.9 / 3.3 / **10.0** m | 5.4 / **2.9** / 10.9 m | 5.0 / 3.0 / 11.1 m | **4.8** / 3.1 / 10.1 m |
| C | 9.1 / 5.3 / 15.9 m | 8.3 / 5.8 / 15.1 m | 5.5 / 4.0 / 10.1 m | 3.9 / 2.6 / 7.0 m | **3.5 / 2.2 / 6.3 m** |
| D (held out) | 12.3 / 10.9 / 17.9 m | 9.6 / 5.1 / 16.3 m | 8.1 / 4.6 / 13.4 m | 7.8 / 4.5 / **12.1** m | **7.6 / 4.0** / 15.7 m |

All filter columns use `--city-multi-gnss --city-nlos late --city-weighting
--city-filter`.

- **C and D.**
  - Waterfront roads, partly under elevated structures from the `brid`
    layer.
  - With the bridges, C's RMS falls from 9.1 m (SPP) to 3.5 m, and its
    median from 5.3 m to 2.2 m.
  - D, kept out of every choice so far, goes from 12.3 m to 7.6 m RMS.
- **A.**
  - The median and p95 improve, but five epochs at 188153–188157 s jump
    up to 59 m.
  - At the reference position there, the model blocks every satellite (an
    overhead structure by Tokyo Station). The signals are weak too.
  - The filter follows the few particles that still see some sky.
  - Fixed by coasting, below.
  - A's RMS is worse for it.
- **B.** Unchanged within a few decimetres: no bridge over its streets.
- **Cost.**
  - C has 23 435 bridge triangles against 9 072 wall triangles. That
    doubles the run time (26 s against 12 s for 421 epochs, 1000
    particles).
  - It stays at double, not more, because bridges are not reflection
    candidates and the ray test skips triangles below the rising ray.
- **Tests.** `CityModelTest.OverheadDeckBlocksFromBelowOnly` checks a deck
  6 m up:
  - it blocks the zenith under it, but not a low satellite beside it;
  - it blocks nothing from on top of it, or from within the clearance;
  - it is not indoors, and it reflects nothing.

### Coasting under structures

At A's jump (188152–188157 s), the C/N0 says fewer than four satellites are
in line of sight, and the model agrees where the particles are. The ranging
there is all diffracted or reflected. Weighting by it pulled the cloud to
wherever some sky was open, up to 51 m away.

- **The rule.**
  - The filter coasts: it moves on the velocity and skips the measurement
    update.
  - It does so when fewer than 4 satellites have a line-of-sight C/N0
    (`cityLineOfSightProbability` > 0.5), and the median particle has at
    most 2 in line of sight in the model.
  - At most 10 s in a row. It is on by default; `--city-no-coast` turns it
    off.
- **Why both conditions.**
  - Weak signals alone happen on 135 of A's 420 epochs, mostly in deep
    canyons where the filter does well.
  - A first rule that trusted the signals over the map (the C/N0 says in
    view, the model says blocked) triggered only after the cloud had
    drifted. It then held it there, and A became worse.

| Segment | Bridges, shadow 0.5 | + coasting | Epochs coasted |
| --- | --- | --- | --- |
| A | 7.1 / 4.0 / 12.6 m | **5.7 / 2.7** / 13.5 m | 5 |
| B | 4.8 / 3.1 / 10.1 m | 4.8 / 3.1 / 10.1 m | 1 |
| C | 3.5 / 2.2 / 6.3 m | 3.6 / 2.4 / 6.1 m | 1 |
| D (held out) | 7.6 / 4.0 / 15.7 m | 7.4 / 4.3 / **11.7** m | 3 |

- **A.**
  - The worst error falls from 51 m to 23 m.
  - The RMS is now back level with the model without bridges (5.5 m).
- **D.** The p95 falls by 4 m.
- **B and C.** No change.
- **Without bridges.** Coasting changes nothing, since the median particle
  never sees so little sky there.
- **Tests.** `CityParticleFilterTest.CoastsUnderAStructure` drives under a
  deck at 10 m/s:
  - with weak signals it coasts on the velocity, and stops at the limit;
  - with strong signals under the deck, or with coasting off, it does not.

Recommended for real data (city model cut with the `brid` files):

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> \
    --city-multi-gnss --city-nlos late --city-weighting --city-filter \
    --city-shadow 0.5
```

| Segment | `gnss spp` | Recommended |
| --- | --- | --- |
| A | 17.7 / 5.3 / 37.5 m | 5.7 / 2.7 / 13.5 m |
| B | 8.1 / 4.1 / 15.4 m | 4.8 / 3.1 / 10.1 m |
| C | 9.1 / 5.3 / 15.9 m | 3.6 / 2.4 / 6.1 m |
| D (held out) | 12.3 / 10.9 / 17.9 m | 7.4 / 4.3 / 11.7 m |

### Whole runs

The segments were picked from runs 1 and 3. Whole runs check what they
missed: run 1 (2390 s, 10.3 km) and run 2 (1830 s, 7.2 km). No choice so
far used run 2. Both are evaluated at 1 Hz, against the reference, by the
same metrics.

- **Models.**
  - Every PLATEAU mesh a trajectory passes within 150 m of: 14 meshes,
    every ward's `bldg` and `brid` file.
  - Cut to one box with `extract_plateau_lod1.py`: 18 459 buildings and
    151 bridges for both runs, and 4 135 buildings and 67 bridges for run 2.
  - Loaded whole (`--city-radius 0`), with the origin at the trajectory's
    centre and mean height.
  - To keep that usable, `indoor()` now looks only at the footprints in the
    point's grid cell (same output).
- **First result: run 2 was worse than SPP.**
  - 5.7 m RMS and 193 epochs over 10 m, against 3.7 m and 48.
  - In its two long failures the car drives on bridges, 2–5 m above the
    fixed search height. In the model it is under the deck, which blocks
    every satellite, while 23 arrive strong. In one of them a second deck
    passes 10 m higher.
- **Deck levels.**
  - `CityModel::deckLevels` rasterises the near-horizontal bridge surfaces
    on a 2 m grid, merging a deck's top and bottom.
  - Where there is one, each particle also tries the antenna 2 m above
    every deck, and keeps the level that explains the epoch best
    (`CityParticleFilterConfig::deck_levels`, on by default).
  - Coasting still tests street level: weak signals already rule out an
    open deck.

| Run | `gnss spp` | `gnss spp --dgnss` | Filter, no buildings | Filter, recommended |
| --- | --- | --- | --- | --- |
| 1 | 8.3 / 1.8 / 20.4 m, 227 > 10 m | 7.1 / **1.2** / 17.6 m, 189 | 6.4 / 2.4 / 13.3 m, 200 | **3.9** / 2.2 / **7.7** m, **60** |
| 2 | 3.7 / 1.3 / 6.3 m, 48 | **3.2 / 0.6 / 4.5** m, 39 | 4.0 / 2.0 / 7.4 m, 35 | 3.7 / 1.7 / 8.0 m, **23** |
| 2, + `--dgnss` | | | | 3.2 / 1.4 / 7.0 m, **15** |

Deck levels on the segments:

| Segment | Before | With deck levels |
| --- | --- | --- |
| A | 5.7 / 2.7 / 13.5 m | 5.7 / 2.7 / 13.4 m |
| B | 4.8 / 3.1 / 10.1 m | 5.1 / 3.3 / 10.2 m |
| C | 3.6 / 2.4 / 6.1 m | 3.2 / 2.2 / 5.8 m |
| D (held out) | 7.4 / 4.3 / 11.7 m | **4.8** / 4.3 / **8.8** m, 9 > 10 m (was 74) |

- **Run 1.**
  - The filter halves SPP's RMS, cuts its p95 to under two fifths, and
    takes epochs over 10 m from 227 to 60.
  - The map does most of that: without buildings it is 6.4 m and 200.
- **Run 2: mostly open sky.**
  - The filter removes the tail: 23 epochs over 10 m against 48, or 15 with
    DGNSS.
  - It does not beat SPP elsewhere. Its median is 1.7 m against 1.3 m,
    and DGNSS SPP reaches 0.6 m.
- **Where it stops.**
  - In the open, the filter's median sits at 1.4–2.2 m. Particles spread
    by 0.5 m/s per second, residuals are scored with a 5 m sigma, and ray
    tracing is shared in 0.5 m cells.
  - Good SPP (or DGNSS) is sharper than that.

### SPP under open sky

`--city-spp-open <sigma>` makes the SPP fix a measurement as strong as the
sky is open.

- **SPP error against openness.** On run 1, by the share f of satellites
  whose C/N0 says line of sight:

  | f | Median | p90 |
  | --- | --- | --- |
  | 0.9 or more | 1.3 m | 2.0 m |
  | 0.8–0.9 | 1.5 m | 6.4 m |
  | 0.7–0.8 | 1.9 m | 15.9 m |
  | under 0.7 | 2.8–3.3 m | 10–19 m |

  Run 2 shows the same order.
- **The rule.**
  - The SPP fix's sigma is `sigma` at f ≥ 0.9 and ten times that at
    f = 0.7, log-linear between. Below 0.7 it is not used.
  - The penalty is capped at 3 sigma, so a single bad fix cannot empty
    the filter.
- **Choosing sigma.** Picked on run 1 from 1, 2 and 3 m:

  | Sigma | RMS | Median | p95 |
  | --- | --- | --- | --- |
  | none | 3.90 m | 2.19 m | 7.67 m |
  | 1 m | 3.81 m | **1.75** m | **7.39** m |
  | 2 m | **3.57** m | 1.92 m | 7.45 m |
  | 3 m | 3.73 m | 2.04 m | 7.77 m |

  1 m was kept, and used unchanged everywhere else.

| | SPP (or DGNSS SPP) | Filter | + `--city-spp-open 1` |
| --- | --- | --- | --- |
| Run 1 | 8.3 / 1.8 / 20.4 m, 227 > 10 m | 3.9 / 2.2 / 7.7 m, 60 | 3.8 / **1.75** / 7.4 m, 56 |
| Run 1, DGNSS | 7.1 / **1.2** / 17.6 m, 189 | | **3.6** / 1.5 / **7.0** m, **55** |
| Run 2 (held out) | 3.7 / **1.3** / **6.3** m, 48 | 3.7 / 1.7 / 8.0 m, 23 | **3.4** / 1.4 / 7.0 m, **23** |
| Run 2, DGNSS | 3.2 / **0.6 / 4.5** m, 39 | 3.2 / 1.4 / 7.0 m, 15 | **3.1** / 0.9 / 6.7 m, **15** |
| A | 17.7 / 5.3 / 37.5 m | 5.7 / 2.7 / 13.4 m | **5.4** / 2.8 / **11.1** m |
| B | 8.1 / 4.1 / 15.4 m | 5.1 / 3.3 / 10.2 m | **4.8 / 2.8 / 9.7** m |
| C | 9.1 / 5.3 / 15.9 m | 3.2 / 2.2 / 5.8 m | **3.0 / 2.0 / 5.5** m |
| D (held out) | 12.3 / 10.9 / 17.9 m | **4.8 / 4.3 / 8.8** m | 5.1 / 4.4 / 10.5 m |

Here *Filter* is the recommended setting with deck levels, and the A–D
rows are without DGNSS.

- **Run 2, held out.**
  - The median comes from 1.7 m to 1.4 m, and RMS from 3.7 m to 3.4 m.
  - SPP still has the better median (1.3 m) and p95 (6.3 m). The filter
    has half its epochs over 10 m.
- **With DGNSS on run 2.**
  - The median comes from 1.4 m to 0.9 m.
  - DGNSS SPP alone is 0.6 m at the median and 4.5 m at p95, against
    39 epochs over 10 m to the filter's 15.
- **Segments.** A, B and C improve. D gets a little worse (5.1 against
  4.8 m RMS).
- **Summary.**
  - Where the sky is open, the filter now comes close to SPP and DGNSS,
    but does not match them.
  - Where it is not, it removes most of their large errors.

Recommended (with DGNSS if a base station is available):

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> --city-radius 0 \
    --city-multi-gnss --city-nlos late --city-weighting --city-filter \
    --city-shadow 0.5 --city-spp-open 1 [--dgnss base.obs]
```

- **Tests.** `CityParticleFilterTest.SppCountsAsMuchAsTheSkyIsOpen` checks
  the sigma:
  - 2 m with every satellite strong, and the log-linear value at about 80%;
  - none at 50%, or without a fix.

### Least-squares polish

`--city-refine <m>` polishes each filter fix with ordinary least squares.

- **Where the floor was.**
  - Narrowing the particles' process noise did not move the open-sky median
    (run 1 with DGNSS: 1.54 m at 0.5 m/s, 1.53 m at 0.2 m/s, 1.49 m at
    1 m/s), and neither did a narrower measurement sigma (3 m).
  - The floor is the map ranging itself: a broad likelihood (sigma 5 m)
    with one median clock per constellation. Without the SPP term the
    filter's median is 1.7–1.9 m even where 90% of the C/N0 says line of
    sight.
- **The polish** (`CityRangingEpoch::refine()`).
  - Takes only the satellites the model gives line of sight at the
    particle mean, and solves for 3D position and one clock per
    constellation, weighted as the map cost.
  - Drops residuals over max(4 × median absolute residual, 5 m) one at a
    time. A threshold on the RMS let one bad range hide itself.
  - Needs three more rows than unknowns, and gives up at an RMS over 5 m.
  - The filter keeps it, horizontally only, when it moves the mean less
    than max(m, 2 × particle spread). The particles are untouched.
- **Choosing m.** 3 m and 1 m on run 1 with DGNSS gave 1.18 and 1.23 m at
  the median; 3 m was kept. About two epochs in three are polished (1598 of
  2385 on run 1).

| | DGNSS SPP | `--city-spp-open 1` | + `--city-refine 3` |
| --- | --- | --- | --- |
| Run 1 | | 3.81 / 1.75 / 7.39 m, 56 | **3.70 / 1.50 / 7.20** m, **52** |
| Run 1, DGNSS | 7.09 / 1.20 / 17.64 m, 189 | 3.57 / 1.54 / 7.01 m, 55 | **3.48 / 1.17 / 6.96** m, **54** |
| Run 2 | | 3.43 / 1.41 / 6.96 m, 23 | **3.34** / 1.41 / **6.77** m, 23 |
| Run 2, DGNSS | 3.21 / **0.58 / 4.50** m, 39 | 3.05 / 0.93 / 6.67 m, 15 | **2.90 / 0.58** / 6.56 m, **14** |
| A | | **5.42** / 2.84 / **11.09** m | 5.61 / **2.61** / 11.14 m |
| B | | 4.79 / 2.80 / 9.69 m | **4.62 / 2.32 / 9.63** m |
| C | | 3.02 / **2.03** / 5.49 m, **3** | **2.98** / 2.08 / **5.33** m, 5 |
| D (held out) | | 5.06 / 4.40 / 10.50 m | **5.04** / 4.40 / 10.50 m |

- **Run 2 is not a clean hold-out any more.** It was used to find the
  floor, so the parameters here were chosen on run 1 only.
- **With DGNSS**, the filter now matches DGNSS SPP's median on both runs
  (1.17 against 1.20 m, 0.58 against 0.58 m) and keeps its small tail:
  14 epochs over 10 m on run 2 against 39.
- DGNSS SPP still has the better p95 on run 2 (4.5 against 6.6 m).
- **Segments** move little. A trades a better median for a slightly worse
  RMS; D is unchanged.

Recommended (with DGNSS if a base station is available):

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> --city-radius 0 \
    --city-multi-gnss --city-nlos late --city-weighting --city-filter \
    --city-shadow 0.5 --city-spp-open 1 --city-refine 3 [--dgnss base.obs]
```

- **Tests.** `CityRangingEpochTest.RefineSolvesOnTheSatellitesInLineOfSight`:
  - from 5 m off, with one range 40 m long, the polish lands within 0.5 m
    and drops exactly that range;
  - inside a building it gives up.

### Feeding the polish back

`--city-refine-feed <sigma>` also weighs the particles by the polished fix,
as a horizontal measurement of that sigma (penalty capped at 3 sigma), so
the next epoch starts from it. The reported spread is then the spread after
it.

- **Choosing sigma.** Picked on run 1 from 1, 2 and 4 m (RMS / median /
  p95, epochs over 10 m):

  | Sigma | Run 1 | Run 1, DGNSS |
  | --- | --- | --- |
  | none | 3.70 / 1.50 / 7.20 m, 52 | 3.48 / 1.17 / 6.96 m, 54 |
  | 1 m | 3.37 / 1.46 / 7.15 m, 46 | 2.98 / **1.09** / 6.32 m, 41 |
  | 2 m | 3.14 / **1.46 / 6.71** m, 39 | **2.94** / 1.11 / **6.18** m, **38** |
  | 4 m | **3.10** / 1.50 / 6.75 m, **37** | 2.97 / 1.14 / 6.19 m, 46 |

  2 m was kept.

| | `--city-refine 3` | + `--city-refine-feed 2` |
| --- | --- | --- |
| Run 2 | 3.34 / 1.41 / 6.77 m, **23** | **3.01 / 1.40 / 5.60** m, 24 |
| Run 2, DGNSS | **2.90** / 0.58 / 6.56 m, **14** | 3.24 / **0.57 / 5.82** m, 25 |
| A | 5.61 / 2.61 / **11.14** m | **4.81 / 2.13** / 11.28 m |
| B | 4.62 / 2.32 / 9.63 m, 9 | **3.85 / 2.30 / 7.73** m, **6** |
| C | 2.98 / 2.08 / 5.33 m, 5 | **2.80** / 2.10 / **5.26** m, **2** |
| D (held out) | 5.04 / 4.40 / 10.50 m, 14 | **4.76 / 4.21 / 9.51** m, **7** |

- **Run 2 with DGNSS got worse with the default seed.** All of it is one
  event: the cloud, narrowed by the feed while the sky was closing, lost
  the car at about 177907 s and sat 30 m off for 12 s.
  - Feeding only under open sky (80% of the C/N0 in line of sight) made
    both runs worse (run 1 with DGNSS: 3.36 m RMS, 56 over 10 m), so it was
    dropped.
  - The event itself comes with every seed (4–5 satellites for three
    seconds); how long the cloud stays off is what differs. With DGNSS,
    seeds 2 and 3
    (RMS / p95, over 10 m, without and with the feed):

    | Seed | Run 1 | Run 2 |
    | --- | --- | --- |
    | 2 | 3.13 → 2.94 m, 6.95 → 6.26 m; 46 → 44 | 2.98 → 2.77 m, 6.35 → 5.33 m; 17 → 15 |
    | 3 | 3.36 → 3.08 m, 6.50 → 6.55 m; 53 → 52 | 3.02 → 2.83 m, 6.79 → 5.55 m; 25 → 17 |

    Over the three seeds and two runs the feed lowers the RMS in five
    cases of six, and the count over 10 m in five.
  - The same seed spread (about ±0.2 m RMS, ±5 epochs over 10 m) applies
    to every table in this document.

Recommended (with DGNSS if a base station is available):

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> --city-radius 0 \
    --city-multi-gnss --city-nlos late --city-weighting --city-filter \
    --city-shadow 0.5 --city-spp-open 1 --city-refine 3 \
    --city-refine-feed 2 [--dgnss base.obs]
```

- **Tests.** `CityParticleFilterTest.PolishedFixTightensTheCloud`: on an
  open street the polish is kept within 0.5 m of the truth, and fed back
  it makes the cloud at least 20% narrower.

### Seed spread and particle count

The particle filter is random. With DGNSS and the recommended setting, five
seeds per run (RMS mean and range; epochs over 10 m, mean and range):

| Setting | Run 1 | Run 2 |
| --- | --- | --- |
| 1000 particles | 2.96 m (2.91–3.08); 44 (38–52) | 2.99 m (2.76–3.32); 17.4 (14–25) |
| Feed penalty capped at 2 instead of 4.5 | 3.07 m (2.98–3.34); 49 (42–59) | 2.99 m (2.80–3.17); 18.6 (14–22) |
| Feed only within 10 m of the SPP fix | 2.97 m (2.91–3.05); 44 (41–51) | 2.93 m (2.59–3.31); 18.4 (16–24) |
| **2000 particles** | **2.91 m (2.77–3.03); 37.4 (33–41)** | **2.90 m (2.75–3.10); 18.4 (17–20)** |

- **The tail is one hard place.** On run 2 the seeds differ mostly in the
  event at about 177907 s: 4–5 satellites for three seconds, then a cloud
  that sits 10–30 m off for 5 to 13 s.
  - The polish, taken around the wrong mean, confirms it, and the 2% of
    particles reset around the SPP fix take its full penalty.
  - Loosening the feed (a lower cap, or feeding only when the polish
    agrees with SPP) did not help on average.
- **More particles** narrow the spread and lower the mean on both runs.
  They cost less than twice the time, because neighbouring particles share
  the ray-tracing cache: on one core of this machine, run 1's 2388 s of
  data take 397 s with 1000 particles (0.17 × real time) and 545 s with
  2000 (0.23 ×).
- The segments (one seed, 240–420 epochs) move both ways with 2000
  particles: D improves (4.76 → 4.39 m RMS), A and B get worse
  (4.81 → 5.09 m, 3.85 → 4.35 m). This is within what one seed varies
  there.
- **Recommended.** Use `--city-particles 2000` when time allows. The
  default stays at 1000, and the tables above use it.

### Lessons from MRTKLIB and tightly-coupled-gnss-imu-fgo

Four ideas from two other projects, each tried in the city filter on its
own, decided on run 1, then checked on run 2 and the segments:

- From MRTKLIB's enhanced SPP seed (`enhanced_spp_seed = "cn0+tdcp"`): TDCP
  velocity and its C/N0 code variance.
- From [tightly-coupled-gnss-imu-fgo](https://github.com/inuex35/tightly-coupled-gnss-imu-fgo)
  (commit `310f448`): its Doppler-phase slip check and its Cauchy
  M-estimator.

#### TDCP velocity (`--city-tdcp`, `--city-hold-velocity`)

- **Why.** The prediction used this epoch's SPP Doppler velocity, or a
  3 m/s random walk when SPP had none. In the run 2 event at 177907 s, SPP
  had 4–5 satellites and no fix, and the cloud drifted.
- **What.** `CarrierVelocity` solves the velocity from one receiver's
  time-differenced carrier phase:
  - It uses the primary signal of each satellite, with no loss of lock.
  - The phase change must agree with the mean Doppler within a cycle
    (the upstream slip check).
  - Rows are solved by `rtk_carrier_prior::solveTdcpDisplacement()`.
  - With no velocity at all, `--city-hold-velocity` keeps the last one.
- **How often.** TDCP gives the velocity on 2267 of 2385 run 1 epochs.
- **Settings on run 1** (DGNSS, RMS / median / p95, over 10 m):
  - TDCP: 2.94 → 2.86 / 0.95 / 4.72 m, but 38 → 56 over 10 m.
  - TDCP plus the velocity hold: 2.60 / 0.94 / 4.73 m, 34 over 10 m.
  - Hold length (3, 5 or 10 s) and TDCP sigma (0.05 to 0.2 m/s) change
    nothing: the 0.2 m-per-step noise floor dominates.
  - Lowering that floor to 0.1 or 0.05 m made p95 worse (6.24 m).
  - Kept: `--city-tdcp 0.1 --city-hold-velocity 5`.

#### C/N0 code variance (`--city-weighting-cn0`)

- **What.** MRTKLIB's enhanced-seed variance: 0.09 (1 + 1/sin² el) m², plus
  0.25 × 10^((50 − C/N0)/10) m² below 50 dB-Hz, uncapped. The default caps
  the C/N0 factor at 4 in sigma.
- **Against the alternatives on run 1** (with TDCP and hold):

  | Weighting | DGNSS | No DGNSS |
  | --- | --- | --- |
  | Default (elevation, C/N0 capped) | 2.60 / 0.94 / 4.73 m, 34 | **2.74 / 1.36** / 5.08 m, 38 |
  | C/N0 only, 20 dB-Hz floor (tightly-coupled-gnss-imu-fgo) | 2.45 / **0.89** / 4.16 m, 31 | 2.89 / 1.49 / 5.90 m, **36** |
  | MRTKLIB | **2.39** / 0.90 / **4.02** m, **28** | 2.88 / 1.43 / **4.17** m, **36** |

  MRTKLIB's was kept for its p95. Without DGNSS it costs a little median.

#### Cauchy loss (`--city-cauchy <k>`)

- **What.** A line-of-sight residual costs k² log(1 + w r²/k²) instead of
  w r², still capped at 20 m. This is the loss tightly-coupled-gnss-imu-fgo
  switched to.
- **Widths on run 1:**

  | k | DGNSS | No DGNSS |
  | --- | --- | --- |
  | none | 2.39 / 0.90 / 4.02 m, 28 | 2.88 / 1.43 / 4.17 m, 36 |
  | 3 m | 2.56 / 0.89 / 3.83 m, 37 | 2.98 / 1.40 / 4.07 m, 59 |
  | 4 m | 2.72 / 0.89 / 4.43 m, 33 | 2.72 / 1.41 / 4.78 m, **28** |
  | **6 m** | **2.27 / 0.88 / 3.58** m, **26** | **2.55** / 1.41 / **3.99** m, 31 |
  | 12 m | 2.33 / 0.88 / 3.53 m, 31 | 2.76 / 1.42 / 4.15 m, 39 |

  6 m was kept.

#### All four together

| | Before (`--city-refine-feed 2`) | + TDCP, hold | + C/N0 variance | + Cauchy 6 m |
| --- | --- | --- | --- | --- |
| Run 1, DGNSS | 2.94 / 1.11 / 6.18 m, 38 | 2.60 / 0.94 / 4.73 m, 34 | 2.39 / 0.90 / 4.02 m, 28 | **2.27 / 0.88 / 3.58** m, **26** |
| Run 1 | 3.14 / 1.46 / 6.71 m, 39 | 2.74 / **1.36** / 5.08 m, 38 | 2.88 / 1.43 / 4.17 m, 36 | **2.55** / 1.41 / **3.99** m, **31** |
| Run 2, DGNSS | 3.24 / 0.57 / 5.82 m, 25 | 2.31 / 0.55 / 5.18 m, 7 | 1.78 / **0.47** / 3.56 m, 7 | **1.61 / 0.47 / 3.45** m, **4** |
| Run 2 | 3.01 / **1.40** / 5.60 m, 24 | 2.66 / **1.40** / 4.63 m, 9 | 2.20 / 1.57 / 3.70 m, 8 | **2.01** / 1.56 / **3.26** m, **5** |
| A | 4.81 / 2.13 / **11.28** m | 4.78 / 1.87 / 11.69 m | 4.74 / **1.84** / 11.07 m | **4.66** / 1.85 / 11.86 m |
| B | 3.85 / 2.30 / **7.73** m | 3.42 / 1.56 / 9.09 m | 3.23 / 1.68 / 8.19 m | **2.95 / 1.47** / 8.19 m |
| C | 2.80 / 2.10 / 5.26 m, 2 | 2.86 / **1.97** / 5.61 m, 2 | 2.82 / 2.07 / 5.11 m, 1 | **2.62** / 2.03 / **5.07** m, **0** |
| D (held out) | 4.76 / 4.21 / 9.51 m, 7 | 4.01 / 3.72 / **5.98** m, **2** | **3.95** / 3.40 / 6.20 m, **2** | 4.06 / **2.26** / 7.96 m, 8 |

- **Against DGNSS SPP.** Its figures are 7.09 / 1.20 / 17.64 m with 189
  over 10 m on run 1, and 3.21 / 0.58 / 4.50 m with 39 on run 2. The filter
  with DGNSS is now better on every measure on both runs.
- **D is mixed.** The Cauchy loss halves its median and loses on p95 and
  the count over 10 m.
- **Over five seeds** (with DGNSS, RMS mean and range; over 10 m, mean and
  range):

  | | Run 1 | Run 2 |
  | --- | --- | --- |
  | Before | 2.96 m (2.91–3.08); 44 (38–52) | 2.99 m (2.76–3.32); 17.4 (14–25) |
  | All four | **2.35 m (2.26–2.46); 28.4 (26–32)** | **1.85 m (1.61–2.22); 6.6 (4–8)** |

  Every seed of the new setting beats every seed of the old one on RMS.
- **Not taken from tightly-coupled-gnss-imu-fgo.**
  - The non-holonomic constraint: with a TDCP velocity at about 0.1 m/s,
    the noise floor dominates the prediction, not the direction.
  - Everything carrier-phase RTK (DD factors, LAMBDA, fix-and-hold): it
    needs the FGO path, not this code-only filter.

Recommended (with DGNSS if a base station is available):

```bash
gnss spp --obs rover.obs --nav base.nav --out city.pos \
    --city-model area.gml <lat> <lon> <h> --city-radius 0 \
    --city-multi-gnss --city-nlos late --city-weighting-cn0 --city-cauchy 6 \
    --city-filter --city-shadow 0.5 --city-spp-open 1 --city-refine 3 \
    --city-refine-feed 2 --city-tdcp 0.1 --city-hold-velocity 5 \
    [--city-particles 2000] [--dgnss base.obs]
```

- **Tests.**
  - `CarrierVelocityTest.RecoversTheVelocityAndDropsASlip`: a receiver
    moving at (5, −3, 0.2) m/s, with a 30 m/s clock drift, gets its
    velocity back within 2 cm/s. A 25-cycle slip is dropped by the
    Doppler-phase check.
  - `CityRangingEpochTest.Cn0VarianceDiscountsAWeakBiasedRange`: a
    25 dB-Hz range 4 m long moves the polish less than half as far as
    under the default weighting.
  - `CityRangingEpochTest.CauchyLossTempersOneLongRange`: an 8 m residual
    costs about 37 m² instead of 64 m².

### Still missing

- **Without a base station**, the filter's median on run 2 (1.56 m) still
  trails SPP's (1.29 m). RMS, p95 and the count over 10 m are better.
- **Carrier-phase RTK.** tightly-coupled-gnss-imu-fgo reaches decimetres
  on the same runs with RTK and an IMU. This code-only filter stays at
  metres; joining it with the FGO path is open.
- **Run 3.** Its 21 meshes are not cut yet. It climbs to 59 m on a long
  bridge, which is a test for deck levels.
- **Learnt C/N0 model.** The line-of-sight probability is one logistic for
  every receiver and constellation. Per-constellation medians differ by
  less than 1.5 dB here, and a model calibrated from the receiver's own
  C/N0 envelope fitted the labels worse than the fixed one, so this is
  left as it is.

The simulation results above stand: there, the model that makes the
signals is also the one that solves for them.

## Limits

- **Signals.** L1 C/A of GPS and QZSS, and Galileo E1 and BeiDou B1C without
  their BOC(6,1) part. There is no orbit in the BeiDou messages.
- **Checked in software only.** The samples have been received with
  `gnss signal-rx` and GNSS-SDR (BeiDou with the first only), not with a
  hardware receiver.
- **Propagation.** Urban effects are single specular reflections, off two
  parallel walls or off PLATEAU LOD1 walls (flat roofs, no LOD2 detail).
  Bridges only block.
  There is no diffraction, ground reflection or antenna pattern.
- **Map-aided ranging.** A fixed height, or the ground the building bases
  outline (`--city-terrain`); a grid search per epoch, or a
  particle filter over time (`--city-filter`). Multi-GNSS code only with
  `--city-multi-gnss`.
- **City-model tests use the same ray tracer for the scene and the
  solver.** A real street differs from LOD1 boxes, so the PLATEAU numbers
  are an upper bound on what a perfect model would give.
- **Navigation data.** There is no almanac, and the orbits do not change during
  a capture. `gnss signal-rx` takes the GPS week from `--gps-week`.
- **Sample rate.** The receiver loads the whole capture into memory. Samples
  per millisecond must be a power of two (2.048, 4.096, 8.192 MHz …).
- **Ionosphere.** `tests/fixtures/signal_sim/base.nav` has no Klobuchar header,
  so the captures made from it have no ionospheric delay.
