# GPS L1 C/A signal simulator and software receiver

Two CLI tools and a library module (`libgnss++/signal/`) that close the loop
from signal to position on the CPU:

1. **`gnss signal-sim`** writes complex baseband I/Q samples of GPS L1 C/A for
   a static receiver, from a RINEX navigation file.
2. **`gnss signal-rx`** acquires and tracks those samples (or any other
   capture in the same format), decodes the LNAV time of week, and writes
   RINEX 3 observations.
3. **`gnss spp`** solves those observations with the same navigation file.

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
  - Words 3–10 carry zero data with valid parity. The receiver takes the
    ephemeris from the RINEX nav file instead (assisted mode).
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
  - The receiver is static and its clock is ideal, so the first sample is at
    `--tow`.
  - Complex white noise has unit variance per component. Every satellite's
    amplitude is set from `--cn0`.
  - Output is interleaved `int8` (sc8) or `int16` (sc16) I/Q, at any IF.
- **Satellites.** Every GPS satellite with an ephemeris that is above
  `--elevation-mask-deg` at the start time is simulated.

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

## Limits

- **Signals.** GPS L1 C/A only, for a static receiver. There is no
  multipath, NLOS or antenna pattern yet.
- **Navigation data.** The simulated LNAV holds no ephemeris, and the GPS
  week comes from `--gps-week`. A real capture works the same way when its
  broadcast nav is available as RINEX.
- **Sample rate.** The receiver loads the whole capture into memory. Samples
  per millisecond must be a power of two (2.048, 4.096, 8.192 MHz …).
- **Ionosphere.** The fixture nav has no Klobuchar header. The ionosphere
  path is therefore not exercised by the tests.
