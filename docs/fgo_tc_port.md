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
