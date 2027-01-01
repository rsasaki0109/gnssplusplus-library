# Agent guide

Practical notes for agents and contributors working in this repository.

## Build & test

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build -L core -j$(nproc)   # the CI gate; expect all to pass
```

`ctest` covers the C++ gtest suites plus the Python lanes (CLI tools,
bindings, web UI, ROS2 node smoke). CI runs only the `core` label
(`scripts/ci/run_core_tests.sh`); the total and per-label counts depend on
the optional components found (GTSAM, ROS 2), so compare against a run of
the base commit rather than a fixed number. A plain `ctest` also runs
unlabelled tests that need more than a fresh checkout:
`python_packaging_tests` and `python_trajectory_bundle_tests` need the
Python bindings (`libgnsspp`; the default configure requires pybind11, and
with `-DGNSSPP_BUILD_PYTHON_BINDINGS=OFF` these two fail), and
`python_smartphone_native_fgo_pdc_factor_hypotheses_tests` reads a local
`output/smartphone-r5/...` artifact. A few Python CLI tests are timing
sensitive; if one fails under `-j`, re-run it serially before treating it
as a regression.

The `RTKRealDataTest.*` gtests skip unless `data/{rover,base,navigation}`
exist; they assert against a historical fixture dataset that is not the
PPC data (see below), so do not point those symlinks at PPC runs.

## Optional GTSAM backend

`find_package(GTSAM QUIET CONFIG PATHS /usr/local/lib/cmake/GTSAM)` gates
the FGO GTSAM backend (`fgo_gtsam_backend.cpp`,
`fgo_gtsam_fixed_lag.cpp`). The backend needs GTSAM 4.3.x
(`gtsam/navigation/CarrierPhaseFactor.h` is not in 4.2).

Local setup used for verification:

```bash
# built from source with system Eigen, no TBB, no Boost:
cmake -S <gtsam-src> -B <gtsam-build> -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=$HOME/.local -DGTSAM_USE_SYSTEM_EIGEN=ON \
    -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
    -DGTSAM_ENABLE_BOOST_SERIALIZATION=OFF -DGTSAM_USE_BOOST_FEATURES=OFF
cmake --build <gtsam-build> -j$(nproc) && cmake --install <gtsam-build>

# configure this repo against it:
cmake -S . -B build -DGTSAM_DIR=$HOME/.local/lib/cmake/GTSAM

# runtime: gtsam's bundled libs live in ~/.local/lib
export LD_LIBRARY_PATH=$HOME/.local/lib:${LD_LIBRARY_PATH:-}
ctest --test-dir build -j8
```

Do not replace `LD_LIBRARY_PATH`; append to it or ROS 2 libraries stop
resolving.

The main CI lanes configure without GTSAM, so they skip this code and its
tests (`gnss_fgo_tc`, `python_gnss_fgo_tc_cli_tests`, the GTSAM gtests).
`.github/workflows/gtsam.yml` builds GTSAM `GTSAM_REF` with the options above
(cached under `~/gtsam-install`) and runs the `core` label against it.
Changing the GTSAM version or its options means updating that workflow and
bumping its cache key.

## Memory and ARM

`tests/test_live_memory.py` (label `core`, Linux) runs `gnss_live` through a
month of data time and fails when its memory exceeds or outgrows the limits;
`scripts/ci/live_memory_soak.py` is the same run at any length. Raise a limit
only on purpose, and update `docs/edge_devices.md` with it.
`.github/workflows/arm64.yml` runs the `core` label on an ARM64 runner every
week and on demand, not on pull requests.

## Published gnss_fgo_tc figures

The README and `docs/fgo_tc_port.md` quote `gnss_fgo_tc` PPC figures held in
`docs/fgo_tc_release_baseline.json`; ctest
(`python_fgo_tc_release_figures_tests`) checks the docs against it. After a
change to the `fgo_tc*` sources, and before a release, run
`python3 scripts/release/check_fgo_tc_figures.py run --binary
build/apps/gnss_fgo_tc --dataset-root <PPC-Dataset> --jobs 3`. If a figure
moves on purpose, rerun with `--update-baseline` and update the docs in the
same change.

## Behavior-preserving refactor gate

Solver refactors must be pure code motion. Verify on real data:

```bash
ln -sf PPC-Dataset/tokyo/run1/rover.obs data/rover.obs
ln -sf PPC-Dataset/tokyo/run1/base.obs  data/base.obs
ln -sf PPC-Dataset/tokyo/run1/base.nav  data/navigation.nav
./build/examples/rtk_positioning data > after.txt 2>&1
```

Diff `after.txt` against a baseline captured from the pre-change tree
(e.g. a `git worktree` at the base commit). Output must be byte-identical.
Remove the symlinks afterwards so `RTKRealDataTest.*` returns to skipping.

## Browser GUI (WebAssembly)

`web/` is an RTKLIB-style GUI (published at `/app/` by
`.github/workflows/docs.yml`) that runs `gnss_convert`, `gnss_rinex_info`,
`gnss_visibility`, `gnss_spp`, `gnss_solve`, `gnss_fuse`, `gnss_ppp`,
`gnss_fgo`, `gnss_signal_sim`, `gnss_signal_rx`, `gnss_city_visibility` and `gnss_multi_antenna` compiled unchanged with Emscripten (`wasm/CMakeLists.txt`,
`bash wasm/build.sh`; see `wasm/README.md`).

- `web/js/commands.js` maps GUI fields to CLI flags, and `web/js/options.js`
  maps them to `--config` TOML keys. Renaming or removing one of those flags
  must update them and `web/test/web_app.test.mjs`
  (`node --test web/test/web_app.test.mjs`, ctest `web_app_js_tests`).
- `wasm/test/smoke.mjs` runs the demo pipeline (RTCM3 -> RINEX -> visibility,
  RTK, RTK + IMU, FGO, SPP, PPP, urban canyon, visibility map, radio propagation, spoofing) on the wasm build in CI; keep it passing when
  solver output changes. `wasm/test/browser.mjs` then drives the assembled
  site in headless Chromium (Playwright 1.63.0) with the same wasm: every
  Post-process mode, Plot with map / error colouring / PNG, *Keep files
  after reload*, and the `sky.html` / `prop.html` / `spoof.html` / `logcheck.html` / `simulator.html` / `attitude.html` / `antennas.html` / `drone.html` / `echo.html` / `imu.html` showcase pages; it fails on page or console errors and on requests to other
  sites than the map tile hosts. Run it locally with
  `node wasm/test/browser.mjs <site dir>` after `wasm/assemble_site.py`.
  With `--samples <dir>` both also run Galileo HAS (IDD and E6-B pages),
  BeiDou PPP-B2b, MADOCA-PPP and CLAS on public samples (`PPP_SAMPLES` in `smoke.mjs`:
  MADOCALIB, CLASLIB, cssrlib-data; the Docs workflow checks out exactly
  those files) and compare with the native `gnss ppp` results recorded there.
- `web/js/interference.js` is the browser twin of
  `scripts/report/interference_check.py`; change thresholds in both
  (`web_app.test.mjs` compares them on `tests/fixtures/interference`).
- `web/js/imu_check.js` is the browser twin of
  `apps/commands/diagnostics/gnss_imu_check.py`; change both
  (`web_app.test.mjs` compares verdicts and numbers).
- The wasm link sets mirror `apps/CMakeLists.txt`; keep them in step, and do
  not add `Threads::Threads` / `-pthread` there (static hosting has no
  cross-origin isolation, so no SharedArrayBuffer).
- The Pages site root is the landing page `pages/` (copied by
  `scripts/docs/assemble_pages_root.py`, which also redirects the old docs
  addresses); MkDocs is published under `/docs/` (`site_url` in
  `mkdocs.yml`), the GUI under `/app/`. Link to docs from `web/` as
  `../docs/<page>/`.
- The page makes no requests to other sites except map tiles in Plot
  (`web/js/tiles.js`), and only after the user picks a map background;
  keep it that way (no CDNs or analytics; vendor anything the GUI needs).

## Conventions

- Conventional commits (`feat:`, `fix:`, `refactor:`, `build:`, `docs:`,
  `test:`).
- Solver implementations follow the per-concern TU pattern:
  `ppp_*.cpp`, `rtk_*.cpp` / `fgo_*.cpp` with shared helpers as inline
  functions in a sibling `*_internal.hpp`
  (`libgnss::ppp_internal` / `rtk_internal` / `fgo_internal` /
  `fgo_gtsam_internal`). Add new solver sources to the canonical lists at
  the top of the root `CMakeLists.txt`; RTK runtime sources compile once
  via the `gnss_rtk_core` OBJECT library and are packaged into both
  `gnss_lib_solvers` and `gnss_rtk_runtime`.
- Test fixtures live under `tests/fixtures/`; generated artifacts
  (`*.png`, `*.pos`) need an explicit negation rule in `.gitignore`.
- `third_party/` holds vendored, always-built dependencies;
  `external/` is gitignored and reserved for opt-in parity checkouts
  (see `third_party/README.md`).
