# Browser GUI (WebAssembly)

**Open it: <https://rsasaki0109.github.io/gnssplusplus-library/app/>**

An RTKLIB-style GUI that runs entirely in the browser. The libgnss++
command-line tools are compiled to WebAssembly unchanged, so a run in the
browser executes the same `main()` as the native CLI, with the same
options and output formats. Files stay in the browser (in the tab's memory,
or in the browser's own storage with *Keep files after reload*); nothing is
uploaded to a server. The only requests the page makes to other sites are
map tiles, and only after you choose a map background in Plot.

| GUI tool | RTKLIB counterpart | Runs | Typical command it shows |
| --- | --- | --- | --- |
| Post-process | RTKPOST | `gnss_spp`, `gnss_solve`, `gnss_fuse`, `gnss_fgo`, `gnss_ppp` | `gnss solve --rover rover.obs --base base.obs --nav base.nav --out rover_rtk.pos --mode kinematic` |
| Convert | RTKCONV | `gnss_convert` | `gnss convert --input base.rtcm --format rtcm --gps-week 2324 --obs-out base.obs --nav-out base.nav` |
| Plot | RTKPLOT | (in the page) | ground track, E/N/U or error vs reference, satellites / ratio / PDOP, statistics |
| Observations | RTKPLOT (observation data, skyplot) | `gnss_visibility` | `gnss visibility --obs rover.obs --nav base.nav --csv rover_vis.csv --summary-json rover_vis_summary.json` |
| RINEX info | — | `gnss_rinex_info` | `gnss rinex-info --count-records rover.obs base.nav` |
| Canyon demo | — | `gnss_signal_sim`, `gnss_signal_rx`, `gnss_spp` | `gnss signal-sim --nav signal_sim.nav --out canyon.bin ... --urban-canyon 135 10 25`, then `gnss signal-rx`, `gnss spp` and `gnss spp --urban-canyon-map ...` |

Four standalone pages, made to be shared
(ja / en, the view in the link, a share card PNG):

- [`sky.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/sky.html),
  the street-level GNSS visibility map: `gnss_city_visibility` over PLATEAU
  buildings of Shibuya, Nishi-Shinjuku, Marunouchi and Umeda, and
  OpenStreetMap buildings of New York, London, Hong Kong and Singapore
  ([guide](city_visibility.md)).
- [`prop.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/prop.html),
  GNSS radio propagation in the city: every satellite ray-traced through
  the same buildings in a 3D view (`gnss_city_visibility --paths`), or at
  every point of a route walked through the street
  (`gnss_city_visibility --track-csv`), then a signal-level check (`gnss_signal_sim --city-model`, `gnss_signal_rx`,
  `gnss_spp` and `gnss_spp --city-model`) ([guide](city_propagation.md)).
- [`spoof.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/spoof.html),
  a GPS spoofing attack and its detection: `gnss_signal_sim --spoof-llh`
  (or `--spoof-offset` from your own position, via the browser's
  geolocation, kept on the device), `gnss_signal_rx` and `gnss_spp`
  ([guide](spoofing.md)); and jammers with a notch against them
  ([guide](signal_simulation.md#jamming)).
- [`logcheck.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/logcheck.html),
  signs of jamming and false signals in your own log (Android GnssLogger,
  RINEX 3/4, u-blox, RTCM3), on a timeline and a map
  ([guide](spoofing.md#checking-your-own-log)). The check itself is
  JavaScript; `gnss_convert` and `gnss_spp` convert and position where needed.
- [`simulator.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/simulator.html),
  GPS (and QZSS, Galileo, BeiDou) signals of a drive to download: a route drawn through the same cities,
  with a jammer or a spoofer, as I/Q samples (SigMF), RINEX and the true track
  (`gnss_city_visibility --track-csv`, `gnss_signal_sim --track`,
  `gnss_signal_rx --reacquire` and `gnss_spp`), and how often RTK would fix there
  on one, two and three frequencies (`gnss_solve` with a simulated base station)
  ([guide](signal_simulation.md#in-the-browser)).
- [`attitude.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/attitude.html),
  the attitude and positions of `gnss fuse` as a car driving along in 3D
  ([below](#attitude-viewer)).
- [`antennas.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/antennas.html),
  a drone with four antennas to tilt: the waves of its satellites at true spacing and the attitudes that
  fit them ([below](#attitudes-that-fit)).
- [`drone.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html),
  `gnss multi-antenna` on a simulated flight, a real recording or your own RINEX files, replayed in 3D
  ([below](#attitude-from-several-antennas)).
- [`echo.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/echo.html),
  a simulated drone between towers: signals that come off the walls tilt its computed attitude, and a switch leaves them
  out ([below](#signals-off-buildings)).
- [`imu.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/imu.html),
  the check of an IMU recording that [`gnss imu-check`](multi_antenna_hardware.md#did-it-work) makes, in JavaScript: vibration and false turns
  over time, and two simulated examples, an IMU that gives moments and one that gives means.

Every run prints the equivalent `gnss ...` command, so a browser session can
be repeated natively, for example on a larger dataset or in a script.

![Post-process: RTK + IMU on the bundled sample, with the run log and the outputs](web_app_post_process.png)

## Attitudes that fit

`antennas.html` shows why [`gnss multi-antenna`](multi_antenna_attitude.md) can tell the attitude of a drone from carrier
phases. Set tilt, heading, antenna spacing and phase error, and choose the satellites: the page draws every attitude that
fits the phases over the drone, and one green frame once a single one is left. Opened as it is, eight attitudes fit with
three satellites, two with four, one with five. With two satellites they form unbroken curves, shown as ∞.

It is a small simulation of its own in JavaScript (`web/js/attitude_search.js`), not the solver: no reflections, no
receiver, and a satellite less than 10° above the plane of the antennas counts as lost. The count is of least-squares
answers with residuals within 3.3 times the phase error (at least 4 mm RMS), upside-down ones left out. The settings are
kept in the link.

The town behind the drone here, in `drone.html` and in `echo.html` is scenery. Phones get a plainer one, and a browser
without a graphics card one without cars, trees and roof equipment; when the picture still moves slowly, more is left out.
`?full` before the `#` of the address asks for everything.

## Signals off buildings

`echo.html` runs [`gnss multi-antenna --imu`](multi_antenna_attitude.md#between-towers) twice on the same simulated recording of
25 s between the towers of Nishi-Shinjuku (`tests/fixtures/multi_antenna_city`): as it is, and with the experimental `--reflections drop`. A signal
off a wall is late, like an echo; with four of them the computed attitude is up to 64° wrong, mostly in roll, without them at most 1.2°. The drone shows the true attitude, the frame the computed one.
Blue signals arrive straight, yellow ones off a wall, red ones were left out. The flight was chosen because it goes wrong. The ways of the signals are
drawn from the simulation; which are left out comes from the tool. Outlines and heights of the buildings
are data (Project PLATEAU); windows, streets, traffic, trees and the town around them (`web/js/cityscape.js`) are made up and have no part in the signals.

## Attitude from several antennas

`drone.html` runs [`gnss multi-antenna`](multi_antenna_attitude.md) itself, compiled to WebAssembly, and replays roll,
pitch and heading in 3D. The town around it is the one of `echo.html`, for looks only: the simulated flight hovers above every roof, as nothing blocks its
signals, and the platform of the real recording stands on the ground, though not where it was recorded.

<video src="../drone_page.mp4" poster="../drone_page.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A model drone tilts above a town with a green frame, the computed attitude, on top of it; five antennas on a tripod in a square turn over a dial until the computed angle reads 89.7 degrees; the page scrolls on a phone"></video>

[Film](drone_page.mp4) (20 s, no sound): the simulated flight, the real recording at 3.5 times its speed (data: F. Kapralov, A. Kozlov,
[Sensors 2025, 25(21):6761](https://doi.org/10.3390/s25216761), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), cut and
thinned out) and the page. The look of the platform is made up; where no attitude was found, the turn is joined across and drawn grey.
Made with `scripts/promo/drone_page/`.

The page has two samples:

- **a simulated flight** of 40 s with four antennas (`tests/fixtures/multi_antenna_flight`): 95 % of the epochs are within
  2.2° of the true attitude, with the simulated IMU within 1.1°;
- **a real recording** of 40 s (`tests/fixtures/multi_antenna_turntable`, Kapralov and Kozlov, CC BY 4.0): five antennas on
  a platform turned by about 90°. The heading changes by 89.7°; how exactly the platform turned is not known. It has no true attitude, so the page states no error.

With the simulated flight you can **let the rotors shake**: choose how strong the vibration at the IMU is, whether the IMU gives its state at single moments
or the mean between its samples, and whether the command doubts it (`--imu-check on`). Each change is computed again in the browser, and the chart
keeps the antennas alone for comparison. At 30 m/s² the error is within 9.9° for 95 % of the epochs with single moments, 1.9° where the IMU is doubted and 1.1°
with means; the antennas alone stay within 2.2°. This is one flight and one set of rotors, the one nearest to the middle of eight;
[Rotors that shake the IMU](multi_antenna_attitude.md#rotors-that-shake-the-imu) has twelve. The 0.1 mm or so by which the antennas shake is left out.
Where the IMU contradicts the antennas the page says when the program [warned](multi_antenna_attitude.md#rotors-that-shake-the-imu), marks it in the chart of the error and
offers to compute again with the IMU doubted, next to the result before. If the error is larger than with the antennas only and there was no warning, it says that, too.
The address of the page keeps the settings ([30 m/s²](https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html#imu=1&shake=30&t=20)), and
the shaken IMU data can be saved.

For your own data, drop one RINEX observation file per antenna, a navigation file and, if there is one, an IMU CSV, and
enter where each antenna is on the vehicle. The files stay in the browser. Three antennas are enough without IMU, two
with. More antennas, and antennas further apart, take longer; both samples take a few seconds at most.

## Attitude viewer

`attitude.html` replays two files of [`gnss fuse`](attitude_ppc_validation.md):

```bash
gnss fuse --rover rover.obs --base base.obs --nav base.nav --imu imu.csv --lever-arm 0.31,0,0.55 \
  --preset vehicle-attitude --outage-output 0.2 --out fused.pos --attitude-csv attitude.csv
```

Drop both on the page: the car drives along the positions and shows roll, pitch and heading with
their estimated errors. The attitude CSV alone works too; the car then moves on the spot. The page
opens with 68 s of `gnss fuse` output for the PPC-Dataset (Tokyo run1, MIT licence). It needs no
WebAssembly, and the files stay in the browser.

`--outage-output 0.2` also writes the time without GNSS, as in a tunnel; without it the car stands still there.

*Lay another result over it* adds up to two more results of the same drive as see-through cars, with the
distance and the angles between them and the white car. Dropping several pairs at once does the same,
the first being the white car; files belong together by the start of their names.
*Sample: 60 s without GNSS* shows it on another part of Tokyo run1: the white car had GNSS, the other two had
no observations for 60 s. After 41 s `vehicle-attitude` is 158 m off and `vehicle-attitude-outage` 2.9 m.
[That preset](attitude_ppc_validation.md) is experimental, and this is one outage chosen because the difference is large.

*Save video* makes an MP4 of 5 to 60 s from the moment shown, with the view, speed and language now chosen, the
angles, and the differences of the results laid over; wide (1920x1080) or tall (1080x1920), 30 frames per second.
Every frame is drawn and encoded in the browser (WebCodecs), nothing is uploaded; a slow computer takes longer, and the
film stays smooth. The format is H.264, or VP9 where the browser has no H.264 encoder, which some apps
cannot play. Without WebCodecs the button is not shown.

- The large numbers are the angles in the file, those of the sensor. If it was written with
  [`--attitude-mounting-pitch`](attitude_ppc_validation.md#pitch-mounting-angle-gnss-fuse---attitude-mounting-pitch), the pitch of the car itself stands below:
  that of the sensor without the last mounting angle in the file, once its error is at most 0.3 degrees.
- The 3D car is drawn without that angle. For roll, and for pitch without the option, it is drawn without what stays constant
  against the road (the middle over all moments above 18 km/h), which looks like the mounting of the sensor; *Show tilt against the road 5 times larger* enlarges what remains.
- The estimated errors are the 1-sigma columns of the CSV. The samples were made with
  [`--attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1`](attitude_ppc_validation.md#roll-and-pitch-sigma-gnss-fuse---attitude-tilt-sigma-scaling)
  and claim 0.5 (roll, pitch) and 1.0 (heading) degrees; the ordinary drive is 0.3, 0.4 and 1.5 degrees off the reference of the
  dataset. Without these options a file claims 0.02 to 0.2 degrees for the same angles. They do not cover everything: without GNSS
  the pitch of `vehicle-attitude` is up to 6 degrees off with an estimated error of at most 1.4.
- The road is the driven path, smoothed over about 13 m; its width and lanes are made up.

## Quick tour

1. Press **Run demo pipeline** in the Files panel. It loads a 40 s excerpt of
   the PPC Tokyo run1 drive (RTCM3 rover and base streams plus the reference
   trajectory), converts both streams to RINEX, runs kinematic RTK and opens
   the result in Plot with the errors against the reference.
2. Or add your own files with **Add files** or drag and drop: RINEX OBS/NAV,
   SP3, CLK, ANTEX, Bias-SINEX, QZSS L6 logs (CLAS, MADOCA L6E / L6D), Galileo HAS
   E6-B page logs (cssrlib text; Septentrio SBF), BeiDou PPP-B2b message logs
   (cssrlib text), RTCM3 (including RTCM SSR),
   u-blox UBX, `.pos` (libgnss++ or RTKLIB) and reference CSV files are
   recognised from their content. Files are lost on reload unless
   **Keep files after reload** is ticked: then inputs and outputs are kept in
   this browser's IndexedDB (on this device, for this site only) and come
   back on the next visit; the note next to it shows how much is kept.
   Removing a file, **Clear**, or unticking the box deletes the stored
   copies. Browsers limit and may evict site storage, and private windows
   usually have none (the box is then disabled).
3. Outputs (`.pos`, `.kml`, RINEX, summary JSON) appear in Files; download
   them or open `.pos` files in Plot. Solution 2 and a reference trajectory
   can be overlaid, as in RTKPLOT. The ground track can be drawn over a map
   (see [Map backgrounds](#map-backgrounds)). With a reference loaded,
   *Colour solution 1 by* → *Horizontal error vs reference* colours its
   epochs in five classes (< 0.1, 0.1–0.3, 0.3–1, 1–3, ≥ 3 m; light to dark)
   instead of by FIX / FLOAT, on every plot, so the stretches where the
   solution goes wrong stand out on the map. **PNG** on each plot saves it
   as an image with its legend (and the map credit when a map is shown).
   For a static receiver, type its coordinate in *Reference point* (ECEF
   X Y Z, or lat lon h) instead of choosing a reference file. With any
   reference, the third plot can show the horizontal or |up| error with the
   *Converged when* thresholds (default 0.2 m / 0.4 m), and Statistics gives
   the convergence time (from the first epoch to the time after which every
   epoch stays below the threshold, as `gnss reproduce has-idd-ppp` scores
   it) and the error at 10, 30 and 60 minutes, for solution 1 and 2 side by
   side. On the OBE4 HAS IDD sample it reads H < 0.2 m after 5.8 min and
   |U| < 0.4 m after 0.0 min, as the lane's table.
   When a run fails, its error message is shown above the log (the same
   `Error: …` line the command prints), and the number of warnings in the
   log is shown next to the result.
4. **Observations** shows the data before you solve: a skyplot, one tracking
   row per satellite coloured by SNR (or system) with loss-of-lock (LLI)
   slip ticks, SNR against elevation, the satellite count and a per-satellite
   table. Hovering a time highlights the satellites of that epoch on the
   skyplot. The receiver position for azimuth/elevation comes from the RINEX
   header, else the first SPP fix (rover files converted from RTCM have no
   header position), or an ECEF position you enter.

![Observations: skyplot, per-satellite tracking coloured by SNR with LLI slips, SNR vs elevation, satellite count](web_app_observations.png)

Post-process exposes the everyday options (positioning mode, elevation mask,
RTK preset, ionosphere option, ratio threshold, base position, KML) and an
**Extra arguments** field for everything else in `gnss solve --help-advanced`,
`gnss spp --help` or `gnss ppp --help`. A token in that field that equals a
file name in Files (an ANTEX or BLQ file, a TOML config) is mounted as an
input automatically.

**Real-time equivalent** (SPP, RTK and PPP modes) adds `--realtime`: each
epoch is solved only with data available at that epoch, as a real-time
receiver would. That means:

- no base interpolation towards the next base epoch;
- no later SSR corrections;
- ephemerides only once broadcast;
- no SP3 / CLK products.

Use it for real-time performance and leave it off for the best
post-processed result ([Real-time and post-processing
modes](processing_modes.md)). It is saved in options files as
`realtime = true`.

**Forward + backward** (RTK and PPP modes, not CLAS) adds `--combined`: after the forward pass a
second filter runs the same epochs backward, and each epoch takes the better
of the two (or their weighted mean), which fills, for example, the FLOAT
epochs after an outage. It is the opposite of *Real-time equivalent* (it uses
every later epoch), takes about twice the run time, and is saved as
`combined = true` ([Forward + backward](processing_modes.md#forward-backward-gnss-solve-combined),
[PPP](processing_modes.md#forward-backward-ppp-gnss-ppp-combined)). In PPP it
covers the forward filter's convergence.

**Kinematic RTK + IMU** runs `gnss fuse` with an IMU CSV (PPC format, or
rtklibexplorer with *IMU format*), the IMU-to-antenna lever arm in body FLU
and, by default, the tight-coupling preset (`--navi776-tc`). It writes the
fused trajectory, the RTK solution the fusion ran on (`*_rtk.pos`) and,
with *Write KML*, the fused trajectory as KML; open both `.pos` files in Plot
(solution 1 / solution 2) to compare. The sample `imu.csv`
covers the 40 s RTCM3 excerpt and fills in the PPC Tokyo lever arm
`0.31, 0, 0.55`. The benefit depends on the data and tuning: see
[RTK only vs RTK + GNSS/IMU on PPC](ppc_rtk_vs_gnss_imu_fusion.md) for the
full-run comparison and its caveats.

For the attitude of a road vehicle choose the preset `vehicle-attitude` (or the experimental
`vehicle-attitude-outage`, see [Attitude on PPC](attitude_ppc_validation.md)); it brings its own tight-coupling
settings, so that box is off then. *Attitude CSV* (on by default) writes `<solution>.att.csv`, and **View in 3D**
next to it, or *3D* in Files, shows it with the solution in the [attitude viewer](#attitude-viewer) in a new tab.
The files go from tab to tab, so keep the app's tab open. *Write through GNSS outages* (`--outage-output 0.2`) is ticked
along with the vehicle presets: without those rows the car stands still in a tunnel; their error grows with time.
So is *Realistic attitude errors* (`--attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1`): it widens the errors in the CSV,
not the angles. Untick it, or give your own floor under *Extra arguments*, if the mounting angle of the IMU was calibrated. With another preset it
adds `--attitude-yaw-sigma-scaling`, which the vehicle presets contain; the combination was checked with `vehicle-attitude` only.
*Pitch of the car itself* (`--attitude-mounting-pitch`), ticked with them too, finds how far the IMU is tilted against the car, for road vehicles after
a minute or more above 18 km/h; the 40 s excerpt never gets that fast, so the viewer says that the angle is not known yet.
A whole PPC drive runs in the tab: Tokyo run1 (40 min, 130 MB of files) took 80 s and run3 (51 min, 240 MB) 140 s,
both at once in Chromium on a 4-core cloud machine. On run1 the positions agree with the native tool to 4 mm.
A result opens where the car first moves with a known heading.

**Kinematic FGO (batch, experimental)** runs `gnss fgo`: one factor graph
over the whole span (or *Max epochs*) with code, TDCP and double-difference
carrier factors, solved with the Eigen backend (the GTSAM backend and the
IMU factors are not in the browser build). *FGO preset* picks
`real-data-float` (default), `real-data-fixed` (adds LAMBDA ambiguity
fixing, see below) or `default`; *AR ratio threshold* maps to
`--lambda-ratio-threshold`. It gives a solution at every epoch but is not
more accurate than RTK on the PPC data checked, so treat it as a comparison
tool:

| Data (vs PPC reference) | RTK (`gnss solve`) | FGO `real-data-float` |
| --- | --- | --- |
| Sample 40 s (201 epochs) | 197 FIX, horizontal RMS 0.06 m | all FLOAT, 0.14 m |
| Tokyo run1 first 400 s | 39 % FIX, 0.43 m (FIX 0.04 m) | all FLOAT, 0.83 m |
| Tokyo run1 full (11 866 epochs) | 10 755 epochs solved, 2.7 m (H95 6.7 m) | all 11 866, 3.6 m (H95 7.5 m) |

`real-data-fixed` runs with `--epoch-lambda-fixed-output
--report-batch-fix-as-float`: an epoch is FIX only when its own conditional
LAMBDA update passes. The batch fix on its own labels every epoch FIX while
the positions stay float-level (the carrier-only Eigen caveat in
[RTK only vs RTK + GNSS/IMU on PPC](ppc_rtk_vs_gnss_imu_fusion.md)); on the
Tokyo run1 400 s window it marked all 2000 epochs FIX with a median 3D
error of 0.98 m (64 % over 0.5 m). With the per-epoch output, 22 epochs are
FIX there (median 3D 0.03 m, none over 0.5 m) and 138 over the full run
(1.2 %, median 0.05 m, max 0.31 m). The per-epoch updates make long spans
much slower (full Tokyo run1: 268 s natively against 28 s for
`real-data-float`), so use *Max epochs* to try it on a window first.

Memory grows with the span: about 0.25 GB plus 0.17 MB per epoch (2.3 GB
natively for the full Tokyo run1), within the 4 GB of a browser run.
`gnss fgo` has no `--config`, so FGO settings are not saved.

### PPP corrections: Galileo HAS, BeiDou PPP-B2b, QZSS MADOCA-PPP and CLAS

In the PPP modes, *PPP corrections* picks where the corrections come from:

- *Broadcast / precise products*: the NAV, SP3 and CLK files above. With SP3
  and CLK, a Bias-SINEX file of the day (`.BIA` / `.BSX`, observable-specific
  code biases) can be added: `--dcb <file>`.
- *Galileo HAS, internet*: the HAS Internet Data Distribution recorded as an
  RTCM 3 SSR file, with the broadcast NAV of the same day:
  `gnss ppp --ssr-rtcm <file> --ssr-rtcm-profile has-idd` (IODE-matched
  orbits, ephemerides from the stream, Galileo I/NAV only; see
  [Galileo HAS support](galileo_has.md)).
- *Galileo HAS, signal in space*: the E6-B pages a receiver logged, as cssrlib
  text, u-blox RXM-SFRBX or Septentrio SBF, with a NAV that holds Galileo
  I/NAV: `gnss ppp --has-pages <log> --has-pages-format <format>`, the format
  taken from the log's content. HAS carries no phase biases, so both HAS modes
  are float PPP (no ambiguity resolution), and East Asia / the Pacific
  (90°E–180°E) is outside the service area.
- *BeiDou PPP-B2b*: the B2b messages a receiver logged from the BDS GEO
  satellites, as cssrlib text, with a RINEX 4 NAV holding the BeiDou B-CNAV1
  (CNV1) records of the same time, such as the receiver's own:
  `gnss ppp --b2b <log>`. Float PPP with GPS and BDS-3 over China and the
  Asia-Pacific; add an ANTEX file for the BDS antenna offsets (see
  [BeiDou PPP-B2b support](bds_ppp_b2b.md)).
- *QZSS MADOCA-PPP*: raw L6E logs (orbit, clock and bias; tick every channel
  and hour of the run, e.g. PRN 204 and 206) and, optionally, L6D logs
  (ionosphere over Japan and Australia), with the broadcast NAV of the same
  day: `gnss ppp --madoca-l6 ... --madoca-l6d ...`, decoded natively. L6D
  needs the per-frequency filter, so it adds `--ar-method per-freq`.
  *PPP ambiguity resolution* adds the PPP-AR settings of MADOCALIB's `pppar`
  sample, which the CI MADOCA matrix also uses: ratio 1.5 unless set, and
  `--convergence-policy local-enu` with 0.75 m / 1.25 m thresholds.
- *QZSS CLAS (experimental)*: one raw CLAS L6 log, decoded natively for the
  CLAS OSR PPP-RTK filter (`--ssr <log> --clas-osr`).

The L6 lists recognise each log's service from its frame headers (vendor
and correction service bits), so they tick the L6E and L6D files on their
own. An ANTEX file can be added to any PPP mode. The logs are the 250-byte
frames of an L6 receiver or the hourly files of the QZSS archive; see
[QZSS L6, CLAS, and MADOCA](use_cases/qzss_l6.md).

On the public samples, the Docs workflow runs both in Node and in Chromium
and compares them with native `gnss ppp`:

| Public sample | Run | Result |
| --- | --- | --- |
| MADOCALIB 0089f7dc: IGS MIZU, 2025-04-01 00–01 h, L6E 204/206, L6D 200/201, ANTEX | kinematic PPP-AR, 120 epochs | 118 solved, 91 FIX (MADOCALIB: 97); without L6D 108 FIX / 10 FLOAT, as MADOCALIB. Same status as native at every epoch, positions within 0.01 mm. 5.8 s in Chromium, 2.5 s natively |
| CLASLIB 4320e844: 2019-08-27 (`0627239Q.obs`, `2019239Q.l6`) | static, 300 epochs | 298 FLOAT / 2 FIX, horizontal RMS 1.6 m over the last 100 epochs from the station coordinate; byte-identical to native. 9.5 s as WebAssembly in Node, 6–8 s natively |
| cssrlib-data ec1dfa2c: OBE4 2023-08-17, HAS IDD (`idd2023229c.rtc`) | static, 1800 epochs (30 min) | 0.12 m horizontal from the OBE4 coordinate (also after the full hour, `gnss reproduce has-idd-ppp`); final position within 0.01 mm of native. 4 s natively |
| cssrlib-data ec1dfa2c: Kamakura 2025-02-15, E6-B pages (`046r_gale6.txt`) and the receiver's NAV | static, 1800 epochs (30 min) | 0.07 m horizontal from the Kamakura coordinate, indicative only (outside the HAS service area); final position within 0.01 mm of native. 4 s natively |
| cssrlib-data ec1dfa2c: Kamakura 2025-02-15, PPP-B2b (`046r_bdsb2b.txt`, C59) and the receiver's RINEX 4 NAV, igs20.atx, 10° mask | static, 1800 epochs (30 min) | 0.11 m horizontal from the Kamakura coordinate (0.01 m after the full hour); final position within 0.01 mm of native. 4 s natively |

cssrlib-data is MIT-licensed, but its LICENSE leaves the sample data to their
sources' terms, so CI checks them out for the test and nothing is
redistributed. MIZU's RINEX header position is 4.4 m
from its PPP-AR fixed solution
([MADOCALIB native migration](madocalib_native_migration.md)), so it is not
a truth for scoring. CLAS is marked experimental: the CLI's `gnss clas-ppp`
expands L6 with Python, which the browser cannot run, and gives 1.4 m on
the same window. Its PPC Tokyo run1 decision is *degraded*: FIX in 10.7 %
of the epochs (see [sub-metre fleet tracking](use_cases/clas_submeter.md)).

**Save options** writes the RTK, RTK + IMU or PPP settings as the flat TOML
that `gnss solve --config`, `gnss fuse --config` and `gnss ppp --config`
read (input and output files, including L6 logs, are left out, as in RTKPOST's options file); **Load options**, or *load* on a
`.toml` in Files, reads one back, including the repository examples in
`configs/examples/`. Options the form has no field for become extra
arguments. For example, a saved static RTK setup runs natively as:

```bash
gnss solve --config rover_rtk_options.toml --rover rover.obs --base base.obs --nav base.nav --out rtk.pos
```

`gnss spp` and `gnss fgo` have no `--config`, so SPP and FGO settings are not
saved.

## Canyon demo

The *Canyon demo* tab runs the urban canyon study of
[the signal simulation guide](signal_simulation.md) in the page:

1. `gnss signal-sim` makes GPS L1 C/A I/Q samples at a receiver near Tokyo
   Station, standing in a street between two walls.
2. `gnss signal-rx` acquires and tracks them and writes RINEX.
3. `gnss spp` solves the position plainly.
4. `gnss spp --urban-canyon-map` solves it again with the street map.

- **Controls.** Move the street azimuth slider and the pipeline re-runs
  when it is released, about 5 s for 3 s of signal. The street width,
  wall height and antenna offset can be changed too, and so can errors in
  the map given to map-aided ranging.
- **Top view.** The SPP fixes are pulled across the street by the
  reflected (NLOS) signals, while the map-aided fixes stay on the antenna.
- **Skyplot.** It shades the sky hidden by the walls and colours every
  satellite as simulated: LOS, LOS with a wall echo, NLOS (reflection only)
  or blocked.
- **Data.** The ephemerides are `samples/signal_sim.nav`. The I/Q capture
  is removed from Files after the receiver has run.

![Canyon demo: 135° street, SPP 42 m vs map-aided 2.5 m](web_app_canyon.png)

## Map backgrounds

The selector next to *Ground track* in Plot puts web map tiles under the
trajectory: OpenStreetMap, or, for Japan, the GSI standard map or GSI
aerial photos (地理院タイル). Wheel zoom, drag and double-click fit work as
without a map, and the map follows.

![Plot: PPC Tokyo run1 RTK coloured by horizontal error vs the reference over OpenStreetMap, with the fused solution as solution 2](web_app_plot_map.png)

The screenshot shows the full PPC Tokyo run1 (`gnss solve` RTK as solution 1,
coloured by error; `gnss fuse` as solution 2; map © OpenStreetMap
contributors).

- The track stays in the same E/N metres around the plot origin as the time
  series and statistics; each tile is placed by converting its corner
  latitude / longitude to that frame, so switching the map on or off does
  not move the track. The map is drawn for views up to 300 km across.
- Tiles are fetched from the chosen server directly by the browser (no
  solution data is sent, but the server sees which area you view). The
  choice is remembered in this browser; *No map*, the default, makes no
  requests.
- The tile servers' attribution is shown under the plot. Use the public
  servers for interactive viewing only; their usage policies
  ([OpenStreetMap](https://operations.osmfoundation.org/policies/tiles/),
  [GSI](https://maps.gsi.go.jp/development/ichiran.html)) apply.
- Offline, or when the tiles are blocked, the plot says so and draws the
  track without a map.

## What runs where

```text
page (index.html, js/app.js)          one module worker per run (js/worker.js)
  Files (in-memory Blobs)   ───────▶   fresh Emscripten instance of <tool>.wasm
  forms -> argv (js/commands.js)       inputs mounted read-only at /in (WORKERFS)
  Plot (js/plot.js, canvas)  ◀───────   main(argc, argv) -> files in /out
```

- **Abort** terminates the worker; the page stays responsive during a run.
- Each run starts a new module instance, so no solver state carries over.
- Memory is limited to 4 GB per run (wasm32). Input files are read in place
  (not copied into the page's memory). Full-size data works: PPC Tokyo run1
  (90 MB rover + 36 MB base RINEX, 40 min at 5 Hz) solves in about 75 s in
  Chromium against 64 s for the native `gnss solve`, with the same FIX/FLOAT
  epochs and positions within 0.1 mm of the native run.
- Live inputs (NTRIP, serial ports, TCP) are not available in a browser; use
  `gnss live` natively for real-time work.
- Browser support: current Chrome / Edge, Firefox and Safari (module workers
  and WebAssembly exception handling: Chrome/Edge 95+, Firefox 114+,
  Safari 15.2+).

## Build and run locally

The GitHub Pages workflow (`.github/workflows/docs.yml`) builds the tools with
the official Emscripten image, runs a Node smoke test of the demo pipeline and
publishes the app under `/app/`. To do the same locally with an
[Emscripten SDK](https://emscripten.org/docs/getting_started/downloads.html):

```bash
bash wasm/build.sh                                # emcmake cmake + build
node wasm/test/smoke.mjs build-wasm/wasm/dist     # same pipeline as the demo
python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out build-wasm/site
python3 -m http.server -d build-wasm/site 8000    # open http://localhost:8000/
```

`wasm/README.md` lists the Emscripten settings and how a tool is added.
