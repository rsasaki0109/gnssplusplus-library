# GNSS radio propagation in the city

Between tall buildings a satellite's signal reaches the antenna in one of
three ways: **directly**, **only as a reflection off a wall** (NLOS: the
pseudorange is too long by the reflection's extra path), or **not at all**.
The browser page [`/app/prop.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/prop.html)
shows every satellite's path through the LOD1 buildings of Shibuya
Crossing, Nishi-Shinjuku, Tokyo Station Marunouchi or Osaka Umeda (PLATEAU),
or of New York Midtown, the City of London, Hong Kong Central or Singapore
Raffles Place (OpenStreetMap, see [the visibility map](city_visibility.md#data)),
in a 3D view you can turn. It also shows how far the reflections move the
position, hour by hour. Then it checks the result at the signal level with
the GPS L1 C/A simulator and software receiver. Everything runs in the
browser (WebAssembly).

## Ray tracing (`gnss city-visibility --paths`)

```bash
gnss city-visibility --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav \
  --city-model tests/fixtures/plateau/marunouchi_lod1.gml --center 35.6812 139.765 \
  --point 35.681649 139.763839 --point-json marunouchi_point.json --paths
```

With `--paths` the point JSON gives each satellite at each time step:

- `state`: `los`, `nlos` (reflection only) or `blocked`;
- `reflections`: up to two specular reflections off walls within 150 m,
  each with its `excess_m` (extra path over the direct ray) and the
  reflection point `at` (local east, north, up of the grid centre).
  Reflections are listed for line-of-sight satellites too (multipath
  echoes).

These come from `CityModel::paths`, the same ray tracer that
`gnss signal-sim --city-model` uses; see
[signal simulation](signal_simulation.md#3d-city-model-plateau).

Per time step it adds `nlos`, `blocked` and `error_enu` / `error_2d_m`.
These give the position error of a least-squares fix that uses every
satellite that arrives:

- direct signals without bias;
- NLOS signals biased by their shortest reflection;
- one receiver clock per constellation.

It is what a receiver that does not reject the reflections would get. The
page computes the same number in JavaScript (`web/js/propview.js`
`nlosError`), for GPS only or all constellations; `wasm/test/smoke.mjs`
checks that the two agree.

## Walking a route (`--track-csv` / `--track-json`)

The page's **Walk a route** mode does the same ray tracing at every point of
a route. Each place has a demo route along open street from its demo point,
and you can tap your own on the map.

```bash
# one "lat,lon" per line; the page puts a point every 2 m along the route
gnss city-visibility --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav \
  --city-model tests/fixtures/plateau/marunouchi_lod1.gml --center 35.6812 139.765 \
  --radius 250 --start 2024-07-23T04:00 --hours 1 \
  --track-csv route.csv --track-json marunouchi_track.json
```

The track JSON holds `times` and, per route point, the same fields as a
`--point-json` file with `--paths`: `lat`, `lon`, `east_m`, `north_m`,
`antenna_up_m`, `indoor`, and per time step every satellite's `state` and
`reflections` with `nlos`, `blocked` and `error_enu` / `error_2d_m`. It
leaves out `skyline_deg`. A point inside a building is marked `indoor` and
has no rays.

The page plays the walk back:

- the antenna moves along the route in the 3D view, with the camera behind it;
- the map shows the route (white) and where a receiver that keeps the
  reflections puts you, point by point (yellow);
- a profile gives the error along the route, with its mean, worst and the
  share over 10 m.

Marunouchi demo route at 13:00 JST, all constellations: 380 m and 191
points, ray-traced in about 2 s in the browser. The fix is off by 37 m on
average and 114 m at worst, and by more than 10 m on 83 % of the route.
`wasm/test/smoke.mjs` checks the C++ errors against the page's JavaScript
and against a `--point` run at a route point.

## Signal-level check

At the chosen point and hour the page runs:

```bash
gnss signal-sim --nav sky_2024205.nav --out prop.bin --receiver-llh <lat> <lon> <h> \
  --gps-week 2324 --tow <hour + 18 s - 0.5 s> --duration 3 --cn0 45 --seed 1 \
  --city-model city_marunouchi.gml --summary-json prop_sim.json
gnss signal-rx --iq prop.bin --gps-week 2324 --obs-out prop.obs --interval 0.5
gnss spp --obs prop.obs --nav sky_2024205.nav --out prop_spp.pos --elevation-mask-deg 5
gnss spp --obs prop.obs --nav sky_2024205.nav --out prop_map.pos --elevation-mask-deg 5 \
  --city-model city_marunouchi.gml <lat> <lon> <h>
```

Here `<h>` is the antenna's ellipsoidal height from the point JSON
(`antenna_up_m`). The capture starts half a second before a 6 s subframe
boundary, so the receiver decodes the time of week.

## Results

Marunouchi default point (35.681649 N, 139.763839 E) at 13:00 JST, all
constellations:

- 20 satellites arrive directly, 14 only as reflections and 17 are blocked.
- Using the reflections as they come moves the fix by 64 m horizontally.

At the signal level, GPS only:

- The simulated GPS satellites: 6 direct (two with an echo), 1 reflection
  only (G13, +102 m) and 3 blocked.
- `gnss spp` lands 6–16 m from the antenna natively (7.6 m mean in
  WebAssembly). It drops part of G13's bias as an outlier; the
  ray-traced prediction with G13 kept is 80 m.
- The 3D-map-aided fix lands 0.7–2.7 m from the antenna natively (0.9 m
  mean in WebAssembly).

The page opens on that point. A run takes about 3 s to ray-trace and about
10–15 s for the signal-level check.

## Limits

- Buildings are LOD1 blocks: no signs, trees or elevated roads.
- Reflections are single specular bounces off walls within 150 m. There is
  no diffraction, ground reflection or antenna pattern, and a reflection
  is 6 dB down in the simulator.
- The signal-level check is GPS L1 C/A only, with a 3 s capture.
- The orbits are the broadcast ephemerides of 2024-07-23.
