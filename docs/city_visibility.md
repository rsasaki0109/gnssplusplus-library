# Street-level GNSS sky forecast

How many navigation satellites can a receiver on the street see past the
buildings, at each point of a neighbourhood and at each hour of the day?
`gnss city-visibility` answers that from real broadcast orbits and a LOD1
3D city model: PLATEAU in Japan, OpenStreetMap buildings elsewhere. The
browser page [`/app/sky.html`](https://rsasaki0109.github.io/gnssplusplus-library/app/sky.html)
runs the same tool, compiled to WebAssembly, over eight bundled places
(Shibuya Crossing, Nishi-Shinjuku, Tokyo Station Marunouchi, Osaka Umeda;
New York Midtown, the City of London, Hong Kong Central, Singapore Raffles
Place), each hour in its local time:
a heat map of the street, a time slider, the sky from any point you tap,
a share card PNG and a link that restores the view.

## How it works

1. The buildings within the radius (plus 300 m) are read from the CityGML
   file (`CityModel`, the same loader as `gnss spp --city-model`).
2. For every street point on a grid (`--step`, default 5 m) the antenna is
   placed `--antenna-height` (1.5 m) above the ground and its **skyline** is
   computed: for each of 360 azimuth bins, the highest elevation a building
   edge reaches within 300 m (`CityModel::skyline`). Points inside a
   footprint are marked as buildings.
3. For each hour (`--start`, `--hours`, `--interval-min`) the satellite
   directions are computed once from the centre with the broadcast
   ephemeris nearest in time (GPS, GLONASS, Galileo, BeiDou, QZSS; at most
   `--max-ephemeris-age-h` 6 h old, GLONASS 1 h). A satellite is in view at
   a point when it is above the mask (10°) and above the skyline in its
   direction. Over a few hundred metres the direction change is far below
   a skyline bin.
4. PDOP uses the satellites in view, with one receiver clock per
   constellation.

The skyline agrees with full ray tracing (`CityModel::lineOfSight`) on more
than 97 % of the directions of the PLATEAU fixture (gtest
`CityModelTest.SkylineAgreesWithRayTracingOnPlateauFixture`).

## Usage

```bash
gnss city-visibility \
  --nav tests/fixtures/sky_forecast/brdc_2024205_thin.nav \
  --city-model tests/fixtures/plateau/shibuya_lod1.gml \
  --center 35.6595 139.7005 --radius 250 --out shibuya_sky.json

# one point: its skyline and every satellite per hour
gnss city-visibility --nav ... --city-model ... --center 35.6595 139.7005 \
  --point 35.65955 139.7006 --point-json shibuya_point.json

# a route ("lat,lon" per line): every satellite ray-traced at every point
gnss city-visibility --nav ... --city-model ... --center 35.6595 139.7005 \
  --track-csv route.csv --track-json shibuya_track.json
```

Without `--start` the day is the UTC day of the median GPS ephemeris. The grid
JSON holds `times`, `cells` (0 street, 1 building, 2 outside the radius),
`los[time][cell]` (satellites in view), `pdop_x10[time][cell]` (−1 off the
street), `mean_los_fraction` and the building outlines in local east/north
metres. The point JSON holds `skyline_deg[360]` and, per time, every
satellite's azimuth, elevation and whether it is in view. With `--paths` it
also ray-traces every satellite (direct, wall reflections, blocked) and the
position error the reflections give; see
[radio propagation](city_propagation.md). `--track-csv` / `--track-json` do
the same ray tracing at every point of a route (at most 5000 points; see
[walking a route](city_propagation.md#walking-a-route-track-csv-track-json)).

## Results (2024-07-23, 24 hours)

| Place | Buildings | Street points | Satellites above 10° | In view (street mean) | Street with < 4 in view |
| --- | ---: | ---: | ---: | ---: | ---: |
| Tokyo Station, Marunouchi | 81 | 4554 | 44–56 | 22.1 (44 %) | 1.1 % |
| Shibuya Crossing | 340 | 4100 | 44–56 | 20.7 (42 %) | 5.3 % |
| Nishi-Shinjuku | 92 | 5157 | 44–56 | 23.2 (47 %) | 0.6 % |
| Osaka Umeda | 106 | 4264 | 44–57 | 23.2 (46 %) | 1.8 % |

With four constellations the street rarely loses a fix altogether, but
more than half of the satellites above the horizon are behind buildings,
and the narrow streets between tall blocks keep only a handful. A native
run over one place takes about 1–2 s; in the browser about 3 s.

## Data

- Buildings: Project PLATEAU (MLIT) LOD1 extracts in `tests/fixtures/plateau/`
  (CC BY 4.0, see its README). `scripts/signal/fetch_plateau_area.py` cuts
  another place out of the PLATEAU CityGML zips.
- Outside Japan: OpenStreetMap buildings in `tests/fixtures/osm/`
  (© OpenStreetMap contributors, ODbL, see its README).
  `scripts/signal/fetch_osm_area.py out.gml --center <lat> <lon> --radius 250`
  extrudes the outlines (and `building:part`s) of any place from the
  OpenStreetMap API to their `height`, else `building:levels` × 3.2 m, else
  10 m, on flat ground, in the same CityGML subset; every tool that takes
  `--city-model` reads it. Buildings without a height or a storey count are
  the weak point: 10 m is low for many offices in London and Hong Kong.
- Orbits: `tests/fixtures/sky_forecast/brdc_2024205_thin.nav`, the IGS
  multi-GNSS broadcast file of 2024-07-23 thinned to one Keplerian record per
  satellite every 4 hours and one GLONASS record per hour
  (`scripts/signal/thin_rinex_nav.py`). The page accepts any RINEX 3 NAV file
  for another day.

## Limits

- LOD1 blocks: no signs, trees, elevated roads or roof details.
- Satellites that only arrive reflected (NLOS) count as not in view; the
  forecast does not model multipath.
- The ground is flat at the centre's height inside the radius.
