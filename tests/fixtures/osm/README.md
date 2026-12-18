# OpenStreetMap building fixtures

LOD1 building solids made by `scripts/signal/fetch_osm_area.py` from
OpenStreetMap (API 0.6 `map` call, fetched 2026-12-18): each building
outline (or each of its `building:part`s) is extruded from flat ground
(height 0) to its `height`, else `building:levels` × 3.2 m, else 10 m. They
take the place of PLATEAU (Japan only) in the browser sky forecast and
radio propagation pages (`web/sky.html`, `web/prop.html`).

| File | Place | Centre (lat, lon) | Radius | Solids | Height from `height` / levels / default |
|---|---|---|---|---|---|
| `midtown_lod1.gml` | New York, Midtown (42nd St) | 40.7553, -73.9855 | 250 m | 308 | 297 / 0 / 11 |
| `cityoflondon_lod1.gml` | London, the City (Bank) | 51.5134, -0.0890 | 250 m | 246 | 38 / 120 / 88 |
| `central_lod1.gml` | Hong Kong, Central | 22.2819, 114.1580 | 250 m | 265 | 87 / 86 / 92 |
| `rafflesplace_lod1.gml` | Singapore, Raffles Place | 1.2840, 103.8514 | 250 m | 173 | 147 / 20 / 6 |

Regenerate one with, for example:

```bash
python3 scripts/signal/fetch_osm_area.py tests/fixtures/osm/midtown_lod1.gml \
    --center 40.7553 -73.9855 --radius 250
```

Limits: buildings without a height or a storey count get 10 m, which is
low for many of them in London and Hong Kong; there is no terrain, and
parts raised on `min_height` stand on the ground.

© OpenStreetMap contributors. The data is available under the Open Database
License (ODbL 1.0, https://opendatacommons.org/licenses/odbl/1-0/); see
https://www.openstreetmap.org/copyright. These files are a derived database
and are under the same licence.
