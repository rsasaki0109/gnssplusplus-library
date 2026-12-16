# PLATEAU building fixtures

LOD1 building solids (extruded footprints) cut out of Project PLATEAU 3D city
models by `scripts/signal/extract_plateau_lod1.py` (the newer three fetched
with `scripts/signal/fetch_plateau_area.py`, which reads only the needed mesh
files out of the published zip):

| File | Place | Centre (lat, lon) | Radius | Buildings | Source |
|---|---|---|---|---|---|
| `marunouchi_lod1.gml` | Tokyo Station, Marunouchi side | 35.6812, 139.7650 | 250 m | 81 | `13101_chiyoda-ku_pref_2025_citygml_1_op/udx/bldg/53394611_bldg_6697_op.gml` |
| `shibuya_lod1.gml` | Shibuya Scramble Crossing | 35.6595, 139.7005 | 250 m | 340 | `13113_shibuya-ku_pref_2023_citygml_1_op`, meshes 53393585, 53393586, 53393595, 53393596 |
| `nishishinjuku_lod1.gml` | Nishi-Shinjuku high-rise district | 35.6900, 139.6940 | 250 m | 92 | `13104_shinjuku-ku_pref_2023_citygml_1_op`, meshes 53394525, 53394535 |
| `umeda_lod1.gml` | Osaka Umeda | 34.7025, 135.4959 | 250 m | 106 | `27100_osaka-shi_city_2024_citygml_1_op`, mesh 52350349 |

出典：国土交通省 Project PLATEAU（3D都市モデル 千代田区・渋谷区・新宿区・大阪市）を加工して作成。
Source: Project PLATEAU, Ministry of Land, Infrastructure, Transport and
Tourism (MLIT), Japan, licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Modified: only
LOD1 solids within the radius are kept.

`marunouchi_lod1.gml` is used by `CityModelTest` and `CityPositioningTest`
in `tests/test_signal_sim.cpp` (see `docs/signal_simulation.md`). All four
are the places of the browser sky forecast (`web/sky.html`,
`docs/city_visibility.md`).
