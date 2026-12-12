# PLATEAU building fixture

`marunouchi_lod1.gml` holds the LOD1 building solids of 81 buildings within
250 m of 35.6812 N, 139.7650 E (Tokyo Station, Marunouchi side), cut out by
`scripts/signal/extract_plateau_lod1.py` from

- `13101_chiyoda-ku_pref_2025_citygml_1_op/udx/bldg/53394611_bldg_6697_op.gml`

of the Project PLATEAU Chiyoda-ku 3D city model (CityGML, EPSG:6697).

出典：国土交通省 Project PLATEAU（3D都市モデル 千代田区）を加工して作成。
Source: Project PLATEAU, Ministry of Land, Infrastructure, Transport and
Tourism (MLIT), Japan, licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Modified: only
LOD1 solids within the radius are kept.

Used by `CityModelTest` and `CityPositioningTest` in
`tests/test_signal_sim.cpp`; see `docs/signal_simulation.md`.
