# A simulated drone flight between towers

34 s, no real drone. Four antennas on a square of 0.4 m and an IMU fly between the buildings of Nishi-Shinjuku; `gnss signal-sim --city-model`
computes what each antenna receives straight and off the walls. Made with
`python3 scripts/promo/city_flight/make_data.py OUT_DIR 0 tests/fixtures/multi_antenna_city`, the flight of the film in `docs/multi_antenna_attitude.md`.

| File | Contents |
|---|---|
| `ant1.obs` to `ant4.obs` | RINEX 3.04 of each antenna, GPS and Galileo L1/E1, 10 Hz: front left, front right, rear right, rear left |
| `imu.csv` | Simulated IMU, 200 Hz, with bias and rotor vibration (x forward, y left, z up) |
| `sky.nav` | The broadcast ephemerides the signals were made from |
| `scene.json` | For drawing: true places (east, north, up in m) and attitudes (forward-left-up to east-north-up, by rows) every 0.05 s, directions of the satellites, how far each signal's straight way is free and where it touches a wall every 0.1 s (0: free, or none), outlines of the buildings with bottom and top |

`web/echo.html` opens with it. Used as it is, the attitude is up to 64° wrong; with `--reflections drop` at most 1.4°.

Buildings: Ministry of Land, Infrastructure, Transport and Tourism (MLIT), Project PLATEAU, Shinjuku, CC BY 4.0, modified
(出典：国土交通省 Project PLATEAU を加工して作成; `tests/fixtures/plateau/README.md`).
