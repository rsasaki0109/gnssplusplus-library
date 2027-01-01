# IMU recordings for `gnss imu-check`

Simulated, no real drone: an IMU read 200 times a second on a drone that is tied down. 4 s without motors, 40 s in which the rotors
run up from 25 to 120 turns a second, 4 s without. The vibration is the same in both files, 15 m/s² at 85 turns a second.

- `moments.csv`: the IMU gives the value at the moment of each sample.
- `means.csv`: it gives the mean since the sample before.

Drone 6 of the study, whose false turns are in the middle of those of drones 1 to 12.

Made by `python3 scripts/analysis/study_imu_check.py --first 6 --write tests/fixtures/imu_check`. `web/imu.html` offers both as examples,
and `web/test/web_app.test.mjs` uses them to compare that page with `gnss imu-check`.
