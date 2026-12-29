# Sample of the attitude viewer

68 s of `tokyo/run1` of the [PPC-Dataset](https://github.com/taroz/PPC-Dataset) (MIT licence, (c) 2025 Taro Suzuki),
GPS time of week 189736 to 189804: two streets, two corners and a slope. The files hold no recorded data, only what
`gnss fuse` worked out from the whole drive:

```bash
gnss fuse --data-dir tokyo/run1 --lever-arm 0.31,0,0.55 --preset vehicle-attitude --out tokyo_run1.pos --attitude-csv tokyo_run1.att.csv \
  --attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1 --attitude-mounting-pitch
```

Against the reference of the dataset (rms over these 68 s): roll 0.32, pitch 0.40, heading 1.49 degrees, nearly constant offsets;
position within 0.24 m. The sigmas in the CSV (0.5 degrees for roll and pitch, 1.0 for heading) allow for such offsets through `--attitude-sigma-floor-deg`;
without the two sigma options they are 0.02 to 0.2 degrees. The last option adds the mounting pitch of the IMU in the car, 2.62 +/- 0.07 degrees here.

Picked because the car turns and tilts a lot there. `web/attitude.html` opens with it, and the tests read it.

## `outage_*`: 60 s without GNSS

54 s (187958 to 188012) of the same drive, three times:

- `outage_reference`: the command above, with GNSS (within 2.1 m of the reference of the dataset).
- `outage_plain`, `outage_preset`: `--preset vehicle-attitude` and `--preset vehicle-attitude-outage`, both with
  `--outage-output 0.2` and the last three options above, on observations from 187843 to 188063 without the rover epochs between 187943 and 188003.

Picked because the two differ a lot there; it says nothing about outages in general
(see `docs/attitude_ppc_validation.md`).
