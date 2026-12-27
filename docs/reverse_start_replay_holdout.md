# Frozen check: the reverse-start option on every start of 22 runs

Pushed before any estimator runs on the windows below. It tests
`--heading-latch-direction-regression` as rebuilt in `5d9f49b`
([reverse starts](imu_fusion.md#reverse-starts)). Decided once, by the rule
below; the result is recorded whatever it is.

## Method

`scripts/analysis/replay_starts.py` cuts every start out of a run and runs
`gnss fuse` on the cut alone, so each one is a cold start with its own heading
latch. Starts come from the truth only: a standstill (below 0.1 m/s for at least
5 s) followed within 60 s by at least 1 m/s for 3 s. A window goes from up to 30 s
before the start to 60 s after it. Each is run twice:

- **plain:** as recorded;
- **mirrored:** the IMU as if mounted turned by 180 deg about its z axis (x and y
  of accelerometer, gyro and lever arm change sign). The same drive is then a
  reverse start for the filter, with real sensor noise.

Mirroring is needed because the runs hold 481 starts of which 2 are in reverse.

- **Flags:** those in the script, `--navi776-tc --output-lateral-constraint`
  and the option under test.
- **Binary:** `gnss_fuse` built from `882cf42`, SHA256
  `651fc14b326439db72c6badb9b05574f6096a5111d15a36b12f737a66d753e76`.
- **Runs:** PPC (6), UrbanNav Odaiba and Shinjuku, SmartPNT-POS Data02-05 and
  Data11-20, with the lever arms of their contracts (zero for UrbanNav).

## Not independent data

All 22 runs were used to develop the option, but only through the first latch of
each. Windows that contain that latch are left out. The other starts share
vehicle, sensors and city with what was seen. Before this contract, five of the
left-out windows were run to test the script; no other window was run.

## Rule

Whether the vehicle moves forward at the heading latch comes from the truth.
Windows that never latch are reported, not counted.

- **Wrong turns:** at most 0.5 % of the plain windows that latch moving forward.
- **Right turns:** at least 90 % of the mirrored windows that latch moving
  forward (a reverse start for the filter).
- **Pass:** both, with at least 200 latched windows of each kind; fewer is
  undecided, anything else fails.

A pass supports proposing the option as a default of `--navi776-tc`; it does not
change the default by itself. Limits set beforehand: a mirrored start is a normal
forward pull-away, usually faster than a car backing out, so the share of right
turns is optimistic for real reversing. Real reverse starts are reported one by one.
