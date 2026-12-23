# Frozen holdout results: the sideways constraint of the output filter

The [contract](lateral_constraint_holdout.md) was pushed as `b6418a0` before
the 24 runs (2026-12-22, one per arm, all exit 0; `gnss_fuse` SHA256
`f68b102d…9efab`).

**Decision: fail.** `--output-lateral-constraint` stays opt-in. The RTK stream
is byte-identical on all twelve runs, but five of the ten usable runs diverge.

| Run | Usable | Heading p50 (deg) | Heading p95 (deg) | 3D p50 (m) | 3D p90 (m) | Heading / position |
| --- | --- | --- | --- | --- | --- | --- |
| Data01 | no | 73.32 → 73.32 | 104.34 → 104.34 | 260 → 260 | 2,488 → 2,488 | equal / equal |
| Data02 | yes | 0.27 → 1.05 | 3.94 → 2.08 | 0.219 → 0.242 | 12.6 → 3.71 | better / better |
| Data03 | yes | 0.48 → 89.51 | 1.90 → 170.75 | 2.76 → 140,501 | 7.57 → 223,570 | worse / worse |
| Data05 | yes | 0.19 → 89.32 | 2.41 → 169.09 | 0.0738 → 314,262 | 1.19 → 382,733 | worse / worse |
| Data11 | yes | 0.78 → 0.82 | 4.16 → 1.76 | 0.79 → 0.763 | 4.42 → 4.17 | better / equal |
| Data12 | yes | 0.41 → 0.84 | 5.14 → 3.71 | 0.143 → 0.179 | 9.44 → 7.26 | better / equal |
| Data13 | yes | 0.30 → 88.86 | 3.38 → 171.15 | 0.118 → 49.1 | 0.792 → 786 | worse / worse |
| Data14 | no | 91.32 → 90.20 | 171.27 → 171.22 | 1,199 → 1,424 | 593,365 → 4,875 | equal / better |
| Data15 | yes | 1.35 → 0.63 | 11.71 → 3.53 | 1.19 → 1.06 | 20 → 14.2 | better / better |
| Data16 | yes | 0.39 → 88.61 | 2.68 → 171.24 | 0.165 → 691 | 76.4 → 47,347 | worse / worse |
| Data19 | yes | 0.27 → 0.20 | 1.14 → 0.65 | 1.26 → 1.24 | 1.82 → 2.24 | better / equal |
| Data20 | yes | 0.20 → 92.14 | 0.76 → 171.28 | 0.186 → 24,202 | 3.31 → 72,008 | worse / worse |

Control → candidate. The other five usable runs are better in heading and none
of them is worse in position.

## After scoring: why it diverged

This look came after the decision and does not change it. From here on the
twelve runs are development data for this option.

- On the five runs the candidate leaves the control within one or two seconds
  of the heading latch.
- The vehicles stand or creep for minutes before the latch, and the output
  filter's roll and pitch 1-sigma grows to hundreds of degrees meanwhile. The
  constraint started at the latch, so its linearized update acted on that
  covariance and threw the attitude away. The control needs 1-3 s after the
  latch to bring the tilt below 1 deg.
- The PPC runs latch early (8-29 deg on four runs looked at), which hid this.
- Large tilt sigma is not the whole story: Data02, Data11, Data12 and Data15
  latch with 65-383 deg and did not diverge.

**Change:** the constraint now also waits until the roll and pitch 1-sigma are
below 1 deg (`nhc_max_tilt_sigma_rad`). The value was set once, not tuned.

## With the wait (development data, not a holdout)

Same control and scorer. No run diverges at the latch any more; eight of the
ten usable runs are better in heading, Data03 is equal and **Data16 is worse**,
so the rule would still say fail.

| Run | Usable | Heading p50 (deg) | Heading p95 (deg) | 3D p50 (m) | 3D p90 (m) | Heading / position |
| --- | --- | --- | --- | --- | --- | --- |
| Data01 | no | 73.32 → 73.32 | 104.34 → 104.34 | 260 → 260 | 2,488 → 2,488 | equal / equal |
| Data02 | yes | 0.27 → 1.05 | 3.94 → 2.17 | 0.219 → 0.242 | 12.6 → 3.71 | better / better |
| Data03 | yes | 0.48 → 1.47 | 1.90 → 1.87 | 2.76 → 3.25 | 7.57 → 8.43 | equal / equal |
| Data05 | yes | 0.19 → 0.12 | 2.41 → 0.61 | 0.0738 → 0.0976 | 1.19 → 1.26 | better / equal |
| Data11 | yes | 0.78 → 0.82 | 4.16 → 1.75 | 0.79 → 0.763 | 4.42 → 4.17 | better / equal |
| Data12 | yes | 0.41 → 0.84 | 5.14 → 3.71 | 0.143 → 0.178 | 9.44 → 7.26 | better / equal |
| Data13 | yes | 0.30 → 0.27 | 3.38 → 1.19 | 0.118 → 0.122 | 0.792 → 0.773 | better / equal |
| Data14 | no | 91.32 → 89.72 | 171.27 → 170.99 | 1,199 → 2,423 | 593,365 → 7,921 | equal / worse |
| Data15 | yes | 1.35 → 0.63 | 11.71 → 3.55 | 1.19 → 1.06 | 20 → 14.2 | better / better |
| Data16 | yes | 0.39 → 0.48 | 2.68 → 27.35 | 0.165 → 0.166 | 76.4 → 83.9 | worse / equal |
| Data19 | yes | 0.27 → 0.20 | 1.14 → 0.66 | 1.26 → 1.24 | 1.82 → 2.24 | better / equal |
| Data20 | yes | 0.20 → 0.19 | 0.76 → 0.51 | 0.186 → 0.286 | 3.31 → 3.18 | better / equal |

- **Heading p50 rises** on Data02, Data03 and Data12 (by 0.4-1.0 deg) while
  p95 falls or holds. A constant angle between the IMU and the direction of
  travel would do this; it was not checked.
- **Data16.** Around TOW 379591-379602 the RTK stream has only SPP and DGPS
  epochs that jump by tens of metres, and the heading of both arms is pulled
  off by 7-12 deg. The control comes back within two minutes. The candidate
  reports a yaw 1-sigma of 0.2-0.4 deg there, does not come back, and drifts
  by about 0.1 deg/s to over 50 deg in the following 9 minutes, mostly at rest,
  which looks like a wrong gyro bias. A likely cause is that the constraint
  counts every IMU sample as independent evidence; not tested.
- **PPC.** The heading p95 of the six runs changes by at most 0.6 deg from the
  version without the wait (at most 0.07 deg on the five that latch forwards)
  and the 3D p90 by at most 0.04 m.

The gyro-bias reading and the overconfidence were followed up: see the
[second contract](lateral_constraint_holdout_v2.md#development-evidence).
