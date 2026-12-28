# Check of `--attitude-mounting-pitch`

**[Passed](#result) on 2026-12-28.** The rule below was pushed (`3d170b1`) after the six PPC-Dataset runs were scored in the prototype, and before the option was run on any other drive.

**What the option estimates.** The pitch of the IMU minus that of the vehicle, from the pitch and the velocity of the filter:
a car follows the road, so on average its velocity lies along the body. The squat of the body under acceleration is estimated along
with it.

**What was fixed on PPC.** One-second means above 5 m/s; sigma of a mean 2 deg, or 10 times the vertical velocity sigma over the
speed if that is larger, none above 4 deg; Huber weights from 3 sigma; prior of the squat 0.3 +/- 0.1 deg per m/s2. A dozen
settings were tried and hardly differed.

**Truth.** The same quantity from the reference velocity instead of that of the filter: the median-based fit of filter pitch minus
road slope on the forward acceleration, over all epochs above 5 m/s with a yaw sigma below 10 deg. The slope is that of the
reference trajectory.

**Already seen on the other drives:** this truth, and that it repeats on the same car and removes the offset to the
reference. Not seen: anything the filter's own velocity gives. The drives are SmartPNT-POS, SmartPNT-MSF, UrbanNav,
GREAT-MSF and GICI, all used before to develop other options.

**Run.** `gnss fuse --preset vehicle-attitude`, with and without the option. All other columns must be identical.

**Score.** The angle at the end of the run against the truth. A run counts if it has at least 300 s above 5 m/s with a yaw sigma
below 10 deg; the others are listed.

**Pass** if all three hold:

1. the median error is at most 0.1 deg;
2. at least 80 % of the runs are within 0.2 deg;
3. at least 90 % of the runs are within 3 of the reported sigmas.

## Result

48 of the 62 inputs count. 14 have less than 300 s above 5 m/s with a heading: ten of the twelve GICI runs, two of UrbanNav Hong Kong
and two of GREAT-MSF. All other columns are identical on every input scored.

| Condition | Needed | Result |
| --- | --- | --- |
| Median error of the angle | at most 0.1 deg | **0.015 deg** |
| Within 0.2 deg | 80 % | **98 %** (47; the other one 0.20) |
| Within 3 reported sigmas | 90 % | **100 %** (48) |

**Pitch of the vehicle** (RMS from 5 minutes above 5 m/s on, from 2.5 minutes on shorter runs; the reference pitch is corrected by its own mounting
angle, found in the same way from the reference velocity):

| Inputs | Largest mounting angle | `pitch_deg` | minus `mounting_pitch_deg` |
| --- | ---: | ---: | ---: |
| PPC (6, development) | 2.7 deg | 2.04 deg | **0.12 deg** |
| Others (48) | 3.0 deg | 0.24 deg | **0.05 deg** |

Medians over the inputs.

- **Time:** on the 48 inputs the median error is 0.06 deg after 1 minute above 5 m/s and 0.03 after 5. The worst are 0.7 deg after 1 minute
  (SmartPNT Data15) and 0.4 after 5 (Data11).
- **Nothing to gain without a mounting angle:** on six SmartPNT inputs with less than 0.1 deg of it the corrected pitch is slightly worse, by up to 0.1 deg.
- **It needs a usable GNSS velocity.** Hong Kong Deep-Urban-1 stays at 0.5 deg, although the angle is within 0.2.
- Weaker than a holdout: the drives were known, and the truth uses the pitch of the same filter.
