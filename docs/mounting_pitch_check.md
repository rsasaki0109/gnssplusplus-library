# Check of `--attitude-mounting-pitch`

The rule was written after the six PPC-Dataset runs were scored and before the option was run on any other drive.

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
