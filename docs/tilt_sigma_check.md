# Check of `--attitude-tilt-sigma-scaling`: rule

Written before any result of this option outside PPC-Dataset was looked at.

**What was fixed on the six PPC-Dataset runs.** The method and the constants are those of
[`--attitude-yaw-sigma-scaling`](attitude_ppc_validation.md#yaw-sigma-from-the-yaw-corrections-gnss-fuse---attitude-yaw-sigma-scaling)
(20 s blocks, 300 s memory, start at 2 squared). Two things were chosen from six variants: the block length stays at 20 s
(5 and 60 s were tried) and roll and pitch share one factor, the mean of their two ratios.

**Data.** The other drives at hand, with a reference attitude: SmartPNT-POS, SmartPNT-MSF, UrbanNav, GREAT-MSF
and GICI. They are **not unseen data**: other options of `gnss fuse` were developed on them, and
`--preset vehicle-attitude` was chosen with most of them. The roll and pitch sigma was not looked at on them for this option.

**Run.** `gnss fuse --preset vehicle-attitude`, with and without `--attitude-tilt-sigma-scaling`.
Angles and yaw sigma must be identical in both.

**Score.** Epochs with a yaw sigma below 10 deg. The error is roll or pitch minus the reference, with the median of
the run removed (the mounting angle, which no sigma of the filter covers). A run counts if it has at least 300 s of such
epochs; the others are listed.

**Pass** if all three hold with the option:

1. the median run has at least 95 % of the epochs within 3 sigma, for roll and for pitch;
2. at least 80 % of the runs have at least 90 % within 3 sigma, in both angles;
3. the median run has at most 90 % within 1 sigma, for roll and for pitch (the sigma is not simply inflated).

**Second question, scored the same way: a floor for an unknown mounting angle.** With the option,
`--attitude-yaw-sigma-scaling` and `--attitude-sigma-floor-deg 0.5,0.5,1`, and nothing removed from the errors: the
median run has at least 95 %, and 80 % of the runs at least 90 %, within 3 sigma in all three angles (yaw: moving
epochs, at least 1 m/s). The floor is the RMS of the offsets of the two PPC cars, 0.32 and 0.62 deg for roll and pitch
(one value for both) and 0.97 deg for yaw, rounded.
