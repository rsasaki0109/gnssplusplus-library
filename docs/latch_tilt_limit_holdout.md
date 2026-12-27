# Rule for a limit on the tilt sigma at the heading latch

`gnss fuse --preset vehicle-attitude` can [diverge after a long stand](attitude_ppc_validation.md#how-much-of-a-gain-is-chance): the sigma of roll and pitch grows without bound until the
heading is found, and the first corrections then tip the attitude over. This page fixes what a limit on that sigma has to show before it joins the preset.
**Written before any limit ran on the windows of step 2.** `--output-latch-tilt-limit` (3 deg) does not reach step 2.

## Step 1: whole development runs

The 74 development inputs, each with the lever arm as it is and moved by 10 cm to the left and to the right, preset without and with the limit. *Better* and *worse*: by more than 10 % and
0.10 m (position p50), 0.30 m (p95), 0.50 deg (heading p95 above 1 m/s, and over all epochs) or 0.20 deg (roll and pitch p95). A change counts if it is there with all three lever arms.

- `Data05_20201128` with the lever arm moved to the left no longer diverges: position p95 below 1 m.
- For each of the five measures, not more inputs worse than better.

This is development data and only decides whether step 2 is worth its one use.

**Values tried: 10, 20 and 30 deg** (`--output-latch-tilt-sigma`), after 3 deg failed below. If several pass, the largest one goes on to step 2, because it touches the fewest starts; the
others are dropped, whatever step 2 says. Written before any of the three ran.

## Step 2: long stands, replayed

`scripts/analysis/replay_long_stands.py` cuts every stand-still of 20 s or more that ends in a start out of the same runs, with up to 600 s before and 90 s after the vehicle moves off, and
runs each alone as a cold start. Scored is only the part after moving off. Starts up to the first latch of the whole run are left out, they were used in the development:
**523 windows on 43 drives** are left. The binary and its SHA256 are added here before the run. One run per limit value that is proposed for the preset, one decision.

- **Usable window:** position p50 of at least one arm at most 10 m, and a latched heading in both. Bands as above.
- **Fail at once,** on any window: with the limit, a position p95 more than 5 times and 50 m above that without; roll and pitch p95 more than 5 times and 10 deg above; epochs or the
  heading latch lost.
- **Undecided:** otherwise, if the output differs on fewer than 100 usable windows or 15 drives.
- **Pass:** for position p50 and p95, heading p95 and roll and pitch p95 each, the geometric mean of the ratios over the drives is at most 1.01, and worse windows are not more than better
  ones, or at most 2 % of the usable. Otherwise **fail**.

Pass: the limit joins the preset. Otherwise the preset stays as it is.

**Not independent.** The vehicles, sensors and places are those of the development, only the starts are new. A pass says that the limit does no harm at a start, which is all it acts on; it says
nothing about other vehicles. The 20 to 600 s of standing are also shorter than the longest stands of the whole runs (1570 s).

## `--output-latch-tilt-limit` (3 deg) fails step 1

Inputs that change with all three lever arms, preset > with the limit, lever arm as it is:

| | better | worse |
| --- | --- | --- |
| position p50 | - | - |
| position p95 (m) | - | `Tunnel1` F9P 41 > 52, NovAtel 483 > 589, `hkstp_s_02` 10.3 > 11.4 |
| heading p95, moving (deg) | `hkstp_l_01` 7.9 > 5.2, `hkstp_s_01` 3.9 > 2.4 | `MEL_20241020_1` 2.7 > 8.4, HKMediumUrban1 4.1 > 5.9, `hkstp_s_02` 5.6 > 7.2, `Tunnel1` F9P 9.1 > 10.1, `MELC_20241114_2` u-blox 2.3 > 3.2 |
| heading p95, all epochs (deg) | `hkstp_s_01` 3.9 > 2.4 | HKMediumUrban1 4.2 > 6.2, `hkstp_s_02` 5.5 > 7.1, `Tunnel1` F9P 9.0 > 9.9 |
| roll and pitch p95 (deg) | - | `Tunnel1` NovAtel 0.64 > 0.94 |

- **It repairs the divergence** (position p95 0.09 m) and leaves the mean over all inputs alone: ratios 1.00 to 1.01.
- **The harm is at the start.** The heading is worse mostly in the first 30 to 60 s after the latch.
- **3 deg is too sure for some starts.** The roll or pitch is off by more than that just before the latch on two inputs: 11.5 deg on `MEL_20241020_1` and 3.6 deg on `hkstp_s_02`; the median
  is 0.2 deg. In the epoch before the latch the sigma without the limit was 3 to 9 deg on six of the eight inputs in the table, which is
  no fault to repair, 22 deg on `MEL_20241020_1` and 62 deg on HKMediumUrban1; the diverging run had 213 deg.
- `--output-doppler-robust` contains the limit, and its two lasting losses, `Tunnel1` F9P and `hkstp_s_02`, are in this table as well. Whether they come from the limit was not tested.

## 10, 20 and 30 deg fail step 1 as well

All three repair `Data05_20201128` with the lever arm moved to the left (position p95 0.09 m), and none has more better than worse inputs. **Step 2 was not run, its windows are unused, and the
preset stays as it is.** Changes that are there with all three lever arms, lever arm as it is; nothing got better by this count:

| limit | runs with the same scores as without | worse |
| --- | --- | --- |
| 10 deg | 60 of 222 | position p95 `Tunnel1` NovAtel 483 > 590 m; heading p95 moving HKMediumUrban1 4.1 > 6.0 deg, `hkstp_s_02` 5.6 > 7.4 deg; the same two over all epochs |
| 20 deg | 87 of 222 | heading p95 HKMediumUrban1, moving 4.1 > 6.0 deg and all epochs 4.2 > 6.3 deg |
| 30 deg | 96 of 222 | heading p95 HKMediumUrban1, moving 4.1 > 6.0 deg and all epochs 4.2 > 6.2 deg |

- **30 deg fails on one input.** Apart from HKMediumUrban1 it only moves `Data05_20201128` (better with either shifted lever arm) and HKHarshUrban1 with the lever arm moved to the left (heading
  12.9 > 21.0 deg, position p95 251 > 399 m), a run whose result [changes that much with the lever arm anyway](attitude_ppc_validation.md#how-much-of-a-gain-is-chance).
- **A larger value does not help HKMediumUrban1:** 10, 20 and 30 deg end at the same heading error. The sigma there was 62 deg, the actual tilt error 0.2 deg, and the heading is 2 to 3 deg
  further off 80 to 120 s after the latch.
- **Suspected, not tested:** at the latch the limit does two things, it lowers the sigma and it sets the correlations of roll and pitch with all other states to zero. The second is the
  same for every value.

## 30 deg with the correlations kept: rule

`--output-latch-tilt-keep-correlations` scales roll and pitch down to the limit and leaves their correlations with the other states as they are. **Written before it ran on any input.**

- **One candidate:** `--output-latch-tilt-sigma 30 --output-latch-tilt-keep-correlations`. No other value and no other variant follows on the result.
- Step 1 and step 2 as above, unchanged. Step 2 only if step 1 passes; it is still unused.
- The variant was made because of the one input that failed 30 deg. A pass of step 1 is therefore weak evidence, and step 2 decides.
- Pass of step 2: both options join the preset. Otherwise the preset stays as it is.

### Step 1 passes

- **The divergence is gone:** `Data05_20201128` with the lever arm moved to the left ends at a position p95 of 0.09 m, moved to the right the heading p95 is 0.4 instead of 6.8 deg.
- **No input is worse,** in any of the five measures and with any of the three lever arms. Only `Data05_20201128` is better, so no change is there with all three lever arms.
- **HKMediumUrban1 is as without the limit** (heading p95 4.07 and 4.08 deg). Its loss came from dropping the correlations, not from the lower sigma.
- 30 deg never applied, or changed no score, in 96 of the 222 runs.

**Binary for step 2:** `gnss_fuse` of commit `aba3138`, SHA256 `323ff73a07c39adf111253d56f61ab4ceaa975722086e654b3abcb6958d17119`, run with `--sigma-deg 30 --keep-correlations`.

### Step 2 fails

One run on the 523 windows. **Decision: fail; the preset stays as it is.** Two windows fail at once, position p95 more than 5 times and 50 m above that without the limit:

| window | stand (s) | position p95 without > with (m) | roll and pitch p95 (deg) |
| --- | --- | --- | --- |
| `20240720_data00` i300, 547341 | 193 | 2.6 > 74 | 35 > 5 |
| HKHarshUrban1, 185025 | 72 | 32 > 29095 | 86 > 96 |

The second has a position p50 above 10 m in both arms and is not usable; the first alone decides the same. The other conditions held: 471 usable windows, output changed on 192 of them and
32 drives, no epoch and no latch lost.

| | mean ratio over the drives | better | worse |
| --- | --- | --- | --- |
| position p50 | 0.977 | 6 | 1 |
| position p95 | 0.964 | 5 | 2 |
| heading p95 | 0.988 | 6 | 5 |
| roll and pitch p95 | 0.998 | 5 | 4 |

**What the two windows show** (looked at after the decision):

- **The attitude tips over without the limit too.** Roll and pitch were right to 1.3 and 0.4 deg up to the latch. One to two seconds after it they are off by up to 168 and 154 deg without the
  limit, and by up to 86 and 166 deg with it. Which arm then ends better is luck.
- **30 deg is still far too loose** for a vehicle whose tilt was right to about 1 deg.
- **It is not rare after a stop.** Without the limit roll and pitch p95 over the 90 s exceed 10 deg on 28 of the 523 windows, with it on 24, most of them the same.
- 3 deg may hold better here, but it fails step 1, and was not run on these windows.

The windows have now been used. A later change can be developed on them, but needs other data to be judged.
