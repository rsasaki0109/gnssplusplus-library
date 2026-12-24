# Frozen holdout: `--output-doppler-robust`

Rule for deciding whether [the Doppler velocity for the city](attitude_ppc_validation.md#doppler-velocity-in-the-city-gnss-fuse---output-doppler-robust)
may join `gnss fuse --preset vehicle-attitude`. The arms, the selection and the rule are fixed here. **The data are not:** too few unused drives are confirmed to meet
the conditions, see [candidates](#candidates-on-2026-12-24). No data set was downloaded. One decision, once; it is recorded whatever it is.

## Arms

`gnss_fuse` built from `5ab3592`, SHA256 `30c60272c87b9bb9349329ed1c4d0babf282944ae1e3a45a3da24a3d82c05429`. Both arms read the same files and write `--rtk-pos-out`.

- **base:** `--preset vehicle-attitude`
- **robust:** adds `--output-doppler-robust`

The [rule for `--output-heading-hold-steady-rate`](heading_hold_steady_holdout.md) may be applied to the same drives if its arms run before either result is looked at.
Passing both does not decide the two options together.

## Data

Car drives this repository has never used, with raw GNSS (carrier phase, Doppler, C/N0) of the rover, a base station within 30 km at an interval of at most 30 s, broadcast
ephemerides, IMU, and truth with roll, pitch and heading from a better unit than the IMU under test.
Conversion and exclusion follow the [options holdout](output_options_holdout.md#data), except for the lever arm:

- **Published lever arm:** used as it is.
- **Not published:** estimated from the truth and an RTK solution without IMU, neither of which depends on the arms:
  `gnss solve --preset low-cost`, then `scripts/analysis/estimate_antenna_offset.py`. It gives the antenna relative to the point of the truth; the published
  offset between that point and the IMU is added. Accepted with at least 30 FIXED epochs, at most 0.30 m between the first and second half, and headings over at least 60 deg.
- **Neither:** the drive is excluded.

A **city drive** is one with FIXED on less than 50 % of the epochs of the RTK stream, which is the same in both arms.

**Before the first run of an arm** an addendum to this page is pushed: drives kept and excluded and why, lever arms and where they come from, and the SHA256 of the
converted files. Checks up to then use the truth, the IMU, the ephemerides, the observation files and `gnss solve` only. If fewer than 6 drives are left, nothing is run.

## Rule

`scripts/analysis/score_doppler_robust_holdout.py` applies it, per drive; receivers of one drive count as one.

- **Scores** as in the options holdout, and heading p95 over all epochs from the latch on, so that stops count.
- **Usable drive:** position p50 of at least one arm at most 10 m, and a latched heading.
- **Better, worse** means by more than 10 % and by more than: position p50 0.10 m, p95 0.30 m, heading 0.50 deg, roll and pitch 0.20 deg.
- **Fail at once,** on any drive: `robust` has a heading p50 above 30 deg where `base` does not; or never latches a heading where `base` does; or gives less than 99 % of the
  epochs; or another RTK stream; or, on a usable drive, its position p95 is more than twice the base's and more than 5 m above it.
- **Undecided:** otherwise, fewer than 6 usable drives or fewer than 4 usable city drives.
- **Pass:** all of the following; otherwise **fail**. *Few* is at most 1 drive, or a fifth of the usable ones if that is more.
  1. City drives, position p95: geometric mean of the ratios to `base` at most 0.90, and better on at least a third of them.
  2. All usable drives, position: ratio at most 1.0 for p95 and 1.02 for p50, either worse on few.
  3. All usable drives, heading p95, above 1 m/s and over all epochs: ratio at most 1.0 each, either worse on few.
  4. All usable drives, roll and pitch p95: ratio at most 1.02, worse on few.

**What follows.** Pass: the option joins the preset. Fail or undecided: it stays a development result. The defaults change in neither case.
Six drives can show a clear gain or a clear harm, not a rare failure; a pass would say so.

### On the development inputs

Same rule and binary on the 74 inputs (67 drives) the option was developed on. **This is no evidence.** All limits are met.

| | drives | ratio | better | worse |
| --- | ---: | ---: | ---: | ---: |
| city, position p95 | 35 | 0.73 | 17 | 0 |
| all, position p50 | 67 | 0.94 | 7 | 0 |
| all, position p95 | 67 | 0.79 | 30 | 1 |
| all, heading p95 above 1 m/s | 67 | 0.88 | 8 | 1 |
| all, heading p95 over all epochs | 67 | 0.88 | 9 | 1 |
| all, roll and pitch p95 | 67 | 0.85 | 5 | 0 |

Receivers of a drive are averaged, which hides that `Tunnel1@f9p` alone got worse (41 to 60 m).

### Why a missing lever arm may be estimated but not left out

- **Left at zero it changes verdicts.** On the five Hong Kong inputs with a known arm of 0.6 to 0.9 m, two verdicts change with zero:
  the heading of `hkstp_s_01` from better (3.87 to 3.03 deg) to worse (2.74 to 4.51), the position p95 of `hkstp_l_01` from equal to better.
- **Estimated it is good to 0.13 m.** On 22 development inputs converted to the antenna, where the answer should be 0, 9 were accepted.
  Eight are within 0.13 m.
- **The ninth is `HKDeepUrban1`: 0.57 m behind the point of the truth.** The Hong Kong converter applies no offset and says so. `Tunnel1@novatel`, from the same group
  with the same make of receiver, has a published -0.56 m. The replays of that set carry this error in all arms; nothing is changed here.
- **It needs FIXED positions.** On six of the eight Hong Kong inputs there were 0 to 53 of them, and none was accepted. Drives of that kind without a
  published arm will mostly be excluded.

## Candidates on 2026-12-24

From public pages, directory listings and the small tables of contents of the bags. The lever arms of TEX-CUP and ECMD were not read.

| Set | Drives | Confirmed | Missing |
| --- | --- | --- | --- |
| UrbanNav `Data20190428`, Hong Kong, 487 s | 1 | rover, IMU, truth, already here and never run; SatRef station at 1 s exists for that day | lever arm |
| [UrbanLoco](https://github.com/weisongwen/UrbanLoco), Hong Kong, CC BY-NC-SA 4.0 | 1, perhaps 4 | `HK-Data20190117` (322 s, 5.4 GB): u-blox M8T raw messages, Xsens MTi-10 at 100 Hz, SPAN-CPT; SatRef exists | lever arm. Three bags of 5.4 to 6.1 GB have no table of contents. **The four drives of April 2019 hold no raw GNSS**, and none is listed for San Francisco |
| UrbanNav `Data20200314`, Hong Kong, 300 s | 1 | RINEX and truth; SatRef exists | IMU only in a 27 GB bag; lever arm |
| [TEX-CUP](https://radionavlab.ae.utexas.edu/texcup-desc/), Austin | 2 of about 2 h | description page is back; research use without fee | **file server still answers 503;** used for RTK tuning here |
| [ECMD](https://arclab-hku.github.io/ecmd/), Hong Kong | many short ones | receivers and IMU fit | raw GNSS files not found, folders refused this environment (HTTP 403) |
| UrbanV2X `hkstp_l_02`, `ek_s`, `ek_l` | 3 | same car as three drives used here | not released yet |

Even if every bag of the first three rows turns out complete, that is 6 drives, the minimum, and their lever arms are likely to fail for lack of FIXED positions.

Looked at and left out: all vehicle runs of SmartPNT-POS and SmartPNT-MSF with a car are used; [Odyssey](https://odyssey.uni-goettingen.de/) and [NavINST](https://navinst.github.io/) (no raw
observations found); [smartLoc](https://www.tu-chemnitz.de/projekt/smartLoc/gnss_dataset.html.en) (raw GNSS, but no accelerometer or gyro, only speed and yaw rate of the car);
[R2NF](https://ieee-dataport.org/documents/r2nf-raw-gnssins-data) (a campus and nearby roads, attitude truth not stated, subscription); the Google Smartphone Decimeter Challenge (no
roll and pitch truth found, mounting not known); the [SJTU van data](https://bat.sjtu.edu.cn/en/gnss-dataset/) (no station or lever arm found).
