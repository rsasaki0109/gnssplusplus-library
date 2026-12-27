# Frozen holdout: `--output-heading-hold-steady-rate`

Rule for deciding whether [the stop test that does not need the gyro bias](attitude_ppc_validation.md#a-stop-test-that-does-not-need-the-gyro-bias---output-heading-hold-steady-rate)
may join `gnss fuse --preset vehicle-attitude`. The arms, the selection and the rule are fixed here. **The data are not:** no public set was confirmed to
meet the conditions, see [candidates](#candidates-on-2026-12-24). Nothing was downloaded. One decision, once; it is recorded whatever it is.

## Arms

`gnss_fuse` built from `c7a7d91`, SHA256 `1d8762b8403ff05e5ec01574c054eb57b2306e84e5ad96a3bf01e84d684315ca`. Both arms read the same files.

- **base:** `--preset vehicle-attitude`
- **steady:** adds `--output-heading-hold-steady-rate`

## Data

Car drives this repository has never used, with raw GNSS (carrier phase and Doppler) of the rover, a base station within 30 km at an interval of at most 30 s, broadcast
ephemerides, IMU, antenna lever arm, and truth with roll, pitch and heading from a better unit than the IMU under test.
Conversion and exclusion follow the [options holdout](output_options_holdout.md#data).

A **target drive** is one the option is meant for:

- **noisy gyro:** white noise of the yaw rate, averaged over 1 s, of at least 0.045 deg/s; and
- **stops:** at least 20 s in all, not counting the first 5 s of each stop (truth below 0.05 m/s).

Every other drive kept is scored too, because the option must not harm it. The scorer computes both values from the IMU and truth files.

**Before the first estimator run** an addendum to this page is pushed: drives kept and excluded and why, their noise and stops, lever arms, and the SHA256 of the
converted files. Checks up to then use the truth, the IMU, the ephemerides and the observation files only. If fewer than 5 target drives are left, nothing is run.

## Rule

`scripts/analysis/score_heading_hold_steady_holdout.py` applies it, per drive; receivers of one drive count as one.

- **Scores** as in the options holdout, and heading p95 over all epochs from the latch on, so that stops count.
- **Usable drive:** position p50 of at least one arm at most 10 m, and a latched heading.
- **Better, worse** means by more than 10 % and by more than: heading 0.50 deg, roll and pitch 0.20 deg, position p50 0.10 m, p95 0.30 m.
- **Fail at once,** on any drive: `steady` has a heading p50 above 30 deg where `base` does not; or gives less than 99 % of the epochs; or, on a usable drive, its position p95
  is more than twice the base's and more than 5 m above it.
- **Undecided:** otherwise, fewer than 5 usable target drives.
- **Pass:** all of the following; otherwise **fail**. *Few* is at most 1 drive, or a fifth of the usable ones if that is more.
  1. Target drives, heading p95 over all epochs: geometric mean of the ratios to `base` at most 0.90, and better on at least half of them.
  2. All usable drives, heading p95 above 1 m/s: ratio at most 1.0.
  3. All usable drives, heading p95 (either) worse on few.
  4. All usable drives, roll and pitch p95: ratio at most 1.02, worse on few.
  5. All usable drives, position p50 and p95: ratio at most 1.02 each, either worse on few.

**What follows.** Pass: the option joins the preset. Fail or undecided: it stays a development result. The defaults change in neither case.

### On the development inputs

Same rule and binary on the 74 inputs (67 drives) the option was developed on. This is no evidence. All limits are met, but only 4 drives are target drives, so the
rule says **undecided**.

| | drives | ratio | better | worse |
| --- | ---: | ---: | ---: | ---: |
| target, heading p95 over all epochs | 4 | 0.42 | 4 | 0 |
| all, heading p95 over all epochs | 67 | 0.95 | 5 | 1 |
| all, heading p95 above 1 m/s | 67 | 0.98 | 4 | 1 |
| all, roll and pitch p95 | 67 | 1.00 | 0 | 0 |
| all, position p50 | 67 | 1.00 | 0 | 0 |
| all, position p95 | 67 | 0.99 | 1 | 0 |

- **Target drives:** HKDeepUrban1, HKMediumUrban1, HKHarshUrban1 and `hkstp_l_01`, all in Hong Kong with an Xsens MTi. Their noise is 0.053 to 0.055 deg/s.
- **The noise limit was chosen after looking at them.** At 0.03 deg/s, three SmartPNT-MSF drives with an HG4930 (0.033 to 0.042) would be target drives; their heading is
  good to 0.2 to 0.4 deg without the option and does not change. The rest of the inputs are below 0.02 deg/s.
- **`Tunnel1`, the one drive that got worse, is not a target drive** by this rule, because it hardly stops. It counts as worse in the conditions on all drives.

## Candidates on 2026-12-24

From public pages only. The noise of an IMU below is the drive's own where measured, else not known.

| Set | Why it could serve | What is missing |
| --- | --- | --- |
| [ECMD](https://arclab-hku.github.io/ecmd/), Hong Kong, 81 sequences, 201 min, most about 2 min | the IMU model of UrbanV2X (Xsens MTi-30), u-blox F9P and M8T, SPAN-CPT, city streets; SatRef could be the station | **raw GNSS files:** announced on the site, no link found, the shared folders refused this environment (HTTP 403). Also the lever arm and the dates. The IMU is in bags of 2 to 105 GB |
| UrbanNav `Data20200314`, Hong Kong, 300 s | same family of drives as the target drives | one drive only; IMU only in a 27 GB bag |
| WHU-Baidu (Wuhan University), cars in 2024 and 2026 | phones, so a noisy gyro is likely | the truth is available on request only; base station and lever arm not stated |
| [TEX-CUP](https://radionavlab.ae.utexas.edu/datasets/texcup/), Austin, 2 drives of 2 h | downtown stops, two MEMS IMUs | file server answers 503; two drives; used for RTK tuning here |
| CardiffNav, 5 drives | stop-and-go in a city, SPAN-CPT7 | base station, date and lever arm not stated; its 3DM-GX5 is likely too quiet for a target drive |
| UrbanV2X `hkstp_l_02`, `ek_s`, `ek_l` | same car as `hkstp_l_01` | not released yet |

Looked at and left out: GVINS (truth from the receiver's own RTK, no attitude), FieldNav (robot), FusionPortable V2 and awesome-gins-datasets (no raw GNSS found), the SJTU van data (no station or
lever arm found).

**ECMD is the only one that could give 5 target drives by itself,** if its raw GNSS files exist and the drives of its long sequences stop often enough.
