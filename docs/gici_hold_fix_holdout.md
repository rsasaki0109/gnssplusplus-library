# Frozen holdout: hold-fix and carrier-track options on GICI (Shanghai)

This contract is committed before any estimator of this repository runs on the
eight urban runs below. The result is added below it, whatever it is.

## What is tested

The opt-in RTK options chosen on six PPC, four UrbanNav Tokyo and eleven
SmartPNT-POS runs, as of `045307c`, with every constant unchanged:

- track: `--max-fixed-carrier-track 0.3`, with the 0.2 m cap
- NIS: `--hold-fix-max-update-nis-per-obs 5 --hold-fix-update-nis-min-epochs 5`
- new pair: `--hold-fix-new-pair-tolerance 0.15`

## Data

[GICI open dataset](https://github.com/chichengcn/gici-open-dataset) (Chi et al.,
doi:10.1109/LRA.2023.3324825), a car in Shanghai, March and May 2023. Tersus David30
rover at 10 Hz; base = a network's virtual station at 1 Hz.

- Scored: all runs the dataset calls typical urban (3.1, 3.2, 3.3), dense urban (4.1,
  4.2, 4.3) and long-term (5.1, 5.2). About 67000 epochs, 1.9 h.
- **Not used before by this project.** Only the raw files' message types, rates and
  times were looked at.
- Run 1.1 (open sky) is not scored. It was solved before this commit to check the
  conversion and the scripts: the median offset of the FIX from the reference is
  within 0.01 m on every axis, in `gnss solve` and `gnss live`.

**Known risks.** The reference is an Inertial Explorer solution of the same receiver
and base with a fibre-optic IMU; it comes without a sigma, so no epoch can be dropped
for a poor reference, and in dense urban parts it can itself be off. A virtual base is
modelled for the area, not measured at one place. The base has no GLONASS carrier.

### Conversion

`scripts/convert_gici_to_ppc_layout.py`. Rover: NovAtel OEM `RANGE` messages to RINEX
3.04 (phase only with phase lock, LLI from the lock time and the parity flag). Base and
navigation: `gnss_convert`. Reference: every row at a rover epoch, moved from the IMU to
the antenna with the lever arm and attitude of the file.

## Arms, claims and gates

Two setups: `gnss solve --preset odaiba --min-fix-satellites 5` and `gnss live --preset
low-cost --min-fix-satellites 5` (RTCM3 replay from files with `--nav-rinex`). Wrong FIX:
FIXED with a 3D error above 0.5 m. Counts are pooled over the eight runs.

| Claim | without | with |
|---|---|---|
| C1 full setup | nothing added | track + NIS + new pair |
| C2 carrier track | nothing added | track |
| C3 new-pair rule | track + NIS | track + NIS + new pair |

Each claim is judged for each setup and passes with all its gates:

- **G0** at least 20 wrong FIX epochs without.
- **G1** C1 and C2: the wrong FIX rate falls by at least a third. C3: correct FIX rise by
  at least 1 %.
- **G2** C1 and C2: correct FIX fall by at most 1 %. C3: the wrong FIX rate does not rise.
- **G3** every run with at least 100 correct FIX epochs keeps 90 % of them.

```bash
python3 scripts/convert_gici_to_ppc_layout.py --raw-root <raw> --output-root <converted>
python3 scripts/run_gici_hold_fix_holdout.py --converted-root <converted>
```
