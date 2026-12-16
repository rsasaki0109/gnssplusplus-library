# Fisheye camera NLOS exclusion for RTK

Use this page when the vehicle carries a sky-pointing fisheye camera and you
want RTK to drop (or down-weight) satellites that the camera shows behind a
building. `gnss fisheye-nlos` turns the images into the per-epoch,
per-satellite `tow,sat,los_prob` CSV that `gnss solve --nlos-weights` already
reads, so the solver itself is unchanged and the feature is off unless you pass
that CSV with a `--nlos-weight-mode`.

The camera model and mask helpers come from `src/visibility/` (ported from
taroz/ge-gnss-visibility). `gnss fisheye-nlos` is built only when CMake finds
OpenCV (`libopencv-dev`: core, imgproc, imgcodecs).

## Inputs

| Input | Format |
|---|---|
| Satellite azimuth/elevation | `gnss visibility --csv` output (`tow`, `satellite`, `azimuth_deg`, `elevation_deg`) |
| Image list | CSV `tow,image[,heading_deg]`, GPS time of week of each frame; relative paths resolve against the CSV's folder |
| Camera model | `fishcam.xml` (image size, centre, radial distance vs. elevation samples, polynomial degree); example: `tests/fixtures/visibility/fishcam.xml` |
| Images | Either binary sky/obstacle masks (for example from a sky segmentation network), or colour frames plus one open-sky reference frame (`--opensky`) |

`heading_deg` is the azimuth the top of the image points to (0 = north). A
camera fixed to the vehicle with the image top facing forward needs the vehicle
heading per frame, for example from a previous `gnss solve` or IMU run.

## First output

```bash
python3 apps/gnss.py visibility --obs rover.obs --nav base.nav --csv rover_vis.csv
python3 apps/gnss.py fisheye-nlos --visibility rover_vis.csv --images frames.csv \
    --camera fishcam.xml --patch-radius 3 --out fisheye_nlos.csv
python3 apps/gnss.py solve --rover rover.obs --base base.obs --nav base.nav \
    --preset low-cost --nlos-weights fisheye_nlos.csv --nlos-weight-mode exclude \
    --out rtk_fisheye.pos
```

For segmentation output where white is sky add `--sky-is-bright`; for raw
colour frames add `--opensky open_sky.png` (pixel colour difference above
`--diff-threshold`, then a morphological opening of `--morph-radius`).
`--patch-radius` makes `los_prob` the sky fraction of a small disk around the
satellite pixel instead of a single 0/1 pixel, which softens satellites on a
roof edge; use it with `--nlos-weight-mode continuous` or `two-tier`.

## Exit criteria

- The summary line reports `with image:` close to the epoch count; otherwise
  widen `--max-image-dt` or fix the image time stamps (GPS TOW, not UTC).
- `gnss solve` prints `Loaded NLOS weights: ... (N distinct epochs)`.
- Compare the OFF and ON `.pos` against a reference trajectory before keeping
  the option. A camera that is mis-calibrated or mis-oriented excludes good
  satellites: check a few frames by eye first (a satellite you know is in open
  sky must come out `los_prob = 1`).

## Boundary

Not yet validated on real camera data: the tool is covered by synthetic-mask
CLI tests and a synthetic end-to-end run through `gnss solve`, but its effect
on accuracy has not been measured. No public dataset with a sky-pointing
fisheye camera, raw GNSS, a base station and a reference trajectory was
downloadable when this page was written (2026-12): SensNav (185° fisheye,
ZED-F9P, base RINEX, CGI-830 reference; CC BY-NC 4.0) had its downloads
suspended for anonymisation; UrbanLoco Hong Kong has a fisheye camera but
raw GNSS only inside ROS bags and no base station; the Calgary sky-pointing
camera dataset (Gakne & O'Keefe 2018) uses a 90° non-fisheye lens with
GPS L1 only. SensNav is the planned evaluation set.

The tool does not estimate heading, calibrate the camera or segment the sky.
Satellites outside the image circle and epochs without a frame get no row,
which the solver treats as line-of-sight. `exclude` keeps at least
`--nlos-min-sats` satellites per epoch.

## Evidence from a 3D-map sky mask (2026-12)

The same `--nlos-weights` path was tried with an ideal-camera stand-in: the
UrbanNav Hong Kong "Skymask" CSV (building elevation per azimuth on a 2 m grid,
from a 3D city model), turned into NLOS weights by
`scripts/urbannav_skymask_to_nlos_weights.py`. Satellites it labels NLOS have a
4-6 dB lower median C/N0, so the labels are plausible. Runs: Deep-Urban-1 and
Harsh-Urban-1 (already used by holdout contract v2; Medium-Urban-1 left
untouched), converted by `scripts/convert_urbannav_hk_to_ppc_layout.py` with
outputs matching the recorded hashes, `gnss solve --preset low-cost
--no-arfilter --no-kinematic-post-filter --ratio 2.4
--max-subset-ar-drop-steps 18`. The PPC 0.5 m score is not usable there (FIXED
epochs already sit 0.6 m horizontally / -3 m vertically from the truth), so the
table gives horizontal-error shares of all reference epochs and P50/P95:

| Run | Mask positions | Mode | H<1 m % | H<2 m % | P50 H m | P95 H m | Positioning % |
|---|---|---|---:|---:|---:|---:|---:|
| Deep | - | off | 34.0 | 50.4 | 1.08 | 7.71 | 71.6 |
| Deep | truth (oracle) | exclude | 30.8 | 50.1 | 1.27 | 7.71 | 73.5 |
| Deep | RTK solution | exclude | 31.3 | 49.1 | 1.20 | 7.70 | 71.6 |
| Deep | truth (oracle) | two-tier | 31.6 | 51.6 | 1.17 | 7.66 | 72.1 |
| Harsh | - | off | 17.2 | 31.4 | 2.07 | 34.10 | 64.1 |
| Harsh | truth (oracle) | exclude | 13.3 | 29.0 | 2.06 | 32.61 | 59.3 |
| Harsh | RTK solution | exclude | 12.9 | 28.1 | 2.51 | 34.34 | 62.7 |
| Harsh | truth (oracle) | two-tier | 15.6 | 31.6 | 1.93 | 34.61 | 61.7 |

Even with oracle positions, excluding or down-weighting the mask's NLOS
satellites does not improve this RTK in deep Hong Kong canyons: the remaining
geometry is too weak (Harsh positioning drops 4.8 pp). A camera mask sees
the same buildings (plus trees and vehicles the 3D model lacks), so do not
expect a gain from `gnss fisheye-nlos` in comparable canyons without changes
on the solver side (for example NLOS-aware code weighting only, keeping the
carrier).

## Next step

Tune the exclusion threshold and the guards in
[Urban canyon RTK options](urban_canyon_rtk_options.md), and see
`gnss solve --help-advanced` for the `--nlos-*` options.
