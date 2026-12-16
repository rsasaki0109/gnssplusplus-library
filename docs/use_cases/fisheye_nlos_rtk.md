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

## Next step

Tune the exclusion threshold and the guards in
[Urban canyon RTK options](urban_canyon_rtk_options.md), and see
`gnss solve --help-advanced` for the `--nlos-*` options.
