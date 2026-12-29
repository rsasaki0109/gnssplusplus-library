#!/usr/bin/env python3
"""Data of the film of `gnss fuse --output-outage-vertical`: prepare.py TOKYO_RUN1_DIR GNSS_FUSE OUT_DIR

Takes the rover epochs of 180 s out of the PPC-Dataset Tokyo run1, solves the drive with and without the option and
writes OUT_DIR/film.json: distance, height and speed from the reference, and the height error of both results.
"""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "analysis"))
import check_outage_vertical as check

BEGIN, END = 189545.8, 189725.8  # time of week
FROM, TO, STEP = 189530.0, 189735.0, 0.1
PATHS = {"without": [], "with": [check.OPTION]}


def main() -> int:
    drive, binary, out = (Path(a).resolve() for a in sys.argv[1:4])
    work = out / "input"
    work.mkdir(parents=True, exist_ok=True)
    for name in ("base.obs", "base.nav", "imu.csv"):
        if not (work / name).exists():
            (work / name).symlink_to(drive / name)
    check.cut(drive / "rover.obs", work / "rover.obs", [(BEGIN, END)])
    jobs = [subprocess.Popen([str(binary), "--preset", "vehicle-attitude-outage", *option, "--data-dir", str(work),
                              "--lever-arm", "0.31,0,0.55", "--outage-output", "0.05", "--out", str(out / f"{name}.pos")],
                             stdout=subprocess.DEVNULL) for name, option in PATHS.items()]
    if any([job.wait() for job in jobs]):
        return 1
    truth = check.table(drive / "reference.csv")
    t = np.arange(FROM, TO, STEP)
    speed = np.interp(t, truth[:, 0], np.hypot(truth[:, 11], truth[:, 12]))
    place = np.column_stack([np.interp(t, truth[:, 0], truth[:, k]) for k in (5, 6, 7)])
    height = np.interp(t, truth[:, 0], truth[:, 4])
    step = np.sqrt(np.maximum((np.diff(place, axis=0) ** 2).sum(1) - np.diff(height) ** 2, 0.0))
    film = {"t0": FROM, "dt": STEP, "begin": BEGIN, "end": END, "s": np.concatenate([[0.0], np.cumsum(step)]),
            "h": height, "v": speed}
    for name in PATHS:
        with (out / f"{name}.pos").open(encoding="utf-8") as lines:
            fused = np.array([line.split()[1:5] for line in lines if not line.startswith("%")], float)
        at = np.column_stack([np.interp(fused[:, 0], truth[:, 0], truth[:, k]) for k in (5, 6, 7)])
        film[name] = np.interp(t, fused[:, 0], ((fused[:, 1:4] - at) * at).sum(1) / np.linalg.norm(at, axis=1))
    (out / "film.json").write_text(json.dumps({k: np.round(v, 3).tolist() for k, v in film.items()}), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
