#!/usr/bin/env python3
"""Data of the film about checking an IMU: python3 make_data.py OUT_DIR

The drone of tests/fixtures/imu_check stands tied down while its rotors run up. Its four antennas receive simulated signals and
`gnss multi-antenna --imu` computes its attitude, once with moments.csv and once with means.csv, the recordings that web/imu.html
offers as examples. The vibration of the antennas, below 0.1 mm, is left out. Writes tied.json. Needs the built tools; some seconds.
"""
import json
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "apps" / "commands" / "diagnostics")]
import gnss_imu_check as check  # noqa: E402
import study_flexible_frame as flex  # noqa: E402

VEHICLE, SECONDS = 6, 48
NED = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])  # and back
FRD = np.diag([1, -1, -1])
study = flex.study


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    data = {"places": flex.PLACES, "runs": {}}
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(4) as pool:
        folder = Path(tmp)
        study.fly(folder, VEHICLE, flex.PLACES, SECONDS, 1.0, flex.TOW)
        for k in range(4):  # stays where it stood before the flight
            rows = np.loadtxt(folder / f"ant{k}.csv", delimiter=",")
            rows[:, 1:] = rows[0, 1:]
            np.savetxt(folder / f"ant{k}.csv", rows, fmt="%.4f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f")
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
        for name in truth.dtype.names:
            if name != "tow":
                truth[name] = truth[name][0]
        print("stands at", [round(float(truth[c][0]), 2) for c in ("roll_deg", "pitch_deg", "heading_deg")])
        list(pool.map(lambda k: study.receive(folder, VEHICLE, VEHICLE, k, SECONDS, flex.TOW, False, "gps"), range(4)))
        antennas = [x for k, p in enumerate(flex.PLACES) for x in ("--obs", f"{k}.obs", "--antenna", ",".join(map(str, p)))]
        for name in ("antennas", "moments", "means"):
            imu = []
            if name != "antennas":
                source = ROOT / "tests/fixtures/imu_check" / f"{name}.csv"
                time, force, rate = check.read_imu(source)
                rows = np.column_stack([time - time[0] + flex.TOW, np.full(len(time), 2324), force, rate])
                np.savetxt(folder / "tied.imu", rows, fmt="%.4f,%d" + ",%.3f" * 6, header=source.read_text().split("\n", 1)[0], comments="")
                imu = ["--imu", "tied.imu"]
                items = check.check(source, True, None)
                start, mean_force, fast = check.windows(time, force, 1 / 200)
                mean_rate = check.windows(time, rate, 1 / 200)[1]
                before, on, _ = check.find_motors(fast.max(1), start, None)
                data[name] = {"t": start.tolist(), "shake": np.round(fast.max(1), 3).tolist(),
                              "turn": np.round(np.abs(mean_rate - mean_rate[before].mean(0)).max(1), 3).tolist(),
                              "motors": [float(start[on.start]), float(start[on.stop])], "verdicts": [x["verdict"] for x in items], "values": items[-1]["values"]}
            study.run(folder, "multi-antenna", "--nav", "sky.nav", "--out", "solved.csv", "--quiet", *antennas, *imu)
            rows = np.genfromtxt(folder / "solved.csv", delimiter=",", names=True)
            off = study.compare.difference(rows, truth)[0]
            turns = NED @ study.compare.rotation(rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"]) @ FRD
            data["runs"][name] = {"t": np.round(rows["tow"] - flex.TOW, 3).tolist(), "R": np.round(turns, 5).reshape(-1, 9).tolist(), "off": np.round(off, 3).tolist()}
            late = rows["tow"] > flex.TOW + 4
            print(name, "epochs", len(off), "p95", round(float(np.percentile(off[late], 95)), 2), "max", round(float(off[late].max()), 2), "at", round(float(rows["tow"][late][off[late].argmax()] - flex.TOW), 1))
        stands = NED @ study.compare.rotation(*(truth[c][:1] for c in ("roll_deg", "pitch_deg", "heading_deg"))) @ FRD
        data["stands"] = np.round(stands, 5).reshape(9).tolist()
    (out / "tied.json").write_text(json.dumps(data, separators=(",", ":")))


if __name__ == "__main__":
    main()
