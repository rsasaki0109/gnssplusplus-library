#!/usr/bin/env python3
"""Data of the film about the field test: python3 make_data.py OUT_DIR (needs the built tools).

One simulated session of `scripts/analysis/simulate_field_test.py`, judged by `gnss antenna-field-test` as a real one would be.  It is
session 9 of `scripts/analysis/study_antenna_field_test.py`, whose errors are nearest to the median of the twelve there.
"""

import json
import random
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "scripts" / "analysis"), str(ROOT / "scripts" / "promo" / "antenna_layout"),
                str(ROOT / "apps" / "commands"), str(ROOT / "apps" / "commands" / "diagnostics")]
import compare_drone_attitude as compare  # noqa: E402
import gnss_antenna_field_test as field  # noqa: E402
from make_data import turn  # noqa: E402

SEED = 9


def sky(folder: Path) -> dict:
    """Unit vectors to the satellites (east, north, up) in the middle of the session."""
    subprocess.run([sys.executable, str(ROOT / "apps/gnss.py"), "visibility", "--obs", str(folder / "ant1.obs"), "--nav", str(folder / "sky.nav"),
                    "--csv", str(folder / "sky.csv"), "--quiet"], check=True)
    rows = np.atleast_1d(np.genfromtxt(folder / "sky.csv", delimiter=",", names=True, dtype=None, encoding="utf-8"))
    out = {}
    for name in np.unique(rows["satellite"]):
        a, e = (np.radians(np.median(rows[rows["satellite"] == name][k])) for k in ("azimuth_deg", "elevation_deg"))
        out[str(name)] = np.round([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)], 4).tolist()
    return out


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        subprocess.run([sys.executable, str(ROOT / "scripts/analysis/simulate_field_test.py"), "--out", tmp, "--seed", str(SEED)], check=True)
        ruler = random.Random(SEED)  # the places are measured to 2 mm
        command = [sys.executable, str(ROOT / "apps/gnss.py"), "antenna-field-test", "--nav", str(folder / "sky.nav"), "--out", str(folder / "r")]
        for k, p in enumerate(json.loads((folder / "session.json").read_text())["places"], 1):
            command += ["--obs", str(folder / f"ant{k}.obs"), "--antenna", ",".join(f"{v + ruler.gauss(0, 2e-3):.5f}" for v in p)]
        subprocess.run(command, check=True)
        report = json.loads((folder / "r" / "report.json").read_text())
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)[::2]
        zero = float(truth["tow"][0])
        data = {"t": np.round(truth["tow"] - zero, 3).tolist(), "R": np.round(turn(truth), 5).reshape(-1, 9).tolist(), "places": report["antennas"],
                "poses": [[round(a - zero, 1), round(b - zero, 1)] for a, b in report["poses"]], "quarters": report["quarters"], "found": []}
        for name in ("without", "with"):
            rows = np.genfromtxt(folder / "r" / f"attitude_{name}_map.csv", delimiter=",", names=True)
            tow, turns = rows["tow"], compare.rotation(rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"])
            if name == "without":  # all along, for the numbers on the screen
                data["computed"] = {"t": np.round(tow - zero, 2).tolist(), "deg": np.round(np.column_stack([rows["roll_deg"], rows["pitch_deg"], rows["heading_deg"]]), 1).tolist()}
            judge = field.Judge(report["poses"], tow, turns)
            laid = field.Laid(judge, list(range(len(judge.poses))), tow, turns, np.ones(len(tow), bool))
            ground = field.mean_rotation(np.array([m @ field.quarter_turn(k).T for m, k in zip(laid.means, laid.quarters)]))
            headings = [float(np.degrees(np.arctan2(m[1, 0], m[0, 0]))) for m in laid.means]
            off = []  # at every pose, each second: how far it is off one slope and quarter turns, as a turn about forward, left, up (deg)
            for t, k in zip(laid.turns, laid.quarters):
                e = np.einsum("ji,njk->nik", ground @ field.quarter_turn(k), t)
                off.append(np.round(np.degrees(np.stack([e[:, 2, 1] - e[:, 1, 2], e[:, 2, 0] - e[:, 0, 2], e[:, 0, 1] - e[:, 1, 0]], 1) / 2)[::5], 3).tolist())
            data["found"].append({"p95": report["map"][f"p95_{name}"], "turned": [round((h - headings[0]) % 360, 1) for h in headings], "off": off})
        shown = ("Signal strength", "Satellites used", "Attitude while at rest", "Attitude error", "Antenna map")  # the film has room for these
        data["checks"] = [check for check in report["checks"] if check["name"] in shown]
        data["sats"] = sky(folder)
    (out / "field.json").write_text(json.dumps(data, separators=(",", ":")))
    print([(f["p95"], f["turned"]) for f in data["found"]], data["poses"], len(data["sats"]), *report["checks"], sep="\n")


if __name__ == "__main__":
    main()
