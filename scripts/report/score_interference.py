#!/usr/bin/env python3
"""Score interference_check.py on recorded attacks (JammerTest 2024).

Data: https://zenodo.org/records/15911589 (GPL-3.0), 24 logs of a u-blox F9P on
the Norwegian test range. The receiver's own gain control (AGC, from MON-RF)
says when something strong was received; the check never sees it.

    score_interference.py <folder with Jamming/ Spoofing/ ...> [--out score.json]
"""

import argparse
import csv
import json
import math
from collections import Counter
from datetime import datetime, timezone
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import interference_check

# The thresholds were chosen on these logs and UrbanNav Odaiba; the others were held out.
TUNED_ON = {"1.10.6", "1.6.4", "2.6.1", "3.1.1,3.1.2", "3.2.7", "2.1.3,2.1.2,2.1.4", "2.2.3,2.3.3", "2.3.5,2.3.8"}
AGC_LOW, AGC_NORMAL = 0.8, 0.9


def seconds(text):
    return datetime.fromisoformat(text).replace(tzinfo=timezone.utc).timestamp()


def score(folder):
    def number(text):
        return float(text) if text else math.nan

    epochs, clock = {}, {}
    with open(folder / "rinex.csv") as handle:
        for r in csv.DictReader(handle):
            if r["time"] not in clock:
                clock[r["time"]] = seconds(r["time"])
            epochs.setdefault(clock[r["time"]], {})[r["satellite"]] = tuple(
                number(r[k]) for k in ("pseudorange_L1", "doppler_L1", "snr_L1", "snr_L2"))
    result = interference_check.check(epochs)
    episodes = result["episodes"]
    with open(folder / "mon_rf.csv") as handle:
        gain = [(seconds(r["real_time"]), float(r["agcCnt_01"]), float(r["agcCnt_02"]))
                for r in csv.DictReader(handle) if r["agcCnt_01"] and r["agcCnt_02"]]
    usual = np.percentile([g[1:] for g in gain], 90, axis=0)
    level = {int(t - result["start_tow"]): min(a / usual[0], b / usual[1]) for t, a, b in gain}
    logged = {int(t - result["start_tow"]) for t in epochs}

    def flagged(wanted):
        chosen = [s for s, v in level.items() if s in logged and wanted(v)]
        hits = sum(any(e["start_s"] <= s < e["end_s"] and e["suspicion"] != "weak_signals" for e in episodes)
                   for s in chosen)
        return hits, len(chosen)

    return {"attack": folder.parents[3].name, "rover": folder.parents[2].name, "id": folder.name,
            "held_out": folder.name not in TUNED_ON,
            "low_gain_s": flagged(lambda v: v < AGC_LOW), "normal_gain_s": flagged(lambda v: v >= AGC_NORMAL),
            "episodes": Counter(e["suspicion"] for e in episodes)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    folders = sorted(p.parent for p in a.folder.rglob("scenario.json"))
    if not folders:
        ap.error(f"no scenario.json below {a.folder}")
    with Pool(a.jobs) as pool:
        rows = pool.map(score, folders, chunksize=1)
    for r in rows:
        print(f"{r['attack']:17s} {r['rover']:10s} {r['id']:18s} {'held out' if r['held_out'] else 'tuned on':8s} "
              f"low gain {r['low_gain_s'][0]:4d}/{r['low_gain_s'][1]:4d} s  "
              f"normal {r['normal_gain_s'][0]:4d}/{r['normal_gain_s'][1]:4d} s  {dict(r['episodes'])}")
    for held_out in (False, True):
        for attack in sorted({r["attack"] for r in rows}):
            group = [r for r in rows if r["attack"] == attack and r["held_out"] == held_out]
            if group:
                low, normal = (np.sum([r[k] for r in group], axis=0) for k in ("low_gain_s", "normal_gain_s"))
                false = sum(r["episodes"]["false_signals"] > 0 for r in group)
                print(f"{'held out' if held_out else 'tuned on'}  {attack:17s} logs {len(group)}  low gain {low[0]}/{low[1]} s "
                      f"({100 * low[0] / low[1]:.0f} %)  normal gain {normal[0]}/{normal[1]} s "
                      f"({100 * normal[0] / normal[1]:.1f} %)  false signals suspected in {false}")
    if a.out:
        a.out.write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
