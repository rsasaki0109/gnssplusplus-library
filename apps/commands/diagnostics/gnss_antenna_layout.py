#!/usr/bin/env python3
"""Where to put the GNSS antennas on a vehicle for its attitude: compares layouts before anything is built.

    gnss antenna-layout --size 0.5x0.4
    gnss antenna-layout --size 1.8x1.2 --motion level --max-antennas 6
    gnss antenna-layout --size 0.5x0.4 --layout "arms:0.3,0,0;-0.2,0.2,0;-0.2,-0.2,0"

Flies the same simulated flights with every layout, simulates what a receiver at each antenna measures, and solves the
attitude with gnss multi-antenna, with and without an IMU: under open sky, with the high satellites only, and with one
antenna broken. The result is a table and a page (--out). Everything is simulated: use it to compare layouts, not as a promise.
"""

from __future__ import annotations

import argparse
import contextlib
import html
import io
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

from support.gnss_runtime import application_root, load_python_module, resolve_gnss_command

ROOT_DIR = application_root(__file__)
ANALYSIS = ROOT_DIR / "scripts" / "analysis"
NAV = ROOT_DIR / "tests" / "fixtures" / "signal_sim" / "base.nav"
GALILEO_NAV = ROOT_DIR / "tests" / "fixtures" / "sky_forecast" / "brdc_2024205_thin.nav"  # of the same day
START_S = 5.0  # scored from here on: take-off is at 3 s
WRONG_DEG = 10.0
MASKS = {"open": 10, "few": 32}  # elevation mask (deg)
SATELLITES = {"gps": {"open": 10, "few": 5}, "gps+galileo": {"open": 18, "few": 10}}  # above it at the simulated place and time
CONDITIONS = ("open", "few", "lost")
MOTIONS = {"level": 0.3, "drone": 1.0, "aggressive": 2.0}  # how hard it flies; tilts to some 9, 30 and 55 deg
IMU_EPOCH_S, ALONE_EPOCH_S = 0.1, 0.5  # without an IMU the epochs are independent, and fewer do
Place = tuple[float, float, float]


def write_navigation(path: Path, systems: str) -> None:
    """The orbits of the simulation: GPS, and Galileo without the two satellites on stray orbits, which many receivers leave out."""
    text = NAV.read_text()
    if systems == "gps+galileo":
        taken = False
        for line in GALILEO_NAV.read_text().partition("END OF HEADER")[2].splitlines()[1:]:
            if line[:1] != " ":
                taken = line[0] == "E" and line[:3] not in ("E14", "E18")
            if taken:
                text += line + "\n"
    path.write_text(text)


def standard_layouts(length: float, width: float, most: int) -> dict[str, list[Place]]:
    """Layouts within length (x) by width (y), by name."""
    x, y = length / 2, width / 2

    def flat(*points: tuple[float, float]) -> list[Place]:
        return [(round(a, 4) + 0.0, round(b, 4) + 0.0, 0.0) for a, b in points]

    corners = ((x, y), (x, -y), (-x, -y), (-x, y))
    every = {
        "2 front-rear": flat((x, 0), (-x, 0)),
        "2 diagonal": flat((x, y), (-x, -y)),
        "3 triangle": flat((x, y), (x, -y), (-x, 0)),
        "3 corners": flat(*corners[:3]),
        "4 half size": flat(*((a / 2, b / 2) for a, b in corners)),
        "4 cross": flat((x, 0), (0, -y), (-x, 0), (0, y)),
        "4 corners": flat(*corners),
        "5 corners + middle": flat(*corners, (0, 0)),
        "6 corners + sides": flat(*corners, (0, y), (0, -y)),
    }
    return {name: places for name, places in every.items() if len(places) <= most}


def parse_layout(text: str) -> tuple[str, list[Place]]:
    name, colon, points = text.partition(":")
    try:
        places = [tuple(float(v) for v in point.split(",")) for point in points.split(";")]
    except ValueError:
        places = []
    if not name.strip() or not colon or not 2 <= len(places) <= 8 or any(len(p) != 3 or not all(map(math.isfinite, p)) for p in places):
        raise argparse.ArgumentTypeError("a layout is name:x,y,z;x,y,z;... with 2 to 8 antennas (m, x forward, y left, z up)")
    if min(math.dist(a, b) for i, a in enumerate(places) for b in places[:i]) < 0.02:
        raise argparse.ArgumentTypeError("two antennas of a layout are at the same place")
    return name.strip(), places  # type: ignore[return-value]


def parse_size(text: str) -> tuple[float, float]:
    try:
        length, width = (float(v) for v in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError("a size is length x width in metres, such as 0.5x0.4") from None
    if not (0.1 <= length <= 5.0 and 0.1 <= width <= 5.0):
        raise argparse.ArgumentTypeError("length and width can be 0.1 to 5 m")
    return length, width


def on_a_line(places: list[Place]) -> bool:
    """Then the turn about that line stays unknown without an IMU."""
    if len(places) < 3:
        return True
    p = np.asarray(places)
    return bool(np.linalg.svd(p - p.mean(0), compute_uv=False)[1] < 0.01)


class Study:
    def __init__(self, layouts: dict[str, list[Place]], motion: str, seconds: float, place_error_m: float, systems: str = "gps") -> None:
        self.layouts, self.motion, self.seconds, self.place_error_m = layouts, motion, seconds, place_error_m
        self.systems = systems
        self.places = list(dict.fromkeys(place for places in layouts.values() for place in places))
        self.flight = load_python_module("gnssplusplus_simulate_drone_flight", ANALYSIS / "simulate_drone_flight.py")
        self.compare = load_python_module("gnssplusplus_compare_drone_attitude", ANALYSIS / "compare_drone_attitude.py")
        self.gnss = resolve_gnss_command(ROOT_DIR)
        self.start_s = 0.0
        self.start_s = min(self.run(Path.cwd(), "multi-antenna", "--help") for _ in range(5))

    def make_flights(self, seeds: list[int], work: Path) -> None:
        """One after the other: the script takes its arguments from the process."""
        self.flight.SHAPES["quad"] = [list(place) for place in self.places]
        argv = sys.argv
        try:
            for seed in seeds:
                sys.argv = ["flight", "--out", str(work / str(seed)), "--seconds", str(self.seconds), "--seed", str(seed),
                            "--agility", str(MOTIONS[self.motion])]
                with contextlib.redirect_stdout(io.StringIO()):
                    self.flight.main()
                write_navigation(work / str(seed) / "sky.nav", self.systems)
        finally:
            sys.argv = argv

    def run(self, folder: Path, *command: Any) -> float:
        """Processor time (s)."""
        with tempfile.TemporaryFile("w+") as said:
            process = subprocess.Popen([*self.gnss, *map(str, command)], cwd=folder, stdout=subprocess.DEVNULL, stderr=said)
            _, status, usage = os.wait4(process.pid, 0)
            process.returncode = os.waitstatus_to_exitcode(status)
            if process.returncode:
                said.seek(0)
                raise RuntimeError(f"gnss {command[0]} failed: {said.read().strip()[-500:]}")
        return usage.ru_utime + usage.ru_stime

    def receive(self, folder: Path, seed: int, k: int) -> None:
        info = json.loads((folder / "flight.json").read_text())
        # Every antenna stands on its own spot of the vehicle, with its own reflection, the same in every layout.
        spot = random.Random(100 * seed + k)
        reflector = f"{spot.uniform(0.03, 0.10):.4f},{16 + spot.uniform(-2, 2):.1f}"
        for sky, mask in MASKS.items():
            for name, interval in (("imu", IMU_EPOCH_S), ("alone", ALONE_EPOCH_S)):
                self.run(folder, "signal-sim", "--nav", "sky.nav", "--motion", f"ant{k}.csv", "--gps-week", info["week"], "--tow", info["tow"],
                         "--duration", self.seconds, "--elevation-mask-deg", mask, "--antenna-edge-loss", 6, "--body-reflector", reflector,
                         "--seed", 100 * seed + k, "--obs-interval", interval, "--obs-out", f"{k}_{sky}_{name}.obs", "--quiet",
                         *(["--galileo"] if self.systems == "gps+galileo" else []))

    def solve(self, folder: Path, seed: int, layout: str, condition: str, imu: bool, lost: int | None) -> dict[str, Any]:
        """Angle errors (deg) at the epochs with an attitude."""
        places = self.layouts[layout]
        measured = random.Random(f"{seed} {layout}")  # the places as measured with a ruler
        tag = "_".join([str(list(self.layouts).index(layout)), condition, "imu" if imu else "alone", str(lost)])
        command: list[Any] = ["multi-antenna", "--nav", "sky.nav", "--out", f"{tag}.csv", "--quiet"]
        left = 0
        for n, place in enumerate(places):
            given = ",".join(f"{v + measured.gauss(0, self.place_error_m):.5f}" for v in place)
            if n != lost:
                left += 1
                command += ["--obs", f"{self.places.index(place)}_{'few' if condition == 'few' else 'open'}_{'imu' if imu else 'alone'}.obs", "--antenna", given]
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
        if imu:
            command += ["--imu", "imu.csv"]
            if left == 1:  # the heading was known before the others broke
                command += ["--initial-heading", truth["heading_deg"][0]]
        cpu = self.run(folder, *command)
        begin, end = truth["tow"][0] + START_S, truth["tow"][-1] - 0.5
        rows = np.atleast_1d(np.genfromtxt(folder / f"{tag}.csv", delimiter=",", names=True))
        rows = rows[(rows["tow"] >= begin) & (rows["tow"] < end)] if rows.size else rows
        interval = IMU_EPOCH_S if imu else ALONE_EPOCH_S
        angle = self.compare.difference(rows, truth)[0] if rows.size else np.zeros(0)
        return {"angle": angle, "epochs": int((end - begin) / interval), "cpu_ms": max(cpu - self.start_s, 0.0) * 1e3 * interval / self.seconds}


def percentile95(flights: list[np.ndarray]) -> float | None:
    every = np.concatenate(flights)
    return float(np.percentile(every, 95)) if len(every) else None


def summarize(flights: list[dict[str, Any]]) -> dict[str, Any]:
    angles = [f["angle"] for f in flights]
    every = np.concatenate(angles)
    result: dict[str, Any] = {"share": min(len(every) / sum(f["epochs"] for f in flights), 1.0), "p95_deg": percentile95(angles),
                              "wrong": int((every > WRONG_DEG).sum()), "epochs": len(every)}
    if len(every):
        # Draws whole flights: the epochs of one are not independent.
        rng = np.random.default_rng(0)
        draws = [percentile95([angles[i] for i in rng.integers(0, len(angles), len(angles))]) for _ in range(300)]
        low, high = np.percentile([d for d in draws if d is not None], [5, 95])
        result["interval_deg"] = [float(low), float(high)]
    return result


def worst(cases: list[dict[str, Any]]) -> dict[str, Any]:
    """The antenna that hurts most when it breaks."""
    return max(cases, key=lambda c: (c["share"] < 0.95, math.inf if c["p95_deg"] is None else c["p95_deg"]))


def compare_layouts(study: Study, seeds: list[int], jobs: int) -> list[dict[str, Any]]:
    with tempfile.TemporaryDirectory(prefix="antenna-layout-") as tmp, ThreadPoolExecutor(jobs) as pool:
        work = Path(tmp)
        study.make_flights(seeds, work)
        list(pool.map(lambda job: study.receive(work / str(job[0]), *job), [(s, k) for s in seeds for k in range(len(study.places))]))
        keys = []
        for name, places in study.layouts.items():
            for imu in (True, False):
                for condition in CONDITIONS:
                    for lost in range(len(places)) if condition == "lost" else (None,):
                        left = [p for n, p in enumerate(places) if n != lost]
                        if imu or not on_a_line(left):
                            keys.append((name, condition, imu, lost))
        tasks = [(key, seed) for key in keys for seed in seeds]
        solved = dict(zip(tasks, pool.map(lambda t: study.solve(work / str(t[1]), t[1], *t[0]), tasks)))
    rows = []
    for name, places in study.layouts.items():
        row: dict[str, Any] = {"name": name, "antennas_m": [list(p) for p in places], "imu": {}, "alone": {}}
        for imu in (True, False):
            part = row["imu" if imu else "alone"]
            for condition in CONDITIONS:
                mine = [key for key in keys if (key[0], key[1], key[2]) == (name, condition, imu)]
                wanted = len(places) if condition == "lost" else 1
                if len(mine) < wanted:  # losing one of them leaves the others on a line
                    part[condition] = {"share": 0.0, "p95_deg": None, "wrong": 0, "epochs": 0}
                    continue
                part[condition] = worst([summarize([solved[key, seed] for seed in seeds]) for key in mine])
            open_sky = [solved[key, seed]["cpu_ms"] for key in keys if key[:3] == (name, "open", imu) for seed in seeds]
            part["cpu_ms"] = round(float(np.median(open_sky)), 2) if open_sky else None
        rows.append(row)
    return rows


def meets(case: dict[str, Any], target: float) -> bool:
    return case["p95_deg"] is not None and case["p95_deg"] <= target and case["share"] >= 0.95


def choose(rows: list[dict[str, Any]], mode: str, target: float) -> dict[str, Any] | None:
    """The fewest antennas that meet the target in every condition; of these the smallest error of its worst condition."""
    fit = [row for row in rows if all(meets(row[mode][c], target) for c in CONDITIONS)]
    return min(fit, key=lambda r: (len(r["antennas_m"]), max(r[mode][c]["p95_deg"] for c in CONDITIONS)), default=None)


def nearest(rows: list[dict[str, Any]], mode: str) -> dict[str, Any] | None:
    """Where none meets the target: the smallest error of its worst condition, of those with an attitude most often."""
    able = [row for row in rows if all(row[mode][c]["p95_deg"] is not None for c in CONDITIONS)]
    return min(able, key=lambda r: max(r[mode][c]["p95_deg"] for c in CONDITIONS), default=None)


def cell(case: dict[str, Any]) -> str:
    if case["p95_deg"] is None:
        return "none"
    return f"{case['p95_deg']:.2f}" + (f" ({100 * case['share']:.0f} %)" if case["share"] < 0.95 else "") + (f" !{case['wrong']}" if case["wrong"] else "")


def table(rows: list[dict[str, Any]], systems: str = "gps") -> str:
    lines = []
    few = f"{SATELLITES[systems]['few']} satellites"
    for mode, title in (("imu", "With IMU"), ("alone", "Without IMU")):
        lines += [f"{title}: angle error, 95th percentile (deg)", f"  {'layout':22}{'open sky':>16}{few:>16}{'one broken':>16}{'ms/epoch':>10}"]
        for row in rows:
            part = row[mode]
            load = "–" if part["cpu_ms"] is None else f"{part['cpu_ms']:.1f}"
            lines.append(f"  {row['name'][:21]:22}" + "".join(f"{cell(part[c]):>16}" for c in CONDITIONS) + f"{load:>10}")
        lines.append("")
    return "\n".join(lines) + "none: no attitude. (n %): share of the epochs with one, where below 95 %. !n: epochs more than 10 deg off."


# --- the page -------------------------------------------------------------------------------------------------------

NAMES_JA = {"2 front-rear": "2本 前後", "2 diagonal": "2本 対角", "3 triangle": "3本 三角", "3 corners": "3本 角", "4 half size": "4本 半分の間隔",
            "4 cross": "4本 十字", "4 corners": "4本 四隅", "5 corners + middle": "5本 四隅と中央", "6 corners + sides": "6本 四隅と左右"}
COLORS = {"open": "s1", "few": "s2", "lost": "s3"}
LABELS = {"open": ("空が開けている", "Open sky"), "few": ("高い衛星だけ", "High satellites only"), "lost": ("1本が故障", "One broken")}


def two(ja: str, en: str) -> str:
    return f'<span lang="ja">{html.escape(ja)}</span><span lang="en">{html.escape(en)}</span>'


def named(name: str) -> str:
    return two(NAMES_JA.get(name, name), name)


def drawing(places: list[list[float]], half: float) -> str:
    """Seen from above, front up."""
    scale = 34 / half
    points = [(50 - p[1] * scale, 50 - p[0] * scale) for p in places]
    lines = "".join(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}"/>' for i, a in enumerate(points) for b in points[:i])
    dots = "".join(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5"/>' for x, y in points)
    return f'<svg class="top" viewBox="0 0 100 100" aria-hidden="true"><path d="M50 3l5 7h-10z"/>{lines}{dots}</svg>'


def bars(part: dict[str, Any], most: float, target: float) -> str:
    out = []
    for condition in CONDITIONS:
        case = part[condition]
        label = two(*LABELS[condition])
        if case["p95_deg"] is None:
            out.append(f'<div class="bar"><span class="what">{label}</span><span class="track"></span><span class="value none">✕ {two("姿勢なし", "no attitude")}</span></div>')
            continue
        low, high = (min(100 * v / most, 100) for v in case["interval_deg"])
        good = meets(case, target)
        note = [] if case["share"] >= 0.95 else [two(f"{100 * case['share']:.0f} %の時刻だけ", f"at {100 * case['share']:.0f} % of epochs")]
        if case["wrong"]:
            note.append(two(f"大外れ {case['wrong']}回", f"{case['wrong']} epochs far off"))
        out.append(f'<div class="bar"><span class="what">{label}</span><span class="track"><i class="{COLORS[condition]}" style="width:{min(100 * case["p95_deg"] / most, 100):.1f}%"></i>'
                   f'<b style="left:{low:.1f}%;width:{max(high - low, 0.3):.1f}%"></b><u style="left:{min(100 * target / most, 100):.1f}%"></u></span>'
                   f'<span class="value">{"✓" if good else "✕"} {case["p95_deg"]:.2f}°' + "".join(f"<small>{n}</small>" for n in note) + "</span></div>")
    return "".join(out)


STYLE = """
:root{color-scheme:light;--page:#f6f6f4;--card:#fff;--ink:#191919;--soft:#666;--line:#e3e3e0;--s1:#257de0;--s2:#f47230;--s3:#00b894}
@media (prefers-color-scheme:dark){:root{color-scheme:dark;--page:#111;--card:#191919;--ink:#efefef;--soft:#9c9c9c;--line:#333;--s1:#338ced;--s2:#e76624;--s3:#00a888}}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);font:16px/1.6 system-ui,"Hiragino Sans","Noto Sans JP",sans-serif}
main{max-width:1080px;margin:auto;padding:28px 16px 48px}h1{font-size:26px;line-height:1.3;margin:0 0 4px}h2{font-size:19px;margin:34px 0 4px}p{margin:4px 0}
.soft,small{color:var(--soft)}span[lang]{display:none}[data-lang=ja] span[lang=ja],[data-lang=en] span[lang=en]{display:inline}
.pick{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px;margin:18px 0}.pick>div,.row{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.pick>div{display:flex;gap:14px;align-items:center}.pick strong{display:block;font-size:21px}.top{width:84px;flex:none}.top line{stroke:var(--line);stroke-width:1.5}.top circle{fill:var(--ink)}.top path{fill:var(--soft)}
.row{display:grid;grid-template-columns:84px 150px 1fr;gap:14px;align-items:center;margin-top:8px}.row h3{margin:0;font-size:16px}
.bar{display:grid;grid-template-columns:130px 1fr 150px;gap:10px;align-items:center;font-size:14px}.track{position:relative;height:12px}
.track i{position:absolute;inset:1px auto 1px 0;border-radius:0 4px 4px 0}.track b{position:absolute;top:5px;height:2px;background:var(--ink);opacity:.75}.track u{position:absolute;top:-4px;bottom:-4px;width:0;border-left:1px dashed var(--soft)}
.s1{background:var(--s1)}.s2{background:var(--s2)}.s3{background:var(--s3)}.value{font-variant-numeric:tabular-nums}.value small{display:block;line-height:1.2}.none{color:var(--soft)}
.legend{display:flex;flex-wrap:wrap;gap:6px 18px;font-size:14px}.legend i{display:inline-block;width:14px;height:10px;border-radius:2px;margin-right:6px}
button{font:inherit;font-size:14px;color:inherit;background:none;border:1px solid var(--line);border-radius:6px;padding:2px 10px;cursor:pointer;float:right}li{margin:3px 0}
@media(max-width:720px){.row{grid-template-columns:64px 1fr}.row .bars{grid-column:1/-1}.top{width:64px}.bar{grid-template-columns:104px 1fr 104px;font-size:13px}}
"""


def page(result: dict[str, Any]) -> str:
    rows, target = result["layouts"], result["target_deg"]
    half = max(max(abs(v) for v in p[:2]) for row in rows for p in row["antennas_m"])
    picks, sections = [], []
    for mode, ja, en in (("imu", "IMUあり", "With an IMU"), ("alone", "アンテナだけ（IMUなし）", "Antennas only, no IMU")):
        row = next((r for r in rows if r["name"] == result["choice"][mode]), None)
        if row:
            picks.append(f'<div>{drawing(row["antennas_m"], half)}<p>{two(ja, en)}<strong>{named(row["name"])}</strong>'
                         f'{two(f"どの条件でも {target:g}° 以内（95 %）になる、いちばん少ない本数", f"the fewest antennas within {target:g}° (95 %) in every condition")}</p></div>')
        else:
            close = nearest(rows, mode)
            hint = ""
            if close:
                error = max(close[mode][c]["p95_deg"] for c in CONDITIONS)
                share = min(close[mode][c]["share"] for c in CONDITIONS)
                rare_ja, rare_en = (f"、姿勢が出るのは {100 * share:.0f} %の時刻", f", an attitude at {100 * share:.0f} % of the epochs") if share < 0.95 else ("", "")
                hint = f'<br>{two("いちばん近いのは", "Nearest:")} {named(close["name"])} {two(f"（悪い条件で {error:.1f}°{rare_ja}）", f"(in bad conditions {error:.1f}°{rare_en})")}'
            picks.append(f'<div>{drawing(close["antennas_m"], half) if close else ""}<p>{two(ja, en)}<strong>{two("該当なし", "None")}</strong>'
                         f'{two(f"すべての条件で {target:g}° 以内（95 %）になる置き方はありません。", f"No layout stays within {target:g}° (95 %) in every condition.")}{hint}</p></div>')
        known = sorted(r[mode][c]["p95_deg"] for r in rows for c in CONDITIONS if r[mode][c]["p95_deg"] is not None)
        most = max(min(known[-1], 3 * known[len(known) // 2]) * 1.1, 1.3 * target) if known else target
        sections.append(f"<h2>{two(ja, en)}</h2>")
        for r in rows:
            load = r[mode]["cpu_ms"]
            info = f"{two('計算', 'computing')} {load:.1f} ms" if load is not None else ""
            sections.append(f'<div class="row">{drawing(r["antennas_m"], half)}<div><h3>{named(r["name"])}</h3><small>{info}</small></div><div class="bars">{bars(r[mode], most, target)}</div></div>')
    legend = "".join(f'<span><i class="{COLORS[c]}"></i>{two(*LABELS[c])}</span>' for c in CONDITIONS)
    length, width = result["size_m"]
    many, few = (SATELLITES[result["systems"]][c] for c in ("open", "few"))
    used_ja, used_en = ("GPSだけ", "GPS only") if result["systems"] == "gps" else ("GPSとGalileo", "GPS and Galileo")
    notes = [
        ("棒は姿勢の誤差で、時刻の95 %がこれより小さいという値。短いほど良い。細い線は飛行を選び直したときの幅（90 %）で、この幅より小さな差に意味はありません。点線は目標で、IMUありとなしでは目盛りが違います。",
         "Bars: attitude error that 95 % of the epochs stay below; shorter is better. The thin line is its 90 % range when other flights are drawn: smaller differences mean nothing. Dashed: the target; the scale with an IMU is another one than without."),
        ("「1本が故障」は、壊れるといちばん困る1本が最初から使えない場合。残り1本のときは、正しい向きから始めています。",
         "“One broken”: the antenna that hurts most is missing from the start. With one antenna left the true heading is given at the start."),
        (f"すべて模擬: {result['flights']}回の飛行、各{result['seconds']:g}秒、{used_ja}（{many}機。「高い衛星だけ」は仰角 {MASKS['few']}° より上の{few}機）。アンテナごとに違う機体の反射、位置の測り間違い {result['place_error_mm']:g} mm（標準偏差）を入れています。",
         f"Everything is simulated: {result['flights']} flights of {result['seconds']:g} s, {used_en} ({many} satellites; “High satellites only”: the {few} above {MASKS['few']}°), a reflection off the vehicle that differs from antenna to antenna, places measured to {result['place_error_mm']:g} mm (standard deviation)."),
        ("入っていないもの: モーターや無線の雑音、周りの建物の反射、枠のたわみ、アンテナの個体差。実機の誤差はこれより大きいと考えてください。比べる目安に使うものです。",
         "Not included: noise of motors and radios, reflections off buildings, a frame that bends, differences between antennas. Expect larger errors on a real vehicle. Use this to compare."),
        ("計算の時間は、このページを作った機械で1回の姿勢にかかったCPU時間です。", "Computing: processor time per epoch on the machine that made this page."),
    ]
    return f"""<!doctype html>
<html data-lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>gnss antenna-layout</title><style>{STYLE}</style></head>
<body><main><button type="button" onclick="show(now==='ja'?'en':'ja')">日本語 / English</button>
<h1>{two("アンテナをどこに置くか", "Where to put the antennas")}</h1>
<p class="soft">{two(f"前後 {length:g} m × 左右 {width:g} m の機体。上から見た図で、三角が前。", f"A vehicle of {length:g} m (front to rear) by {width:g} m, seen from above; the triangle is the front.")}</p>
<div class="pick">{"".join(picks)}</div><div class="legend">{legend}</div>{"".join(sections)}
<h2>{two("読み方と限界", "Reading it, and its limits")}</h2><ul>{"".join(f"<li>{two(*n)}</li>" for n in notes)}</ul></main>
<script>let now;function show(l){{now=l;document.documentElement.dataset.lang=l;document.documentElement.lang=l}}show(navigator.language.startsWith('ja')?'ja':'en')</script></body></html>
"""


def main() -> int:
    parser = argparse.ArgumentParser(prog="gnss antenna-layout", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--size", type=parse_size, required=True, metavar="LxW", help="room for antennas, front to rear by side to side (m), 0.1 to 5")
    parser.add_argument("--motion", choices=list(MOTIONS), default="drone", help="how it moves: level tilts to some 9 deg, drone 30, aggressive 55")
    parser.add_argument("--systems", choices=list(SATELLITES), default="gps", help="satellites the receivers use (default: gps)")
    parser.add_argument("--max-antennas", type=int, choices=range(2, 7), default=4, help="of the layouts that are tried by themselves (default: 4)")
    parser.add_argument("--layout", type=parse_layout, action="append", default=[], metavar="NAME:X,Y,Z;...", help="compare this one too (m, x forward, y left, z up)")
    parser.add_argument("--target-deg", type=float, default=1.0, help="wanted angle error, 95th percentile (default: 1)")
    parser.add_argument("--place-error-mm", type=float, default=2.0, help="how well the places are measured, standard deviation (default: 2)")
    parser.add_argument("--flights", type=int, default=12, help="simulated flights (default: 12)")
    parser.add_argument("--seconds", type=float, default=40.0, help="of each flight (default: 40)")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path, default=Path("antenna_layout.html"), help="page with the comparison (default: antenna_layout.html)")
    parser.add_argument("--json", type=Path, help="the numbers")
    parser.add_argument("--open", action="store_true", help="open the page")
    args = parser.parse_args()
    if args.target_deg <= 0 or args.place_error_mm < 0 or args.flights < 2 or not 15.0 <= args.seconds <= 600.0 or args.jobs < 1:
        parser.error("--target-deg needs more than 0, --place-error-mm 0 or more, --flights 2 or more, --seconds 15 to 600, --jobs 1 or more")
    if not NAV.exists() or not ANALYSIS.exists():
        parser.error(f"this needs the source tree of libgnss++: {ANALYSIS} is missing")
    layouts = standard_layouts(*args.size, args.max_antennas)
    for name, places in args.layout:
        if name in layouts:
            parser.error(f"there is a layout {name!r} already")
        layouts[name] = places
    print(f"{len(layouts)} layouts, {args.flights} flights of {args.seconds:g} s ...", file=sys.stderr)
    rows = compare_layouts(Study(layouts, args.motion, args.seconds, args.place_error_mm * 1e-3, args.systems), list(range(1, args.flights + 1)), args.jobs)
    choice = {mode: (choose(rows, mode, args.target_deg) or {"name": None})["name"] for mode in ("imu", "alone")}
    result = {"size_m": list(args.size), "motion": args.motion, "systems": args.systems, "flights": args.flights, "seconds": args.seconds, "target_deg": args.target_deg,
              "place_error_mm": args.place_error_mm, "simulated": True, "choice": choice, "layouts": rows}
    print(table(rows, args.systems))
    for mode, title in (("imu", "with IMU"), ("alone", "without IMU")):
        print(f"Fewest antennas within {args.target_deg:g} deg in every condition, {title}: {choice[mode] or 'none of these'}")
    args.out.write_text(page(result), encoding="utf-8")
    print(f"Simulated flights only; the page says what is left out: {args.out}")
    if args.json:
        args.json.write_text(json.dumps(result, indent=1) + "\n")
    if args.open:
        webbrowser.open(args.out.resolve().as_uri())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
