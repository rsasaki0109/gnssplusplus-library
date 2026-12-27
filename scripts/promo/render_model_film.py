#!/usr/bin/env python3
r"""Render the attitude film as a scale model in daylight: a tunnel, a steered dish, a drone and a board with antennas.

    python3 scripts/promo/render_model_film.py --inputs inputs.json --three <folder>/node_modules/three --output film.mp4
    ... --size 1080x1920 --scenes tunnel dish drone    # for phones

    ... --size 960x540 --text 1.7 --scenes tunnel --no-end --no-notes
    ffmpeg -i X.mp4 -vf "fps=8,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];\
        [b][p]paletteuse=dither=none:diff_mode=rectangle" docs/attitude_tunnel.gif

inputs.json names the solved data, the same as for the scripts whose readers are used here:

    {"tunnel": {"reference_csv", "road_csv", "before", "after", "outage"},          render_tunnel_exit.py
     "dish": [options of render_antenna_pointing.py, one --scene],
     "drone": {"radio", "nav_obs"},                                                 render_drone_attitude.py
     "board": {"all", "four", "two_before", "two_now", "turns", "span"}}            render_real_antennas.py

model/scenes.js draws with three.js (`npm install three`, tried with 0.188) in headless Chromium by Playwright.
Needs Node.js, Pillow, NumPy and ffmpeg with libx264.  A minute of film takes about half an hour on four cores.
"""

from __future__ import annotations

import argparse
import json
from multiprocessing import Pool
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import render_antenna_pointing as rap  # noqa: E402
import render_attitude_opening as opening  # noqa: E402
import render_drone_attitude as rda  # noqa: E402
import render_real_antennas as rra  # noqa: E402
import render_tunnel_exit as rte  # noqa: E402
from render_attitude import rot_body_to_enu  # noqa: E402
from render_montage import font  # noqa: E402

FPS, DISSOLVE = 30, 10
PAPER, INK, GREY, TEAL = (230, 224, 211), (38, 40, 43), (112, 112, 110), (20, 104, 98)
LENGTH = {"tunnel": 16.0, "dish": 9.0, "drone": 9.0, "board": 9.0, "end": 6.0}
SHORT = {"tunnel": 16.0, "dish": 8.0, "drone": 6.0, "board": 7.0, "end": 5.0}
CREDIT = {
    "tunnel": ("PPC-Dataset (MIT, Taro Suzuki). GNSS taken out on purpose, the tunnel is only drawn.", "Cars are set on the road, distances are horizontal."),
    "dish": ("PPC-Dataset (MIT, Taro Suzuki). Real drive, shown at double speed. Antenna and beam are simulated.", "The road is drawn along the driven path."),
    "drone": ("Raw signals of four antennas simulated, then tracked and solved.", "Orange: weak or lost on some antennas. Dashed: lost."),
    "board": ("F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0), thinned out; IGS ephemerides.", "No true attitude was recorded. Stand and board are drawn."),
}


def rounded(values, digits: int = 5) -> list:
    return np.round(np.asarray(values, float), digits).tolist()


def tunnel_data(given: dict) -> dict:
    args = argparse.Namespace(**{k: Path(v) for k, v in given.items() if k != "outage"}, outage=rte.span(given["outage"]))
    drive, down = rte.Drive(args), np.array([0, 0, rte.ANTENNA_M])
    frames = []
    for t in np.arange(18.0, 58.0, 1 / FPS):
        now = drive.out[0] + t
        row = {"t": round(float(t), 4), "v": 3.6 * float(drive.speed[drive.index(now)]), "true": [rounded(drive.at(now) - down), rounded(rot_body_to_enu(*drive.true_pose(now)))]}
        for name in ("before", "after"):
            row[name] = [rounded(drive.estimate(name, now) - down), rounded(rot_body_to_enu(*drive.pose(name, now)))]
        frames.append(row)
    return {"frames": frames, "tunnel": rounded(drive.tunnel), "road": rounded(drive.road)}


def dish_data(given: list[str], length: float) -> dict:
    args = rap.build_parser().parse_args(given)
    data, scene = rap.Data(args), args.scenes[0]
    at = lambda t: np.array([np.interp(t, data.ref_t, data.ref_e), np.interp(t, data.ref_t, data.ref_n), 0.0])  # noqa: E731
    origin, path = at(scene["start"]), []
    for t in np.arange(scene["start"] - 200, scene["end"] + 200, 0.1):
        if not path or np.linalg.norm(at(t) - path[-1]) > 2.5:
            path.append(at(t))
    path = [p - origin for p in path if np.linalg.norm(p - origin) < 90]
    frames = []
    for i in range(round(length * FPS) + 1):
        t = scene["start"] + i / FPS * scene["speed"]
        rot = rot_body_to_enu(float(np.interp(t, data.ref_t, data.roll)), float(np.interp(t, data.ref_t, data.pitch)), float(np.degrees(np.interp(t, data.ref_t, data.head))))
        frames.append({"at": rounded(at(t) - origin), "rot": rounded(rot), "sat": rounded(data.interp(t, data.sat)), "v": 3.6 * float(data.interp(t, data.speed)),
                       **{law: [rounded(data.interp(t, data.beam[law])), float(data.interp(t, data.error[law]))] for law in ("attitude", "course")}})
    return {"path": rounded(path), "frames": frames}


def drone_data(given: dict, length: float) -> dict:
    flight = rda.Flight(Path(given["radio"]), opening.directions_of(Path(given["nav_obs"])), True)
    frames = []
    for i in range(round(length * FPS) + 1):
        t = 8.0 + i / FPS
        epoch = flight.obs[flight.epoch(t)]
        sats = []
        for name, direction in flight.sats.items():
            level = [table[name][1] for table in epoch if name in table]
            sats.append([name, rounded(direction), bool(level), len(level) < len(epoch)])
        miss = flight.miss("antennas", t)
        if miss is None:
            raise SystemExit(f"no attitude of the four antennas at {t:.1f} s")
        frames.append({"rot": rounded(flight.rot[flight.index(t)]), "tilt": float(flight.tilt[flight.index(t)]), "off": float(np.linalg.norm(miss)), "sats": sats})
    return {"places": rounded(flight.places), "frames": frames}


def board_data(given: dict, length: float) -> dict:
    args = argparse.Namespace(**{k: Path(given[k]) for k in ("all", "four", "two_before", "two_now")}, turns=[Path(p) for p in given["turns"]])
    data, (begin, end) = rra.Data(args), given["span"]
    count, frames = round(length * FPS), []
    for i in range(count + 1):
        pose, solved = data.pose(begin + (end - begin) * min(1.0, i / (0.85 * count)))
        frames.append({"rot": rounded(rra.to_enu(pose)), "heading": float(pose[2]), "solved": bool(solved)})
    return {"places": rounded(rra.PLACES), "centre": rounded(rra.CENTRE), "frames": frames}


def smooth(x: float, a: float, b: float) -> float:
    x = min(1.0, max(0.0, (x - a) / (b - a)))
    return x * x * (3 - 2 * x)


def finish(job: tuple[Path, str, float, bool]) -> None:
    """Put the marks and the small print on one drawn frame."""
    path, scene, scale, notes = job
    img, marks = Image.open(path).convert("RGB"), json.loads(path.with_suffix(".json").read_text())
    (w, h), k = img.size, 2
    tall = h > w
    q = (1.0 if tall else w / 1920) * scale
    upper, lower = ((300, 520), (1440, 1560)) if tall else ((70 * q, 210 * q), (h - 150 * q, h - 50 * q))
    mask = Image.new("L", (1, h))
    mask.putdata([int(255 * 0.86 * max(1 - smooth(y, *upper), smooth(y, *lower))) for y in range(h)])
    img = Image.composite(Image.new("RGB", (w, h), PAPER), img, mask.resize((w, h)))
    layer = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)

    def text(p, words, size, colour, alpha=1.0, anchor="ls", weight="regular") -> None:
        d.text((p[0] * k, p[1] * k), words, font=font(weight, round(size * k)), fill=tuple(colour) + (int(255 * alpha),), anchor=anchor)

    for m in marks:
        if "pts" in m:
            d.line([(x * k, y * k) for x, y in m["pts"]], fill=tuple(m["c"]) + (int(255 * min(1, m["a"])),), width=max(1, round(m["w"] * k)), joint="curve")
        else:
            text(m["p"], m["text"], m["size"], m["c"], min(1, m["a"]), m["anchor"], m["weight"])
    if tall:
        for i, line in enumerate(wrap(d, " ".join(CREDIT[scene]), font("regular", 23 * k), 940 * k)):
            text((70, 1500 + 32 * i), line, 23, GREY)
        text((w - 70, 300), "libgnss++", 30, INK, anchor="rs", weight="semibold")
    else:
        lines = wrap(d, " ".join(CREDIT[scene]), font("regular", round(18 * q * k)), (w - 260 * q) * k)
        for i, line in enumerate(lines if notes else []):
            text((64 * q, h - (46 + 24 * (len(lines) - 1 - i)) * q), line, 18 * q, GREY)
        text((w - 64 * q, h - 46 * q), "libgnss++", 22 * q, INK, anchor="rs", weight="semibold")
    img = Image.alpha_composite(img.convert("RGBA"), layer.resize((w, h), Image.LANCZOS)).convert("RGB")
    img.save(path.with_suffix(".jpg"), quality=95, subsampling=0)


def wrap(d, words: str, f, width: float) -> list[str]:
    lines = [""]
    for word in words.split():
        longer = (lines[-1] + " " + word).strip()
        if d.textlength(longer, font=f) > width and lines[-1]:
            lines.append(word)
        else:
            lines[-1] = longer
    return lines


def end_card(path: Path, size: tuple[int, int], scenes: list[str]) -> None:
    w, h = size
    tall = h > w
    img = Image.new("RGB", size, PAPER)
    d = ImageDraw.Draw(img)
    x, y = (70, 560) if tall else (240, 330)
    d.text((x, y), "libgnss++", font=font("semibold", 104 if tall else 96), fill=INK, anchor="ls")
    lines = ["Roll, pitch and heading", "from GNSS and an IMU, or from several antennas"] if tall else ["Roll, pitch and heading from GNSS and an IMU, or from several antennas"]
    for i, line in enumerate(lines):
        d.text((x, y + 80 + 50 * i), line, font=font("regular", 36), fill=INK, anchor="ls")
    d.text((x, y + 80 + 50 * len(lines) + 20), "github.com/rsasaki0109/gnssplusplus-library", font=font("semibold", 36), fill=TEAL, anchor="ls")
    notes = "The drives were picked because they show the effect well. The outage settings are experimental, not yet tested on new data, and worse on some drives."
    if "drone" in scenes:
        notes += " No attitude from several antennas was tried in a real flight."
    notes += " Data: PPC-Dataset (MIT, Taro Suzuki)" + ("; F. Kapralov and A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0), thinned out" if "board" in scenes else "") + ". Solved and drawn with libgnss++."
    for i, line in enumerate(wrap(d, notes, font("regular", 26), 940 if tall else 1300)):
        d.text((x, y + (420 if tall else 330) + 40 * i), line, font=font("regular", 26), fill=GREY, anchor="ls")
    img.save(path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--three", type=Path, required=True, help="the installed three package")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenes", nargs="+", choices=list(LENGTH)[:-1], default=list(LENGTH)[:-1])
    parser.add_argument("--size", default="1920x1080")
    parser.add_argument("--text", type=float, default=1.0, help="size of the words, larger for a small picture")
    parser.add_argument("--samples", type=int, default=12, help="pictures averaged for one frame")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--no-notes", action="store_true", help="without the small print: say it beside the picture")
    parser.add_argument("--no-end", action="store_true", help="without the end card, for one scene in a page")
    parser.add_argument("--still", type=float, action="append", help="only these seconds of every scene, as JPEG")
    args = parser.parse_args()
    for tool in ("node", "ffmpeg"):
        if shutil.which(tool) is None:
            raise SystemExit(f"{tool} not found")
    size = tuple(int(v) for v in args.size.split("x"))
    length = SHORT if size[1] > size[0] else LENGTH
    given = json.loads(args.inputs.read_text())
    work = args.output.with_suffix(".frames")
    (work / "data").mkdir(parents=True, exist_ok=True)
    makers = {"tunnel": lambda: tunnel_data(given["tunnel"]), "dish": lambda: dish_data(given["dish"], length["dish"]),
              "drone": lambda: drone_data(given["drone"], length["drone"]), "board": lambda: board_data(given["board"], length["board"])}
    clips = []
    for scene in args.scenes:
        (work / "data" / f"{scene}.json").write_text(json.dumps(makers[scene]()))
        folder, count = work / scene, round(length[scene] * FPS)
        shots = [(round(s * FPS), round(s * FPS) + 1, 1) for s in args.still] if args.still else [(j, count, args.jobs) for j in range(args.jobs)]
        for i in range(0, len(shots), args.jobs):
            running = [subprocess.Popen(["node", str(HERE / "model/shoot.cjs"), str(args.three.resolve()), str((work / "data").resolve()), str(folder.resolve()), scene,
                                         args.size, str(args.samples), *map(str, shot), str(args.text)]) for shot in shots[i:i + args.jobs]]
            if any([p.wait() for p in running]):
                raise SystemExit(f"drawing {scene} failed")
        with Pool(args.jobs) as pool:
            pool.map(finish, [(p, scene, args.text, not args.no_notes) for p in sorted(folder.glob("*.png"))])
        for p in folder.glob("*.png"):  # large, and the finished frame is beside it
            p.unlink()
        clips.append((["-framerate", str(FPS), "-pattern_type", "glob", "-i", str(folder / "*.jpg")], length[scene]))
    end_card(work / "end.png", size, args.scenes)
    if args.still:
        print(work)
        return 0
    if not args.no_end:
        clips.append((["-loop", "1", "-framerate", str(FPS), "-t", str(length["end"]), "-i", str(work / "end.png")], length["end"]))
    graph, last, at, d = [f"[{i}:v]format=yuv444p,setsar=1,settb=1/{FPS}[c{i}]" for i in range(len(clips))], "c0", clips[0][1], DISSOLVE / FPS
    for i in range(1, len(clips)):
        graph.append(f"[{last}][c{i}]xfade=duration={d:.4f}:offset={at - d:.4f}[x{i}]")
        last, at = f"x{i}", at + clips[i][1] - d
    code = subprocess.run(["ffmpeg", "-v", "error", "-y", *[v for c, _ in clips for v in c], "-filter_complex", ";".join(graph) + f";[{last}]format=yuv420p[out]", "-map", "[out]",
                           "-c:v", "libx264", "-crf", "17", "-preset", "medium", "-movflags", "+faststart", str(args.output)], check=False, env=os.environ).returncode
    if code == 0:
        shutil.rmtree(work)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
