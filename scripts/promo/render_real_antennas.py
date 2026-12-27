#!/usr/bin/env python3
"""Render a video of `gnss multi-antenna` on a real recording: five antennas on a turntable, no IMU.

    python3 scripts/promo/render_real_antennas.py --all five.csv --turns turn0.csv turn1.csv ... --four four.csv \\
        --two-before old.csv --two-now new.csv --output real_antennas.mp4

The recording is the supplement of Kapralov and Kozlov (docs/multi_antenna_attitude.md).  --all, --four and --two-*
are outputs of `gnss multi-antenna` at 1 Hz with all antennas, A1 A2 A3 A4 and A1 A2 A5; --two-before is that of the
version before 1f5c20c.  --turns are those of all antennas at 10 Hz around the turns.  Needs Pillow, NumPy and ffmpeg
with libx264.
"""

from __future__ import annotations

import argparse
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "analysis")]

from compare_drone_attitude import rotation  # noqa: E402
from render_drone_attitude import EDGE, FLU, NED2ENU, PANEL, SS, View, ring  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, W, centre, faded, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402

PLACES = np.array([[0, 0, 0], [0.8754, 0, 0.004], [0.8777, -0.315, 0.0023], [0.0007, -0.315, 0.0063], [0.2892, -0.157, 0.0985]])
CENTRE = np.array([0.44, -0.157, -0.02])
ANTENNA = ((70, 225, 190), (255, 200, 80), (105, 165, 255), (255, 130, 170), (205, 145, 255))
GOOD, BAD = (70, 225, 190), (255, 100, 90)
A5_ON = 329172
FIRST, LAST = 328870, 337560
TURNS = [(331594, 331626), (332796, 332832), (334470, 334498), (335538, 335564), (336522, 336560)]  # after the first
CREDIT = ("Data: F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0), thinned out; IGS ephemerides. "
          "Solved and drawn with libgnss++. Stand and board are drawn, only the antenna places are given.")


def load(path: Path) -> np.ndarray:
    a = np.genfromtxt(path, delimiter=",", skip_header=1)[:, :4]
    a[:, 3] = 333 + (a[:, 3] - 333 + 60) % 360 - 60  # the turns go from 333 to 603
    return a


def to_enu(rpy) -> np.ndarray:
    return NED2ENU @ rotation(*(np.array([v]) for v in rpy))[0] @ FLU


class Data:
    def __init__(self, args) -> None:
        self.all, self.four = load(args.all), load(args.four)
        self.before, self.now = load(args.two_before), load(args.two_now)
        self.fast = np.concatenate([load(p) for p in args.turns])
        self.fast = self.fast[np.argsort(self.fast[:, 0])]

    def pose(self, t: float) -> tuple[np.ndarray, bool]:
        """Median of 1 s around the turns, of 40 s at rest; False when drawn between two answers."""
        rows = self.fast[np.abs(self.fast[:, 0] - t) <= 0.5]
        if len(rows):
            return np.median(rows[:, 1:], axis=0), True
        i = int(np.searchsorted(self.fast[:, 0], t))
        if 0 < i < len(self.fast) and self.fast[i, 0] - self.fast[i - 1, 0] < 30:
            a, b = self.fast[i - 1], self.fast[i]
            return a[1:] + (t - a[0]) / (b[0] - a[0]) * (b[1:] - a[1:]), False
        rows = self.all[np.abs(self.all[:, 0] - t) <= 20]
        return np.median(rows[:, 1:], axis=0), True


def latest(a: np.ndarray, t: float, age: float = 1.5):
    i = np.searchsorted(a[:, 0], t + 1e-6) - 1
    return a[i, 1:] if i >= 0 and t - a[i, 0] <= age else None


def draw_ground(d, view: View, drop: float, radius: float) -> None:
    e, n, u = np.eye(3)
    d.polygon(pts(view(ring(-drop * u, e, n, radius, 121))[0]), fill=(24, 34, 50, 255), outline=(70, 86, 112, 255))
    for deg in range(0, 360, 10):
        v = np.array([np.sin(np.radians(deg)), np.cos(np.radians(deg)), 0])
        d.line(pts(view(np.stack([radius * v, (radius - (0.09 if deg % 90 == 0 else 0.04)) * v]) - drop * u)[0]), fill=(110, 128, 158, 255), width=2 * SS)
    for name, v in (("N", n), ("E", e), ("S", -n), ("W", -e)):
        p = view((radius + 0.09) * v - drop * u)[0]
        d.text((p[0], p[1]), name, font=font("bold", 24 * SS), fill=(FG if name == "N" else MUTED) + (255,), anchor="mm")


def draw_board(d, view: View, rot, pivot, lit=(0, 1, 2, 3, 4), ghost=None, labels=True, size=1.0) -> None:
    """The board with its antennas, turned about `pivot` (body frame)."""
    world = lambda p: (np.asarray(p, float) - pivot) @ rot.T  # noqa: E731
    x0, x1, y0, y1, z0, z1 = -0.05, 0.93, -0.365, 0.05, -0.055, -0.025
    corner = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    top, bottom = (world(np.c_[corner, np.full(4, z)]) for z in (z1, z0))
    if ghost is not None:
        d.line(pts(view(np.concatenate([top, top[:1]]))[0]), fill=ghost, width=round(2 * SS * size))
        return
    faces = [(np.stack([bottom[i], bottom[(i + 1) % 4], top[(i + 1) % 4], top[i]]), (116, 84, 54)) for i in range(4)]
    faces += [(top, (176, 134, 90)), (bottom, (84, 60, 40))]
    for face, col in sorted(faces, key=lambda f: view(f[0])[1].mean()):
        d.polygon(pts(view(face)[0]), fill=col + (255,), outline=(70, 50, 34, 255))
    up = rot[:, 2]
    if view(up)[1] > 0:
        a, b, c = world([[0.70, -0.157, z1], [0.62, -0.12, z1], [0.62, -0.194, z1]])
        d.polygon(pts(view(np.stack([a, b, c]))[0]), fill=(96, 66, 40, 255))
    hubs = world(PLACES)
    for i in np.argsort(view(hubs)[1]):
        on, h = i in lit, hubs[i]
        col = ANTENNA[i] if on else (86, 92, 104)
        foot = world([PLACES[i][0], PLACES[i][1], z1])
        d.line(pts(view(np.stack([foot, h]))[0]), fill=(196, 204, 218, 255), width=round(6 * SS * size))
        for z in np.linspace(-0.012, 0.022, 36)[:: 1 if view(up)[1] > 0 else -1]:
            r = 0.052 * np.sqrt(max(0.05, 1 - (max(z, 0) / 0.026) ** 2))
            shade = 0.6 + 0.4 * (z + 0.012) / 0.034
            d.polygon(pts(view(ring(h + z * up, rot[:, 0], rot[:, 1], r))[0]), fill=tuple(int(shade * v) for v in col) + (255,))
        if labels:
            p = view(h + 0.085 * up)[0]
            d.text((p[0], p[1]), f"A{i + 1}", font=font("bold", round(21 * SS * size)), fill=col + (255,), anchor="mm")


def head(d, title: str, caption: str, note: str) -> None:
    d.text((40, 16), title, font=font("bold", 38), fill=FG + (255,))
    d.text((40, 62), caption, font=font("regular", 26), fill=(205, 214, 226, 255))
    right_text(d, W - 40, 24, note, font("bold", 28), FG + (255,))
    centre(d, H - 30, CREDIT, font("regular", 18), MUTED + (255,))


def intro_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    now = k * scene["length"]
    centre(d, 330, "Which way does this board point?", font("bold", 80), FG + (255,))
    centre(d, 460, "Five GNSS antennas. No compass, no gyro, no camera.", font("regular", 44), faded(GOOD, ease((now - 0.7) / 0.6)))
    centre(d, 600, "A real recording: Moscow, 2 August 2023, on the ground", font("regular", 30), faded(MUTED, ease((now - 1.3) / 0.6)))
    return img


def turn_frame(data: Data, scene: dict, k: float) -> Image.Image:
    t = float(np.interp(k, scene["k"], scene["t"]))
    img = Image.new("RGB", (W, H), BG)
    big = Image.new("RGB", (1240 * SS, 670 * SS), (9, 13, 21))
    d = ImageDraw.Draw(big, "RGBA")
    view = View(196, 30, 620 * SS, 262 * SS, 590 * SS)
    pose, solved = data.pose(t)
    rot = to_enu(pose)
    draw_ground(d, view, 0.30, 0.66)
    d.line(pts(view(np.array([[0, 0, -0.30], [0, 0, -0.04]]))[0]), fill=(88, 98, 118, 255), width=22 * SS)
    draw_board(d, view, rot, CENTRE)
    img.paste(big.resize((1240, 670), Image.LANCZOS), (0, 104))
    d = ImageDraw.Draw(img, "RGBA")
    caption = [c for a, c in scene["captions"] if t >= a][-1]
    speed = (np.interp(k + 1e-3, scene["k"], scene["t"]) - np.interp(k - 1e-3, scene["k"], scene["t"])) / (2e-3 * scene["length"])
    head(d, scene["title"], caption, f"×{max(1, round(speed, 0 if speed < 100 else -2)):.0f}" if 2e-3 < k < 1 - 2e-3 else "")
    d.rectangle((1240, 104, W, 774), fill=PANEL + (255,))
    d.text((1290, 140), "HEADING", font=font("bold", 28), fill=GOOD + (255,))
    d.text((1290, 172), f"{pose[2] % 360:.1f}°", font=font("bold", 118), fill=(FG if solved else MUTED) + (255,))
    if not solved:
        d.text((1480, 142), "no answer, drawn between", font=font("bold", 24), fill=(255, 200, 80, 255))
    d.text((1290, 330), "TILT", font=font("bold", 28), fill=GOOD + (255,))
    d.text((1290, 368), f"roll {pose[0]:+.1f}°   pitch {pose[1]:+.1f}°", font=font("bold", 44), fill=FG + (255,))
    for i, text in enumerate(("Only the radio waves of GPS and Galileo:", "their phase at five antennas, one frequency.",
                              "Every moment is solved on its own,", "nothing is carried over from the one before.")):
        d.text((1290, 470 + 36 * i + (12 if i > 1 else 0)), text, font=font("regular", 26), fill=(205, 214, 226, 255))
    d.text((1290, 650), "Shown: median of 1 s in the turns,", font=font("regular", 22), fill=MUTED + (255,))
    d.text((1290, 680), "of 40 s at rest. No true attitude was recorded.", font=font("regular", 22), fill=MUTED + (255,))
    x0, y0, x1, y1 = 130, 812, 1880, 1000
    lo, hi = 318, 618
    a, b = scene["span"]
    X = lambda v: x0 + (np.asarray(v) - a) / (b - a) * (x1 - x0)  # noqa: E731
    Y = lambda v: y1 - (np.asarray(v) - lo) / (hi - lo) * (y1 - y0)  # noqa: E731
    d.rectangle((x0, y0, x1, y1), fill=PANEL + (255,), outline=EDGE + (255,))
    for v in (333, 423, 513, 603):
        d.line((x0, Y(v), x1, Y(v)), fill=(46, 56, 76, 255))
        right_text(d, x0 - 12, Y(v) - 13, f"{v % 360}°", font("bold", 20), MUTED + (255,))
    rows = data.fast if b - a < 1000 else data.all
    rows = rows[(rows[:, 0] >= a) & (rows[:, 0] <= t)]
    for x, y in pts(np.stack([X(rows[:, 0]), Y(rows[:, 3])], 1)):
        d.ellipse((x - 2, y - 2, x + 2, y + 2), fill=GOOD + (255,))
    d.line((X(t), y0, X(t), y1), fill=FG + (200,), width=2)
    unit = 30 if b - a < 1000 else 1200
    for v in np.arange(np.ceil(a / unit) * unit, b, unit):
        label = f"{int(v % 86400 // 3600):02d}:{int(v % 3600 // 60):02d}" + (f":{int(v % 60):02d}" if unit < 60 else "")
        centre(d, y1 + 6, label, font("regular", 18), MUTED + (255,), X(v))
    d.text((x0 + 10, y0 + 6), "Heading, every solution (GPS time)", font=font("bold", 20), fill=FG + (255,))
    return img


def two_frame(data: Data, scene: dict, k: float) -> Image.Image:
    t = scene["t0"] + k * (scene["t1"] - scene["t0"])
    on = t >= A5_ON
    img = Image.new("RGB", (W, H), BG)
    pivot = np.array([0.44, 0, 0])
    four = latest(data.four, t, 5)
    for i, (label, col, rows, lit) in enumerate((("FOUR ANTENNAS", GOOD, data.four, (0, 1, 2, 3)),
                                                 ("TWO, BEFORE THE FIX", BAD, data.before, (0, 1, 4) if on else (0, 1)),
                                                 ("TWO, AFTER THE FIX", GOOD, data.now, (0, 1, 4) if on else (0, 1)))):
        if i and on:
            label = "THREE" + label[3:]
        cell = Image.new("RGB", (630 * SS, 620 * SS), (9, 13, 21))
        d = ImageDraw.Draw(cell, "RGBA")
        view = View(232, 30, 315 * SS, 300 * SS, 500 * SS)
        draw_ground(d, view, 0.40, 0.46)
        pose = latest(rows, t, 5 if i == 0 else 2.5)
        if pose is not None:
            draw_board(d, view, to_enu(pose), pivot, lit, size=0.9)
        elif i == 2:
            for roll in np.arange(-60, 61, 12):
                draw_board(d, view, to_enu([roll, four[1], four[2]]), pivot, ghost=(150, 170, 200, 150), size=0.9)
            ends = (PLACES[:2] - pivot) @ to_enu([0, four[1], four[2]]).T
            d.line(pts(view(ends)[0]), fill=GOOD + (255,), width=5 * SS)
            for j in range(2):
                p = view(ends[j])[0]
                d.ellipse((p[0] - 15 * SS, p[1] - 15 * SS, p[0] + 15 * SS, p[1] + 15 * SS), fill=ANTENNA[j] + (255,))
        x = 5 + 640 * i
        img.paste(cell.resize((630, 620), Image.LANCZOS), (x, 104))
        d = ImageDraw.Draw(img, "RGBA")
        d.text((x + 24, 116), label, font=font("bold", 28), fill=col + (255,))
        d.rectangle((x, 724, x + 630, 880), fill=PANEL + (255,))
        if pose is not None:
            wrong = abs(pose[0] - four[0]) > 10
            d.text((x + 24, 738), "ROLL", font=font("bold", 24), fill=MUTED + (255,))
            d.text((x + 24, 764), f"{round(pose[0]):+d}°".replace("+0", "0"), font=font("bold", 84), fill=(BAD if wrong else FG) + (255,))
            d.text((x + 250, 792), "made up" if wrong else "", font=font("bold", 40), fill=BAD + (255,))
        else:
            d.text((x + 24, 738), "ROLL", font=font("bold", 24), fill=MUTED + (255,))
            d.text((x + 24, 772), "cannot tell", font=font("bold", 64), fill=GOOD + (255,))
    d = ImageDraw.Draw(img, "RGBA")
    caption = ("A5 is switched on. A third antenna off the line settles the roll" if on else
               "A1 and A2 alone: the board can roll about the line between them, and no phase changes")
    head(d, "What if only two antennas work?", caption, f"×{(scene['t1'] - scene['t0']) / scene['length']:.0f}")
    centre(d, 906, "Real data found this fault: every roll fits, but the program picked one and called it solved. Now it refuses.",
           font("bold", 29), FG + (255,))
    centre(d, 954, "Each answer is of one epoch, one per second. Grey antennas: no data used.", font("regular", 23), MUTED + (255,))
    return img


def end_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    now = k * scene["length"]
    centre(d, 110, "Five antennas over 2 h 9 min at rest", font("bold", 52), FG + (255,))
    for i, (big, small) in enumerate((("98 %", "of the seconds had an answer"), ("0", "answers jumped by more than 10°"),
                                      ("89.7–90.2°", "came out for each quarter turn"))):
        a, x = ease((now - 0.3 - 0.4 * i) / 0.6), 340 + 620 * i
        centre(d, 260, big, font("bold", 92), faded(GOOD, a), x)
        centre(d, 385, small, font("regular", 28), faded(FG, a), x)
    a = ease((now - 1.8) / 0.6)
    for i, text in enumerate(("No true attitude was recorded: this shows that the answers agree, not how accurate they are.",
                              "Two groups of three antennas differ by about 2° in roll (median), up to 4° for a whole standstill.",
                              "Solving pair by pair, the usual way, does as well with five antennas. Not in flight, no IMU.")):
        centre(d, 520 + 52 * i, text, font("regular", 30), faded((205, 214, 226), a))
    centre(d, 780, "gnss multi-antenna", font("bold", 56), FG + (255,))
    centre(d, 856, "github.com/rsasaki0109/gnssplusplus-library", font("regular", 32), GOOD + (255,))
    centre(d, H - 50, CREDIT, font("regular", 19), MUTED + (255,))
    return img


FRAMES = {"intro": intro_frame, "turn": turn_frame, "two": two_frame, "end": end_frame}
_STATE: dict = {}


def render(i: int) -> bytes:
    t, scenes = i / FPS, _STATE["scenes"]
    for scene in scenes:
        if t < scene["length"] - 1e-9 or scene is scenes[-1]:
            break
        t -= scene["length"]
    img = FRAMES[scene["kind"]](_STATE["data"], scene, min(1.0, t / scene["length"]))
    fade = min(1.0, (t + 1 / FPS) / FADE_S, max(0.0, (scene["length"] - t) / FADE_S))
    return (Image.blend(Image.new("RGB", (W, H), BG), img, fade) if fade < 1 else img).tobytes()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for option in ("--all", "--four", "--two-before", "--two-now", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--turns", type=Path, nargs="+", required=True)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    # The rest of the recording: standstills in 0.7 s each, turns slowly.
    t, s = [330590.0], [0.0]
    for a, b in TURNS:
        for until, seconds in ((a - 4, 0.7), (b + 4, 1.9)):
            t.append(until)
            s.append(s[-1] + seconds)
    t.append(LAST)
    s.append(s[-1] + 0.9)
    scenes = [dict(kind="intro", length=4.0),
              dict(kind="turn", length=12.0, t=[330430, 330594], k=[0, 1], span=(330425, 330600), title="The board turns",
                   captions=[(0, "A wooden board on a turntable, five antennas on it"), (330446, "A quarter turn to the right ..."),
                             (330470, "... and straight back"), (330488, "At rest again, where it was"),
                             (330551, "Then the quarter turn once more, and this time it stays")]),
              dict(kind="turn", length=s[-1], t=t, k=list(np.array(s) / s[-1]), span=(FIRST, LAST), title="Two hours in a few seconds",
                   captions=[(0, "Three quarter turns to the right ..."), (333600, "... and three back to where it began")]),
              dict(kind="two", length=13.0, t0=329144.0, t1=329190.0),
              dict(kind="end", length=9.0)]
    _STATE.update(data=Data(args), scenes=scenes)
    if args.still:
        for v in args.still:
            Image.frombytes("RGB", (W, H), render(int(v * FPS))).save(args.output.with_name(f"{args.output.stem}_{v:g}.png"))
        return 0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(args.jobs) as pool:
        for frame in pool.imap(render, range(round(sum(s["length"] for s in scenes) * FPS)), chunksize=4):
            encoder.stdin.write(frame)
    encoder.stdin.close()
    return encoder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
