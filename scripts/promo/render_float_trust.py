#!/usr/bin/env python3
"""Render a before / after video of the `gnss fuse` options against bad RTK positions in a city.

Before: `gnss fuse --navi776-tc` with the output-filter heading options.  After: the same with
--tc-velocity-check 2 --rtk-doppler-slip-mean --min-fix-satellites 4 --output-float-covariance
(docs/navi776_techniques.md).

    python3 scripts/promo/render_float_trust.py \\
        --first "Odaiba=<drive>/reference.csv:<prefix before>:<prefix after>" \\
        --second "Shinjuku=<drive>/reference.csv:<prefix before>:<prefix after>" \\
        --output float_trust.mp4

A prefix stands for <prefix>.pos, <prefix>.att.csv and <prefix>.rtk (--rtk-pos-out).  The times of the
scenes are those of the UrbanNav Tokyo drives (Trimble rover).  Maps are north up and centred on the
reference.  Needs Pillow, NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import math
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))

import render_lost_heading as base  # noqa: E402
from render_lost_heading import (FADE_S, FPS, H, TRUTH, W, centre, faded, metres, pts, right_text)  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402

# The car view of the other video, for two columns.
base.COLOURS = COLOURS = {"before": (255, 120, 90), "after": (70, 225, 190)}
base.LABELS = LABELS = {"before": "BEFORE", "after": "NOW"}
base.CW, base.VH = CW, VH = 960, 190
MH, SS, TOP, EDGE = 560, base.SS, base.TOP, base.EDGE
STRIP = (110, 896, 1890, 1036)
STRIP_MAX_M = 60.0
RTK = (150, 170, 205)


class Drive(base.Data):
    def __init__(self, spec: str) -> None:
        self.place, rest = spec.split("=", 1)
        reference, before, after = rest.split(":")
        super().__init__(SimpleNamespace(reference_csv=reference, before=before, after=after))
        self.rtk = {}
        for name, stem in (("before", before), ("after", after)):
            rows = np.array([[float(v) for v in line.split()[1:9]] for line in open(stem + ".rtk", encoding="utf-8")
                             if line[0] != "%"])
            self.rtk[name] = rows[:, 0] - self.t0, (rows[:, 1:4] - self.origin) @ self.to_enu.T, rows[:, 7]
        far = [0]  # the route, a point every 4 m
        for i, p in enumerate(self.truth[:, :2]):
            if np.hypot(*(p - self.truth[far[-1], :2])) > 4:
                far.append(i)
        self.route = self.truth[far, :2]

    def stats(self, name: str) -> dict:
        arm = self.arms[name]
        known = arm["sigma"] < base.KNOWN_SIGMA_DEG
        return dict(p95=np.percentile(arm["miss"], 95), over=100 * np.mean(arm["miss"] > 5), largest=arm["miss"].max(),
                    tilt=np.percentile(arm["tilt"][known], 95), heading=np.percentile(np.abs(arm["yaw"][known]), 95))


def draw_map(data: Drive, name: str, t: float, half: float, trail_s: float) -> Image.Image:
    img = Image.new("RGB", (CW * SS, MH * SS), (11, 15, 22))
    d = ImageDraw.Draw(img, "RGBA")
    here, scale = data.at(t)[:2], CW / 2 / half * SS
    mid = np.array([CW / 2, MH / 2]) * SS
    px = lambda p: mid + (np.asarray(p)[..., :2] - here) * [scale, -scale]  # noqa: E731
    step = 20 if half < 150 else 100
    for axis in (0, 1):
        for g in np.arange(math.floor((here[axis] - half) / step), (here[axis] + half) / step + 1) * step:
            v = px([g, g])[axis]
            d.line((v, 0, v, MH * SS) if axis == 0 else (0, v, CW * SS, v), fill=(70, 90, 125, 60), width=SS)
    near = np.abs(data.route - here).max(axis=1) < 3 * half
    for part in np.split(np.arange(len(near)), np.flatnonzero(np.diff(near.astype(int))) + 1):
        if near[part[0]] and len(part) > 1:
            d.line(pts(px(data.route[part])), fill=(36, 42, 54, 255), width=round(8 * scale), joint="curve")
    k = (data.t > t - trail_s) & (data.t <= t)
    d.line(pts(px(np.vstack([data.truth[k][:, :2], here]))), fill=TRUTH + (150,), width=3 * SS, joint="curve")
    rt, rtk, _ = data.rtk[name]
    for when, p in zip(rt[(rt > t - 12) & (rt <= t)], px(rtk[(rt > t - 12) & (rt <= t)])):
        r = 4 * SS
        d.ellipse((p[0] - r, p[1] - r, p[0] + r, p[1] + r), fill=RTK + (round(190 * (1 - (t - when) / 12) ** 1.5),))
    arm, col = data.arms[name], COLOURS[name]
    k = (arm["pt"] > t - trail_s) & (arm["pt"] <= t)
    now = data.estimate(name, t)[:2]
    d.line(pts(px(np.vstack([arm["enu"][k][:, :2], now]))), fill=col + (235,), width=4 * SS, joint="curve")
    p, q = mid, px(now)
    if np.hypot(*(q - p)) > 14 * SS:
        d.line(pts([p, q]), fill=col + (120,), width=SS)
    d.ellipse((p[0] - 9 * SS, p[1] - 9 * SS, p[0] + 9 * SS, p[1] + 9 * SS), outline=TRUTH + (255,), width=3 * SS)
    err, sigma, _ = data.heading(name, t)
    if sigma < base.KNOWN_SIGMA_DEG:
        a = math.radians(np.interp(t, data.t, np.degrees(np.unwrap(np.radians(data.attitude[:, 2])))) + err)
        f, s = np.array([math.sin(a), -math.cos(a)]), np.array([math.cos(a), math.sin(a)])
        d.polygon(pts([q + 20 * SS * f, q - 11 * SS * f + 11 * SS * s, q - 5 * SS * f, q - 11 * SS * f - 11 * SS * s]),
                  fill=col + (255,), outline=BG + (255,))
    else:
        d.ellipse((q[0] - 8 * SS, q[1] - 8 * SS, q[0] + 8 * SS, q[1] + 8 * SS), fill=col + (255,))
    img = img.resize((CW, MH), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    bar = 20 if half < 150 else 100
    d.line((24, MH - 20, 24 + bar * CW / 2 / half, MH - 20), fill=FG + (255,), width=3)
    d.text((24, MH - 50), f"{bar} m", font=font("regular", 22), fill=FG + (255,))
    return img


def strip(d, data: Drive, now: float, t0: float, t1: float) -> None:
    x0, y0, x1, y1 = STRIP
    d.rectangle(STRIP, fill=base.PANEL + (255,), outline=EDGE + (255,))
    Y = lambda v: y1 - np.minimum(v, STRIP_MAX_M) / STRIP_MAX_M * (y1 - y0)  # noqa: E731
    X = lambda t: x0 + (t - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    for v in (20, 40):
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, x0 - 10, Y(v) - 11, f"{v} m", font("regular", 18), MUTED + (255,))
    step = 300 if t1 - t0 > 600 else 20
    for t in np.arange(math.ceil(t0 / step) * step, t1 - 0.03 * (t1 - t0), step):
        centre(d, y1 + 6, f"{t / 60:.0f} min" if step == 300 else f"{t:.0f} s", font("regular", 18), MUTED + (255,), X(t))
    for name, col in COLOURS.items():
        arm = data.arms[name]
        k = (arm["pt"] >= t0) & (arm["pt"] <= now)
        if k.sum() > 1:
            line = pts(np.stack([X(arm["pt"][k]), Y(arm["miss"][k])], 1))
            d.polygon([(line[0][0], y1), *line, (line[-1][0], y1)], fill=col + (50,))
            d.line(line, fill=col + (255,), width=3)
    d.line((X(now), y0, X(now), y1), fill=FG + (140,), width=2)


def drive_frame(scene: dict, k: float) -> Image.Image:
    data, t0, t1 = _STATE[scene["drive"]], scene["t0"], scene["t1"]
    t, rate = t0 + k * (t1 - t0), (t1 - t0) / scene["length"]
    img = Image.new("RGB", (W, H), BG)
    for i, name in enumerate(LABELS):
        img.paste(draw_map(data, name, t, scene["half"], 25.0 if rate < 20 else 90.0), (i * CW, TOP))
        img.paste(base.draw_car(data, name, t), (i * CW, TOP + MH))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 64), scene["caption"], font=font("regular", 24), fill=MUTED + (255,))
    speed = data.speed[data.index(t)]
    right_text(d, W - 40, 22, f"{'standing still' if speed < 0.3 else f'{3.6 * speed:.0f} km/h'}   ×{rate:.0f} speed",
               font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, col = i * CW, COLOURS[name]
        d.line((x, TOP, x, TOP + MH + VH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 14, TOP + 12, x + 330, TOP + 146), 12, fill=(11, 15, 22, 215))
        d.text((x + 28, TOP + 16), LABELS[name], font=font("bold", 26), fill=col + (255,))
        d.text((x + 28, TOP + 50), metres(data.error(name, t)), font=font("bold", 54), fill=FG + (255,))
        d.text((x + 28, TOP + 114), "from the true position", font=font("regular", 19), fill=MUTED + (255,))
    d.line((0, TOP + MH, W, TOP + MH), fill=EDGE + (255,), width=2)
    x, y = 110, STRIP[1] - 27
    for text, col in (("3D position error", FG), ("ring and white line: truth", TRUTH), ("arrow: estimate", MUTED),
                      ("dots: RTK positions of the last 12 s", RTK)):
        d.text((x, y), text, font=font("bold" if col == FG else "regular", 19), fill=col + (255,))
        x += d.textlength(text, font=font("bold", 19)) + 50
    strip(d, data, t, t0, t1)
    return img


def intro_frame(scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 360, "The car is parked.", font("bold", 88), FG + (255,))
    centre(d, 490, "Why does its position walk 25 m away?", font("regular", 50), COLOURS["before"] + (255,))
    centre(d, 650, "Tokyo between high buildings  ·  UrbanNav dataset  ·  GNSS + IMU, no camera", font("regular", 28), MUTED + (255,))
    return img


def why_frame(scene: dict, k: float) -> Image.Image:
    """RTK positions of one stop at their true scale, and what the RTK said about them."""
    data, t0, t1 = _STATE["first"], scene["t0"], scene["t1"]
    now = k * scene["length"]
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 56, "FLOAT positions of the RTK while the car stands still", font("bold", 50), FG + (255,))
    rt, rtk, status = data.rtk["before"]
    keep = (rt >= t0) & (rt <= t1) & (status == 3)
    miss = rtk[keep] - np.array([np.interp(rt[keep], data.t, data.truth[:, i]) for i in range(3)]).T
    c, scale = np.array([560.0, 580.0]), 380 / 60
    for r in (20, 40, 60):
        d.ellipse((c[0] - r * scale, c[1] - r * scale, c[0] + r * scale, c[1] + r * scale), outline=EDGE + (255,), width=2)
        d.text((c[0] + 6, c[1] - r * scale + 4), f"{r} m", font=font("regular", 20), fill=MUTED + (255,))
    shown = miss[:int(len(miss) * min(1.0, now / 3.0))]
    for e, n, _ in shown:
        p = c + [e * scale, -n * scale]
        d.ellipse((p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4), fill=COLOURS["before"] + (150,))
    d.ellipse((c[0] - 9, c[1] - 9, c[0] + 9, c[1] + 9), outline=TRUTH + (255,), width=3)
    centre(d, 990, f"seen from above, without the height  ·  {data.place}, {t1 - t0:.0f} s", font("regular", 22), MUTED + (255,), c[0])
    steps = [("The RTK said", "0.1 m, for every one of them", COLOURS["before"]),
             ("They were off by", f"{np.median(np.linalg.norm(miss, axis=1)):.0f} m as a rule, up to "
              f"{np.linalg.norm(miss, axis=1).max():.0f} m (3D)", COLOURS["before"]),
             ("Now", "each position comes with its own error,", COLOURS["after"]),
             ("", "and a hundred alike at a stop count as one", COLOURS["after"])]
    for i, (label, text, col) in enumerate(steps):
        a = ease(min(1.0, max(0.0, (now - 1.0 - 1.3 * i) / 0.6)))
        y = (300, 430, 600, 646)[i]
        d.text((1080, y), label, font=font("regular", 30), fill=faded(MUTED, a))
        d.text((1080, y + 38), text, font=font("bold", 36), fill=faded(col, a))
    return img


def end_frame(scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 60, "Same files, same drives", font("bold", 60), FG + (255,))
    xs = (800, 1060, 1420, 1680)
    drives = [_STATE["first"], _STATE["second"]]
    for i, data in enumerate(drives):
        centre(d, 170, data.place, font("bold", 40), FG + (255,), (xs[2 * i] + xs[2 * i + 1]) / 2)
        for j, name in enumerate(LABELS):
            centre(d, 228, LABELS[name], font("bold", 26), COLOURS[name] + (255,), xs[2 * i + j])
    stats = [[data.stats(name) for name in LABELS] for data in drives]
    rows = [("Position, 95 % of the time below", "p95", metres), ("More than 5 m off", "over", lambda v: f"{v:.1f} %"),
            ("Largest position error", "largest", metres), ("Roll / pitch, 95 % below", "tilt", lambda v: f"{v:.1f}°"),
            ("Heading, 95 % below", "heading", lambda v: f"{v:.1f}°")]
    for i, (label, key, form) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.5 * i))), 280 + 104 * i
        d.line((90, y - 6, 1830, y - 6), fill=faded(EDGE, a), width=2)
        d.text((90, y + 26), label, font=font("bold", 32), fill=faded(FG, a))
        for x, cell, name in zip(xs, [c for pair in stats for c in pair], list(LABELS) * 2):
            centre(d, y + 20, form(cell[key]), font("bold", 44), faded(COLOURS[name], a), x)
    centre(d, 834, "--navi776-tc --tc-velocity-check 2 --rtk-doppler-slip-mean --min-fix-satellites 4 --output-float-covariance",
           font("bold", 26), FG + (255,))
    centre(d, 892, "Development drives, against the reference of the dataset. The options are off by default.", font("regular", 24), MUTED + (255,))
    centre(d, 928, "Shinjuku, 29 min: 55 m from a vertical velocity error. --output-doppler-sigma-from-imu, added later, leaves 6 m there.",
           font("regular", 24), MUTED + (255,))
    centre(d, 1000, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    return img


FRAMES = {"intro": intro_frame, "why": why_frame, "drive": drive_frame, "end": end_frame}
_STATE: dict = {}


def render(i: int) -> bytes:
    t, scenes = i / FPS, _STATE["scenes"]
    for scene in scenes:
        if t < scene["length"] - 1e-9 or scene is scenes[-1]:
            break
        t -= scene["length"]
    img = FRAMES[scene["kind"]](scene, min(1.0, t / scene["length"]))
    fade = min(1.0, (t + 1 / FPS) / FADE_S, max(0.0, (scene["length"] - t) / FADE_S))
    return (Image.blend(Image.new("RGB", (W, H), BG), img, fade) if fade < 1 else img).tobytes()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--first", required=True, metavar="PLACE=REFERENCE:BEFORE:AFTER")
    parser.add_argument("--second", required=True, metavar="PLACE=REFERENCE:BEFORE:AFTER")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    first, second = Drive(args.first), Drive(args.second)

    def drive(which: str, t0: float, t1: float, length: float, half: float, title: str, caption: str) -> dict:
        return dict(kind="drive", drive=which, t0=t0, t1=t1, length=length, half=half, title=title, caption=caption)

    scenes = [dict(kind="intro", length=4.0),
              drive("first", 372, 500, 16.0, 52, f"{first.place}: waiting at a stop", "The RTK positions wander; the car does not"),
              dict(kind="why", length=9.0, t0=395, t1=475),
              drive("first", 0, first.end, 14.0, 110, f"{first.place}: the whole drive", "One pass over the full recording"),
              drive("second", 1575, 1650, 12.0, 85, f"{second.place}: between towers", "The RTK positions jump by tens of metres"),
              drive("second", 0, second.end, 18.0, 110, f"{second.place}: the whole drive", "Better for most of it, but not everywhere"),
              dict(kind="end", length=10.0)]
    _STATE.update(first=first, second=second, scenes=scenes)
    if args.still:
        for t in args.still:
            Image.frombytes("RGB", (W, H), render(int(t * FPS))).save(
                args.output.with_name(f"{args.output.stem}_{t:g}.png"))
        return 0
    count = round(sum(s["length"] for s in scenes) * FPS)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(args.jobs) as pool:
        for frame in pool.imap(render, range(count), chunksize=4):
            encoder.stdin.write(frame)
    encoder.stdin.close()
    return encoder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
