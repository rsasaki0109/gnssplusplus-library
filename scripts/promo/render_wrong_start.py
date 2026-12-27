#!/usr/bin/env python3
"""Render a video of a heading taken from a wrong Doppler velocity, without and with `gnss fuse --output-doppler-robust`.

    python3 scripts/promo/render_wrong_start.py --reference-csv <drive>/reference.csv --road-csv <drive>/reference.csv \\
        --before <prefix> --after <prefix> --outage 547401:547581 --output wrong_start.mp4

The scenes and figures are those of SmartPNT-MSF 20240720_data00 with the i300 IMU, tow 547148 to 547641, the rover
observations between --outage left out.  Both arms are `--preset vehicle-attitude-outage --output-gyro-noise-from-rest` of
commit fc02a1b; --after adds --output-doppler-robust, which that preset holds since 57e9fbd.  <prefix>.vel.csv holds
the Doppler velocities the output filter was given (tow, east, north), from a debug print; <prefix>.coast.csv, the drawing
and the requirements are those of render_standing_heading.py.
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

sys.path.insert(0, str(Path(__file__).resolve().parent))

import render_standing_heading as base  # noqa: E402
from render_standing_heading import BG, EDGE, FG, FPS, H, MUTED, TRUTH, W, centre, ease, faded, font, metres, pts, right_text, rte  # noqa: E402

base.LABELS = {"before": "PLAIN DOPPLER", "after": "ROBUST DOPPLER"}
base.CREDIT = ("Data: SmartPNT-MSF, 20 July 2024, i300 IMU. GNSS taken out for 180 s on purpose. Road drawn along the true track. "
               "Solved and drawn with libgnss++.")
LATCH = (-62.0, -36.0)  # from the begin of the outage: the scene in which the heading is found
# The 399 pseudo tunnels of docs/navi776_techniques.md, "A wrong Doppler velocity at the heading latch"
STUDY = (("399 test outages: heading above 10°", "8", "2"), ("399 test outages: position above 50 m", "10", "8"))
WORSE, BETTER = 18, 56


def strip(d, data, key: str, box: tuple, now: float) -> None:
    """Doppler speed and heading error while the heading is found, then heading and position error."""
    x0, y0, x1, y1 = box
    a = data.out[0]
    early = now < a + LATCH[1]
    if early:
        key = {"yaw": "speed", "miss": "yaw"}[key]
        t0, t1 = a + LATCH[0], a + LATCH[1]
        marks = [(a + v, f"{v} s") for v in (-60, -55, -50, -45, -40)]
    else:
        t0, t1 = a + LATCH[0], 59.0
        marks = [(a, "GNSS off"), (-120, "60 s"), (-60, "120 s"), (0, "GNSS back")]
    top, ticks, unit, title = {"speed": (60, (0, 20, 40, 60), " km/h", "Doppler speed, one dot per second"),
                               "yaw": (180, (0, 45, 90, 135, 180), "°", "heading error"),
                               "miss": (2500, (0, 1000, 2000), " m", "3D position error")}[key]
    X = lambda t: x0 + (np.asarray(t) - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    Y = lambda v: y1 - np.clip(v, 0, top) / top * (y1 - y0)  # noqa: E731
    d.rectangle(box, fill=rte.base.PANEL + (255,), outline=EDGE + (255,))
    if not early:
        d.rectangle((X(a), y0, X(0), y1), fill=(86, 36, 48, 130))
        d.text((X(a) + 8, y0 + 5), "no GNSS for 180 s", font=font("bold", 18), fill=(255, 170, 175, 255))
    for v in ticks:
        d.line((x0, Y(v), x1, Y(v)), fill=(48, 58, 78, 255), width=1)
        right_text(d, x0 - 8, Y(v) - 11, f"{v}{unit}", font("regular", 18), MUTED + (255,))
    for t, text in marks:
        centre(d, y1 + 4, text, font("regular", 18), MUTED + (255,), float(X(t)))
    k = (data.t >= t0) & (data.t <= now)
    if key == "speed":
        curves = [(3.6 * data.speed, TRUTH)]
        right_text(d, x1, y0 - 26, "white: truth", font("regular", 18), MUTED + (255,))
    else:
        curves = [(np.abs(arm[key]), base.COLOURS[name]) for name, arm in data.arms.items()]
    for values, col in curves:
        if k.sum() > 1:
            d.line(pts(np.stack([X(data.t[k]), Y(values[k])], 1)), fill=col + (255,), width=4)
    for name, size in (("before", 9), ("after", 6)) if key == "speed" else ():
        for t, speed in data.arms[name]["doppler"]:
            if t0 <= t <= now:
                x, y = X(t), Y(3.6 * speed)
                d.ellipse((x - size, y - size, x + size, y + size), fill=base.COLOURS[name] + (255,))
    d.line((X(now), y0, X(now), y1), fill=FG + (160,), width=2)
    d.text((x0, y0 - 27), title, font=font("bold", 20), fill=FG + (255,))


base.strip = strip


def intro_frame(data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 330, "A few seconds of wrong velocity.", font("bold", 92), FG + (255,))
    centre(d, 460, "Four minutes later: 2.3 km off.", font("bold", 66), base.COLOURS["before"] + (255,))
    centre(d, 630, "A real drive, its GNSS taken out for 180 seconds  ·  GNSS + IMU, no camera, no wheel sensor", font("regular", 28), MUTED + (255,))
    centre(d, H - 46, base.CREDIT, font("regular", 19), MUTED + (255,))
    return img


def end_frame(data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 40, "Ask whether the satellites agree", font("bold", 56), FG + (255,))
    centre(d, 112, "same data, same filter, one option more", font("regular", 28), MUTED + (255,))
    xs, shown = (1230, 1600), k * scene["length"]
    for x, name, text in zip(xs, base.LABELS, ("PLAIN", "ROBUST")):
        centre(d, 172, text, font("bold", 30), base.COLOURS[name] + (255,), x)
    last = data.index(-0.2)
    one = [(f"{abs(a['yaw'][last]):.0f}°", metres(float(a["miss"][last]))) for a in data.arms.values()]
    rows = (("This drive, 180 s without GNSS: heading", one[0][0], one[1][0]), ("This drive, 180 s without GNSS: position", one[0][1], one[1][1]), *STUDY)
    for i, (label, *values) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, shown / 0.8 - 0.45 * i))), 218 + 92 * i
        d.line((190, y - 4, 1730, y - 4), fill=faded(EDGE, a), width=2)
        d.text((190, y + 22), label, font=font("bold", 33), fill=faded(FG, a))
        for x, name, value in zip(xs, base.LABELS, values):
            centre(d, y + 12, value, font("bold", 50), faded(base.COLOURS[name], a), x)
    centre(d, 690, "gnss fuse ... --output-doppler-robust     now part of  --preset vehicle-attitude-outage", font("bold", 29), base.COLOURS["after"] + (255,))
    for i, text in enumerate((
            "This drive was picked because it shows the effect well. All outages are simulated: observations left out of real drives.",
            "399 test outages: errors that 95 % of the 60 s after the outage stay below, both columns with the other options for outages.",
            f"In {WORSE} of the 399 the position got worse by a quarter or more, in {BETTER} better. Tuned on these data, not yet tested on new ones.")):
        centre(d, 770 + 38 * i, text, font("regular", 25), (190, 199, 214, 255))
    centre(d, 930, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    centre(d, H - 56, base.CREDIT, font("regular", 19), MUTED + (255,))
    return img


base.FRAMES.update(intro=intro_frame, end=end_frame)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for option in ("--reference-csv", "--road-csv", "--before", "--after", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--outage", type=rte.span, required=True, help="from:to, tow")
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = base.Drive(args)
    for name, arm in data.arms.items():
        v = np.genfromtxt(f"{getattr(args, name)}.vel.csv", delimiter=",")
        arm["doppler"] = np.column_stack([v[:, 0] - args.outage[1], np.hypot(v[:, 1], v[:, 2])])
    a = data.out[0]
    gap = np.max([np.linalg.norm((arm["at"] - data.truth)[:, :2], axis=1) for arm in data.arms.values()], axis=0)
    peak = np.maximum(35.0, 0.62 * np.maximum.accumulate(np.where(data.t < a, 0, gap)))
    data.half = np.convolve(np.pad(peak, 30, mode="edge"), np.full(61, 1 / 61), mode="valid")
    scenes = [dict(kind="intro", length=4.0),
              dict(kind="drive", t0=a + LATCH[0], t1=a + LATCH[1] - 0.05, length=17.0, title="Which way does the car point?",
                   captions=[(-1e9, "Until the car moves nobody knows: both filters hold the same arbitrary heading"),
                             (a - 53, "The car pulls away among weak signals. The plain Doppler velocity says 50 km/h at a true 14"),
                             (a - 50, "Left the heading is the direction of that velocity: 65° off. Right the bad signals are weighted down")]),
              dict(kind="drive", t0=a + LATCH[1], t1=a, length=8.0, title="Looks repaired",
                   captions=[(-1e9, "Better signals turn the left heading back, but part of the error went into the gyro bias")]),
              dict(kind="drive", t0=a, t1=-0.2, length=18.0, title="Into the outage",
                   captions=[(-1e9, "GNSS is gone. Only the IMU is left"),
                             (a + 30, "Left the wrong bias turns the car by almost one degree every second"),
                             (a + 100, "The position follows the heading, sideways and then backwards")]),
              dict(kind="drive", t0=0.0, t1=58.0, length=10.0, title="GNSS is back",
                   captions=[(-1e9, "The position is repaired at once. The left heading is not: the car drives backwards in the filter")]),
              dict(kind="end", length=11.0)]
    base._STATE.update(data=data, scenes=scenes)
    if args.still:
        for t in args.still:
            Image.frombytes("RGB", (W, H), base.render(int(t * FPS))).save(args.output.with_name(f"{args.output.stem}_{t:g}.png"))
        return 0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(args.jobs) as pool:
        for frame in pool.imap(base.render, range(round(sum(s["length"] for s in scenes) * FPS)), chunksize=4):
            encoder.stdin.write(frame)
    encoder.stdin.close()
    return encoder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
