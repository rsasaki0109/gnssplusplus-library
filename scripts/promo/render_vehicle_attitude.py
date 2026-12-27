#!/usr/bin/env python3
"""Render a comparison of `gnss fuse --preset vehicle-attitude` with the first 12 of its 17 options.

    python3 scripts/promo/render_vehicle_attitude.py --reference-csv <drive>/reference.csv \\
        --before <drive>.base --after <drive>.options --output vehicle_attitude.mp4

The two arms are those of docs/output_options_holdout_v2.md; --before and --after are prefixes of <prefix>.pos
and <prefix>.att.csv.  The scenes and captions are those of the UrbanV2X drive hkstp_l_01, whose data are
CC BY-NC-SA 4.0: a video made of them carries that licence, and the frames say so.  Headings are those
of the vehicle, corrected for the mounting angles as in the scorer of the holdout, and the end card has its figures.
Between the 1 Hz epochs the drawing is interpolated.  Needs Pillow, NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import math
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))

import render_lost_heading as base  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, TRUTH, W, centre, faded, metres, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402
import score_output_options_holdout as score  # noqa: E402

base.COLOURS = COLOURS = {"before": (255, 120, 90), "after": (70, 225, 190)}
base.LABELS = LABELS = {"before": "12 OPTIONS", "after": "--preset vehicle-attitude"}
base.CW, base.MH, base.VH = CW, MH, VH = 960, 540, 210
base.MIN_HALF_M = 70.0
TOP, EDGE = base.TOP, base.EDGE
STRIPS = ((130, 890, 930, 1010), (1070, 890, 1870, 1010))
CREDIT = ("Data: UrbanV2X (hkstp_l_01), CC BY-NC-SA 4.0, changed: solved and drawn with libgnss++.  "
          "Base station: Hong Kong SatRef.  This video: CC BY-NC-SA 4.0")


class Drive(base.Data):
    def __init__(self, args) -> None:
        super().__init__(args)
        reference = score.attitude_eval.read_reference(args.reference_csv)
        own = score.trust.reference_mounting_deg(reference)
        self.stats = {}
        for name in LABELS:
            stem, arm = getattr(args, name), self.arms[name]
            mounting = np.array(score.trust.read_mounting(Path(f"{stem}.att.csv")))
            slip = own - np.interp(arm["at"] + self.t0, mounting[:, 0], mounting[:, 1])
            arm["yaw"] = base.wrap(arm["yaw"] + slip)
            arm["turned"] = np.degrees(np.unwrap(np.radians(arm["yaw"])))
            size = sorted(math.hypot(*e) for e in score.position_errors(stem, args.reference_csv))
            self.stats[name] = dict(score.attitude_scores(stem, reference), p50=score.trust.percentile(size, 0.5),
                                    p95=score.trust.percentile(size, 0.95))

    def heading(self, name: str, t: float) -> tuple[float, float, np.ndarray]:
        arm = self.arms[name]
        _, sigma, att = super().heading(name, t)
        return float(base.wrap(np.interp(t, arm["at"], arm["turned"]))), sigma, att


def strip(d, data: Drive, box: tuple, key: str, now: float, t0: float, t1: float) -> None:
    x0, y0, x1, y1 = box
    d.rectangle(box, fill=base.PANEL + (255,), outline=EDGE + (255,))
    if key == "miss":
        ticks = ((1, "1 m"), (30, "30 m"), (1000, "1 km"))
        Y = lambda v: y1 - np.log10(np.clip(v, 0.3, 4000) / 0.3) / math.log10(4000 / 0.3) * (y1 - y0)  # noqa: E731
    else:
        ticks = ((-180, "-180°"), (0, "0°"), (180, "180°"))
        Y = lambda v: (y0 + y1) / 2 - np.asarray(v) / 195 * (y1 - y0) / 2  # noqa: E731
    X = lambda t: x0 + (t - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    for v, label in ticks:
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, x0 - 10, Y(v) - 11, label, font("regular", 18), MUTED + (255,))
    step = 120 if t1 - t0 > 300 else 20
    for t in np.arange(math.ceil(t0 / step) * step, t1 - 0.03 * (t1 - t0), step):
        centre(d, y1 + 5, f"{t / 60:.0f} min" if step == 120 else f"{t:.0f} s", font("regular", 18), MUTED + (255,), X(t))
    for name, col in COLOURS.items():
        arm = data.arms[name]
        times = arm["pt" if key == "miss" else "at"]
        k = (times >= t0) & (times <= now)
        if key == "yaw":
            k &= arm["sigma"] < base.KNOWN_SIGMA_DEG
        xs, ys = X(times[k]), Y(arm[key][k])
        cuts = np.flatnonzero(np.abs(np.diff(arm[key][k])) > 180) + 1 if key == "yaw" else []
        for part in np.split(np.arange(len(xs)), cuts):
            if len(part) > 1:
                d.line(pts(np.stack([xs[part], ys[part]], 1)), fill=col + (255,), width=3)
    d.line((X(now), y0, X(now), y1), fill=FG + (140,), width=2)


def drive_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    frame = min(int(k * len(scene["times"])), len(scene["times"]) - 1)
    t, rate = float(scene["times"][frame]), (scene["t1"] - scene["t0"]) / scene["length"]
    img = Image.new("RGB", (W, H), BG)
    for i, name in enumerate(LABELS):
        img.paste(base.draw_map(data, name, t, float(scene["zoom"][name][frame]), 40.0 if rate < 10 else 120.0), (i * CW, TOP))
        img.paste(base.draw_car(data, name, t), (i * CW, TOP + MH))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    caption = [text for since, text in scene["captions"] if t >= since][-1]
    d.text((40, 64), caption, font=font("regular", 26), fill=MUTED + (255,))
    speed = data.speed[data.index(t)]
    right_text(d, W - 40, 22, f"{'standing still' if speed < 0.3 else f'{3.6 * speed:.0f} km/h'}   ×{rate:.0f} speed",
               font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, col = i * CW, COLOURS[name]
        d.line((x, TOP, x, TOP + MH + VH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 14, TOP + 12, x + 400, TOP + 146), 12, fill=(11, 15, 22, 215))
        d.text((x + 28, TOP + 16), LABELS[name], font=font("bold", 26), fill=col + (255,))
        d.text((x + 28, TOP + 50), metres(data.error(name, t)), font=font("bold", 54), fill=FG + (255,))
        d.text((x + 28, TOP + 114), "from the true position", font=font("regular", 19), fill=MUTED + (255,))
        right_text(d, x + CW - 20, TOP + MH - 34, "ring, white line: truth   dot, colour: estimate   own scale each", font("regular", 18),
                   MUTED + (255,))
    d.line((0, TOP + MH, W, TOP + MH), fill=EDGE + (255,), width=2)
    for box, key, text in zip(STRIPS, ("miss", "yaw"), ("3D position error, log scale", "Heading error")):
        d.text((box[0], box[1] - 25), text, font=font("bold", 19), fill=FG + (255,))
        strip(d, data, box, key, t, scene["t0"], scene["t1"])
    d.text((40, H - 30), CREDIT, font=font("regular", 17), fill=MUTED + (255,))
    return img


def intro_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 350, "The car waits for 50 seconds.", font("bold", 84), FG + (255,))
    centre(d, 480, "The estimate starts to spin, and does not stop.", font("regular", 48), COLOURS["before"] + (255,))
    centre(d, 630, "Hong Kong Science Park  ·  ten minutes  ·  GNSS + IMU, no camera", font("regular", 28), MUTED + (255,))
    centre(d, H - 46, CREDIT, font("regular", 19), MUTED + (255,))
    return img


def end_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 60, "Same files, five more options", font("bold", 60), FG + (255,))
    xs = (1100, 1560)
    for x, name in zip(xs, LABELS):
        centre(d, 175, LABELS[name], font("bold", 30), COLOURS[name] + (255,), x)
    degrees = lambda v: f"{v:.1f}°"  # noqa: E731
    rows = [("Position error, half of the time below", "p50", metres), ("Position error, 95 % of the time below", "p95", metres),
            ("Heading error, 95 % below, moving", "heading_p95_deg", degrees), ("Roll / pitch error, 95 % below", "tilt_p95_deg", degrees)]
    for i, (label, key, form) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.5 * i))), 240 + 112 * i
        d.line((150, y - 6, 1770, y - 6), fill=faded(EDGE, a), width=2)
        d.text((150, y + 30), label, font=font("bold", 34), fill=faded(FG, a))
        for x, name in zip(xs, LABELS):
            centre(d, y + 20, form(data.stats[name][key]), font("bold", 52), faded(COLOURS[name], a), x)
    centre(d, 716, "gnss fuse --data-dir <run> --lever-arm x,y,z --preset vehicle-attitude", font("bold", 32), FG + (255,))
    for i, text in enumerate((
            "The largest improvement of 11 unused drives: over all of them position P95 fell by 81 % and heading P95 by 63 % (geometric means),",
            "one drive got worse in the median position. Metres, not centimetres; tested on cars at 1 Hz. Scored after the first 60 epochs.")):
        centre(d, 790 + 36 * i, text, font("regular", 24), MUTED + (255,))
    centre(d, 910, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    centre(d, H - 66, CREDIT, font("regular", 20), MUTED + (255,))
    return img


FRAMES = {"intro": intro_frame, "drive": drive_frame, "end": end_frame}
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
    parser.add_argument("--reference-csv", type=Path, required=True)
    parser.add_argument("--before", type=Path, required=True)
    parser.add_argument("--after", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = Drive(args)
    scenes = [dict(kind="intro", length=4.0),
              dict(kind="drive", t0=45.0, t1=140.0, length=19.0, title="A stop",
                   captions=[(0, "The car slows down and stops"), (56, "Left the heading turns while the car stands still"),
                             (80, "Right it turns too, by about 40°"), (105, "The car drives off: right the heading comes back, left it does not")]),
              dict(kind="drive", t0=0.0, t1=data.end, length=28.0, title="The whole drive",
                   captions=[(0, "Ten minutes; the maps zoom so that the estimate stays in view")]),
              dict(kind="end", length=10.0)]
    for scene in scenes:
        if scene["kind"] == "drive":
            scene["times"] = np.linspace(scene["t0"], scene["t1"], round(scene["length"] * FPS))
            scene["zoom"] = {name: base.zoom_series(data, name, scene["times"]) for name in LABELS}
    _STATE.update(data=data, scenes=scenes)
    if args.still:
        for t in args.still:
            Image.frombytes("RGB", (W, H), render(int(t * FPS))).save(args.output.with_name(f"{args.output.stem}_{t:g}.png"))
        return 0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-metadata", f"copyright={CREDIT}", "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(args.jobs) as pool:
        for frame in pool.imap(render, range(round(sum(s["length"] for s in scenes) * FPS)), chunksize=4):
            encoder.stdin.write(frame)
    encoder.stdin.close()
    return encoder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
