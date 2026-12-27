#!/usr/bin/env python3
"""Render a video of a car that waits without GNSS, with `--preset vehicle-attitude` and with the options for outages.

    python3 scripts/promo/render_standing_heading.py --reference-csv <cut>/reference.csv --road-csv <drive>/reference.csv --before <prefix> --after <prefix> \\
        --outage 185535:185715 --output standing_heading.mp4

The scenes and figures are those of UrbanNav HKHarshUrban1 (NovAtel), tow 185430 to 185775, the rover observations between
--outage left out.  <prefix>.coast.csv holds the state of the output filter every 0.1 s from a debug print, as for
render_outage_return.py; --after is NEW with the preset of commit fc02a1b (it holds both options and
another one since then).  Both cars are drawn at the true position, only their attitude is the estimated one; the
estimated position is on the small maps.  Needs Pillow, NumPy and ffmpeg with libx264.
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

import render_tunnel_exit as rte  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, TRUTH, W, centre, faded, metres, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402

CW, SS, PH = rte.CW, rte.SS, 620
rte.PH = PH  # the camera of render_tunnel_exit.py centres on it
TOP, EDGE = 110, rte.EDGE
LABELS = {"before": "vehicle-attitude", "after": "WITH THE NEW OPTIONS"}
NEW = ("--preset vehicle-attitude-outage", "--output-gyro-noise-from-rest")
COLOURS = rte.COLOURS
STRIPS = (("yaw", (110, 778, 940, 990)), ("miss", (1070, 778, 1890, 990)))
MAP = 250                 # small map, pixels square
DIST, RING_M = 21.0, 5.2  # camera distance, compass ring on the ground
STILL_MPS = 0.2
# Position and heading P95 after the 399 pseudo tunnels of docs/navi776_techniques.md: label, before, new
STUDY = (("399 test outages: position above 50 m", "85", "10"), ("399 test outages: heading above 30°", "24", "5"))
WORSE = 37
CREDIT = ("Data: UrbanNav (PolyU), HK-Data20200314 Harsh-Urban-1. GNSS taken out for 180 s on purpose. Road drawn along the true track. "
          "Solved and drawn with libgnss++.")


def wrap(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


class Drive:
    """Everything on the 0.1 s epochs of the arms, times from the end of the outage."""

    def __init__(self, args) -> None:
        ref = np.genfromtxt(args.reference_csv, delimiter=",", skip_header=1)
        arms = {n: np.genfromtxt(f"{getattr(args, n)}.coast.csv", delimiter=",") for n in LABELS}
        t0 = args.outage[1]
        self.out = (args.outage[0] - t0, 0.0)
        self.t = np.arange(round((arms["before"][0, 0] - t0) * 10) + 1, round((arms["before"][-1, 0] - t0) * 10)) / 10
        lat, lon = np.radians(ref[0, 2:4])
        s, c, sl, cl = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        enu = np.array([[-sl, cl, 0], [-s * cl, -s * sl, c], [c * cl, c * sl, s]])
        origin = ref[0, 5:8]
        on = lambda when, v: np.stack([np.interp(self.t, when - t0, x) for x in v.T], 1)  # noqa: E731
        turn = lambda v: np.degrees(np.unwrap(np.radians(v)))  # noqa: E731
        self.truth = on(ref[:, 0], (ref[:, 5:8] - origin) @ enu.T)
        self.pose = on(ref[:, 0], np.column_stack([ref[:, 8:10], turn(ref[:, 10])]))
        self.speed = np.interp(self.t, ref[:, 0] - t0, np.hypot(ref[:, 11], ref[:, 12]))
        self.arms = {}
        for name, a in arms.items():
            at, pose = on(a[:, 0], (a[:, 1:4] - origin) @ enu.T), on(a[:, 0], np.column_stack([a[:, 4:6], turn(a[:, 6])]))
            yaw = wrap(pose[:, 2] - self.pose[:, 2])
            late = self.t >= 0
            self.arms[name] = dict(at=at, pose=pose, yaw=yaw, miss=np.linalg.norm(at - self.truth, axis=1),
                                   speed=np.interp(self.t, a[:, 0] - t0, a[:, 7]))
            self.arms[name]["p95"] = [float(np.percentile(v[late], 95)) for v in (np.abs(yaw), self.arms[name]["miss"])]
        road = np.genfromtxt(args.road_csv, delimiter=",", skip_header=1)
        road = road[np.abs(road[:, 0] - t0) < 260, 5:8]
        self.road = rte.Drive.by_distance((road - origin) @ enu.T, 1.0)
        self.azimuth = float(self.pose[self.index(self.out[0]), 2]) + 28.0

    def index(self, t: float) -> int:
        return int(np.clip(round((t - self.t[0]) * 10), 0, len(self.t) - 1))

    def at(self, v: np.ndarray, t: float):
        x = np.clip((t - self.t[0]) * 10, 0, len(self.t) - 1.001)
        return v[int(x)] + (x % 1) * (v[int(x) + 1] - v[int(x)])


def draw_panel(data: Drive, name: str, t: float) -> Image.Image:
    img = Image.new("RGB", (CW * SS, PH * SS), (10, 14, 21))
    d = ImageDraw.Draw(img, "RGBA")
    arm, col = data.arms[name], COLOURS[name]
    here = data.at(data.truth, t) - [0, 0, rte.ANTENNA_M]
    cam = rte.Camera(here + [0, 0, 0.4], DIST, data.azimuth)
    for axis in (0, 1):
        for g in np.arange(math.ceil((here[axis] - 90) / 5), (here[axis] + 90) / 5) * 5:
            s = np.linspace(-90, 90, 61) + here[1 - axis]
            line = np.column_stack([np.full_like(s, g), s] if axis == 0 else [s, np.full_like(s, g)])
            q, z = cam(np.column_stack([line, np.full(len(s), here[2] - 0.06)]))
            if (z > 2).sum() > 1:
                d.line(pts(q[z > 2]), fill=(60, 80, 115, 70), width=SS)
    near = np.linalg.norm(data.road[:, :2] - here[:2], axis=1) < 110
    road = np.column_stack([data.road[near][:, :2], np.full(near.sum(), here[2] - 0.05)])
    if len(road) > 2:
        rte.ribbon(d, cam, road, 4.0, (40, 47, 62, 255), (100, 114, 142, 255))
    # compass ring and the swept error
    truth, yaw = data.at(data.pose, t), data.at(arm["pose"], t)
    error = float(wrap(yaw[2] - truth[2]))
    around = lambda deg, r: here + np.column_stack([r * np.sin(np.radians(deg)), r * np.cos(np.radians(deg)), 0 * np.asarray(deg)])  # noqa: E731
    d.line(pts(cam(around(np.linspace(0, 360, 121), RING_M))[0]), fill=(130, 145, 170, 150), width=SS)
    for a in range(0, 360, 15):
        d.line(pts(cam(np.vstack([around(np.array([truth[2] + a]), r) for r in (RING_M - (0.5 if a % 90 == 0 else 0.25), RING_M)]))[0]), fill=(150, 165, 190, 190), width=SS)
    if abs(error) > 1.0:
        sweep = truth[2] + np.linspace(0, error, 60)
        d.polygon(pts(np.vstack([cam(here[None])[0], cam(around(sweep, RING_M))[0]])), fill=col + (70,))
    for deg, c, width in ((truth[2], TRUTH, 3), (yaw[2], col, 5)):
        tip, a, b = (cam(around(np.array([deg + v]), r))[0][0] for v, r in ((0, RING_M + 1.7), (6, RING_M + 0.3), (-6, RING_M + 0.3)))
        d.line(pts([cam(here[None])[0][0], cam(around(np.array([deg]), RING_M + 0.6))[0][0]]), fill=c + (220,), width=width * SS)
        d.polygon(pts([tip, a, b]), fill=c + (255,))
    rte.draw_mesh(d, cam, cam.at, here, tuple(yaw), 1.0, col)
    rte.draw_mesh(d, cam, cam.at, here, tuple(truth), 1.0)
    if data.out[0] <= t < 0:
        d.rectangle((0, 0, CW * SS, PH * SS), fill=(70, 6, 18, 40))
    return img.resize((CW, PH), Image.LANCZOS)


def draw_small_map(data: Drive, name: str, t: float, half: float) -> Image.Image:
    img = Image.new("RGB", (MAP * SS, MAP * SS), (13, 18, 27))
    d = ImageDraw.Draw(img, "RGBA")
    arm, col = data.arms[name], COLOURS[name]
    true, est = data.at(data.truth, t), data.at(arm["at"], t)
    mid = (true + est) / 2
    P = lambda v: (np.atleast_2d(v)[:, :2] - mid[:2]) * [1, -1] * MAP * SS / 2 / half + MAP * SS / 2  # noqa: E731
    d.line(pts(P(data.road)), fill=(70, 82, 106, 255), width=7 * SS)
    k = (data.t <= t) & (data.t >= data.out[0] - 20)
    if k.sum() > 1:
        d.line(pts(P(arm["at"][k])), fill=col + (255,), width=2 * SS)
    for p, c in ((true, TRUTH), (est, col)):
        x, y = P(p)[0]
        d.ellipse((x - 5 * SS, y - 5 * SS, x + 5 * SS, y + 5 * SS), fill=c + (255,), outline=(10, 14, 21, 255), width=SS)
    bar = next(v for v in (1000, 500, 200, 100, 50, 20, 10, 5) if v <= 0.8 * half)
    x, y = 12 * SS, (MAP - 14) * SS
    d.line((x, y, x + bar / half * MAP * SS / 2, y), fill=FG + (255,), width=2 * SS)
    d.text((x, y - 24 * SS), f"{bar} m", font=font("regular", 16 * SS), fill=FG + (255,))
    return img.resize((MAP, MAP), Image.LANCZOS)


def strip(d, data: Drive, key: str, box: tuple, now: float) -> None:
    x0, y0, x1, y1 = box
    t0, t1 = data.out[0] - 40.0, 59.0
    X = lambda t: x0 + (np.asarray(t) - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    top, ticks, unit, title = ((120, (0, 30, 60, 90), "°", "heading error") if key == "yaw" else (330, (0, 100, 200, 300), " m", "3D position error"))
    Y = lambda v: y1 - np.clip(v, 0, top) / top * (y1 - y0)  # noqa: E731
    d.rectangle(box, fill=rte.base.PANEL + (255,), outline=EDGE + (255,))
    still = np.flatnonzero(np.diff(np.concatenate([[0], (data.speed < STILL_MPS) & (data.t >= t0), [0]])))
    for a, b in still.reshape(-1, 2):
        d.rectangle((X(max(data.t[a], t0)), y1 - 10, min(X(data.t[b - 1]), x1), y1), fill=(120, 134, 160, 255))
    d.rectangle((X(data.out[0]), y0, X(0), y1 - 11), fill=(86, 36, 48, 130))
    for v in ticks:
        d.line((x0, Y(v), x1, Y(v)), fill=(48, 58, 78, 255), width=1)
        right_text(d, x0 - 8, Y(v) - 11, f"{v}{unit}", font("regular", 18), MUTED + (255,))
    d.text((X(data.out[0]) + 8, y0 + 5), "no GNSS for 180 s", font=font("bold", 18), fill=(255, 170, 175, 255))
    for v in (-180, -120, -60, 0, 50):
        centre(d, y1 + 4, f"{v:+d} s" if v else "GNSS back", font("regular", 18), MUTED + (255,), float(X(v)))
    for name, col in COLOURS.items():
        k = (data.t >= t0) & (data.t <= now)
        if k.sum() > 1:
            d.line(pts(np.stack([X(data.t[k]), Y(np.abs(data.arms[name][key][k]))], 1)), fill=col + (255,), width=4)
    d.line((X(now), y0, X(now), y1), fill=FG + (160,), width=2)
    d.text((x0, y0 - 27), title, font=font("bold", 20), fill=FG + (255,))
    if key == "yaw":
        right_text(d, x1, y0 - 26, "grey bar: the car stands still", font("regular", 18), MUTED + (255,))


def drive_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    t = scene["t0"] + k * (scene["t1"] - scene["t0"])
    rate, dark, img = (scene["t1"] - scene["t0"]) / scene["length"], data.out[0] <= t < 0, Image.new("RGB", (W, H), BG)
    my = TOP + PH - MAP - 14
    for i, name in enumerate(LABELS):
        img.paste(draw_panel(data, name, t), (i * CW, TOP))
        img.paste(draw_small_map(data, name, t, float(np.interp(t, data.t, data.half))), (i * CW + CW - MAP - 14, my))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 64), [text for since, text in scene["captions"] if t >= since][-1], font=font("regular", 26), fill=(190, 199, 214, 255))
    speed = float(np.interp(t, data.t, data.speed))
    right_text(d, W - 40, 22, ("STANDING STILL" if speed < STILL_MPS else f"true speed {3.6 * speed:.0f} km/h") + f"   ×{rate:.0f}", font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, arm, col, j = i * CW, data.arms[name], COLOURS[name], data.index(t)
        d.line((x, TOP, x, TOP + PH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 14, TOP + 12, x + 400, TOP + 190), 12, fill=(11, 15, 22, 225))
        d.text((x + 28, TOP + 18), LABELS[name], font=font("bold", 26), fill=col + (255,))
        d.text((x + 28, TOP + 50), f"{abs(arm['yaw'][j]):.0f}°", font=font("bold", 72), fill=FG + (255,))
        d.text((x + 44 + d.textlength(f"{abs(arm['yaw'][j]):.0f}°", font=font("bold", 72)), TOP + 84), "heading error", font=font("regular", 24), fill=MUTED + (255,))
        d.text((x + 28, TOP + 146), f"believes {3.6 * arm['speed'][j]:.0f} km/h", font=font("bold", 23), fill=FG + (255,))
        text, tone = ("NO GNSS", (200, 60, 75)) if dark else (f"GNSS BACK FOR {t:.0f} s", (50, 125, 90)) if t >= 0 else ("GNSS", (50, 125, 90))
        w = d.textlength(text, font=font("bold", 26))
        d.rounded_rectangle((x + CW - w - 48, TOP + 14, x + CW - 14, TOP + 60), 10, fill=tone + (255,))
        d.text((x + CW - w - 31, TOP + 21), text, font=font("bold", 26), fill=FG + (255,))
        mx = x + CW - MAP - 14
        d.rectangle((mx, my - 34, mx + MAP, my), fill=(13, 18, 27, 255))
        d.text((mx + 10, my - 30), f"position: {metres(float(arm['miss'][j]))} off", font=font("bold", 21), fill=col + (255,))
        d.rectangle((mx, my - 34, mx + MAP, my + MAP), outline=EDGE + (255,), width=2)
        d.text((x + 18, TOP + PH - 30), "white: truth   colour: estimated attitude, drawn at the true place", font=font("regular", 18), fill=(160, 170, 188, 255))
    for key, box in STRIPS:
        strip(d, data, key, box, t)
    d.text((40, H - 32), CREDIT, font=font("regular", 17), fill=MUTED + (255,))
    return img


def intro_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 330, "The car stands still.", font("bold", 100), FG + (255,))
    centre(d, 460, "One filter keeps turning it.", font("bold", 72), COLOURS["before"] + (255,))
    centre(d, 630, "Hong Kong  ·  a real drive, its GNSS taken out for 180 seconds  ·  GNSS + IMU, no camera, no wheel sensor", font("regular", 28), MUTED + (255,))
    centre(d, H - 46, CREDIT, font("regular", 19), MUTED + (255,))
    return img


def end_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 40, "Same data, less trust in the gyros", font("bold", 56), FG + (255,))
    centre(d, 112, "errors that 95 % of the 60 s after the outage stay below", font("regular", 28), MUTED + (255,))
    xs, shown = (1230, 1600), k * scene["length"]
    for x, name, text in zip(xs, LABELS, ("BEFORE", "NEW")):
        centre(d, 172, text, font("bold", 30), COLOURS[name] + (255,), x)
    p = [data.arms[n]["p95"] for n in LABELS]
    rows = (("This outage: heading", f"{p[0][0]:.0f}°", f"{p[1][0]:.0f}°"), ("This outage: position", f"{p[0][1]:.0f} m", f"{p[1][1]:.0f} m"), *STUDY)
    for i, (label, *values) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, shown / 0.8 - 0.45 * i))), 218 + 92 * i
        d.line((190, y - 4, 1730, y - 4), fill=faded(EDGE, a), width=2)
        d.text((190, y + 22), label, font=font("bold", 33), fill=faded(FG, a))
        for x, name, value in zip(xs, LABELS, values):
            centre(d, y + 12, value, font("bold", 50), faded(COLOURS[name], a), x)
    centre(d, 700, "gnss fuse ... " + "  ".join(NEW), font("bold", 29), COLOURS["after"] + (255,))
    for i, text in enumerate((
            "This drive was picked because it shows the effect well. Most of the gain of the last option is on Hong Kong drives with noisy gyros.",
            f"All outages are simulated: observations left out of real drives. In {WORSE} of the 399 the position got worse by a quarter or more.",
            "Tuned on these data, not yet tested on new ones. Off by default.")):
        centre(d, 776 + 38 * i, text, font("regular", 25), (190, 199, 214, 255))
    centre(d, 930, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    centre(d, H - 56, CREDIT, font("regular", 19), MUTED + (255,))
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
    for option in ("--reference-csv", "--road-csv", "--before", "--after", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--outage", type=rte.span, required=True, help="from:to, tow")
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = Drive(args)
    # one scale for both maps, never shrinking
    gap = np.max([np.linalg.norm((a["at"] - data.truth)[:, :2], axis=1) for a in data.arms.values()], axis=0)
    gap[data.t < data.out[0]] = 0
    peak = np.maximum(25.0, 0.62 * np.maximum.accumulate(gap))
    data.half = np.convolve(np.pad(peak, 30, mode="edge"), np.full(61, 1 / 61), mode="valid")
    a = data.out[0]
    scenes = [dict(kind="intro", length=4.0),
              dict(kind="drive", t0=a - 38, t1=a + 28, length=14.0, title="Waiting",
                   captions=[(-1e9, "The car stops. Position fixes cannot tell which way a standing car points"),
                             (a - 20, "Left the filter has learned a wrong gyro bias, so the standing car seems to turn"),
                             (a, "GNSS is gone. Only the IMU is left"),
                             (a + 12, "Right the filter learned bias and noise of the gyros while the car stood: the heading stays")]),
              dict(kind="drive", t0=a + 28, t1=a + 60, length=9.0, title="A short pull forward",
                   captions=[(-1e9, "The car creeps on. A wrong heading sends the position sideways")]),
              dict(kind="drive", t0=a + 60, t1=a + 143, length=10.0, title="Waiting again",
                   captions=[(-1e9, "Nothing moves for more than a minute. Left the car keeps turning")]),
              dict(kind="drive", t0=a + 143, t1=8.0, length=13.0, title="Driving off",
                   captions=[(-1e9, "The car drives off. Left it goes sideways in the filter, right it follows the road"),
                             (0.0, "Signals are back, but between tall buildings RTK finds no position in the whole minute")]),
              dict(kind="drive", t0=8.0, t1=58.0, length=10.0, title="Still no position",
                   captions=[(-1e9, "The car stands again. Right the steady IMU tells the filter so, and the estimate stays near the car"),
                             (32.0, "Left the car has turned by more than 90° without moving")]),
              dict(kind="end", length=11.0)]
    _STATE.update(data=data, scenes=scenes)
    if args.still:
        for t in args.still:
            Image.frombytes("RGB", (W, H), render(int(t * FPS))).save(args.output.with_name(f"{args.output.stem}_{t:g}.png"))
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
