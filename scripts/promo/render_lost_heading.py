#!/usr/bin/env python3
"""Render a video of what a wrong label in a RINEX header does to `gnss fuse`, and of two options against it.

Three runs over the same input files: without the options, with --output-prelatch-guard (position
kept, no heading) and with --output-heading-from-positions (position and heading).

    python3 scripts/promo/render_lost_heading.py --reference-csv <drive>/reference.csv \\
        --before off --guard guard --course course --place "SmartPNT-MSF, 15 July 2024" \\
        --closeup 395:455:10 --output lost_heading.mp4

--before, --guard and --course are prefixes of <prefix>.pos and <prefix>.att.csv; --closeup is
from:to:length, from and to in seconds after the first epoch.  Maps are north up and centred on the
reference; all three zoom by the same rule, so that the estimate stays in view, down to the disc of
the Earth (orthographic, seen from above the car).  Needs Pillow, NumPy and ffmpeg with libx264.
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

from render_attitude import CAR, LIGHT, rot_body_to_enu  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font, mix  # noqa: E402

W, H, FPS = 1920, 1080, 30
COLOURS = {"before": (255, 120, 90), "guard": (255, 196, 80), "course": (70, 225, 190)}
LABELS = {"before": "BEFORE", "guard": "POSITION GUARD", "course": "HEADING FROM POSITIONS"}
FLAGS = {"before": "no option", "guard": "--output-prelatch-guard", "course": "--output-heading-from-positions"}
TRUTH = (235, 240, 248)
PANEL, EDGE = (15, 20, 30), (48, 56, 70)
CW, MH, VH, SS = 640, 500, 230, 2   # column width, map and car view height, supersampling
TOP = 110
STRIP = (150, 892, 1890, 1030)
LOG_LO, LOG_HI = -0.5, 7.5          # error strip, decades of metres
EARTH_M = 6371000.0
MIN_HALF_M = 220.0
KNOWN_SIGMA_DEG = 30.0
INTRO_S, WHY_S, LAPSE_S, END_S, FADE_S = 4.0, 8.0, 34.0, 9.0, 0.4


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def nearest(times: np.ndarray, t: np.ndarray) -> np.ndarray:
    i = np.clip(np.searchsorted(times, t), 1, len(times) - 1)
    return i - (t - times[i - 1] < times[i] - t)


def metres(v: float) -> str:
    return f"{v:.1f} m" if v < 10 else f"{v:.0f} m" if v < 1000 else f"{v / 1000:,.1f} km" if v < 1e4 else f"{v / 1000:,.0f} km"


class Data:
    def __init__(self, args) -> None:
        ref = np.genfromtxt(args.reference_csv, delimiter=",", skip_header=1)
        self.t0 = ref[0, 0]
        self.t = ref[:, 0] - self.t0
        lat, lon = np.radians(ref[0, 2:4])
        self.to_enu = np.array([[-math.sin(lon), math.cos(lon), 0],
                                [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
                                [math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)]])
        self.origin = ref[0, 5:8]
        self.truth = (ref[:, 5:8] - self.origin) @ self.to_enu.T
        self.attitude = ref[:, 8:11]
        self.speed = np.hypot(ref[:, 11], ref[:, 12])
        self.end = float(self.t[-1])
        self.arms = {}
        for name in LABELS:
            stem = str(getattr(args, name))
            pos = np.array([[float(v) for v in line.split()[1:5]] for line in open(stem + ".pos", encoding="utf-8")
                            if line[0] != "%"])
            att = np.genfromtxt(stem + ".att.csv", delimiter=",", skip_header=1)
            pos, att = (a[np.abs(ref[nearest(ref[:, 0], a[:, c]), 0] - a[:, c]) < 0.02] for a, c in ((pos, 0), (att, 1)))
            pt, at = pos[:, 0] - self.t0, att[:, 1] - self.t0
            enu = (pos[:, 1:4] - self.origin) @ self.to_enu.T
            miss = np.linalg.norm(enu - self.truth[nearest(self.t, pt)], axis=1)
            miss_att = np.abs(wrap(att[:, 2:5] - self.attitude[nearest(self.t, at)]))
            yaw = wrap(att[:, 4] - self.attitude[nearest(self.t, at), 2])
            self.arms[name] = dict(pt=pt, enu=enu, miss=miss, at=at, att=att[:, 2:5], yaw=yaw, sigma=att[:, 7],
                                   tilt=miss_att[:, :2].max(axis=1))

    def index(self, t: float) -> int:
        return int(np.clip(np.searchsorted(self.t, t + 1e-6) - 1, 0, len(self.t) - 1))

    def at(self, t: float) -> np.ndarray:
        return np.array([np.interp(t, self.t, self.truth[:, i]) for i in range(3)])

    def estimate(self, name: str, t: float) -> np.ndarray:
        arm = self.arms[name]
        return np.array([np.interp(t, arm["pt"], arm["enu"][:, i]) for i in range(3)])

    def error(self, name: str, t: float) -> float:
        """The last epoch's error: figures are epochs, only the drawing is interpolated."""
        arm = self.arms[name]
        return float(arm["miss"][max(0, np.searchsorted(arm["pt"], t + 1e-6) - 1)])

    def heading(self, name: str, t: float) -> tuple[float, float, np.ndarray]:
        arm = self.arms[name]
        i = max(0, np.searchsorted(arm["at"], t + 1e-6) - 1)
        return float(arm["yaw"][i]), float(arm["sigma"][i]), arm["att"][i]


def zoom_series(data: Data, name: str, times: np.ndarray) -> np.ndarray:
    """Half width of the map per frame: the estimate stays inside, and the zoom is smooth."""
    off = np.array([np.abs(data.estimate(name, t)[:2] - data.at(t)[:2]) for t in times])
    want = np.log(np.maximum(MIN_HALF_M, 1.35 * np.maximum(off[:, 0], off[:, 1] * CW / MH)))
    hold = 20
    padded = np.pad(want, hold, mode="edge")
    peak = np.array([padded[i:i + 2 * hold + 1].max() for i in range(len(want))])
    kernel = np.hanning(2 * hold + 1)
    return np.exp(np.convolve(np.pad(peak, hold, mode="edge"), kernel / kernel.sum(), mode="valid"))


def pts(a) -> list[tuple[float, float]]:
    return [(float(x), float(y)) for x, y in a]


def right_text(d, x, y, text, f, fill) -> None:
    d.text((x - d.textlength(text, font=f), y), text, font=f, fill=fill)


def centre(d, y, text, f, fill, x=W / 2) -> None:
    d.text((x - d.textlength(text, font=f) / 2, y), text, font=f, fill=fill)


def graticule(data: Data) -> list[np.ndarray]:
    """Meridians and parallels every 15 degrees as ENU points, the far side cut away."""
    lines = []
    for lines_of in range(2):
        for v in np.arange(-180 if lines_of == 0 else -75, 180 if lines_of == 0 else 76, 15):
            s = np.radians(np.linspace(-90, 90, 61) if lines_of == 0 else np.linspace(-180, 180, 121))
            lat, lon = (s, np.full_like(s, math.radians(v))) if lines_of == 0 else (np.full_like(s, math.radians(v)), s)
            xyz = EARTH_M * np.stack([np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)], -1)
            enu = xyz @ data.to_enu.T
            enu[enu[:, 2] < 0] = np.nan
            lines.append(enu[:, :2])
    return lines


def draw_map(data: Data, name: str, t: float, half: float, trail_s: float) -> Image.Image:
    img = Image.new("RGB", (CW * SS, MH * SS), (11, 15, 22))
    d = ImageDraw.Draw(img, "RGBA")
    here, scale = data.at(t)[:2], CW / 2 / half * SS
    mid = np.array([CW / 2, MH / 2]) * SS
    px = lambda p: mid + (np.asarray(p)[..., :2] - here) * [scale, -scale]  # noqa: E731
    globe = float(np.clip((math.log10(half) - 5.3) / 0.9, 0, 1))
    if globe < 1:  # street grid, 1-2-5 spacing
        step = 10 ** math.floor(math.log10(half / 2))
        step *= 5 if half / 2 / step >= 5 else 2 if half / 2 / step >= 2 else 1
        for axis in (0, 1):
            for g in np.arange(math.floor((here[axis] - half) / step), (here[axis] + half) / step + 1) * step:
                v = px([g, g])[axis]
                box = (v, 0, v, MH * SS) if axis == 0 else (0, v, CW * SS, v)
                d.line(box, fill=(70, 90, 125, int(70 * (1 - globe))), width=SS)
    if globe > 0:
        r, c = EARTH_M * scale, mid
        d.ellipse((c[0] - r, c[1] - r, c[0] + r, c[1] + r), fill=(28, 62, 110, int(200 * globe)),
                  outline=(120, 180, 255, int(255 * globe)), width=2 * SS)
        for line in _STATE["graticule"]:
            q = c + line * [scale, -scale]
            for a, b in zip(q[:-1], q[1:]):
                if np.isfinite(a).all() and np.isfinite(b).all():
                    d.line(pts([a, b]), fill=(140, 190, 255, int(70 * globe)), width=SS)
    for line, colour, width in getattr(data, "roads", ()):  # what a subclass draws below the tracks
        d.line(pts(px(line)), fill=colour, width=width * SS, joint="curve")
    k = (data.t > t - trail_s) & (data.t <= t)
    line = np.vstack([data.truth[k][:, :2], here])
    if not hasattr(data, "roads"):
        d.line(pts(px(line)), fill=TRUTH + (90,), width=9 * SS, joint="curve")
    arm, col = data.arms[name], COLOURS[name]
    k = (arm["pt"] > t - trail_s) & (arm["pt"] <= t)
    now = data.estimate(name, t)[:2]
    line = px(np.vstack([arm["enu"][k][:, :2], now]))
    d.line(pts(line), fill=col + (230,), width=3 * SS, joint="curve")
    p, q = mid, px(now)
    if np.hypot(*(q - p)) > 14 * SS:
        d.line(pts([p, q]), fill=col + (110,), width=SS)
    d.ellipse((p[0] - 7 * SS, p[1] - 7 * SS, p[0] + 7 * SS, p[1] + 7 * SS), outline=TRUTH + (255,), width=2 * SS)
    d.ellipse((q[0] - 5 * SS, q[1] - 5 * SS, q[0] + 5 * SS, q[1] + 5 * SS), fill=col + (255,))
    img = img.resize((CW, MH), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    bar = 10 ** math.floor(math.log10(half * 0.7))
    bar *= 5 if half * 0.7 / bar >= 5 else 2 if half * 0.7 / bar >= 2 else 1
    length = bar * CW / 2 / half
    d.line((20, MH - 18, 20 + length, MH - 18), fill=FG + (255,), width=3)
    d.text((20, MH - 46), metres(bar).replace(".0 ", " "), font=font("regular", 20), fill=FG + (255,))
    return img


def draw_car(data: Data, name: str, t: float) -> Image.Image:
    """The estimated attitude in a frame that looks along the true heading."""
    img = Image.new("RGB", (CW * SS, VH * SS), (14, 19, 28))
    d = ImageDraw.Draw(img, "RGBA")
    tilt = math.radians(28.0)
    fwd, up = np.array([0, math.cos(tilt), -math.sin(tilt)]), np.array([0, math.sin(tilt), math.cos(tilt)])
    cam = np.array([0.0, -11.0, 7.0])

    def to_px(p):
        q = np.asarray(p, float) - cam
        z = np.maximum(q @ fwd, 0.05)
        return SS * np.stack([CW / 2 + 520 * q[..., 0] / z, 118 - 520 * (q @ up) / z], -1), q @ fwd

    ring = lambda a, r: np.stack([r * np.sin(a), r * np.cos(a), np.zeros_like(a)], -1)  # noqa: E731
    err, sigma, att = data.heading(name, t)
    col, known = COLOURS[name], sigma < KNOWN_SIGMA_DEG
    if known:
        a = np.radians(np.linspace(err - 3 * sigma, err + 3 * sigma, 31))
        d.polygon(pts(to_px(np.vstack([np.zeros((1, 3)), ring(a, 30.0)]))[0]), fill=col + (90,))
    else:
        d.polygon(pts(to_px(ring(np.linspace(0, 2 * math.pi, 73), 5.2))[0]), fill=col + (45,), outline=col + (150,))
    for r in np.arange(3.0, 34.0, 3.0):
        d.line(pts(to_px([[0, r, 0], [0, r + 1.8, 0]])[0]), fill=TRUTH + (230,), width=3 * SS)
    k = data.index(t)
    rot = np.asarray(rot_body_to_enu(att[0], att[1], err))
    faces = []
    for face, shade_col in CAR:
        world = face @ rot.T
        normal = np.cross(world[1] - world[0], world[2] - world[0])
        size = np.linalg.norm(normal)
        if size < 1e-9 or np.dot(normal, cam - world.mean(0)) <= 0:
            continue
        shade = 0.42 + 0.58 * max(0.0, float(np.dot(normal / size, LIGHT)))
        q, z = to_px(world)
        body = shade_col if known else mix(shade_col, (120, 126, 138), 0.55)
        faces.append((float(z.mean()), q, tuple(round(v * shade) for v in body)))
    for _, q, face_col in sorted(faces, key=lambda f: -f[0]):
        d.polygon(pts(q), fill=face_col + (255,), outline=mix(face_col, BG, 0.4) + (255,))
    img = img.resize((CW, VH), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    d.text((16, 8), "Heading", font=font("regular", 20), fill=MUTED + (255,))
    d.text((16, 32), f"{round(err, 1) + 0.0:+.1f}°" if known else "unknown", font=font("bold", 34), fill=(FG if known else col) + (255,))
    d.text((16, 72), "error" if known else "", font=font("regular", 18), fill=MUTED + (255,))
    tilt_err = max(abs(wrap(att[0] - data.attitude[k, 0])), abs(att[1] - data.attitude[k, 1]))
    right_text(d, CW - 16, 8, "Roll / pitch error", font("regular", 20), MUTED + (255,))
    right_text(d, CW - 16, 32, f"{tilt_err:.1f}°", font("bold", 34), FG + (255,))
    return img


def strip(d, data: Data, now: float, t0: float, t1: float) -> None:
    x0, y0, x1, y1 = STRIP
    d.rectangle(STRIP, fill=PANEL + (255,), outline=EDGE + (255,))
    Y = lambda v: y1 - (np.log10(np.maximum(v, 0.1)).clip(LOG_LO, LOG_HI) - LOG_LO) / (LOG_HI - LOG_LO) * (y1 - y0)  # noqa: E731
    X = lambda t: x0 + (t - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    for v, label in ((1, "1 m"), (100, "100 m"), (1e4, "10 km"), (1e6, "1,000 km")):
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, x0 - 10, Y(v) - 11, label, font("regular", 18), MUTED + (255,))
    step = 600 if t1 - t0 > 1000 else 10
    for t in np.arange(math.ceil(t0 / step) * step, t1 - 0.03 * (t1 - t0), step):
        centre(d, y1 + 6, f"{t / 60:.0f} min" if step == 600 else f"{t - t0:.0f} s", font("regular", 18), MUTED + (255,), X(t))
    for name, col in COLOURS.items():
        arm = data.arms[name]
        k = (arm["pt"] >= t0) & (arm["pt"] <= now)
        if k.sum() > 1:
            d.line(pts(np.stack([X(arm["pt"][k]), Y(arm["miss"][k])], 1)), fill=col + (255,), width=2)
    d.line((X(now), y0, X(now), y1), fill=FG + (140,), width=2)


def drive_frame(data: Data, scene: dict, k: float) -> Image.Image:
    frame = min(int(k * len(scene["times"])), len(scene["times"]) - 1)
    t = float(scene["times"][frame])
    img = Image.new("RGB", (W, H), BG)
    rate = (scene["t1"] - scene["t0"]) / scene["length"]
    for i, name in enumerate(LABELS):
        img.paste(draw_map(data, name, t, float(scene["zoom"][name][frame]), 60.0 if rate < 20 else 300.0), (i * CW, TOP))
        img.paste(draw_car(data, name, t), (i * CW, TOP + MH))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 64), scene["caption"], font=font("regular", 24), fill=MUTED + (255,))
    speed = data.speed[data.index(t)]
    right_text(d, W - 40, 22, f"{'standing still' if speed < 0.3 else f'{3.6 * speed:.0f} km/h'}   ×{rate:.0f} speed",
               font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, col = i * CW, COLOURS[name]
        d.line((x, TOP, x, TOP + MH + VH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 12, TOP + 10, x + 420, TOP + 142), 12, fill=(11, 15, 22, 215))
        d.text((x + 24, TOP + 14), LABELS[name], font=font("bold", 26), fill=col + (255,))
        d.text((x + 24, TOP + 48), metres(data.error(name, t)), font=font("bold", 52), fill=FG + (255,))
        d.text((x + 24, TOP + 110), "from the true position", font=font("regular", 19), fill=MUTED + (255,))
    d.line((0, TOP + MH, W, TOP + MH), fill=EDGE + (255,), width=2)
    d.text((40, TOP + MH + VH + 6), "white: truth    colour: estimate    maps zoom to keep the estimate in view    "
           "fan or disc: claimed ±3σ of the heading", font=font("regular", 19), fill=(205, 212, 224, 255))
    d.text((150, STRIP[1] - 24), "3D position error, log scale", font=font("bold", 18), fill=FG + (255,))
    strip(d, data, t, scene["t0"], scene["t1"])
    return img


def intro_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 380, "One wrong line in a file header", font("bold", 84), FG + (255,))
    centre(d, 500, "and a car in Wuhan leaves the Earth", font("regular", 46), COLOURS["before"] + (255,))
    centre(d, 640, f"{scene['place']}  ·  GNSS + IMU, no camera", font("regular", 28), MUTED + (255,))
    return img


def faded(colour: tuple, a: float) -> tuple:
    """Pillow draws text opaque whatever its alpha, so fade towards the background."""
    return mix(BG, colour, a) + (255,)


def why_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    now = k * scene["length"]
    centre(d, 80, "The receiver file, BeiDou columns", font("bold", 52), FG + (255,))
    colours = {"2I": (88, 166, 255), "7I": (190, 140, 255), "7D": (255, 170, 70)}
    for y, label, order, start in ((230, "the header says", ("2I", "7I", "7D"), 0.3), (390, "the data hold", ("7D", "2I", "7I"), 1.3)):
        a = ease(min(1.0, max(0.0, (now - start) / 0.6)))
        right_text(d, 640, y + 30, label, font("regular", 38), faded(FG, a))
        for i, code in enumerate(order):
            x = 700 + 270 * i
            d.rounded_rectangle((x, y, x + 240, y + 110), 14, fill=faded(colours[code], 0.35 * a),
                                outline=faded(colours[code], a), width=3)
            centre(d, y + 24, code, font("bold", 52), faded(FG, a), x + 120)
    steps = ["Another band means another wavelength: the Doppler gives a wrong speed",
             "The satellites disagree, so nearly every epoch loses its velocity",
             "Without a velocity the filter does not learn which way the car is facing"]
    for i, text in enumerate(steps):
        a = ease(min(1.0, max(0.0, (now - 2.6 - 1.2 * i) / 0.6)))
        d.ellipse((330, 608 + 100 * i, 370, 648 + 100 * i), fill=faded(COLOURS["before"], a))
        centre(d, 610 + 100 * i, str(i + 1), font("bold", 28), BG + (255,), 350)
        d.text((400, 605 + 100 * i), text, font=font("regular", 36), fill=faded(FG, a))
    return img


def end_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 70, "Same files, same drive", font("bold", 64), FG + (255,))
    xs = (760, 1160, 1560)
    for x, name in zip(xs, LABELS):
        centre(d, 190, LABELS[name], font("bold", 30), COLOURS[name] + (255,), x)
        centre(d, 232, FLAGS[name], font("regular", 20), MUTED + (255,), x)

    def heading(name: str) -> str:
        arm = data.arms[name]
        known = arm["sigma"] < KNOWN_SIGMA_DEG
        return f"{np.percentile(np.abs(arm['yaw'][known]), 50):.1f}°" if known.any() else "never found"

    rows = [("Position error, median", lambda n: metres(np.percentile(data.arms[n]["miss"], 50))),
            ("95 % of the time below", lambda n: metres(np.percentile(data.arms[n]["miss"], 95))),
            ("Largest", lambda n: metres(data.arms[n]["miss"].max())),
            ("Heading error, median", heading),
            ("Roll / pitch error, median", lambda n: f"{np.percentile(data.arms[n]['tilt'], 50):.1f}°")]
    for i, (label, value) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.5 * i))), 292 + 112 * i
        d.line((120, y - 8, 1800, y - 8), fill=faded(EDGE, a), width=2)
        d.text((120, y + 26), label, font=font("bold", 34), fill=faded(FG, a))
        for x, name in zip(xs, LABELS):
            centre(d, y + 18, value(name), font("bold", 46), faded(COLOURS[name], a), x)
    centre(d, 868, "Best is to correct the header: that repairs the signals for RTK as well.", font("regular", 28), FG + (255,))
    centre(d, 922, f"{scene['place']}, {data.end / 60:.0f} minutes, against the reference of the dataset. A development drive, picked "
           "because it is the worst one.", font("regular", 22), MUTED + (255,))
    centre(d, 956, "Both options are off by default. The heading comes from the course between RTK positions.", font("regular", 22), MUTED + (255,))
    centre(d, 1010, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    return img


FRAMES = {"intro": intro_frame, "why": why_frame, "drive": drive_frame, "end": end_frame}
_STATE: dict = {}


def render(i: int) -> bytes:
    data, scenes = _STATE["data"], _STATE["scenes"]
    t = i / FPS
    for scene in scenes:
        if t < scene["length"] - 1e-9 or scene is scenes[-1]:
            break
        t -= scene["length"]
    img = FRAMES[scene["kind"]](data, scene, min(1.0, t / scene["length"]))
    fade = min(1.0, (t + 1 / FPS) / FADE_S, max(0.0, (scene["length"] - t) / FADE_S))
    return (Image.blend(Image.new("RGB", (W, H), BG), img, fade) if fade < 1 else img).tobytes()


def span(text: str) -> tuple[float, float, float]:
    a, b, length = (float(v) for v in text.split(":"))
    if not (0 <= a < b and length > 0):
        raise argparse.ArgumentTypeError("needs from:to:length with 0 <= from < to")
    return a, b, length


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--reference-csv", type=Path, required=True)
    for name in LABELS:
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--place", default="")
    parser.add_argument("--closeup", type=span, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = Data(args)

    def drive(t0: float, t1: float, length: float, title: str, caption: str) -> dict:
        times = np.linspace(t0, t1, round(length * FPS))
        return dict(kind="drive", t0=t0, t1=t1, length=length, title=title, caption=caption, times=times,
                    zoom={name: zoom_series(data, name, times) for name in LABELS})

    scenes = [dict(kind="intro", length=INTRO_S, place=args.place),
              dict(kind="why", length=WHY_S),
              drive(*args.closeup, "Pulling away", "Without a speed the heading stays unknown, unless the RTK positions show the course"),
              drive(args.closeup[1], data.end, LAPSE_S, "The rest of the drive", "Three estimates from the same files"),
              dict(kind="end", length=END_S, place=args.place)]
    _STATE.update(data=data, scenes=scenes, graticule=graticule(data))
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
