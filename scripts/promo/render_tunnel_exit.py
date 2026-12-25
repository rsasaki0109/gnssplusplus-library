#!/usr/bin/env python3
"""Render a video of `gnss fuse` coming out of a tunnel, without and with the options for outages, in a tilted 3D view.

    python3 scripts/promo/render_tunnel_exit.py --reference-csv <drive>/reference.csv --road-csv <run>/reference.csv \\
        --before <prefix> --after <prefix> --outage 187943:188003 --output tunnel_exit.mp4

Drive, files and the <prefix>.coast.csv of a debug print are those of render_outage_return.py; --after is the preset with
OPTIONS.  The tunnel is drawn where the rover observations were left out, there is none in the street.  Needs Pillow, NumPy
and ffmpeg with libx264.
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

import render_outage_return as ror  # noqa: E402
from render_attitude import CAR, LIGHT, rot_body_to_enu  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, TRUTH, W, centre, faded, metres, nearest, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font, mix  # noqa: E402

base = ror.base
LABELS, COLOURS, EDGE, GNSS, span = base.LABELS, base.COLOURS, base.EDGE, ror.GNSS, ror.span
LABELS.update(before="WITHOUT", after="WITH THE OUTAGE OPTIONS")
OPTIONS = ("--output-outage-return 10 --output-rest-by-vibration", "--rtk-reseed-after-spp-gate --output-reseed-settle 10")
CREDIT = ("Data: PPC-Dataset (Taroz and others), tokyo/run1. GNSS taken out for 60 s on purpose, the tunnel is only drawn. "
          "Solved and drawn with libgnss++.")
TOP, CW, PH, SS = 110, 960, 700, 2   # panel top, width, height, supersampling
STRIP = (130, 846, 1880, 1010)
SIDE = (250, 128)                    # inset seen from the side
FOCAL, NEAR, LOOK_DEG, DOWN_DEG = 1050.0, 34.0, 62.0, 30.0
ANTENNA_M = 1.9                      # drawn height of the antenna above the road
TUNNEL = (235, 90, 110)
# Counts of docs/navi776_techniques.md, position p95 over the 60 s after the exit: label, without, with
STUDY = (("203 tunnels of 60 s: median of that value", "7.0 m", "2.0 m"), ("… of these above 50 m", "32", "9"),
         ("196 tunnels of 180 s: median of that value", "10.7 m", "3.0 m"), ("… of these above 50 m", "53", "10"))


class Camera:
    """Looks at `target` from `dist` metres; pixels of a CW x PH panel, supersampled."""

    def __init__(self, target, dist: float, azimuth: float) -> None:
        a, e = math.radians(azimuth), math.radians(DOWN_DEG)
        self.fwd = np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), -math.sin(e)])
        self.right = np.array([math.cos(a), -math.sin(a), 0.0])
        self.up = np.cross(self.right, self.fwd)
        self.at, self.dist = np.asarray(target, float) - dist * self.fwd, dist

    def __call__(self, p):
        q = np.asarray(p, float) - self.at
        z = q @ self.fwd
        safe = np.maximum(z, 0.02 * self.dist)
        return SS * np.stack([CW / 2 + FOCAL * (q @ self.right) / safe, PH * 0.54 - FOCAL * (q @ self.up) / safe], -1), z


class Drive(ror.Drive):
    def __init__(self, args) -> None:
        super().__init__(args)
        road = np.genfromtxt(args.road_csv, delimiter=",", skip_header=1)[:, 5:8]
        self.road = self.by_distance((road - self.origin) @ self.to_enu.T, 4.0)
        k = (self.t >= self.out[0]) & (self.t <= self.out[1])
        self.tunnel = self.by_distance(self.truth[k], 4.0)
        self.azimuth = float(self.attitude[self.index(self.out[1]), 2]) + LOOK_DEG
        self.exit, self.fixes = {}, {}
        for name, arm in self.arms.items():
            self.exit[name] = float(np.percentile(arm["miss"][arm["pt"] >= self.out[1] - 1e-3], 95))
            with open(f"{getattr(args, name)}.rtk", encoding="utf-8") as lines:
                rows = np.array([[float(v) for v in line.split()[1:5]] for line in lines if line[0] != "%"])
            self.fixes[name] = rows[:, 0] - self.t0, (rows[:, 1:4] - self.origin) @ self.to_enu.T

    @staticmethod
    def by_distance(line: np.ndarray, step: float) -> np.ndarray:
        keep = [0]
        for i, p in enumerate(line):
            if np.hypot(*(p - line[keep[-1]])[:2]) >= step:
                keep.append(i)
        return line[keep] - [0, 0, ANTENNA_M]

    def views(self, name: str, times: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Target and distance of the camera per frame: both cars stay in view, all smooth."""
        gap = np.array([self.estimate(name, t) - self.at(t) for t in times])
        dist = np.log(np.maximum(NEAR, 1.75 * np.linalg.norm(gap, axis=1)))
        n = 18
        peak = np.pad(dist, n, mode="edge")
        peak = np.array([peak[i:i + 2 * n + 1].max() for i in range(len(dist))])
        kernel = np.hanning(2 * n + 1) / np.hanning(2 * n + 1).sum()
        smooth = lambda v: np.convolve(np.pad(v, n, mode="edge"), kernel, mode="valid")  # noqa: E731
        half = np.stack([smooth(gap[:, i] / 2) for i in range(3)], 1)
        return np.array([self.at(t) for t in times]) + half - [0, 0, ANTENNA_M], np.exp(smooth(peak))

    def pose(self, name: str, t: float) -> tuple[float, float, float]:
        """Roll, pitch and heading as estimated, the heading without the mounting angle."""
        arm = self.arms[name]
        att = [float(np.interp(t, arm["at"], arm["att"][:, i])) for i in (0, 1)]
        return att[0], att[1], self.true_pose(t)[2] + self.heading(name, t)[0]

    def true_pose(self, t: float) -> tuple[float, float, float]:
        turn = np.degrees(np.unwrap(np.radians(self.attitude[:, 2])))
        return tuple(float(np.interp(t, self.t, v)) for v in (self.attitude[:, 0], self.attitude[:, 1], turn))


def draw_mesh(d, project, eye, where, pose, scale: float, tint=None, ambient: float = 0.45) -> None:
    """The car; with `tint` only as a see-through shell of that colour."""
    rot = np.asarray(rot_body_to_enu(*pose))
    faces = []
    for face, colour in CAR:
        world = scale * face @ rot.T + where
        normal = np.cross(world[1] - world[0], world[2] - world[0])
        size = np.linalg.norm(normal)
        if size < 1e-9 or normal @ (eye - world.mean(0)) <= 0:
            continue
        q, z = project(world)
        shade = ambient + (1 - ambient) * max(0.0, float(normal @ LIGHT / size))
        faces.append((float(z.mean()), q, colour, shade))
    for _, q, colour, shade in sorted(faces, key=lambda f: -f[0]):
        if tint is None:
            d.polygon(pts(q), fill=TRUTH + (60,), outline=TRUTH + (230,), width=SS)
        else:
            body = mix(colour, tint, 0.72) if colour[2] > colour[0] + 40 else colour
            d.polygon(pts(q), fill=tuple(round(v * shade) for v in body) + (255,))


def ribbon(d, cam: Camera, line: np.ndarray, half: float, fill, edge) -> None:
    step = max(1, int(cam.dist / 90))
    line = line[::step]
    along = np.gradient(line[:, :2], axis=0)
    side = np.stack([-along[:, 1], along[:, 0]], 1) / np.maximum(np.linalg.norm(along, axis=1), 1e-9)[:, None] * half
    left, right = (np.column_stack([line[:, :2] + s * side, line[:, 2]]) for s in (1, -1))
    (a, za), (b, zb) = cam(left), cam(right)
    ok = (za > 0.1 * cam.dist) & (zb > 0.1 * cam.dist) & (za < 9 * cam.dist)
    ok[:-1] &= np.linalg.norm(np.diff(line[:, :2], axis=0), axis=1) < 12 * step  # the road file may jump
    for i in np.flatnonzero(ok[:-1] & ok[1:]):
        quad = np.stack([a[i], a[i + 1], b[i + 1], b[i]])
        if (quad.max(0) < 0).any() or (quad.min(0) > [CW * SS, PH * SS]).any():
            continue
        d.polygon(pts(quad), fill=fill)
        for e in (a, b):
            d.line(pts(e[i:i + 2]), fill=edge, width=SS)


def draw_panel(data: Drive, name: str, t: float, target, dist: float) -> Image.Image:
    img = Image.new("RGB", (CW * SS, PH * SS), (10, 14, 21))
    d = ImageDraw.Draw(img, "RGBA")
    cam, big = Camera(target, dist, data.azimuth), dist / NEAR
    dark = data.out[0] <= t < data.out[1]
    # ground grid, 1-2-5 spacing
    step = 10 ** math.floor(math.log10(dist / 3))
    step *= 5 if dist / 3 / step >= 5 else 2 if dist / 3 / step >= 2 else 1
    reach = 5 * dist
    for axis in (0, 1):
        for g in np.arange(math.ceil((target[axis] - reach) / step), (target[axis] + reach) / step) * step:
            s = np.linspace(-reach, reach, 41) + target[1 - axis]
            line = np.column_stack([np.full_like(s, g), s] if axis == 0 else [s, np.full_like(s, g)])
            q, z = cam(np.column_stack([line, np.full(len(s), target[2] - 0.05 * big)]))
            ok = z > 0.1 * dist
            if ok.sum() > 1:
                d.line(pts(q[ok]), fill=(60, 80, 115, 60), width=SS)
    wide = max(4.0, 0.012 * dist)
    ribbon(d, cam, data.road, wide, (52, 60, 78, 255), (104, 118, 146, 255))
    ribbon(d, cam, data.tunnel, wide, (98, 42, 54, 255), TUNNEL + (255,))
    # truth so far, the estimate's track, and RTK positions
    down = np.array([0, 0, ANTENNA_M])
    arm, col = data.arms[name], COLOURS[name]
    when, fixes = data.fixes[name]
    seen = (when <= t) & (when > (data.out[1] - 0.05 if t >= data.out[1] else t - 12))
    for p, z in zip(*cam(fixes[seen][::2] - down)):
        if z > 0.1 * dist:
            d.ellipse((p[0] - 3 * SS, p[1] - 3 * SS, p[0] + 3 * SS, p[1] + 3 * SS), fill=GNSS + (255,))
    k = (arm["pt"] > max(t - 90, data.out[0] - 12)) & (arm["pt"] <= t)
    q, z = cam(np.vstack([arm["enu"][k], data.estimate(name, t)]) - down)
    ok = z > 0.1 * dist
    if ok.sum() > 1:
        d.line(pts(q[ok]), fill=col + (235,), width=3 * SS, joint="curve")
    # portals of the drawn tunnel, far ones first
    along = np.gradient(data.tunnel[:, :2], axis=0)
    along /= np.maximum(np.linalg.norm(along, axis=1), 1e-9)[:, None]
    line, along = (v[::max(1, round(dist / NEAR) * 2)] for v in (data.tunnel, along))
    order = np.argsort(-cam(line)[1])
    for i in order:
        a = np.linspace(0, math.pi, 17)
        r = 1.25 * wide
        arch = np.column_stack([line[i, 0] - along[i, 1] * r * np.cos(a), line[i, 1] + along[i, 0] * r * np.cos(a), line[i, 2] + 1.1 * r * np.sin(a)])
        q, z = cam(arch)
        if z.min() > 0.1 * dist:
            d.line(pts(q), fill=TUNNEL + (210 if dark else 120,), width=3 * SS, joint="curve")
    true, est = data.at(t) - down, data.estimate(name, t) - down
    gap = float(np.linalg.norm(est - true))
    if gap > 0.35 * dist:  # so far apart that a line helps
        a, b = cam(np.stack([true, est]))[0]
        for s in np.arange(0, 1, 0.04):
            d.line(pts([a + s * (b - a), a + (s + 0.02) * (b - a)]), fill=col + (170,), width=2 * SS)
    for p, c in ((true, TRUTH), (est, col)):  # light pillars
        foot, top = cam(np.stack([p, p + [0, 0, 6.0 * big]]))[0]
        for w, alpha in ((9, 26), (5, 46), (2, 150)):
            d.line(pts([foot, top]), fill=c + (alpha,), width=w * SS)
    cars = [(true, data.true_pose(t), None), (est, data.pose(name, t), col)]
    for where, pose, tint in sorted(cars, key=lambda c: (c[2] is None, )):  # the shell of the truth on top
        draw_mesh(d, cam, cam.at, where, pose, big, tint)
    if gap > 0.35 * dist:
        for p, c, text in ((true, TRUTH, "TRUE CAR"), (est, col, "WHERE THE FILTER PUTS IT")):
            x, y = cam(p)[0] + [0, 62 * SS]
            f = font("bold", 19 * SS)
            half = d.textlength(text, font=f) / 2
            d.text((min(max(x, half + 12 * SS), CW * SS - half - 12 * SS), y), text, font=f, fill=c + (255,), anchor="mm")
    if dark:
        d.rectangle((0, 0, CW * SS, PH * SS), fill=(70, 6, 18, 46))
    return img.resize((CW, PH), Image.LANCZOS)


def draw_side(data: Drive, name: str, t: float) -> Image.Image:
    """The estimated car from its right side, pitch as estimated; white: the true slope."""
    w, h = SIDE
    img = Image.new("RGB", (w * SS, h * SS), (13, 18, 27))
    d = ImageDraw.Draw(img, "RGBA")
    pitch, true = data.pose(name, t)[1], data.true_pose(t)[1]
    mid, scale = np.array([w / 2, 84.0]) * SS, 26.0 * SS
    project = lambda p: (mid + np.stack([p[..., 1], -p[..., 2]], -1) * scale, -p[..., 0])  # noqa: E731
    for angle, col, width in ((true, TRUTH, 2), (pitch, COLOURS[name], 2)):
        a = math.radians(angle)
        v = np.array([math.cos(a), -math.sin(a)]) * (w / 2 - 10) * SS
        d.line(pts([mid - v, mid + v]), fill=col + (255,), width=width * SS)
    draw_mesh(d, project, np.array([1e3, 0.0, 200.0]), np.zeros(3), (0.0, pitch, 0.0), 1.0, COLOURS[name], 0.9)
    return img.resize(SIDE, Image.LANCZOS)


def strip(d, data: Drive, now: float) -> None:
    x0, y0, x1, y1 = STRIP
    t0, t1 = data.out[0] - 15.0, data.end
    X = lambda t: x0 + (np.asarray(t) - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    Y = lambda v: y1 - np.log10(np.clip(v, 0.1, 3000) / 0.1) / math.log10(3000 / 0.1) * (y1 - y0)  # noqa: E731
    d.rectangle(STRIP, fill=base.PANEL + (255,), outline=EDGE + (255,))
    d.rectangle((X(data.out[0]), y0, X(data.out[1]), y1), fill=(86, 36, 48, 150))
    for v, label in ((0.1, "10 cm"), (1, "1 m"), (10, "10 m"), (100, "100 m"), (1000, "1 km")):
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, x0 - 10, Y(v) - 11, label, font("regular", 18), MUTED + (255,))
    d.text((X(data.out[0]) + 10, y0 + 20), "no GNSS for 60 s", font=font("bold", 18), fill=(255, 170, 175, 255))
    for v in (-60, -40, -20, 0, 20, 40):
        centre(d, y1 + 5, f"{v:+d} s" if v else "GNSS back", font("regular", 18), MUTED + (255,), float(X(data.out[1] + v)))
    for name, col in COLOURS.items():
        arm = data.arms[name]
        k = (arm["pt"] >= t0) & (arm["pt"] <= now)
        if k.sum() > 1:
            d.line(pts(np.stack([X(arm["pt"][k]), Y(arm["miss"][k])], 1)), fill=col + (255,), width=4)
    d.line((X(now), y0, X(now), y1), fill=FG + (160,), width=2)
    d.text((x0, y0 - 27), "3D position error, log scale", font=font("bold", 19), fill=FG + (255,))


def drive_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    frame = min(int(k * len(scene["times"])), len(scene["times"]) - 1)
    t, rate = float(scene["times"][frame]), (scene["t1"] - scene["t0"]) / scene["length"]
    dark = data.out[0] <= t < data.out[1]
    img = Image.new("RGB", (W, H), BG)
    for i, name in enumerate(LABELS):
        target, dist = scene["views"][name]
        img.paste(draw_panel(data, name, t, target[frame], float(dist[frame])), (i * CW, TOP))
        img.paste(draw_side(data, name, t), (i * CW + 14, TOP + PH - SIDE[1] - 44))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 64), [text for since, text in scene["captions"] if t - data.out[1] >= since][-1], font=font("regular", 26), fill=(190, 199, 214, 255))
    right_text(d, W - 40, 22, f"true speed {3.6 * data.speed[data.index(t)]:.0f} km/h   ×{rate:.1f}", font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, arm, col = i * CW, data.arms[name], COLOURS[name]
        d.line((x, TOP, x, TOP + PH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 14, TOP + 12, x + 420, TOP + 184), 12, fill=(11, 15, 22, 225))
        d.text((x + 28, TOP + 18), LABELS[name], font=font("bold", 26), fill=col + (255,))
        d.text((x + 28, TOP + 50), metres(data.error(name, t)), font=font("bold", 62), fill=FG + (255,))
        d.text((x + 28, TOP + 122), "from the true position", font=font("regular", 19), fill=MUTED + (255,))
        d.text((x + 28, TOP + 148), f"believes {3.6 * np.interp(t, arm['speed_t'], arm['speed']):.0f} km/h", font=font("bold", 23), fill=FG + (255,))
        text, tone = ("NO GNSS", (200, 60, 75)) if dark else (f"GNSS BACK FOR {t - data.out[1]:.0f} s", (50, 125, 90)) if t >= data.out[1] else ("GNSS", (50, 125, 90))
        w = d.textlength(text, font=font("bold", 26))
        d.rounded_rectangle((x + CW - w - 48, TOP + 14, x + CW - 14, TOP + 60), 10, fill=tone + (255,))
        d.text((x + CW - w - 31, TOP + 21), text, font=font("bold", 26), fill=FG + (255,))
        sx, sy = x + 14, TOP + PH - SIDE[1] - 44
        d.rectangle((sx, sy, sx + SIDE[0], sy + SIDE[1] + 30), outline=EDGE + (255,), width=2)
        d.rectangle((sx + 1, sy + SIDE[1], sx + SIDE[0] - 1, sy + SIDE[1] + 29), fill=(13, 18, 27, 255))
        d.text((sx + 10, sy + SIDE[1] + 2), f"slope {data.pose(name, t)[1]:+.1f}°", font=font("bold", 20), fill=col + (255,))
        right_text(d, sx + SIDE[0] - 10, sy + SIDE[1] + 2, f"true {data.true_pose(t)[1]:+.1f}°", font("bold", 20), TRUTH + (255,))
        right_text(d, x + CW - 18, TOP + PH - 30, "white: truth   colour: estimate   yellow: GNSS   cars not to scale from afar",
                   font("regular", 17), (160, 170, 188, 255))
    strip(d, data, t)
    d.text((40, H - 32), CREDIT, font=font("regular", 17), fill=MUTED + (255,))
    return img


def intro_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 340, "Out of the tunnel", font("bold", 104), FG + (255,))
    centre(d, 490, "One filter is lost. The other knows where it is.", font("regular", 48), COLOURS["after"] + (255,))
    centre(d, 630, "Tokyo  ·  a real drive, its GNSS taken out for 60 seconds  ·  GNSS + IMU, no camera, no wheel sensor", font("regular", 28), MUTED + (255,))
    centre(d, H - 46, CREDIT, font("regular", 19), MUTED + (255,))
    return img


def end_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 40, "Same data, four options more", font("bold", 56), FG + (255,))
    centre(d, 112, "3D position error that 95 % of the 60 s after the exit stay below", font("regular", 28), MUTED + (255,))
    xs = (1230, 1600)
    for x, (name, text) in zip(xs, (("before", "WITHOUT"), ("after", "WITH"))):
        centre(d, 172, text, font("bold", 30), COLOURS[name] + (255,), x)
    rows = [("This tunnel", *(metres(data.exit[n]) for n in LABELS)), *STUDY]
    for i, (label, *values) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.45 * i))), 218 + 92 * i
        d.line((190, y - 4, 1730, y - 4), fill=faded(EDGE, a), width=2)
        d.text((190, y + 22), label, font=font("bold", 33), fill=faded(FG, a))
        for x, name, value in zip(xs, LABELS, values):
            centre(d, y + 12, value, font("bold", 50), faded(COLOURS[name], a), x)
    centre(d, 706, "gnss fuse ... --preset vehicle-attitude", font("bold", 29), FG + (255,))
    for i, text in enumerate(OPTIONS):
        centre(d, 746 + 40 * i, text, font("bold", 29), COLOURS["after"] + (255,))
    for i, text in enumerate((
            "This tunnel was picked because it shows the effect well. All tunnels are simulated: observations left out of real drives.",
            "39 of the 399 tunnels got worse by a quarter or more. Tuned on these data, not yet tested on new ones. Off by default.")):
        centre(d, 846 + 36 * i, text, font("regular", 25), (190, 199, 214, 255))
    centre(d, 940, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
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
    parser.add_argument("--outage", type=span, required=True, help="from:to, tow")
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = Drive(args)
    back = data.out[1]
    scenes = [dict(kind="intro", length=4.0),
              dict(kind="drive", t0=data.out[0] - 12.0, t1=back + 0.5, length=15.0, title="Into the dark",
                   captions=[(-1e9, "The car stops with centimetre positions"), (-60, "GNSS is gone. Only the IMU is left"),
                             (-37, "The car pulls away. Left the push is taken for a slope, and the speed falls behind"),
                             (-20, "Right the vibration tells that the car is moving, so the slope stays right")]),
              dict(kind="drive", t0=back - 2.0, t1=back + 16.0, length=14.0, title="Out of the tunnel",
                   captions=[(-1e9, "60 seconds without GNSS"), (0.0, "GNSS is back. Left its positions look impossible and are refused. Right they are taken"),
                             (6.0, "Left the estimate runs away. Right it stays on the car")]),
              dict(kind="drive", t0=back + 16.0, t1=data.end, length=10.0, title="The way back",
                   captions=[(-1e9, "Left the positions get through late and pull the estimate back slowly")]),
              dict(kind="end", length=11.0)]
    for scene in scenes:
        if scene["kind"] == "drive":
            scene["times"] = np.linspace(scene["t0"], scene["t1"], round(scene["length"] * FPS))
            scene["views"] = {name: data.views(name, scene["times"]) for name in LABELS}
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
