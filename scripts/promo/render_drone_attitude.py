#!/usr/bin/env python3
"""Render a video of `gnss multi-antenna`: a simulated drone, the phases at its four antennas and five attitude methods.

    python3 scripts/promo/render_drone_attitude.py --radio <flight> --few <flight> --nav-obs vis.csv --errors errors.json \\
        --output drone_attitude.mp4

--radio is a flight whose signals went through `gnss signal-sim` and `gnss signal-rx`, --few one of the 4-satellite
flights of scripts/analysis/compare_drone_attitude.py, --errors the errors.json of all its flights (docs/multi_antenna_attitude.md).
A flight directory holds truth.csv, flight.json, 0.obs ... 3.obs and one CSV per method.  --nav-obs is the CSV of
`gnss visibility`, for the directions of the satellites.  Needs Pillow, NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import csv
import json
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "analysis")]

import compare_drone_attitude as cda  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, W, centre, faded, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402

LAMBDA = 299792458.0 / 1575.42e6
PANEL, EDGE, TRUTH = (15, 20, 30), (48, 56, 70), (235, 240, 248)
METHODS = {  # name in the comparison: label, colour, file name in the radio-level flight
    "antennas+imu": ("4 ANTENNAS + IMU", (70, 225, 190), "joint_imu"),
    "2 antennas+imu": ("2 ANTENNAS + IMU", (105, 165, 255), "two_imu"),
    "1 antenna+imu": ("1 ANTENNA + IMU", (255, 200, 80), "one_imu"),
    "antennas": ("4 ANTENNAS, NO IMU", (205, 145, 255), "joint"),
    "pairs": ("PAIR BY PAIR, NO IMU", (255, 120, 90), "pairs"),
}
ANTENNA = ((70, 225, 190), (255, 200, 80), (105, 165, 255), (255, 130, 170))
SKY = (0, 96, 1150, 690)      # x0, y0, x1, y1
DIALS = (1150, 96, 1920, 690)
CELL_Y, CELL_H = 690, 200
STRIP = (110, 922, 1890, 1030)
SS, MAGNIFY, GAP_S = 2, 10.0, 0.15
CREDIT = "Simulated flight and signals (GPS L1), no real drone. Simulated, solved and drawn with libgnss++."
NED2ENU = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]])
FLU = np.diag([1.0, -1.0, -1.0])


def turn(vector_deg) -> np.ndarray:
    v = np.radians(np.asarray(vector_deg, float))
    a = np.linalg.norm(v)
    if a < 1e-12:
        return np.eye(3)
    x, y, z = v / a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def read_obs(path: Path, begin: float) -> list[dict]:
    """[seconds since begin, {satellite: (carrier phase, C/N0)}] of one antenna, GPS time of day as in the files."""
    out = []
    for line in path.read_text().split("END OF HEADER", 1)[1].splitlines()[1:]:
        if line[:1] == ">":
            p = line.split()
            day = (int(p[4]) * 60 + int(p[5])) * 60 + float(p[6])
            out.append((day - begin % 86400, {}))
        elif line[:1] == "G" and line[19:33].strip():
            out[-1][1][line[:3]] = (float(line[19:33]), float(line[51:65]))
    return out


class Flight:
    def __init__(self, folder: Path, directions: dict, radio: bool) -> None:
        truth = np.genfromtxt(folder / "truth.csv", delimiter=",", names=True)
        self.begin, self.t = truth["tow"][0], truth["tow"] - truth["tow"][0]
        ned = cda.rotation(truth["roll_deg"], truth["pitch_deg"], truth["heading_deg"])
        self.rot = NED2ENU @ ned @ FLU  # body forward-left-up to east-north-up
        self.tilt = np.degrees(np.arccos(np.clip(self.rot[:, 2, 2], -1, 1)))
        self.places = np.array(json.loads((folder / "flight.json").read_text())["antennas_m"])
        self.arms = {}
        for name, (_, _, short) in METHODS.items():
            path = folder / f"{short if radio else name.replace(' ', '_')}.csv"
            a = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
            i = np.rint((a["tow"] - self.begin) / (self.t[1] - self.t[0])).astype(int)
            a, i = a[i < len(self.t)], i[i < len(self.t)]
            e = cda.rotation(a["roll_deg"], a["pitch_deg"], a["heading_deg"]) @ ned[i].transpose(0, 2, 1)
            vee = np.stack([e[:, 2, 1] - e[:, 1, 2], e[:, 0, 2] - e[:, 2, 0], e[:, 1, 0] - e[:, 0, 1]], 1) / 2
            size = np.linalg.norm(vee, axis=1)
            angle = np.arctan2(size, (np.trace(e, axis1=1, axis2=2) - 1) / 2)
            vector = np.degrees(vee * (angle / np.maximum(size, 1e-12))[:, None]) @ NED2ENU.T
            scored = cda.errors(path, folder / "truth.csv")
            self.arms[name] = dict(t=a["tow"] - self.begin, angle=np.degrees(angle), vector=vector,
                                   p95=np.percentile(scored["angle"], 95), share=len(scored["angle"]) / scored["epochs"],
                                   wrong=sum(v > cda.WRONG_DEG for v in scored["angle"]))
        obs = [read_obs(folder / f"{k}.obs", self.begin) for k in range(len(self.places))]
        common = sorted(set.intersection(*({round(t, 2) for t, _ in o} for o in obs)))
        self.obs_t = np.array(common)
        tables = [{round(t, 2): sats for t, sats in o} for o in obs]
        self.obs = [[table[t] for table in tables] for t in common]
        seen = {s for epoch in self.obs for sats in epoch for s in sats}
        self.sats = {s: directions[s] for s in sorted(directions, key=lambda s: -directions[s][2]) if s in seen}

    def index(self, t: float) -> int:
        return int(np.clip(round(t / (self.t[1] - self.t[0])), 0, len(self.t) - 1))

    def epoch(self, t: float) -> int:
        return int(np.clip(np.searchsorted(self.obs_t, t + 1e-6) - 1, 0, len(self.obs_t) - 1))

    def miss(self, name: str, t: float):
        """Error of a method as a rotation vector (deg, ENU) between its epochs; None without a recent answer."""
        arm = self.arms[name]
        i = np.searchsorted(arm["t"], t + 1e-6) - 1
        if i < 0 or t - arm["t"][i] > GAP_S:
            return None
        if i + 1 < len(arm["t"]) and arm["t"][i + 1] - arm["t"][i] < GAP_S:
            k = (t - arm["t"][i]) / (arm["t"][i + 1] - arm["t"][i])
            if abs(arm["angle"][i + 1] - arm["angle"][i]) < 5:
                return arm["vector"][i] * (1 - k) + arm["vector"][i + 1] * k
        return arm["vector"][i]

    def phases(self, i: int, rot: np.ndarray):
        """Per satellite and antenna 2.. : phase against antenna 1 and the highest satellite, measured and expected (cycles)."""
        epoch = self.obs[i]
        ref = next((s for s in self.sats if all(s in sats for sats in epoch)), None)
        out = {}
        for s, u in self.sats.items():
            if ref is None or s == ref:
                continue
            for k in range(1, len(epoch)):
                if not all(x in epoch[j] for x in (s, ref) for j in (0, k)):
                    continue
                measured = (epoch[k][s][0] - epoch[0][s][0]) - (epoch[k][ref][0] - epoch[0][ref][0])
                out[s, k] = measured, -(u - self.sats[ref]) @ rot @ (self.places[k] - self.places[0]) / LAMBDA
        return ref, out


class View:
    """Parallel projection of east, north, up from azimuth `az` and `el` degrees above the horizon."""

    def __init__(self, az: float, el: float, cx: float, cy: float, scale: float) -> None:
        a, e = np.radians([az, el])
        back = np.array([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)])
        right = np.array([-np.cos(a), np.sin(a), 0.0])
        self.axes, self.at, self.scale = np.stack([right, np.cross(back, right), back]), np.array([cx, cy]), scale

    def __call__(self, p):
        q = np.asarray(p, float) @ self.axes.T
        return self.at + q[..., :2] * [self.scale, -self.scale], q[..., 2]


def circle(d, xy, r, **kw) -> None:
    d.ellipse((xy[0] - r, xy[1] - r, xy[0] + r, xy[1] + r), **kw)


def ring(centre_, a, b, r, n=30, lo=0.0, hi=2 * np.pi):
    s = np.linspace(lo, hi, n)[:, None]
    return np.asarray(centre_) + r * (np.cos(s) * a + np.sin(s) * b)


def draw_drone(d, view: View, rot, places, spin: float, width: float, colour=None) -> None:
    """Four arms with rotors, an antenna above each rotor hub; `colour` alone draws it as lines."""
    fwd, left, up = rot.T
    hubs = places @ rot.T
    if colour is not None:
        for h in hubs:
            d.line(pts(view(np.stack([0 * h, h]))[0]), fill=colour, width=round(3 * width))
            d.line(pts(view(ring(h, fwd, left, 0.115, 24))[0]), fill=colour, width=round(2 * width))
        d.line(pts(view(np.stack([0 * fwd, 0.27 * fwd]))[0]), fill=colour, width=round(3 * width))
        d.line(pts(view(np.stack([0 * up, 0.13 * up]))[0]), fill=colour, width=round(3 * width))
        return
    for i in np.argsort(view(hubs)[1]):
        h = hubs[i]
        d.line(pts(view(np.stack([-0.02 * up, h - 0.02 * up]))[0]), fill=(92, 104, 126, 255), width=round(11 * width))
        d.line(pts(view(np.stack([-0.02 * up, h - 0.02 * up]))[0]), fill=(150, 164, 188, 255), width=round(4 * width))
    seen_from_above = view(up)[1] > 0
    for z in np.linspace(-0.05, 0.03, 49)[:: 1 if seen_from_above else -1]:
        col = (104, 120, 148, 255) if z > 0.029 else (56 + int(200 * (z + 0.05)), 66 + int(220 * (z + 0.05)), 86 + int(260 * (z + 0.05)), 255)
        box = np.array([[0.13, 0.05], [0.13, -0.05], [0.05, -0.075], [-0.12, -0.06], [-0.12, 0.06], [0.05, 0.075]])
        d.polygon(pts(view(box[:, :1] * fwd + box[:, 1:] * left + z * up)[0]), fill=col)
    d.line(pts(view(np.stack([0.06 * fwd + 0.03 * up, 0.13 * fwd + 0.03 * up]))[0]), fill=(255, 90, 90, 255), width=round(6 * width))
    for i in np.argsort(view(hubs)[1]):
        h, a = hubs[i], spin * (1 if i % 2 else -1)
        blade = np.cos(a) * fwd + np.sin(a) * left
        d.polygon(pts(view(ring(h, fwd, left, 0.115))[0]), fill=(150, 180, 220, 46), outline=(160, 185, 220, 120))
        d.line(pts(view(np.stack([h - 0.112 * blade, h + 0.112 * blade]))[0]), fill=(205, 220, 240, 150), width=round(4 * width))
        top = h + 0.045 * up
        d.line(pts(view(np.stack([h, top]))[0]), fill=(205, 215, 230, 255), width=round(5 * width))
        for z in np.linspace(0, 0.016, 16)[:: 1 if seen_from_above else -1]:
            shade = 1.0 if z > 0.015 else 0.62
            d.polygon(pts(view(ring(top + z * up, fwd, left, 0.036))[0]), fill=tuple(int(shade * v) for v in ANTENNA[i % 4]) + (255,))


def strength(cn0: float) -> tuple:
    """Red at 32 dB-Hz and less, blue-white at 44 and more."""
    k = float(np.clip((cn0 - 32) / 12, 0, 1))
    return tuple(int(a * (1 - k) + b * k) for a, b in zip((255, 84, 84), (150, 215, 255)))


def draw_sky(flight: Flight, t: float, az: float) -> Image.Image:
    x0, y0, x1, y1 = SKY
    img = Image.new("RGB", ((x1 - x0) * SS, (y1 - y0) * SS), (9, 13, 21))
    d = ImageDraw.Draw(img, "RGBA")
    view = View(az, 24.0, 575 * SS, 425 * SS, 385 * SS)
    e, n, u = np.eye(3)
    for el in (0, 30, 60):
        a = np.radians(el)
        line = pts(view(ring(np.sin(a) * u, e, n, np.cos(a), 121))[0])
        if el == 0:
            d.polygon(line, fill=(30, 42, 62, 120))
        d.line(line, fill=(62, 76, 100, 255 if el == 0 else 130), width=2 * SS)
    for name, v in (("N", n), ("E", e), ("S", -n), ("W", -e)):
        p = view(1.06 * v)[0]
        d.text((p[0], p[1]), name, font=font("bold", 20 * SS), fill=MUTED + (255,), anchor="mm")
    i, rot = flight.epoch(t), flight.rot[flight.index(t)]
    craft = View(az, 24.0, 575 * SS, 425 * SS, 470 * SS)
    labels = []
    for s, direction in flight.sats.items():
        level = [sats[s][1] for sats in flight.obs[i] if s in sats]
        p, _ = view(direction)
        base = view(0 * u)[0]
        lost = len(level) < len(flight.places)
        col = (120, 126, 140) if not level else strength(np.mean(level))
        a, b = p + 0.07 * (base - p), p + 0.80 * (base - p)
        if lost:
            for k in np.arange(0, 1, 0.05):
                d.line(pts([a + k * (b - a), a + (k + 0.02) * (b - a)]), fill=col + (150,), width=2 * SS)
        else:
            d.line(pts([a, b]), fill=col + (60,), width=2 * SS)
            side = np.array([-(b - a)[1], (b - a)[0]]) / np.linalg.norm(b - a)
            for k in (np.arange(0, 1, 0.125) + 0.45 * t) % 1.0:  # wave fronts on their way down
                c, w = a + k * (b - a), (5 + 7 * k) * SS
                d.line(pts([c - w * side, c + w * side]), fill=col + (int(230 * min(1, 5 * k, 5 * (1 - k))),), width=3 * SS)
        d.rectangle((p[0] - 7 * SS, p[1] - 7 * SS, p[0] + 7 * SS, p[1] + 7 * SS), fill=col + (255,))
        for side in (-1, 1):
            q = sorted((p[0] + side * 9 * SS, p[0] + side * 23 * SS))
            d.rectangle((q[0], p[1] - 5 * SS, q[1], p[1] + 5 * SS), outline=col + (255,), width=2 * SS)
        text = f"{s} lost on {len(flight.places) - len(level)} of {len(flight.places)}" if lost and level else f"{s} lost" if lost else f"{s}  {np.mean(level):.0f}"
        labels.append((p, text, col, 23 if lost else -23))
    draw_drone(d, craft, rot, flight.places, 47.0 * t, SS)
    img = img.resize((x1 - x0, y1 - y0), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    for p, text, col, below in labels:
        d.text((p[0] / SS, p[1] / SS + below), text, font=font("bold", 17), fill=col + (255,), anchor="mm")
    return img


def draw_dials(flight: Flight, t: float) -> Image.Image:
    x0, y0, x1, y1 = DIALS
    w, h = x1 - x0, y1 - y0
    img = Image.new("RGB", (w * SS, h * SS), PANEL)
    d = ImageDraw.Draw(img, "RGBA")
    i = flight.epoch(t)
    now = float(flight.obs_t[i])
    miss = flight.miss("antennas+imu", now)
    rot = flight.rot[flight.index(now)]
    ref, table = flight.phases(i, rot if miss is None else turn(miss) @ rot)
    rows = [s for s in flight.sats if s != (ref or next(iter(flight.sats)))]
    top, step = 92, min(98.0, (h - 128) / len(rows))
    r = min(38.0, step / 2 - 4)
    cols = [250 + 200 * k for k in range(len(flight.places) - 1)]
    texts, residuals = [], []
    for j, s in enumerate(rows):
        y = top + step * (j + 0.5)
        ok = any((s, k) in table for k in range(1, len(flight.places)))
        texts.append((40, y, s, 26, FG if ok else MUTED, "lm"))
        texts.append((102, y, "" if ok else "lost", 20, MUTED, "lm"))
        for k, x in enumerate(cols, 1):
            c = np.array([x, y]) * SS
            circle(d, c, r * SS, fill=(9, 13, 21, 255), outline=(70, 82, 104, 255), width=2 * SS)
            if (s, k) not in table:
                continue
            measured, expected = table[s, k]
            off = measured - expected - round(measured - expected)
            hand = lambda v: np.array([np.sin(2 * np.pi * v), -np.cos(2 * np.pi * v)])  # noqa: E731
            if miss is not None:
                residuals.append(off * LAMBDA * 1000)
                d.line(pts([c, c + (r - 3) * SS * hand(expected)]), fill=TRUTH + (255,), width=3 * SS)
            circle(d, c + (r - 6) * SS * hand(measured), 6 * SS, fill=ANTENNA[k] + (255,))
    img = img.resize((w, h), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), "Carrier phase at each antenna, against antenna 1", font=font("bold", 23), fill=FG + (255,))
    d.text((40, 44), "dot: measured   hand: what the solved attitude expects   one turn: 19 cm", font=font("regular", 18), fill=MUTED + (255,))
    for k, x in enumerate(cols, 1):
        circle(d, (x - 52, 80), 7, fill=ANTENNA[k] + (255,))
        d.text((x - 38, 80), f"antenna {k + 1}", font=font("bold", 18), fill=FG + (255,), anchor="lm")
    for x, y, text, size, col, anchor in texts:
        d.text((x, y), text, font=font("bold", size), fill=col + (255,), anchor=anchor)
    if residuals:
        text = f"{len(residuals)} phases, one attitude: they agree to {np.sqrt(np.mean(np.square(residuals))):.0f} mm RMS"
        d.text((w / 2, h - 16), text, font=font("bold", 20), fill=METHODS["antennas+imu"][1] + (255,), anchor="mm")
    return img


def draw_cell(flight: Flight, name: str, t: float, az: float, w: int) -> Image.Image:
    label, col, _ = METHODS[name]
    img = Image.new("RGB", (w * SS, CELL_H * SS), BG)
    d = ImageDraw.Draw(img, "RGBA")
    rot, miss = flight.rot[flight.index(t)], flight.miss(name, t)
    view = View(az, 24.0, (w - 92) * SS, 118 * SS, 190 * SS)
    draw_drone(d, view, rot, flight.places, 0, SS * 0.8, TRUTH + (190,))
    if miss is not None:
        size = np.linalg.norm(miss)
        shown = size if size > cda.WRONG_DEG else MAGNIFY * size
        draw_drone(d, view, turn(miss / max(size, 1e-9) * shown) @ rot, flight.places, 0, SS * 0.8, col + (255,))
    img = img.resize((w, CELL_H), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    d.text((18, 12), label, font=font("bold", 21), fill=col + (255,))
    if miss is None:
        d.text((18, 62), "no answer", font=font("bold", 30), fill=MUTED + (255,))
    else:
        bad = np.linalg.norm(miss) > cda.WRONG_DEG
        d.text((18, 48), f"{np.linalg.norm(miss):.1f}°", font=font("bold", 54), fill=((255, 80, 80) if bad else FG) + (255,))
        d.text((18, 116), "WRONG, drawn as is" if bad else "off now", font=font("bold" if bad else "regular", 20), fill=((255, 80, 80) if bad else MUTED) + (255,))
    d.text((18, 160), f"p95 of the flight {flight.arms[name]['p95']:.1f}°", font=font("regular", 18), fill=MUTED + (255,))
    return img


def strip(d, flight: Flight, t: float, t0: float, t1: float, top: float) -> None:
    x0, y0, x1, y1 = STRIP
    X = lambda v: x0 + (np.asarray(v) - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    Y = lambda v: y1 - np.minimum(v, top) / top * (y1 - y0)  # noqa: E731
    d.rectangle(STRIP, fill=PANEL + (255,), outline=EDGE + (255,))
    for v in np.linspace(0, top, 3):
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255))
        right_text(d, x0 - 10, Y(v) - 11, f"{v:.0f}°", font("regular", 18), MUTED + (255,))
    for v in np.arange(np.ceil(t0 / 5) * 5, t1 - 0.5, 5):
        d.text((float(X(v)), y1 + 12), f"{v:.0f} s", font=font("regular", 16), fill=MUTED + (255,), anchor="mm")
    for name in reversed(METHODS):
        arm, col = flight.arms[name], METHODS[name][1]
        k = np.flatnonzero((arm["t"] >= t0) & (arm["t"] <= t))
        for part in np.split(k, np.flatnonzero(np.diff(arm["t"][k]) > GAP_S) + 1) if len(k) else ():
            line = np.stack([X(arm["t"][part]), Y(arm["angle"][part])], 1)
            if len(part) > 1:
                d.line(pts(line), fill=col + (255,), width=4 if name == "antennas+imu" else 2)
            else:
                circle(d, line[0], 2, fill=col + (255,))
        for v in k[arm["angle"][k] > cda.WRONG_DEG]:
            circle(d, (float(X(arm["t"][v])), float(Y(arm["angle"][v]))), 7, fill=col + (255,), outline=FG + (255,))
    d.line((float(X(t)), y0, float(X(t)), y1), fill=FG + (140,), width=2)


def flight_frame(data, scene: dict, k: float) -> Image.Image:
    flight, t = data[scene["flight"]], scene["t0"] + k * (scene["t1"] - scene["t0"])
    az = scene["az"] + 1.2 * k * scene["length"]
    img = Image.new("RGB", (W, H), BG)
    img.paste(draw_sky(flight, t, az), SKY[:2])
    img.paste(draw_dials(flight, t), DIALS[:2])
    w = W // len(METHODS)
    for i, name in enumerate(METHODS):
        img.paste(draw_cell(flight, name, t, az, w), (i * w, CELL_Y))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 10), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 58), [text for since, text in scene["captions"] if t >= since][-1], font=font("regular", 25), fill=MUTED + (255,))
    right_text(d, W - 40, 20, f"tilt {flight.tilt[flight.index(t)]:.0f}°   {t:.0f} s", font("bold", 34), FG + (255,))
    d.text((24, 110), "Signal at the drone, dB-Hz", font=font("bold", 20), fill=FG + (255,))
    for i in range(120):
        d.line((24 + i, 142, 24 + i, 152), fill=strength(32 + 12 * i / 119) + (255,))
    d.text((24, 156), "32", font=font("regular", 16), fill=MUTED + (255,))
    right_text(d, 144, 156, "44", font("regular", 16), MUTED + (255,))
    for i in range(len(METHODS) + 1):
        d.line((i * w, CELL_Y, i * w, CELL_Y + CELL_H), fill=EDGE + (255,), width=2)
    d.line((0, CELL_Y, W, CELL_Y), fill=EDGE + (255,), width=2)
    d.line((0, CELL_Y + CELL_H, W, CELL_Y + CELL_H), fill=EDGE + (255,), width=2)
    d.line((DIALS[0], DIALS[1], DIALS[0], DIALS[3]), fill=EDGE + (255,), width=2)
    d.text((STRIP[0], STRIP[1] - 27), f"Angle between solved and true attitude (cut at {scene['top']:.0f}°)", font=font("bold", 18), fill=FG + (255,))
    right_text(d, STRIP[2], STRIP[1] - 27, f"Drones above: white is the truth, errors are drawn {MAGNIFY:.0f} times larger", font("regular", 18), MUTED + (255,))
    strip(d, flight, t, scene["t0"], scene["t1"], scene["top"])
    d.text((40, H - 32), f"{CREDIT}  {scene['note']}", font=font("regular", 16), fill=MUTED + (255,))
    return img


def intro_frame(data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W * SS, H * SS), BG)
    d = ImageDraw.Draw(img, "RGBA")
    flight, t = data["radio"], 14.0 + k * scene["length"]
    draw_drone(d, View(40 + 14 * k * scene["length"], 18, W * SS / 2, 700 * SS, 950 * SS), flight.rot[flight.index(t)], flight.places, 47 * t, SS * 1.7)
    img = img.resize((W, H), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 110, "Which way is it tilted?", font("bold", 88), FG + (255,))
    centre(d, 232, "Four antennas on a drone, 40 cm apart, ask the radio waves", font("regular", 44), METHODS["antennas+imu"][1] + (255,))
    centre(d, H - 46, CREDIT, font("regular", 19), MUTED + (255,))
    return img


def why_frame(data, scene: dict, k: float) -> Image.Image:
    """Two antennas on a bar and the wave of one satellite from straight above, to scale."""
    img = Image.new("RGB", (W * SS, H * SS), BG)
    d = ImageDraw.Draw(img, "RGBA")
    s = k * scene["length"]
    tilt = 24.0 * np.sin(2 * np.pi * max(0.0, s - 1.6) / 6.4) * ease((s - 1.6) / 1.0)
    px, mid = 1500 * SS, np.array([620, 640]) * SS  # pixels a metre
    wave = LAMBDA * px
    phase = 0.35 * s
    for y in range(215 * SS, 930 * SS, SS):  # the wave itself: bright at its crests, which are the lines
        level = 0.5 + 0.5 * np.cos(2 * np.pi * ((y - mid[1]) / wave - phase))
        d.line((190 * SS, y, 1050 * SS, y), fill=(60, 110, 190, int(110 * level)), width=SS)
    for j in range(-1, 6):
        y = mid[1] + ((j + phase) - 3) * wave
        if 215 * SS < y < 930 * SS:
            d.line((190 * SS, y, 1050 * SS, y), fill=(110, 170, 255, 150), width=4 * SS)
    a = np.radians(tilt)
    ends = [mid + side * 0.2 * px * np.array([np.cos(a), np.sin(a)]) for side in (-1, 1)]
    d.line(pts(ends), fill=(150, 164, 188, 255), width=12 * SS)
    for c, col in zip(ends, (ANTENNA[0], ANTENNA[1])):
        d.line((c[0], mid[1], c[0], c[1]), fill=col + (150,), width=3 * SS)
        circle(d, c, 17 * SS, fill=col + (255,))
    for x, c, col in ((1290, ends[0], ANTENNA[0]), (1620, ends[1], ANTENNA[1])):
        v = 2 * np.pi * (phase - (c[1] - mid[1]) / wave)
        circle(d, (x * SS, 450 * SS), 120 * SS, fill=PANEL + (255,), outline=(90, 104, 130, 255), width=4 * SS)
        d.line((x * SS, 450 * SS, (x + 104 * np.sin(v)) * SS, (450 - 104 * np.cos(v)) * SS), fill=col + (255,), width=9 * SS)
    img = img.resize((W, H), Image.LANCZOS)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 54, "A tilt moves one antenna into another part of the wave", font("bold", 54), FG + (255,))
    centre(d, 134, "GPS waves are 19 cm long, and a receiver reads their phase to millimetres", font("regular", 32), MUTED + (255,))
    height = 1000 * 0.4 * np.sin(np.radians(tilt))
    centre(d, 600, "phase at each antenna", font("regular", 26), MUTED + (255,), 1455)
    centre(d, 672, f"tilt {abs(tilt):.0f}°", font("bold", 64), FG + (255,), 1455)
    centre(d, 756, f"{abs(height):.0f} mm between the antennas", font("bold", 36), METHODS["antennas+imu"][1] + (255,), 1455)
    centre(d, 812, f"= {abs(height) / 1000 / LAMBDA:.2f} waves", font("regular", 34), FG + (255,), 1455)
    centre(d, 960, "1° of tilt is 7 mm. Whole waves cannot be told apart, so many satellites must agree on one attitude.", font("regular", 30), FG + (255,))
    centre(d, H - 46, "To scale: antennas 40 cm apart, satellite straight above, the wave slowed down.", font("regular", 19), MUTED + (255,))
    return img


CONDITION = {"open sky": "Open sky", "open sky, aggressive": "Aggressive flying", "open sky, hovering": "Hovering", "strong reflections": "Strong reflections",
             "5 satellites": "5 satellites", "4 satellites": "4 satellites", "small frame (0.2 m)": "Small frame, 20 cm", "6 antennas": "6 antennas"}


def end_frame(data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 36, "80 simulated flights: angle error, 95 % of the time below", font("bold", 50), FG + (255,))
    xs = [590 + 272 * i for i in range(len(METHODS))]
    heads = (("ALL ANTENNAS", "+ IMU"), ("2 ANTENNAS", "+ IMU"), ("1 ANTENNA", "+ IMU"), ("ALL ANTENNAS", "no IMU"), ("PAIR BY PAIR", "no IMU"))
    for x, head, (_, col, _) in zip(xs, heads, METHODS.values()):
        for j, text in enumerate(head):
            centre(d, 122 + 30 * j, text, font("bold", 25), col + (255,), x)
    for i, (key, label) in enumerate(CONDITION.items()):
        a, y = ease((k * scene["length"] - 0.25 * i) / 0.6), 196 + 72 * i
        d.line((90, y, 1830, y), fill=faded(EDGE, a), width=2)
        d.text((90, y + 18), label, font=font("bold", 30), fill=faded(FG, a))
        values = [data["table"][key][n] for n in METHODS]
        for x, (v, wrong), (_, col, _) in zip(xs, values, METHODS.values()):
            best = v == min(q for q, _ in values)
            centre(d, y + (12 if best else 16), f"{v:.2f}°", font("bold" if best else "regular", 38 if best else 32), faded(col if best else FG, a), x)
            if wrong:
                d.text((x + 58, y + 26), f"{wrong} wrong", font=font("bold", 17), fill=faded((255, 100, 100), a))
    d.line((90, 772, 1830, 772), fill=EDGE + (255,), width=2)
    wins = data["wins"]
    centre(d, 792, f"All antennas + IMU beat 2 antennas + IMU in {wins['2 antennas+imu']} of 80 flights, 1 antenna + IMU in {wins['1 antenna+imu']}, "
                   f"the two without IMU in {min(wins['antennas'], wins['pairs'])}.", font("bold", 25), METHODS["antennas+imu"][1] + (255,))
    for i, text in enumerate((
            "Two antennas + IMU come close, and are as good in hovering. Wrong: off by more than 10°. With 4 satellites the methods without IMU",
            f"answer only {100 * data['share']['antennas']:.0f} % and {100 * data['share']['pairs']:.0f} % of the time, 2 antennas + IMU {100 * data['share']['2 antennas+imu']:.0f} %; the errors are of these answers.",
            "Simulation only: steady IMU biases and a stiff frame help the methods with IMU. Pair by pair is our own version of the published method.")):
        centre(d, 842 + 34 * i, text, font("regular", 23), MUTED + (255,))
    centre(d, 962, "gnss multi-antenna     github.com/rsasaki0109/gnssplusplus-library", font("bold", 28), FG + (255,))
    centre(d, H - 50, CREDIT, font("regular", 19), MUTED + (255,))
    return img


FRAMES = {"intro": intro_frame, "why": why_frame, "flight": flight_frame, "end": end_frame}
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
    for option in ("--radio", "--few", "--nav-obs", "--errors", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--few-from", type=float, default=33.5, help="seconds of the 4-satellite flight to show")
    parser.add_argument("--few-to", type=float, default=52.5)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    directions = {}
    with args.nav_obs.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            a, e = np.radians([float(row["azimuth_deg"]), float(row["elevation_deg"])])
            directions.setdefault(row["satellite"], np.array([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)]))
    data = {"radio": Flight(args.radio, directions, True), "few": Flight(args.few, directions, False)}
    rows = json.loads(args.errors.read_text())
    pooled = lambda key, n: np.concatenate([r[n]["angle"] for r in rows if r["condition"] == key])  # noqa: E731
    data["table"] = {key: {n: (float(np.percentile(pooled(key, n), 95)), int((pooled(key, n) > cda.WRONG_DEG).sum())) for n in METHODS}
                     for key in CONDITION}
    p95 = {n: np.array([np.percentile(r[n]["angle"], 95) for r in rows]) for n in METHODS}
    data["wins"] = {n: int((p95["antennas+imu"] < p95[n]).sum()) for n in METHODS}
    data["share"] = {n: len(pooled("4 satellites", n)) / sum(r[n]["epochs"] for r in rows if r["condition"] == "4 satellites") for n in METHODS}
    print(data["table"], data["wins"], data["share"], sep="\n")
    end = float(data["radio"].t[-1])
    scenes = [dict(kind="intro", length=4.0), dict(kind="why", length=9.0),
              dict(kind="flight", flight="radio", t0=2.5, t1=end - 0.4, length=end - 2.9, az=200.0, top=4.0, title="Radio waves in, attitude out",
                   note="Raw samples of 4 antennas, tracked by a software receiver. 1 antenna + IMU is given the true first heading.",
                   captions=[(0, "On the ground. Every antenna has its own receiver; the attitude is searched in the phases"),
                             (3.2, "Take-off. The drone tilts, and satellites sink below its antennas: red is weak, dashed is not tracked"),
                             (13, "Every dial must agree with one attitude. That settles the whole waves"),
                             (23, "The IMU carries the attitude between the phases and steadies it"),
                             (31, "Without IMU the same phases still give the attitude, but noisier")]),
              dict(kind="flight", flight="few", t0=args.few_from, t1=args.few_to, length=args.few_to - args.few_from, az=150.0, top=20.0,
                   title="Only 4 satellites", note="Phases simulated directly here, without raw samples. 1 antenna + IMU is given the true first heading.",
                   captions=[(0, "As between high walls, nothing below 38° is received. Fewer phases to check an answer with"),
                             (args.few_from + 7, "Shown is the one of 10 such flights in which pair by pair is wrong most often")]),
              dict(kind="end", length=12.0)]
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
