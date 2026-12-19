#!/usr/bin/env python3
"""Render a short promotional montage of libgnss++ (MP4 + GIF preview).

Scenes, in order:

1. title: satellites of five constellations lock onto a receiver in Tokyo,
   then the name comes in;
2. the README hero (docs/odaiba_hero.gif, UrbanNav Odaiba, selected segment);
3. gnss_fgo_tc on PPC Tokyo run1, drawn from a solution CSV you pass in;
4. the browser GUI walkthrough (docs/web_app_demo.gif);
5. a feature list;
6. an end card with the install routes.

Every number on screen comes from a tracked document (README, release notes)
or is computed here from the solution CSV, so the video stays reproducible:

    gnss_fgo_tc rover.obs base.obs base.nav imu.csv reference.csv \\
        --hybrid --zupt --quiet --out tokyo_run1_hybrid.csv
    python3 scripts/promo/render_montage.py \\
        --fgo-solution tokyo_run1_hybrid.csv \\
        --fgo-reference PPC-Dataset/tokyo/run1/reference.csv

Needs Pillow, NumPy and an ffmpeg executable with libx264.
"""

from __future__ import annotations

import argparse
import csv
import math
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterator

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont, ImageSequence

REPO = Path(__file__).resolve().parents[2]
W, H = 1920, 1080
FPS = 30

BG = (13, 17, 23)
FG = (240, 246, 252)
MUTED = (139, 148, 158)
ACCENT = (88, 166, 255)
GOOD = (63, 185, 80)
WARN = (240, 136, 62)
GRID = (33, 38, 45)

FONT_CANDIDATES = {
    "bold": [
        "/usr/share/fonts/opentype/inter/InterDisplay-Bold.otf",
        "/usr/share/fonts/opentype/inter/Inter-Bold.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ],
    "semibold": [
        "/usr/share/fonts/opentype/inter/Inter-SemiBold.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ],
    "regular": [
        "/usr/share/fonts/opentype/inter/Inter-Regular.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ],
    "mono": [
        "/usr/share/fonts/truetype/jetbrains-mono/JetBrainsMono-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    ],
}


def font(kind: str, size: int) -> ImageFont.FreeTypeFont:
    for path in FONT_CANDIDATES[kind]:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def ease(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def blank() -> Image.Image:
    return Image.new("RGB", (W, H), BG)


def text_center(draw: ImageDraw.ImageDraw, y: int, text: str, fnt, fill) -> None:
    w = draw.textlength(text, font=fnt)
    draw.text(((W - w) / 2, y), text, font=fnt, fill=fill)


def fade(img: Image.Image, alpha: float) -> Image.Image:
    if alpha >= 1.0:
        return img
    return Image.blend(blank(), img, max(alpha, 0.0))


def caption(img: Image.Image, kicker: str, headline: str, note: str = "") -> None:
    d = ImageDraw.Draw(img)
    d.text((80, 44), kicker.upper(), font=font("semibold", 26), fill=ACCENT)
    d.text((80, 80), headline, font=font("bold", 54), fill=FG)
    if note:
        d.text((80, H - 52), note, font=font("regular", 24), fill=MUTED)


def fit(img: Image.Image, box: tuple[int, int, int, int]) -> tuple[Image.Image, tuple[int, int]]:
    x0, y0, x1, y1 = box
    scale = min((x1 - x0) / img.width, (y1 - y0) / img.height)
    size = (round(img.width * scale), round(img.height * scale))
    out = img.resize(size, Image.LANCZOS)
    return out, (x0 + (x1 - x0 - size[0]) // 2, y0 + (y1 - y0 - size[1]) // 2)


@dataclass
class Scene:
    seconds: float
    frame: Callable[[float], Image.Image]  # local time in seconds -> frame
    fade_s: float = 0.35


MEDIA_BOX = (80, 170, W - 80, H - 80)


CONSTELLATIONS = [  # name, colour, satellites shown, orbit inclination (deg)
    ("GPS", (88, 166, 255), 8, 55.0),
    ("GLONASS", (248, 81, 73), 6, 64.8),
    ("Galileo", (210, 168, 255), 6, 56.0),
    ("BeiDou", (240, 136, 62), 6, 55.0),
    ("QZSS", (63, 185, 80), 3, 41.0),
]
TOKYO = (35.68, 139.77)  # receiver marker, lat/lon in degrees


def mix(a: tuple, b: tuple, x: float) -> tuple:
    x = min(max(x, 0.0), 1.0)
    return tuple(round(a[i] + (b[i] - a[i]) * x) for i in range(3))


def glow_text(img: Image.Image, center: tuple[float, float], text: str, fnt,
              fill: tuple, glow: tuple, alpha: float, scale: float = 1.0) -> None:
    """Draw text centred on `center` with a soft additive glow."""
    if alpha <= 0:
        return
    box = fnt.getbbox(text)
    tw, th = box[2] - box[0], box[3] - box[1]
    pad = 60
    layer = Image.new("L", (tw + 2 * pad, th + 2 * pad), 0)
    ImageDraw.Draw(layer).text((pad - box[0], pad - box[1]), text, font=fnt, fill=255)
    if scale != 1.0:
        layer = layer.resize((round(layer.width * scale), round(layer.height * scale)), Image.LANCZOS)
    x, y = round(center[0] - layer.width / 2), round(center[1] - layer.height / 2)
    halo = layer.filter(ImageFilter.GaussianBlur(22))
    glow_img = Image.new("RGB", layer.size, tuple(round(c * 0.9 * alpha) for c in glow))
    region = img.crop((x, y, x + layer.width, y + layer.height))
    region = ImageChops.add(region, Image.composite(glow_img, Image.new("RGB", layer.size), halo))
    region.paste(Image.new("RGB", layer.size, fill), (0, 0),
                 layer.point(lambda v: round(v * alpha)))
    img.paste(region, (x, y))


def text_center_alpha(img: Image.Image, y: int, text: str, fnt, fill: tuple, alpha: float) -> None:
    """Centred text blended over whatever is behind it (text_center assumes a plain BG)."""
    if alpha <= 0:
        return
    mask = Image.new("L", img.size, 0)
    md = ImageDraw.Draw(mask)
    w = md.textlength(text, font=fnt)
    md.text(((W - w) / 2, y), text, font=fnt, fill=round(255 * min(alpha, 1.0)))
    img.paste(Image.new("RGB", img.size, fill), (0, 0), mask)


def title_scene(seconds: float = 5.5) -> Scene:
    rng = np.random.default_rng(7)
    stars = [(rng.uniform(0, W), rng.uniform(0, H), rng.uniform(0.2, 1.0), rng.uniform(0, 6.3))
             for _ in range(260)]
    sats = []  # (colour, inclination, node, phase)
    for c, (_, col, n, inc) in enumerate(CONSTELLATIONS):
        for k in range(n):
            sats.append((col, math.radians(inc), math.radians(72 * c + 360 / n * k * 0.37),
                         2 * math.pi * k / n + c))
    order = list(rng.permutation(len(sats)))
    cx, cy, r0 = W / 2, H / 2 + 10, 300.0
    tilt = math.radians(20)

    def rot(v: np.ndarray, spin: float) -> np.ndarray:
        """Earth-fixed -> view: spin about the pole, then tilt toward the viewer."""
        x, y, z = v
        x, y = x * math.cos(spin) - y * math.sin(spin), x * math.sin(spin) + y * math.cos(spin)
        # view axes: screen-x = y, screen-up = z, depth (toward viewer) = x
        up = z * math.cos(tilt) - x * math.sin(tilt)
        depth = x * math.cos(tilt) + z * math.sin(tilt)
        return np.array([y, up, depth])

    def ll(lat: float, lon: float) -> np.ndarray:
        la, lo = math.radians(lat), math.radians(lon)
        return np.array([math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)])

    def frame(t: float) -> Image.Image:
        # spin so that Tokyo faces the viewer at t = 1.9 s
        spin = math.radians(-TOKYO[1]) + math.radians(14) * (t - 1.9)
        zoom = 1.0 + 0.55 * ease((t - 1.9) / 1.4)
        dim = 1.0 - 0.8 * ease((t - 2.0) / 1.0)
        r = r0 * zoom

        def px(v: np.ndarray, rad: float) -> tuple[float, float, float]:
            q = rot(v, spin)
            return cx + q[0] * rad, cy - q[1] * rad, q[2]

        img = blank()
        d = ImageDraw.Draw(img)
        for sx, sy, b, ph in stars:
            v = round(255 * b * (0.75 + 0.25 * math.sin(3 * t + ph)) * (0.55 + 0.45 * dim))
            d.point((sx, sy), fill=(v, v, min(255, v + 15)))

        globe = Image.new("RGB", (W, H))
        g = ImageDraw.Draw(globe)
        # atmosphere halo
        halo = Image.new("L", (W, H), 0)
        ImageDraw.Draw(halo).ellipse((cx - r - 6, cy - r - 6, cx + r + 6, cy + r + 6), fill=255)
        halo = halo.filter(ImageFilter.GaussianBlur(28))
        globe = Image.composite(Image.new("RGB", (W, H), (30, 80, 150)), globe, halo)
        g = ImageDraw.Draw(globe)
        g.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(10, 22, 40))
        line = (52, 110, 180)
        for lat in range(-60, 61, 30):
            pts = [px(ll(lat, lon), r) for lon in range(0, 361, 4)]
            for a, b in zip(pts, pts[1:]):
                if a[2] > 0 and b[2] > 0:
                    g.line((a[0], a[1], b[0], b[1]), fill=line, width=2)
        for lon in range(0, 360, 30):
            pts = [px(ll(lat, lon), r) for lat in range(-90, 91, 4)]
            for a, b in zip(pts, pts[1:]):
                if a[2] > 0 and b[2] > 0:
                    g.line((a[0], a[1], b[0], b[1]), fill=line, width=2)

        # satellites on inclined circular orbits (radius 2.1 R)
        ro = 2.1
        sat_px = []
        for col, inc, node, ph in sats:
            u = ph + 0.35 * t
            p = np.array([math.cos(u), math.sin(u) * math.cos(inc), math.sin(u) * math.sin(inc)])
            p = np.array([p[0] * math.cos(node) - p[1] * math.sin(node),
                          p[0] * math.sin(node) + p[1] * math.cos(node), p[2]]) * ro
            sx, sy, sz = px(p, r)
            hidden = sz < 0 and math.hypot(sx - cx, sy - cy) < r
            above = float(np.dot(p - ll(*TOKYO), ll(*TOKYO))) > 0.05
            sat_px.append((sx, sy, sz, col, hidden, above))

        rx, ry, rz = px(ll(*TOKYO), r)
        layer = Image.new("RGB", (W, H))
        ld = ImageDraw.Draw(layer)
        locked = 0
        for i, idx in enumerate(order):
            sx, sy, sz, col, hidden, above = sat_px[idx]
            if hidden or not above or rz <= 0:
                continue
            on = ease((t - 0.45 - 0.045 * i) / 0.35)
            if on <= 0:
                continue
            locked += 1
            ex, ey = sx + (rx - sx) * on, sy + (ry - sy) * on
            ld.line((sx, sy, ex, ey), fill=mix((0, 0, 0), col, 0.85), width=3)
        glow = layer.filter(ImageFilter.GaussianBlur(6))
        globe = ImageChops.add(globe, ImageChops.add(layer, glow))
        g = ImageDraw.Draw(globe)
        for sx, sy, sz, col, hidden, _ in sat_px:
            if hidden:
                continue
            rad = 7 if sz >= 0 else 5
            g.ellipse((sx - rad - 5, sy - rad - 5, sx + rad + 5, sy + rad + 5), fill=mix((0, 0, 0), col, 0.35))
            g.ellipse((sx - rad, sy - rad, sx + rad, sy + rad), fill=col)
        if rz > 0:
            for k in range(3):
                ph = (t * 1.3 + k / 3) % 1.0
                rr = 10 + 60 * ph
                g.ellipse((rx - rr, ry - rr, rx + rr, ry + rr), outline=mix((0, 0, 0), FG, 1 - ph), width=2)
            g.ellipse((rx - 8, ry - 8, rx + 8, ry + 8), fill=FG)
            fix = ease((t - 1.75) / 0.15) * (1 - ease((t - 1.95) / 0.5))
            if fix > 0:
                fl = Image.new("L", (W, H), 0)
                rr = 40 + 160 * ease((t - 1.75) / 0.6)
                ImageDraw.Draw(fl).ellipse((rx - rr, ry - rr, rx + rr, ry + rr), fill=round(255 * fix))
                fl = fl.filter(ImageFilter.GaussianBlur(40))
                globe = Image.composite(Image.new("RGB", (W, H), FG), globe, fl)
            lab = ease((t - 1.9) / 0.2) * (1 - ease((t - 2.3) / 0.4))
            if lab > 0:
                m = Image.new("L", (W, H), 0)
                ImageDraw.Draw(m).text((rx + 34, ry - 62), "FIX", font=font("bold", 44),
                                       fill=round(255 * lab))
                globe.paste(Image.new("RGB", (W, H), GOOD), (0, 0), m)
        img = ImageChops.add(img, globe.point(lambda v: round(v * dim)))
        band = ease((t - 2.0) / 0.8)
        if band > 0:  # darken the middle so the title reads over the globe
            m = Image.new("L", (W, H), 0)
            ImageDraw.Draw(m).rectangle((0, 330, W, 810), fill=round(200 * band))
            img = Image.composite(blank(), img, m.filter(ImageFilter.GaussianBlur(70)))

        a = ease((t - 2.05) / 0.6)
        glow_text(img, (W / 2, 430), "libgnss++", font("bold", 170), FG, ACCENT, a,
                  scale=1.0 + 0.25 * (1 - a))
        text_center_alpha(img, 560, "A modern C++20 GNSS toolkit", font("regular", 50), FG,
                          ease((t - 2.6) / 0.6))
        text_center_alpha(img, 640, "CLI  ·  library  ·  browser GUI  ·  Python  ·  ROS 2",
                          font("semibold", 36), ACCENT, ease((t - 3.0) / 0.6))
        d = ImageDraw.Draw(img)
        chip = font("semibold", 28)
        widths = [d.textlength(name, font=chip) + 56 for name, *_ in CONSTELLATIONS]
        x = (W - sum(widths) - 18 * (len(widths) - 1)) / 2
        for i, ((name, col, *_), w) in enumerate(zip(CONSTELLATIONS, widths)):
            e = ease((t - 3.35 - 0.1 * i) / 0.4)
            if e > 0:
                y = 740 + round((1 - e) * 20)
                d.rounded_rectangle((x, y, x + w, y + 50), radius=25,
                                    outline=mix(BG, col, e), width=2, fill=mix(BG, col, 0.12 * e))
                d.ellipse((x + 18, y + 19, x + 30, y + 31), fill=mix(BG, col, e))
                d.text((x + 40, y + 9), name, font=chip, fill=mix(BG, FG, e))
            x += w + 18
        return img

    return Scene(seconds, frame)


def gif_scene(path: Path, speed: float, kicker: str, headline: str, note: str,
              max_seconds: float | None = None) -> Scene:
    gif = Image.open(path)
    frames: list[Image.Image] = []
    stamps: list[float] = []
    t = 0.0
    for f in ImageSequence.Iterator(gif):
        frames.append(f.convert("RGB"))
        stamps.append(t)
        t += (f.info.get("duration", 100) or 100) / 1000.0
    total = t / speed
    if max_seconds is not None:
        total = min(total, max_seconds)
    fitted = [fit(f, MEDIA_BOX) for f in frames]

    def frame(local: float) -> Image.Image:
        src_t = local * speed
        idx = max(0, np.searchsorted(stamps, src_t, side="right") - 1)
        img = blank()
        pic, pos = fitted[min(idx, len(fitted) - 1)]
        img.paste(pic, pos)
        caption(img, kicker, headline, note)
        return img

    return Scene(total, frame)


def read_fgo(solution: Path, reference: Path):
    ref: dict[float, tuple[float, float, float]] = {}
    with reference.open() as fh:
        rows = csv.reader(fh)
        next(rows)
        for r in rows:
            ref[round(float(r[0]), 1)] = (float(r[5]), float(r[6]), float(r[7]))
    tows, xyz, err = [], [], []
    with solution.open() as fh:
        for row in csv.DictReader(fh):
            tow = round(float(row["tow"]), 1)
            if tow not in ref:
                continue
            p = (float(row["x"]), float(row["y"]), float(row["z"]))
            tows.append(tow)
            xyz.append(p)
            err.append(math.dist(p, ref[tow]))
    ref_tows = sorted(ref)
    ref_xyz = np.array([ref[t] for t in ref_tows])
    return np.array(tows), np.array(xyz), np.array(err), ref_xyz


def ecef_to_enu(points: np.ndarray, origin: np.ndarray) -> np.ndarray:
    x, y, z = origin
    lon = math.atan2(y, x)
    lat = math.atan2(z, math.hypot(x, y))  # geocentric is fine for a picture
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    rot = np.array([[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]])
    return (points - origin) @ rot.T


def fgo_scene(solution: Path, reference: Path, seconds: float = 9.0) -> Scene:
    tows, xyz, err, ref_xyz = read_fgo(solution, reference)
    origin = ref_xyz[0]
    ref_en = ecef_to_enu(ref_xyz, origin)[:, :2]
    sol_en = ecef_to_enu(xyz, origin)[:, :2]
    within = err < 0.5
    pct_final = 100.0 * within.mean()

    plot_box = (80, 190, 1220, H - 90)
    lo = ref_en.min(axis=0)
    hi = ref_en.max(axis=0)
    span = hi - lo
    scale = min((plot_box[2] - plot_box[0]) / span[0], (plot_box[3] - plot_box[1]) / span[1]) * 0.94
    cx = (plot_box[0] + plot_box[2]) / 2
    cy = (plot_box[1] + plot_box[3]) / 2
    mid = (lo + hi) / 2

    def to_px(en: np.ndarray) -> np.ndarray:
        return np.column_stack([cx + (en[:, 0] - mid[0]) * scale, cy - (en[:, 1] - mid[1]) * scale])

    ref_px = to_px(ref_en)
    sol_px = to_px(sol_en)

    base = blank()
    d = ImageDraw.Draw(base)
    d.rounded_rectangle(plot_box, radius=18, fill=(18, 23, 30), outline=GRID, width=2)
    d.line([tuple(p) for p in ref_px], fill=(72, 79, 88), width=7, joint="curve")
    caption(base, "New in v0.7.0  ·  gnss_fgo_tc",
            "Tightly coupled GNSS/IMU factor graph",
            "PPC-Dataset Tokyo run1, --hybrid --zupt  ·  3D error vs the PPC reference")
    # scale bar: 500 m
    bar = 500 * scale
    d.line([(plot_box[0] + 40, plot_box[3] - 40), (plot_box[0] + 40 + bar, plot_box[3] - 40)], fill=MUTED, width=4)
    d.text((plot_box[0] + 40, plot_box[3] - 78), "500 m", font=font("regular", 24), fill=MUTED)

    draw_s = seconds - 2.0  # trace for most of the scene, then hold the result
    n = len(sol_px)
    layer = base.copy()
    drawn = 0

    def frame(t: float) -> Image.Image:
        nonlocal layer, drawn
        upto = n if t >= draw_s else int(n * ease(t / draw_s) if t > 0 else 0)
        if upto < drawn:  # frames are requested in order; restart if not
            layer, drawn = base.copy(), 0
        ld = ImageDraw.Draw(layer)
        for i in range(drawn, upto):
            x, y = sol_px[i]
            col = GOOD if within[i] else WARN
            ld.ellipse((x - 3, y - 3, x + 3, y + 3), fill=col)
        drawn = upto
        img = layer.copy()
        dd = ImageDraw.Draw(img)
        if 0 < upto < n:
            x, y = sol_px[upto - 1]
            dd.ellipse((x - 11, y - 11, x + 11, y + 11), outline=FG, width=4)
        pct = 100.0 * within[:max(upto, 1)].mean()
        px0 = 1300
        dd.text((px0, 230), "within 50 cm (3D)", font=font("semibold", 34), fill=MUTED)
        dd.text((px0, 275), f"{pct:4.1f}%", font=font("bold", 150), fill=GOOD)
        elapsed = (tows[max(upto, 1) - 1] - tows[0]) / 60.0
        dd.text((px0, 470), f"{elapsed:4.1f} min of driving", font=font("mono", 34), fill=FG)
        dd.text((px0, 520), f"{max(upto, 0):,} / {n:,} epochs", font=font("mono", 34), fill=FG)
        y = 640
        for col, label in ((GOOD, "< 50 cm"), (WARN, "≥ 50 cm"), ((72, 79, 88), "reference track")):
            dd.ellipse((px0, y + 8, px0 + 22, y + 30), fill=col)
            dd.text((px0 + 40, y), label, font=font("regular", 32), fill=FG)
            y += 56
        if t >= draw_s:
            a = ease((t - draw_s) / 0.6)
            col = tuple(round(BG[i] + (ACCENT[i] - BG[i]) * a) for i in range(3))
            dd.text((px0, 860), "C++ port: 6–16× faster", font=font("semibold", 36), fill=col)
            dd.text((px0, 910), "than the upstream original", font=font("semibold", 36), fill=col)
        return img

    print(f"fgo scene: {n} epochs, {pct_final:.1f}% within 50 cm (3D)")
    return Scene(seconds, frame)


FEATURES = [
    ("Positioning", "SPP  ·  RTK  ·  PPP-AR  ·  RTK + IMU  ·  FGO"),
    ("Corrections", "CLAS  ·  MADOCA  ·  Galileo HAS  ·  BeiDou PPP-B2b  ·  RTCM SSR"),
    ("Formats", "RINEX 2/3/4  ·  RTCM 3  ·  UBX  ·  QZSS L6  ·  NMEA  ·  SBF"),
    ("Streams", "File  ·  NTRIP  ·  TCP  ·  serial"),
    ("Interfaces", "C++ API  ·  Python  ·  ROS 2  ·  WebAssembly GUI"),
]


def features_scene() -> Scene:
    def frame(t: float) -> Image.Image:
        img = blank()
        d = ImageDraw.Draw(img)
        text_center(d, 120, "One native stack, no RTKLIB runtime", font("bold", 64), FG)
        for i, (label, items) in enumerate(FEATURES):
            a = ease((t - 0.3 - 0.45 * i) / 0.5)
            if a <= 0:
                continue
            y = 300 + 130 * i
            x_shift = round((1 - a) * 60)
            lab = tuple(round(BG[k] + (ACCENT[k] - BG[k]) * a) for k in range(3))
            txt = tuple(round(BG[k] + (FG[k] - BG[k]) * a) for k in range(3))
            d.text((150 + x_shift, y + 6), label.upper(), font=font("semibold", 30), fill=lab)
            d.text((470 + x_shift, y - 4), items, font=font("regular", 40), fill=txt)
        return img

    return Scene(5.5, frame)


def end_scene() -> Scene:
    lines = [
        ("pip install gnsspp", "mono", 56, FG),
        ("docker pull ghcr.io/rsasaki0109/gnssplusplus-library:v0.7.0", "mono", 38, FG),
        ("Browser GUI: rsasaki0109.github.io/gnssplusplus-library/app/", "regular", 38, MUTED),
    ]

    def frame(t: float) -> Image.Image:
        img = blank()
        d = ImageDraw.Draw(img)
        text_center(d, 200, "libgnss++ v0.7.0", font("bold", 110), FG)
        for i, (text, kind, size, col) in enumerate(lines):
            a = ease((t - 0.3 - 0.35 * i) / 0.5)
            c = tuple(round(BG[k] + (col[k] - BG[k]) * a) for k in range(3))
            text_center(d, 420 + 110 * i, text, font(kind, size), c)
        a = ease((t - 1.5) / 0.6)
        c = tuple(round(BG[k] + (ACCENT[k] - BG[k]) * a) for k in range(3))
        text_center(d, 820, "github.com/rsasaki0109/gnssplusplus-library", font("semibold", 52), c)
        return img

    return Scene(4.5, frame)


def frames(scenes: list[Scene]) -> Iterator[Image.Image]:
    for scene in scenes:
        count = round(scene.seconds * FPS)
        for i in range(count):
            t = i / FPS
            img = scene.frame(t)
            alpha = min(1.0, t / scene.fade_s, (scene.seconds - t) / scene.fade_s)
            yield fade(img, alpha)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--fgo-solution", type=Path, required=True,
                   help="gnss_fgo_tc --hybrid --zupt output for PPC Tokyo run1")
    p.add_argument("--fgo-reference", type=Path, required=True,
                   help="PPC Tokyo run1 reference.csv")
    p.add_argument("--output", type=Path, default=REPO / "output/promo/libgnsspp_montage.mp4")
    p.add_argument("--gif", type=Path, default=None,
                   help="also write a 960 px GIF preview (default: next to --output)")
    p.add_argument("--no-gif", action="store_true")
    args = p.parse_args()

    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise SystemExit("ffmpeg not found")
    args.output.parent.mkdir(parents=True, exist_ok=True)

    scenes = [
        title_scene(),
        gif_scene(REPO / "docs/odaiba_hero.gif", 1.0, "Urban RTK",
                  "Built for urban canyons",
                  "UrbanNav Odaiba, selected segment: median horizontal error 0.38 m (libgnss++) vs 7.41 m (RTKLIB demo5)"),
        fgo_scene(args.fgo_solution, args.fgo_reference),
        gif_scene(REPO / "docs/web_app_demo.gif", 2.0, "Browser GUI  ·  WebAssembly",
                  "The same solvers, in your browser",
                  "No install, no upload: files stay in the browser (shown at 2× speed)"),
        features_scene(),
        end_scene(),
    ]
    total = sum(s.seconds for s in scenes)
    print(f"{len(scenes)} scenes, {total:.1f} s")

    enc = subprocess.Popen(
        [ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
         "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(args.output)],
        stdin=subprocess.PIPE)
    assert enc.stdin is not None
    for img in frames(scenes):
        enc.stdin.write(img.tobytes())
    enc.stdin.close()
    if enc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    print(f"wrote {args.output}")

    if not args.no_gif:
        gif = args.gif or args.output.with_suffix(".gif")
        vf = "fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4"
        subprocess.run([ffmpeg, "-v", "error", "-y", "-i", str(args.output), "-vf", vf, str(gif)], check=True)
        print(f"wrote {gif}")


if __name__ == "__main__":
    main()
