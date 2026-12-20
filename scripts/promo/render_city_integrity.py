#!/usr/bin/env python3
"""Render a promotional video of the urban RTK integrity work (MP4 + GIF).

Three axes, one story, on PLATEAU Nishi-Shinjuku (docs/city_rtk_integrity.md):

1. cold open: in a street canyon, wall reflections pull RTK off;
2. 3D-map NLOS detection: the PLATEAU buildings in 3D, the simulated car
   driving through them, every satellite's ray (line of sight or a wall
   reflection), and how well ``gnss city-nlos`` labels them;
3. false-fix detection: FIX errors over the drive before and after;
4. honest covariance: the error against the reported 3-sigma band, before
   and after ``--fixed-covariance``;
5. the results on both drives (Marunouchi held out) and an end card.

Every number on screen is read from the benchmark output, so the video is
reproducible:

    python3 scripts/run_city_rtk_integrity_benchmark.py --out-dir output/city_rtk_integrity
    python3 scripts/promo/render_city_integrity.py --bench-dir output/city_rtk_integrity --lang ja

Needs Pillow, NumPy and an ffmpeg executable with libx264. Japanese text uses
IPA (P)Gothic when installed. Building data: Project PLATEAU (MLIT), CC BY 4.0.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import shutil
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterator

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))
import run_city_rtk_integrity_benchmark as bench  # noqa: E402

W, H = 1920, 1080
FPS = 30

BG = (13, 17, 23)
PANEL = (22, 27, 34)
FG = (240, 246, 252)
MUTED = (139, 148, 158)
ACCENT = (88, 166, 255)
GOOD = (63, 185, 80)
BAD = (248, 81, 73)
WARN = (240, 136, 62)
GRID = (40, 46, 54)

FONTS = {
    "bold": ["/usr/share/fonts/opentype/inter/InterDisplay-Bold.otf",
             "/usr/share/fonts/opentype/inter/Inter-Bold.otf",
             "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"],
    "semibold": ["/usr/share/fonts/opentype/inter/Inter-SemiBold.otf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"],
    "regular": ["/usr/share/fonts/opentype/inter/Inter-Regular.otf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"],
    "mono": ["/usr/share/fonts/truetype/jetbrains-mono/JetBrainsMono-Regular.ttf",
             "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"],
    "ja": ["/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf",
           "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf",
           "/usr/share/fonts/opentype/ipafont-gothic/ipag.ttf"],
}
_font_cache: dict[tuple[str, int], ImageFont.FreeTypeFont] = {}

TEXT = {
    "en": {
        "open1": "In a street canyon,",
        "open2": "reflections pull RTK off.",
        "open3": ["Reflected signals", "Wrong fixes", "Overconfident σ"],
        "open4": "libgnss++ checks all three.",
        "map_k": "1 · 3D city model",
        "map_h": "Which satellites are behind a building?",
        "map_n": "PLATEAU Nishi-Shinjuku · simulated 5 Hz drive · green: line of sight, red: wall reflection (NLOS)",
        "map_res": "gnss city-nlos labels NLOS from the 3D model",
        "recall": "recall", "precision": "precision",
        "nlos_share": "of the tracked signals are NLOS",
        "fix_k": "2 · False-fix detection",
        "fix_h": "Wrong fixes, caught",
        "fix_n": "FIX epochs, 3D error (log scale) · red: wrong FIX (> 0.5 m)",
        "before": "Before  ·  gnss solve --preset odaiba",
        "after": "After  ·  + 3D-map NLOS exclusion + --max-fix-misfit",
        "wrong": "wrong FIX",
        "cov_k": "3 · Covariance",
        "cov_h": "A σ you can trust",
        "cov_n": "Horizontal error of FIX epochs (line) against the reported 3σ (band) · x: misleading (> 5.33σ)",
        "cov_before": "Before  ·  constant 0.1 m σ for every FIX",
        "cov_after": "After  ·  --fixed-covariance",
        "sigma": "median σ_H", "mislead": "misleading epochs",
        "sum_h": "Same thresholds, a district it never saw",
        "sum_rows": ["Wrong FIX", "Misleading epochs (H / V)", "Median σ_H of FIX", "NLOS recall / precision"],
        "dev": "Nishi-Shinjuku", "hold": "Marunouchi (held out)",
        "sum_n": "Simulated PLATEAU drives (gnss city-rtk-sim) · real PPC drives: docs/city_rtk_integrity.md",
        "end_h": "Urban RTK you can check",
        "end_n": "Buildings: Project PLATEAU (MLIT), CC BY 4.0 · docs/city_rtk_integrity.md",
    },
    "ja": {
        "open1": "ビル街のRTKは、",
        "open2": "壁の反射に引っぱられる。",
        "open3": ["反射波 (NLOS)", "ミスFIX", "過信した共分散"],
        "open4": "libgnss++ は、3つとも検査する。",
        "map_k": "1 · 3D都市モデル",
        "map_h": "どの衛星がビルの陰にいるか",
        "map_n": "PLATEAU 西新宿 · 5 Hz 走行シミュレーション · 緑: 見通し (LOS)  赤: 壁面反射 (NLOS)",
        "map_res": "gnss city-nlos が 3D モデルから NLOS を判定",
        "recall": "再現率", "precision": "適合率",
        "nlos_share": "の受信信号が NLOS",
        "fix_k": "2 · ミスFIX検知",
        "fix_h": "ミスFIXを捕まえる",
        "fix_n": "FIX エポックの 3D 誤差 (対数軸) · 赤: ミスFIX (> 0.5 m)",
        "before": "Before  ·  gnss solve --preset odaiba",
        "after": "After  ·  + 3D地図 NLOS 除外 + --max-fix-misfit",
        "wrong": "ミスFIX率",
        "cov_k": "3 · 共分散",
        "cov_h": "信じられる σ を出す",
        "cov_n": "FIX エポックの水平誤差 (線) と出力した 3σ (帯) · ×: 誤誘導 (> 5.33σ)",
        "cov_before": "Before  ·  全 FIX に一定の σ = 0.1 m",
        "cov_after": "After  ·  --fixed-covariance",
        "sigma": "σ_H 中央値", "mislead": "誤誘導エポック",
        "sum_h": "同じしきい値のまま、未知の街区でも",
        "sum_rows": ["ミスFIX率", "誤誘導エポック (水平 / 垂直)", "FIX の σ_H 中央値", "NLOS 再現率 / 適合率"],
        "dev": "西新宿", "hold": "丸の内 (ホールドアウト)",
        "sum_n": "PLATEAU 都市での走行シミュレーション (gnss city-rtk-sim) · PPC 実データ: docs/city_rtk_integrity.md",
        "end_h": "検証できる都市RTK",
        "end_n": "建物データ: Project PLATEAU (国土交通省), CC BY 4.0 · docs/city_rtk_integrity.md",
    },
}
LANG = "en"


def tr(key: str):
    return TEXT[LANG][key]


def font(kind: str, size: int) -> ImageFont.FreeTypeFont:
    if LANG == "ja" and kind in ("bold", "semibold", "regular"):
        kind = "ja"
    key = (kind, size)
    if key not in _font_cache:
        for path in FONTS[kind]:
            if Path(path).exists():
                _font_cache[key] = ImageFont.truetype(path, size)
                break
        else:
            _font_cache[key] = ImageFont.load_default(size)
    return _font_cache[key]


def ease(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def mix(a: tuple, b: tuple, x: float) -> tuple:
    x = min(max(x, 0.0), 1.0)
    return tuple(round(a[i] + (b[i] - a[i]) * x) for i in range(3))


def blank() -> Image.Image:
    return Image.new("RGB", (W, H), BG)


def text_center(d: ImageDraw.ImageDraw, y: float, text: str, fnt, fill, cx: float = W / 2) -> None:
    d.text((cx - d.textlength(text, font=fnt) / 2, y), text, font=fnt, fill=fill)


def caption(img: Image.Image, kicker: str, headline: str, note: str = "") -> None:
    d = ImageDraw.Draw(img)
    d.text((80, 44), kicker.upper() if LANG == "en" else kicker, font=font("semibold", 28), fill=ACCENT)
    d.text((80, 84), headline, font=font("bold", 56), fill=FG)
    if note:
        d.text((80, H - 54), note, font=font("regular", 24), fill=MUTED)


@dataclass
class Scene:
    seconds: float
    frame: Callable[[float], Image.Image]
    fade_s: float = 0.35
    fade_in: bool = True  # False: the first frame is shown at full strength (cold open, thumbnail)


# ---------------------------------------------------------------------------
# data
# ---------------------------------------------------------------------------
@dataclass
class Building:
    ring: np.ndarray  # (n, 2) ENU
    bottom: float
    top: float


def load_buildings(gml: Path, lat0: float, lon0: float, geoid: float = 36.7) -> list[Building]:
    text = gml.read_text()
    r = 6378137.0
    kx = math.radians(1.0) * r * math.cos(math.radians(lat0))
    ky = math.radians(1.0) * r
    out = []
    for block in re.findall(r"<bldg:Building.*?</bldg:Building>", text, re.S):
        polys = []
        for pl in re.findall(r"<gml:posList>(.*?)</gml:posList>", block):
            v = np.array(pl.split(), dtype=float).reshape(-1, 3)
            polys.append(v)
        if not polys:
            continue
        zmin = min(p[:, 2].min() for p in polys)
        zmax = max(p[:, 2].max() for p in polys)
        foot = next((p for p in polys if np.ptp(p[:, 2]) < 1e-6 and abs(p[0, 2] - zmin) < 1e-6), None)
        if foot is None or zmax - zmin < 1.0:
            continue
        ring = np.column_stack(((foot[:, 1] - lon0) * kx, (foot[:, 0] - lat0) * ky))[:-1]
        out.append(Building(ring, zmin + geoid, zmax + geoid))
    return out


def read_reference_enu(path: Path) -> dict[float, np.ndarray]:
    out = {}
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            out[round(float(row["GPS TOW (s)"]), 1)] = np.array(
                [float(row["East (m)"]), float(row["North (m)"]), float(row["Up (m)"])])
    return out


def read_rays(path: Path) -> dict[float, list[tuple]]:
    out: dict[float, list[tuple]] = defaultdict(list)
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            az, el = math.radians(float(row["azimuth_deg"])), math.radians(float(row["elevation_deg"]))
            d = np.array([math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el)])
            refl = np.array([float(row["refl_e"]), float(row["refl_n"]), float(row["refl_u"])])
            out[round(float(row["tow"]), 1)].append((row["sat"], d, row["los"] == "1", refl))
    return out


def fix_series(pos: Path, ref_path: Path) -> list[dict]:
    """FIX epochs: time, 3D error, horizontal error and reported sigma_H."""
    ref = bench.read_reference(ref_path)
    header: list[str] = []
    out = []
    t0 = min(ref)
    for line in pos.read_text().splitlines():
        if line.startswith("%"):
            header = line[1:].split()
            continue
        p = line.split()
        ix = {k: i for i, k in enumerate(header)}
        t = round(float(p[ix["GPS_TOW"]]), 1)
        if t not in ref or p[ix["Status"]] != "4":
            continue
        lat, lon, _h, x, y, z = ref[t]
        d = [float(p[ix["X(m)"]]) - x, float(p[ix["Y(m)"]]) - y, float(p[ix["Z(m)"]]) - z]
        r = bench.enu_rotation(lat, lon)
        e, n, u = (sum(r[i][j] * d[j] for j in range(3)) for i in range(3))
        sh = math.hypot(float(p[ix["sdn(m)"]]), float(p[ix["sde(m)"]]))
        out.append({"t": t - t0, "e3": math.sqrt(e * e + n * n + u * u), "eh": math.hypot(e, n), "sh": sh})
    return out


# ---------------------------------------------------------------------------
# scenes
# ---------------------------------------------------------------------------
class Camera:
    def __init__(self, eye: np.ndarray, target: np.ndarray, focal: float, scale: float):
        f = target - eye
        f /= np.linalg.norm(f)
        r = np.cross(f, [0.0, 0.0, 1.0])
        r /= np.linalg.norm(r)
        u = np.cross(r, f)
        self.eye, self.basis, self.focal, self.scale = eye, np.stack([r, u, f]), focal, scale

    def project(self, p: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        c = (np.atleast_2d(p) - self.eye) @ self.basis.T
        z = np.maximum(c[:, 2], 1.0)
        x = (W / 2 + self.focal * c[:, 0] / z) * self.scale
        y = (H / 2 + 40 - self.focal * c[:, 1] / z) * self.scale
        return np.column_stack([x, y]), c[:, 2]


class CityRenderer:
    """PLATEAU buildings, the route, the car and its satellite rays, drawn in 3D."""

    ss = 2  # supersampling

    def __init__(self, buildings: list[Building], ref_enu: dict[float, np.ndarray], rays: dict[float, list[tuple]]):
        light = np.array([0.55, -0.35, 0.76])
        light /= np.linalg.norm(light)
        self.faces = []  # (points (n,3), colour, centroid, outward normal or None for roofs)
        for b in buildings:
            ring = b.ring
            n = len(ring)
            roof = mix((52, 64, 82), (120, 150, 196), min((b.top - b.bottom) / 180.0, 1.0))
            for i in range(n):
                a, c = ring[i], ring[(i + 1) % n]
                edge = c - a
                if np.linalg.norm(edge) < 0.2:
                    continue
                normal = np.array([edge[1], -edge[0], 0.0]) / np.linalg.norm(edge)
                shade = 0.45 + 0.55 * max(0.0, float(normal @ light))
                col = tuple(int(v * shade) for v in (96, 116, 148))
                quad = np.array([[a[0], a[1], b.bottom], [c[0], c[1], b.bottom],
                                 [c[0], c[1], b.top], [a[0], a[1], b.top]])
                self.faces.append((quad, col, quad.mean(axis=0), normal))
            top = np.column_stack([ring, np.full(n, b.top)])
            self.faces.append((top, roof, top.mean(axis=0), None))
        self.ref_enu, self.rays = ref_enu, rays
        self.tows = sorted(ref_enu)
        self.route = np.array([ref_enu[t] for t in self.tows if t - self.tows[0] < 80.0])

    def nearest_tow(self, tow: float) -> float:
        tow = round(round(tow * 5.0) / 5.0, 1)
        return tow if tow in self.ref_enu else min(self.tows, key=lambda x: abs(x - tow))

    def render(self, eye: np.ndarray, target: np.ndarray, tow: float, focal: float = 1350.0,
               grow: Callable[[int], float] = lambda i: 1.0,
               pulse: Callable[[int], float] | None = None) -> tuple[Image.Image, int, int]:
        """The scene at `tow`; grow(i) in [0, 1] is how far ray i has left the car, and pulse(i)
        where along it (0: satellite, 1: car) a bright signal pulse is."""
        ss = self.ss
        cam = Camera(eye, target, focal, ss)
        img = Image.new("RGB", (W * ss, H * ss), (16, 21, 28))
        d = ImageDraw.Draw(img)
        for g in range(-300, 301, 50):
            for line in (np.array([[g, -300, 38.0], [g, 300, 38.0]]), np.array([[-300, g, 38.0], [300, g, 38.0]])):
                pts, _ = cam.project(line)
                d.line([tuple(p) for p in pts], fill=(26, 32, 40), width=ss)
        rpts, _ = cam.project(self.route)
        d.line([tuple(p) for p in rpts], fill=(60, 72, 88), width=3 * ss, joint="curve")
        for quad, col, cen, normal in sorted(self.faces, key=lambda f: -np.linalg.norm(f[2] - eye)):
            if normal is not None and float(normal @ (eye - cen)) < 0:
                continue  # back-facing wall
            pts, depth = cam.project(quad)
            if depth.min() < 5.0:
                continue  # behind or at the camera
            d.polygon([tuple(p) for p in pts], fill=col, outline=tuple(min(255, v + 18) for v in col))

        tow = self.nearest_tow(tow)
        car = self.ref_enu[tow]
        overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        od = ImageDraw.Draw(overlay)

        def dot(p, r, fill):
            od.ellipse([p[0] - r * ss, p[1] - r * ss, p[0] + r * ss, p[1] + r * ss], fill=fill)

        n_los = n_nlos = 0
        for i, (_sat, direction, los, refl) in enumerate(self.rays.get(tow, [])):
            g = min(max(grow(i), 0.0), 1.0)
            n_los += los
            n_nlos += not los
            if g <= 0.0:
                continue
            path = [car, car + 260.0 * direction] if los else [car, refl, refl + 260.0 * direction]
            lengths = [float(np.linalg.norm(path[j + 1] - path[j])) for j in range(len(path) - 1)]
            left = g * sum(lengths)
            pts3 = [path[0]]
            for j, seg in enumerate(lengths):
                if left <= 0:
                    break
                f = min(1.0, left / seg)
                pts3.append(path[j] + f * (path[j + 1] - path[j]))
                left -= seg
            pts, _ = cam.project(np.array(pts3))
            colour = GOOD if los else BAD
            od.line([tuple(p) for p in pts], fill=colour + ((150,) if los else (235,)),
                    width=(3 if los else 4) * ss, joint="curve")
            if not los and len(pts3) > 2:
                dot(cam.project(refl)[0][0], 6, (255, 220, 120, 255))
            if g >= 1.0:
                dot(pts[-1], 7, colour + (230,))
                if pulse is not None:
                    # travel from the satellite towards the car
                    f = pulse(i) % 1.0
                    left = (1.0 - f) * sum(lengths)
                    for j, seg in enumerate(lengths):
                        if left <= seg:
                            q = path[j] + (left / seg) * (path[j + 1] - path[j])
                            dot(cam.project(q)[0][0], 9 if not los else 7, (255, 245, 220, 255))
                            break
                        left -= seg
        cp = cam.project(car)[0][0]
        glow = Image.new("RGBA", img.size, (0, 0, 0, 0))
        ImageDraw.Draw(glow).ellipse([cp[0] - 26 * ss, cp[1] - 26 * ss, cp[0] + 26 * ss, cp[1] + 26 * ss],
                                     fill=ACCENT + (120,))
        overlay = Image.alpha_composite(glow.filter(ImageFilter.GaussianBlur(10 * ss)), overlay)
        dot_d = ImageDraw.Draw(overlay)
        dot_d.ellipse([cp[0] - 11 * ss, cp[1] - 11 * ss, cp[0] + 11 * ss, cp[1] + 11 * ss], fill=FG + (255,))
        img = Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB").resize((W, H), Image.LANCZOS)
        return img, n_los, n_nlos


def vignette(img: Image.Image, strength: float = 0.75) -> Image.Image:
    yy, xx = np.mgrid[0:H, 0:W]
    r = np.hypot((xx - W / 2) / (W / 2), (yy - H / 2) / (H / 2)) / math.sqrt(2)
    mask = np.clip((r - 0.35) / 0.65, 0, 1) ** 1.6 * strength
    return Image.composite(Image.new("RGB", (W, H), BG), img, Image.fromarray((mask * 255).astype(np.uint8)))


def overlay_text(img: Image.Image, xy: tuple[float, float], text: str, fnt, colour: tuple, alpha: float,
                 glitch: float = 0.0) -> None:
    """Text blended over whatever is behind it; `glitch` pixels of chromatic split."""
    if alpha <= 0.0:
        return
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ld = ImageDraw.Draw(layer)
    if glitch >= 0.5:
        ld.text((xy[0] - glitch, xy[1]), text, font=fnt, fill=(0, 200, 255, int(170 * alpha)))
        ld.text((xy[0] + glitch, xy[1] + glitch * 0.3), text, font=fnt, fill=(255, 40, 90, int(170 * alpha)))
    ld.text(xy, text, font=fnt, fill=tuple(colour) + (int(255 * alpha),))
    img.paste(Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB"))


def hero_scene(city: CityRenderer, seconds: float = 6.5) -> Scene:
    """Cold open: from the first frame, the city and its reflected signals, with the claim on top."""
    nlos_at = {t: sum(not r[2] for r in city.rays.get(t, [])) for t in city.tows}
    tow = max(city.tows, key=lambda t: (nlos_at[t], -abs(t - city.tows[len(city.tows) // 2])))
    car = city.ref_enu[tow]
    order = sorted(range(len(city.rays[tow])), key=lambda i: city.rays[tow][i][2])  # NLOS first
    rank = {i: k for k, i in enumerate(order)}
    # darken the lower left, where the words go
    yy, xx = np.mgrid[0:H, 0:W]
    shade = np.clip((yy - 430) / 420.0, 0, 1) ** 0.8 * np.clip(1.25 - xx / 1500.0, 0, 1) * 0.93
    shade = Image.fromarray((np.clip(shade, 0, 1) * 255).astype(np.uint8))
    title_f, sub_f = font("bold", 96), font("semibold", 40)

    def frame(t: float) -> Image.Image:
        k = ease(t / seconds)
        theta = math.radians(-45.0 - 45.0 * k)
        radius, height = 250.0 + 150.0 * k, 330.0 - 50.0 * k
        eye = car + np.array([radius * math.cos(theta), radius * math.sin(theta), height])
        right = np.array([math.sin(theta), -math.cos(theta), 0.0])  # screen-right, horizontal
        target = car + 0.24 * radius * right + np.array([0.0, 0.0, 10.0])
        img, _, _ = city.render(eye, target, tow, focal=1250.0 + 150.0 * k,
                                grow=lambda i: 0.8 + t / 0.5 - 0.03 * rank[i],
                                pulse=lambda i: 0.37 * i + t / 1.6)
        img = vignette(img, 0.6)
        img = Image.composite(Image.new("RGB", (W, H), BG), img, shade)
        x = 110
        a1, a2 = 1.0, ease((t - 0.25) / 0.4)  # the first line is there from frame 0 (thumbnail)
        overlay_text(img, (x, 590 + 40 * (1 - a1)), tr("open1"), title_f, FG, a1)
        glitch = 14.0 * max(0.0, 1.0 - abs(t - 0.8) / 0.35) + (6.0 if 2.05 < t < 2.15 else 0.0)
        overlay_text(img, (x, 705 + 40 * (1 - a2)), tr("open2"), title_f, BAD, a2, glitch)
        d = ImageDraw.Draw(img)
        cx = x
        for i, (label, colour) in enumerate(zip(tr("open3"), (BAD, WARN, (240, 200, 80)))):
            a = ease((t - 1.6 - 0.3 * i) / 0.4)
            w = d.textlength(label, font=sub_f) + 74
            if a > 0:
                y = 865 + 20 * (1 - a)
                layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
                ld = ImageDraw.Draw(layer)
                ld.rounded_rectangle([cx, y, cx + w, y + 66], 33, fill=BG + (int(200 * a),),
                                     outline=colour + (int(255 * a),), width=3)
                ld.ellipse([cx + 24, y + 24, cx + 42, y + 42], fill=colour + (int(255 * a),))
                ld.text((cx + 54, y + 10), label, font=sub_f, fill=FG + (int(255 * a),))
                img = Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")
                d = ImageDraw.Draw(img)
            cx += w + 24
        overlay_text(img, (x, 965), tr("open4"), font("semibold", 44), ACCENT, ease((t - 3.1) / 0.6))
        brand = font("bold", 44)
        overlay_text(img, (W - 110 - ImageDraw.Draw(img).textlength("libgnss++", font=brand), 60), "libgnss++",
                     brand, FG, 1.0)
        return img

    return Scene(seconds, frame, fade_in=False)


def map_scene(city: CityRenderer, detection: dict[str, float], seconds: float = 11.0) -> Scene:
    tows = city.tows
    span = 5.0 * seconds  # the drive plays at 5x
    nlos_at = np.array([sum(not r[2] for r in city.rays.get(t, [])) for t in tows])
    starts = [i for i, t in enumerate(tows) if t + span <= tows[-1]]
    best = max(starts[::5], key=lambda i: nlos_at[i:i + int(span * 5)].sum())
    t_start = tows[best]
    center = np.array([32.0, 0.0, 45.0])

    def frame(t: float) -> Image.Image:
        k = t / seconds
        theta = math.radians(-128.0 + 38.0 * k)
        eye = center + np.array([470.0 * math.cos(theta), 470.0 * math.sin(theta), 330.0 - 40.0 * k])
        img, n_los, n_nlos = city.render(eye, center, t_start + 5.0 * t)
        # top shade for the caption
        shade = Image.linear_gradient("L").rotate(180).resize((W, 260))
        img.paste(Image.new("RGB", (W, 260), BG), (0, 0), shade.point(lambda v: int(v * 0.85)))
        caption(img, tr("map_k"), tr("map_h"), tr("map_n"))
        d = ImageDraw.Draw(img)
        d.text((W - 430, 190), f"LOS  {n_los:2d}", font=font("mono", 40), fill=GOOD)
        d.text((W - 430, 240), f"NLOS {n_nlos:2d}", font=font("mono", 40), fill=BAD)
        a = ease((t - seconds * 0.55) / 0.8)
        if a > 0:
            box = Image.new("RGBA", (W, H), (0, 0, 0, 0))
            ImageDraw.Draw(box).rounded_rectangle([80, 700, 1010, 990], 18, fill=PANEL + (int(225 * a),))
            img = Image.alpha_composite(img.convert("RGBA"), box).convert("RGB")
            d = ImageDraw.Draw(img)
            d.text((110, 720), tr("map_res"), font=font("semibold", 32), fill=mix(PANEL, FG, a))
            d.text((110, 775), f"{100 * detection['recall']:.1f}%", font=font("bold", 110), fill=mix(PANEL, GOOD, a))
            d.text((110, 905), tr("recall"), font=font("regular", 30), fill=mix(PANEL, MUTED, a))
            d.text((560, 775), f"{100 * detection['precision']:.1f}%", font=font("bold", 110),
                   fill=mix(PANEL, GOOD, a))
            d.text((560, 905), tr("precision"), font=font("regular", 30), fill=mix(PANEL, MUTED, a))
            d.text((110, 945), f"{100 * detection['nlos_truth_fraction']:.0f}% " + tr("nlos_share"),
                   font=font("regular", 26), fill=mix(PANEL, MUTED, a))
        return img

    return Scene(seconds, frame)


def log_y(v: float, y0: float, y1: float, lo: float = 0.005, hi: float = 30.0) -> float:
    v = min(max(v, lo), hi)
    return y1 - (math.log10(v) - math.log10(lo)) / (math.log10(hi) - math.log10(lo)) * (y1 - y0)


def axes(d: ImageDraw.ImageDraw, box, ticks=(0.01, 0.1, 1.0, 10.0), hi: float = 30.0) -> None:
    x0, y0, x1, y1 = box
    d.rounded_rectangle([x0 - 20, y0 - 20, x1 + 20, y1 + 20], 14, fill=PANEL)
    for v in ticks:
        y = log_y(v, y0, y1, hi=hi)
        d.line([(x0, y), (x1, y)], fill=GRID, width=1)
        label = f"{v:g} m"
        d.text((x0 - 12 - d.textlength(label, font=font("mono", 20)), y - 12), label, font=font("mono", 20), fill=MUTED)


def fix_scene(before: list[dict], after: list[dict], wrong_before: float, wrong_after: float,
              seconds: float = 9.0) -> Scene:
    t_end = max(e["t"] for e in before + after)
    panels = [(before, tr("before"), wrong_before, 190), (after, tr("after"), wrong_after, 600)]

    def frame(t: float) -> Image.Image:
        img = blank()
        caption(img, tr("fix_k"), tr("fix_h"), tr("fix_n"))
        d = ImageDraw.Draw(img)
        sweep = ease(t / (seconds * 0.6))
        for k, (series, title, wrong, top) in enumerate(panels):
            if k == 1 and t < 1.2:
                continue
            local = sweep if k == 0 else ease((t - 1.2) / (seconds * 0.6))
            box = (180, top + 60, 1420, top + 330)
            axes(d, box)
            d.text((180, top + 8), title, font=font("semibold", 30), fill=FG)
            y_thr = log_y(0.5, box[1], box[3])
            d.line([(box[0], y_thr), (box[2], y_thr)], fill=BAD, width=2)
            shown = wrong_shown = 0
            for e in series:
                if e["t"] > local * t_end:
                    break
                x = box[0] + e["t"] / t_end * (box[2] - box[0])
                y = log_y(e["e3"], box[1], box[3])
                bad = e["e3"] > 0.5
                r = 6 if bad else 2
                d.ellipse([x - r, y - r, x + r, y + r], fill=BAD if bad else GOOD)
                shown += 1
                wrong_shown += bad
            rate = 100.0 * wrong_shown / max(shown, 1) if local < 1.0 else wrong
            col = BAD if k == 0 else GOOD
            d.text((1500, top + 90), f"{rate:.2f}%", font=font("bold", 120), fill=col)
            d.text((1505, top + 235), tr("wrong"), font=font("regular", 32), fill=MUTED)
        return img

    return Scene(seconds, frame)


def cov_scene(before: list[dict], after: list[dict], stats_before: dict, stats_after: dict,
              window: tuple[float, float], seconds: float = 9.0) -> Scene:
    panels = [(before, tr("cov_before"), stats_before, 190, BAD),
              (after, tr("cov_after"), stats_after, 600, GOOD)]
    t0, t1 = window

    def frame(t: float) -> Image.Image:
        img = blank()
        caption(img, tr("cov_k"), tr("cov_h"), tr("cov_n"))
        d = ImageDraw.Draw(img)
        for k, (series, title, st, top, col) in enumerate(panels):
            if k == 1 and t < 1.0:
                continue
            local = ease((t - (0.0 if k == 0 else 1.0)) / (seconds * 0.55))
            box = (180, top + 60, 1420, top + 330)
            axes(d, box, ticks=(0.01, 0.1, 1.0), hi=3.0)
            d.text((180, top + 8), title, font=font("semibold", 30), fill=FG)
            pts = [e for e in series if t0 <= e["t"] <= t0 + local * (t1 - t0)]
            band = Image.new("RGBA", (W, H), (0, 0, 0, 0))
            bd = ImageDraw.Draw(band)
            line, marks = [], []
            for e in pts:
                x = box[0] + (e["t"] - t0) / (t1 - t0) * (box[2] - box[0])
                bd.line([(x, box[3]), (x, log_y(3.0 * e["sh"], box[1], box[3], 0.005, 3.0))],
                        fill=ACCENT + (70,), width=3)
                y = log_y(e["eh"], box[1], box[3], 0.005, 3.0)
                line.append((x, y))
                if e["eh"] > 5.33 * e["sh"]:
                    marks.append((x, y))
            img.paste(Image.alpha_composite(img.convert("RGBA"), band).convert("RGB"))
            d = ImageDraw.Draw(img)
            for p in line:
                d.ellipse([p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2], fill=FG)
            for x, y in marks:
                d.line([(x - 11, y - 11), (x + 11, y + 11)], fill=BAD, width=5)
                d.line([(x - 11, y + 11), (x + 11, y - 11)], fill=BAD, width=5)
            a = ease((t - (2.0 if k == 0 else 3.0)) / 0.6)
            d.text((1490, top + 60), f"{st['fix_sigma_h_median_m'] * 100:.1f} cm", font=font("bold", 70),
                   fill=mix(BG, col if k == 1 else WARN, a))
            d.text((1495, top + 140), tr("sigma"), font=font("regular", 28), fill=mix(BG, MUTED, a))
            d.text((1490, top + 185), f"{st['fix_misleading_h']} / {st['fix_misleading_v']}", font=font("bold", 70),
                   fill=mix(BG, col, a))
            d.text((1495, top + 265), tr("mislead") + " (H / V)", font=font("regular", 28), fill=mix(BG, MUTED, a))
        return img

    return Scene(seconds, frame)


def summary_scene(summary: dict, seconds: float = 7.0) -> Scene:
    cols = [("nishishinjuku", tr("dev")), ("marunouchi", tr("hold"))]

    def cell(name: str, row: int) -> tuple[str, str]:
        b, a = summary[name]["arms"]["baseline"], summary[name]["arms"]["all"]
        det = summary[name]["nlos_detection"]
        if row == 0:
            return f"{b['wrong_fix_rate']:.2f}%", f"{a['wrong_fix_rate']:.2f}%"
        if row == 1:
            return f"{b['fix_misleading_h']} / {b['fix_misleading_v']}", f"{a['fix_misleading_h']} / {a['fix_misleading_v']}"
        if row == 2:
            return f"{100 * b['fix_sigma_h_median_m']:.1f} cm", f"{100 * a['fix_sigma_h_median_m']:.1f} cm"
        return "", f"{100 * det['recall']:.0f}% / {100 * det['precision']:.0f}%"

    def frame(t: float) -> Image.Image:
        img = blank()
        d = ImageDraw.Draw(img)
        text_center(d, 90, tr("sum_h"), font("bold", 62), FG)
        for j, (_name, label) in enumerate(cols):
            text_center(d, 230, label, font("semibold", 38), ACCENT if j == 0 else WARN, 1010 + 500 * j)
        for i, row in enumerate(tr("sum_rows")):
            a = ease((t - 0.4 - 0.45 * i) / 0.5)
            y = 330 + 150 * i
            d.line([(120, y - 25), (W - 120, y - 25)], fill=GRID, width=2)
            d.text((130, y + 15), row, font=font("semibold", 36), fill=mix(BG, FG, a))
            for j, (name, _label) in enumerate(cols):
                before, after = cell(name, i)
                cx = 1010 + 500 * j
                if before:
                    txt = f"{before}  →  "
                    full = txt + after
                    w_full = d.textlength(full, font=font("bold", 48))
                    x = cx - w_full / 2
                    d.text((x, y + 5), txt, font=font("bold", 48), fill=mix(BG, MUTED, a))
                    d.text((x + d.textlength(txt, font=font("bold", 48)), y + 5), after, font=font("bold", 48),
                           fill=mix(BG, GOOD, a))
                else:
                    text_center(d, y + 5, after, font("bold", 48), mix(BG, GOOD, a), cx)
        text_center(d, H - 70, tr("sum_n"), font("regular", 26), MUTED)
        return img

    return Scene(seconds, frame)


def end_scene() -> Scene:
    lines = [
        "gnss city-nlos --pos first.pos --city-model plateau.gml ...",
        "gnss solve --nlos-weights map_nlos.csv --nlos-weight-mode exclude \\",
        "           --max-fix-misfit 12 --fixed-covariance --pos-uncertainty",
    ]

    def frame(t: float) -> Image.Image:
        img = blank()
        d = ImageDraw.Draw(img)
        text_center(d, 170, tr("end_h"), font("bold", 96), FG)
        for i, text in enumerate(lines):
            a = ease((t - 0.4 - 0.3 * i) / 0.5)
            d.text((250, 400 + 80 * i), text, font=font("mono", 40), fill=mix(BG, FG, a))
        a = ease((t - 1.6) / 0.6)
        text_center(d, 760, "github.com/rsasaki0109/gnssplusplus-library", font("semibold", 52), mix(BG, ACCENT, a))
        text_center(d, H - 70, tr("end_n"), font("regular", 24), MUTED)
        return img

    return Scene(5.0, frame)


def frames(scenes: list[Scene]) -> Iterator[Image.Image]:
    for scene in scenes:
        for i in range(round(scene.seconds * FPS)):
            t = i / FPS
            img = scene.frame(t)
            alpha = min(1.0, t / scene.fade_s if scene.fade_in else 1.0, (scene.seconds - t) / scene.fade_s)
            yield img if alpha >= 1.0 else Image.blend(blank(), img, max(alpha, 0.0))


def misleading_window(series: list[dict], span: float = 120.0) -> tuple[float, float]:
    """The span-second window with the most misleading epochs of `series`."""
    marks = [e["t"] for e in series if e["eh"] > 5.33 * e["sh"]]
    t_max = max(e["t"] for e in series)
    best = (0.0, -1)
    for start in np.arange(0.0, max(t_max - span, 0.0) + 1.0, 5.0):
        count = sum(start <= m <= start + span for m in marks)
        if count > best[1]:
            best = (float(start), count)
    return best[0], best[0] + span


def main() -> None:
    global LANG
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bench-dir", type=Path, default=REPO / "output/city_rtk_integrity",
                   help="output of scripts/run_city_rtk_integrity_benchmark.py")
    p.add_argument("--lang", choices=sorted(TEXT), default="en")
    p.add_argument("--output", type=Path, default=None,
                   help="default: output/promo/city_rtk_integrity_<lang>.mp4")
    p.add_argument("--no-gif", action="store_true")
    p.add_argument("--preview", type=float, default=None,
                   help="write one PNG frame at this time (s) instead of the video")
    args = p.parse_args()
    LANG = args.lang
    out = args.output or REPO / f"output/promo/city_rtk_integrity_{LANG}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)

    summary = json.loads((args.bench_dir / "summary.json").read_text())
    sc = bench.SCENARIOS["nishishinjuku"]
    run = args.bench_dir / "nishishinjuku"
    buildings = load_buildings(REPO / sc["gml"], *sc["center"])
    ref_enu = read_reference_enu(run / "reference.csv")
    rays = read_rays(run / "rays.csv")
    before = fix_series(run / "baseline.pos", run / "reference.csv")
    after = fix_series(run / "all.pos", run / "reference.csv")
    arms = summary["nishishinjuku"]["arms"]
    window = misleading_window(before)

    city = CityRenderer(buildings, ref_enu, rays)
    scenes = [
        hero_scene(city),
        map_scene(city, summary["nishishinjuku"]["nlos_detection"]),
        fix_scene(before, after, arms["baseline"]["wrong_fix_rate"], arms["all"]["wrong_fix_rate"]),
        cov_scene(before, after, arms["baseline"], arms["all"], window),
        summary_scene(summary),
        end_scene(),
    ]
    if args.preview is not None:
        t = args.preview
        for s in scenes:
            if t < s.seconds:
                png = out.with_suffix(f".{args.preview:g}s.png")
                s.frame(t).save(png)
                print(f"wrote {png}")
                return
            t -= s.seconds
        raise SystemExit("--preview is past the end")

    # the cold open, fully revealed, doubles as the poster / thumbnail
    poster = out.with_suffix(".png")
    scenes[0].frame(5.5).save(poster)
    print(f"wrote {poster}")

    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise SystemExit("ffmpeg not found")
    print(f"{len(scenes)} scenes, {sum(s.seconds for s in scenes):.1f} s")
    enc = subprocess.Popen(
        [ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    assert enc.stdin is not None
    for img in frames(scenes):
        enc.stdin.write(img.tobytes())
    enc.stdin.close()
    if enc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    print(f"wrote {out}")
    if not args.no_gif:
        gif = out.with_suffix(".gif")
        vf = ("fps=10,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];"
              "[b][p]paletteuse=dither=bayer:bayer_scale=4")
        subprocess.run([ffmpeg, "-v", "error", "-y", "-i", str(out), "-vf", vf, str(gif)], check=True)
        print(f"wrote {gif}")


if __name__ == "__main__":
    main()
