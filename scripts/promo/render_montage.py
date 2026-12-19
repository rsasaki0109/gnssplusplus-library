#!/usr/bin/env python3
"""Render a short promotional montage of libgnss++ (MP4 + GIF preview).

Scenes, in order:

1. a cold open: quick cuts of the three results below, each with its
   headline number, ending on the name;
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
from PIL import Image, ImageDraw, ImageFilter, ImageFont, ImageSequence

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


def gif_frames(path: Path) -> tuple[list[Image.Image], list[float]]:
    gif = Image.open(path)
    frames: list[Image.Image] = []
    stamps: list[float] = []
    t = 0.0
    for f in ImageSequence.Iterator(gif):
        frames.append(f.convert("RGB"))
        stamps.append(t)
        t += (f.info.get("duration", 100) or 100) / 1000.0
    return frames, stamps


def cover(img: Image.Image, zoom: float = 1.0) -> Image.Image:
    """Scale to fill the whole frame (cropping the overflow), with an extra zoom."""
    s = max(W / img.width, H / img.height) * zoom
    big = img.resize((round(img.width * s), round(img.height * s)), Image.LANCZOS)
    x, y = (big.width - W) // 2, (big.height - H) // 2
    return big.crop((x, y, x + W, y + H))


def lower_third(img: Image.Image, big: str, big_col: tuple, line: str, note: str, a: float) -> None:
    """Dark gradient along the bottom, a headline number and two lines of text."""
    grad = Image.new("L", (1, H))
    for y in range(H):
        grad.putpixel((0, y), round(235 * ease((y - H * 0.45) / (H * 0.4))))
    img.paste(blank(), (0, 0), grad.resize((W, H)))
    if a <= 0:
        return
    shift = round((1 - a) * 40)
    mask = Image.new("L", (W, H), 0)
    md = ImageDraw.Draw(mask)
    md.text((110, 700 + shift), big, font=font("bold", 190), fill=255)
    img.paste(Image.new("RGB", (W, H), big_col), (0, 0), mask.point(lambda v: round(v * a)))
    d = ImageDraw.Draw(img)
    x = 110 + md.textlength(big, font=font("bold", 190)) + 50
    d.text((x, 770 + shift), line, font=font("semibold", 54), fill=mix(BG, FG, a))
    d.text((x, 850 + shift), note, font=font("regular", 30), fill=mix(BG, MUTED, a))


def mix(a: tuple, b: tuple, x: float) -> tuple:
    x = min(max(x, 0.0), 1.0)
    return tuple(round(a[i] + (b[i] - a[i]) * x) for i in range(3))


def teaser_scene(solution: Path, reference: Path) -> Scene:
    """Cold open: the three results that follow, cut fast, then the name."""
    hero, hero_t = gif_frames(REPO / "docs/odaiba_hero.gif")
    hero = [f.crop((270, 118, f.width, 446)) for f in hero]  # the 3D view only
    gui, gui_t = gif_frames(REPO / "docs/web_app_demo.gif")
    gui = [f.crop((0, 0, f.width, f.height - 40)) for f in gui]  # drop the caption strip

    tows, xyz, err, ref_xyz = read_fgo(solution, reference)
    origin = ref_xyz[0]
    ref_en = ecef_to_enu(ref_xyz, origin)[:, :2]
    sol_en = ecef_to_enu(xyz, origin)[:, :2]
    within = err < 0.5
    lo, hi = ref_en.min(axis=0), ref_en.max(axis=0)
    box = (160, 60, W - 160, 660)
    sc = min((box[2] - box[0]) / (hi - lo)[0], (box[3] - box[1]) / (hi - lo)[1])
    mid = (lo + hi) / 2
    cxp, cyp = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    sol_px = np.column_stack([cxp + (sol_en[:, 0] - mid[0]) * sc, cyp - (sol_en[:, 1] - mid[1]) * sc])
    ref_px = np.column_stack([cxp + (ref_en[:, 0] - mid[0]) * sc, cyp - (ref_en[:, 1] - mid[1]) * sc])
    fgo_base = blank()
    ImageDraw.Draw(fgo_base).line([tuple(p) for p in ref_px], fill=(52, 58, 66), width=12, joint="curve")
    fgo_layer, fgo_drawn = fgo_base.copy(), 0
    n = len(sol_px)

    cuts = [2.1, 2.1, 1.9, 2.2]  # urban RTK, FGO, browser, title
    starts = np.cumsum([0.0] + cuts)
    title_bg: list[Image.Image] = []

    def pick(frames, stamps, src_t):
        return frames[min(len(frames) - 1, max(0, int(np.searchsorted(stamps, src_t, side="right")) - 1))]

    def frame(t: float) -> Image.Image:
        nonlocal fgo_layer, fgo_drawn
        k = int(np.searchsorted(starts, t, side="right")) - 1
        k = min(k, len(cuts) - 1)
        lt = t - starts[k]
        punch = 1.0 + 0.06 * (1 - ease(lt / 0.35))  # small zoom-in on every cut
        if k == 0:
            img = cover(pick(hero, hero_t, 2.4 + lt * 2.0), punch + 0.04 * lt)
            lower_third(img, "0.38 m", GOOD, "vs 7.41 m (RTKLIB demo5)",
                        "Urban RTK, UrbanNav Odaiba: median horizontal error, selected segment",
                        ease((lt - 0.15) / 0.4))
        elif k == 1:
            upto = int(n * ease(lt / 1.6))
            if upto < fgo_drawn:
                fgo_layer, fgo_drawn = fgo_base.copy(), 0
            ld = ImageDraw.Draw(fgo_layer)
            for i in range(fgo_drawn, upto):
                x, y = sol_px[i]
                ld.ellipse((x - 6, y - 6, x + 6, y + 6), fill=GOOD if within[i] else WARN)
            fgo_drawn = upto
            img = fgo_layer.copy()
            if 0 < upto < n:
                x, y = sol_px[upto - 1]
                ImageDraw.Draw(img).ellipse((x - 14, y - 14, x + 14, y + 14), outline=FG, width=5)
            if punch > 1.0:
                img = cover(img, punch)
            pct = 100.0 * within[:max(upto, 1)].mean()
            lower_third(img, f"{pct:.1f}%", GOOD, "within 50 cm, GNSS/IMU factor graph",
                        "gnss_fgo_tc on PPC-Dataset Tokyo run1  ·  3D error vs reference",
                        ease((lt - 0.1) / 0.3))
        elif k == 2:
            src = 15.0 + lt * 3.2  # map overlay, then the skyplot
            img = cover(pick(gui, gui_t, src), punch + 0.03 * lt)
            if lt > cuts[2] - 0.05 and not title_bg:
                title_bg.append(img.filter(ImageFilter.GaussianBlur(18)))
            lower_third(img, "0 installs", ACCENT, "the same solvers in your browser",
                        "WebAssembly GUI  ·  files never leave the page",
                        ease((lt - 0.1) / 0.4))
        else:
            bg = title_bg[0] if title_bg else blank()
            img = Image.blend(bg, blank(), 0.55 + 0.25 * ease(lt / 0.6))
            a = ease(lt / 0.45)
            mask = Image.new("L", (W, H), 0)
            md = ImageDraw.Draw(mask)
            fnt = font("bold", 190)
            w = md.textlength("libgnss++", font=fnt)
            md.text(((W - w) / 2, 330 + round((1 - a) * 30)), "libgnss++", font=fnt, fill=round(255 * a))
            img.paste(Image.new("RGB", (W, H), FG), (0, 0), mask)
            d = ImageDraw.Draw(img)
            b = ease((lt - 0.35) / 0.5)
            if b > 0:
                text_center(d, 590, "A modern C++20 GNSS toolkit", font("regular", 52), mix(BG, FG, b))
                text_center(d, 670, "CLI  ·  library  ·  browser GUI  ·  Python  ·  ROS 2",
                            font("semibold", 38), mix(BG, ACCENT, b))
        flash = 1 - ease(lt / 0.12) if k > 0 else 0.0
        if flash > 0:
            img = Image.blend(img, Image.new("RGB", (W, H), FG), 0.7 * flash)
        return img

    return Scene(float(starts[-1]), frame)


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
        teaser_scene(args.fgo_solution, args.fgo_reference),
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
