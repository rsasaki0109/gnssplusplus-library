#!/usr/bin/env python3
"""Render a video of what three `gnss fuse` options do to the heading.

Left without, right with --output-heading-hold, --attitude-yaw-sigma-scaling and
--output-mounting-yaw; both sides use --output-lateral-constraint and
--heading-latch-direction-check.

    python3 scripts/promo/render_heading_trust.py --before off.att.csv --after on.att.csv \\
        --reference-csv <PPC-Dataset>/tokyo/run2/reference.csv --place "PPC-Dataset Tokyo run2" \\
        --mounting 0:180:12 --stop 890:1000:12 --output heading_trust.mp4

--mounting and --stop are from:to:length, the first two in seconds after the heading latch.
Shown is the heading of the vehicle: yaw_deg on the left, yaw_deg - mounting_yaw_deg on
the right, against the reference heading corrected by the median angle between it and the
reference course.  The band is 3 times yaw_sigma_deg.  The angles on the road are
magnified, as the picture says.  Needs Pillow, NumPy and ffmpeg with libx264.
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
BEFORE, AFTER, BAD = (255, 170, 70), (70, 225, 190), (255, 92, 92)
PANEL, EDGE = (15, 20, 30), (48, 56, 70)
MAG = 6.0          # magnification of the angles on the road
VW, VH = 960, 620  # one 3D view
SS = 2             # its supersampling
STRIP = (110, 800, 1880, 1000)
INTRO_S, OVERVIEW_S, END_S, FADE_S = 4.0, 14.0, 7.0, 0.4


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def table(path: Path) -> np.ndarray:
    return np.genfromtxt(path, delimiter=",", skip_header=1)


class Data:
    def __init__(self, args) -> None:
        ref = table(args.reference_csv)
        speed, course = np.hypot(ref[:, 11], ref[:, 12]), np.degrees(np.arctan2(ref[:, 11], ref[:, 12]))
        slip = wrap(course - ref[:, 10])
        self.reference_mount = -float(np.median(slip[(speed > 5) & (np.abs(slip) < 20)]))
        before, after = table(args.before), table(args.after)
        if after.shape[1] < 10:
            raise SystemExit("--after needs the mounting_yaw_deg columns of --output-mounting-yaw")
        self.t0 = max(a[np.argmax(a[:, 7] < 30), 1] for a in (before, after))
        self.rt = ref[:, 0] - self.t0
        self.roll, self.pitch = ref[:, 8], ref[:, 9]
        self.head = np.unwrap(np.radians(ref[:, 10] - self.reference_mount))
        self.speed = speed
        dt = np.diff(self.rt, prepend=self.rt[0])
        self.e, self.n = np.cumsum(ref[:, 11] * dt), np.cumsum(ref[:, 12] * dt)
        self.arms = {}
        for name, a in (("before", before), ("after", after)):
            t = a[:, 1] - self.t0
            k = np.searchsorted(self.rt, t - 1e-3).clip(0, len(ref) - 1)
            ok = (t >= 0) & (np.abs(self.rt[k] - t) < 0.02)
            yaw = a[ok, 4] - (a[ok, 8] if name == "after" else 0.0)
            self.arms[name] = (t[ok], wrap(yaw - np.degrees(self.head[k[ok]])), a[ok, 7])
        self.mt, self.mount, self.mount_sigma = after[:, 1] - self.t0, after[:, 8], after[:, 9]
        self.end = float(self.arms["after"][0][-1])

    def arm(self, name: str, t: float) -> tuple[float, float]:
        at, err, sig = self.arms[name]
        return float(np.interp(t, at, err)), float(np.interp(t, at, sig))

    def inside(self, name: str, until: float = math.inf) -> float:
        t, err, sig = self.arms[name]
        k = t <= until
        return 100.0 * float(np.mean(np.abs(err[k]) < 3 * sig[k])) if k.any() else 100.0

    def drift_at_rest(self, name: str, t0: float, t1: float) -> float:
        """Change of the error from the first to the last epoch standing still in t0..t1."""
        t, err, _ = self.arms[name]
        k = np.flatnonzero((t >= t0) & (t <= t1) & (np.interp(t, self.rt, self.speed) < 0.3))
        return float(err[k[-1]] - err[k[0]]) if len(k) else math.nan

    def p95(self, name: str) -> float:
        return float(np.percentile(np.abs(self.arms[name][1]), 95))


def to_px(p: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Vehicle-heading frame (x right, y ahead, z up) to supersampled view pixels."""
    tilt = math.radians(23.0)
    fwd = np.array([0.0, math.cos(tilt), -math.sin(tilt)])
    up = np.array([0.0, math.sin(tilt), math.cos(tilt)])
    q = p - np.array([0.0, -9.5, 6.2])
    z = q @ fwd
    s = np.maximum(z, 0.05)
    return SS * np.stack([VW / 2 + 700 * q[..., 0] / s, 300 - 700 * (q @ up) / s], -1), z


def pts(a) -> list[tuple[float, float]]:
    return [(float(x), float(y)) for x, y in a]


def on_road(angle_deg, radius) -> np.ndarray:
    a, r = np.broadcast_arrays(np.radians(angle_deg), radius)
    return np.stack([r * np.sin(a), r * np.cos(a), np.zeros_like(r, float)], -1)


def view(data: Data, name: str, t: float, col: tuple) -> Image.Image:
    img = Image.new("RGB", (VW * SS, VH * SS), (11, 15, 22))
    d = ImageDraw.Draw(img, "RGBA")
    for y in range(0, 90 * SS, SS):
        k = y / (90 * SS)
        d.rectangle((0, y, VW * SS, y + SS), fill=mix((14, 22, 44), (11, 15, 22), k))
    head = float(np.interp(t, data.rt, data.head))
    e, n = float(np.interp(t, data.rt, data.e)), float(np.interp(t, data.rt, data.n))
    c, s = math.cos(head), math.sin(head)
    turn = lambda x, y: np.stack([c * x - s * y, s * x + c * y, np.zeros_like(x)], -1)  # noqa: E731

    grid = np.arange(-60.0, 61.0, 4.0)
    along = np.linspace(-60, 60, 61)
    for axis, origin in ((0, e), (1, n)):
        for g in grid - origin % 4.0:
            x, y = (np.full(61, g), along) if axis == 0 else (along, np.full(61, g))
            line = turn(x, y)
            px, z = to_px(line)
            for i in range(60):
                if z[i] > 0.6 and z[i + 1] > 0.6:
                    fade = max(0.0, 1 - math.hypot(*line[i, :2]) / 60)
                    d.line(pts(px[i:i + 2]), fill=(70, 90, 125, int(130 * fade)), width=SS)
    m = (data.rt > t - 12) & (data.rt <= t)
    if m.sum() > 1:
        px, z = to_px(turn(data.e[m] - e, data.n[m] - n))
        for i in range(len(px) - 1):
            if z[i] > 0.6 and z[i + 1] > 0.6:
                d.line(pts(px[i:i + 2]), fill=(88, 166, 255, 70), width=int(min(60, 1000 / z[i])))

    err, sig = data.arm(name, t)
    inside = abs(err) < 3 * sig
    fan = np.clip(np.linspace(err - 3 * sig, err + 3 * sig, 41) * MAG, -80, 80)
    for r, alpha in ((34.0, 60), (24.0, 45), (14.0, 40)):
        px, _ = to_px(np.vstack([np.zeros((1, 3)), on_road(fan, r)]))
        d.polygon(pts(px), fill=col + (alpha,))
    for edge in (fan[0], fan[-1]):
        px, _ = to_px(np.stack([np.zeros(3), on_road(edge, 34.0)]))
        d.line(pts(px), fill=col + (170,), width=2 * SS)
    px, _ = to_px(np.stack([np.zeros(3), on_road(np.clip(err * MAG, -80, 80), 34.0)]))
    d.line(pts(px), fill=col + (255,), width=5 * SS)
    for r in np.arange(3.0, 40.0, 3.0):  # the reference: straight ahead
        px, _ = to_px(on_road(0.0, np.array([r, r + 1.8])))
        d.line(pts(px), fill=((255, 255, 255) if inside else BAD) + (255,), width=4 * SS)

    k = min(int(np.searchsorted(data.rt, t)), len(data.rt) - 1)
    rot = np.asarray(rot_body_to_enu(data.roll[k], data.pitch[k], 0.0))
    cam = np.array([0.0, -9.5, 6.2])
    faces = []
    for face, shade_col in CAR:
        world = face @ rot.T
        normal = np.cross(world[1] - world[0], world[2] - world[0])
        size = np.linalg.norm(normal)
        if size < 1e-9 or np.dot(normal, cam - world.mean(0)) <= 0:
            continue
        shade = 0.42 + 0.58 * max(0.0, float(np.dot(normal / size, LIGHT)))
        px, z = to_px(world)
        faces.append((float(z.mean()), px, tuple(round(v * shade) for v in shade_col)))
    for _, px, face_col in sorted(faces, key=lambda f: -f[0]):
        d.polygon(pts(px), fill=face_col + (255,), outline=mix(face_col, BG, 0.4) + (255,))
    return img.resize((VW, VH), Image.LANCZOS)


def right_text(d, x, y, text, f, fill) -> None:
    d.text((x - d.textlength(text, font=f), y), text, font=f, fill=fill)


def plot(d, box, data: Data, name: str, col: tuple, t0: float, t1: float, now: float, limit: float, band=True) -> None:
    """Heading error with its 3-sigma band, up to `now`; red where the error leaves the band."""
    x0, y0, x1, y1 = box
    t, err, sig = data.arms[name]
    k = (t >= t0 - 1) & (t <= min(now, t1))
    if k.sum() < 2:
        return
    X = x0 + (t[k] - t0) / (t1 - t0) * (x1 - x0)
    X = X.clip(x0, x1)
    Y = lambda v: (y0 + y1) / 2 - np.clip(v, -limit, limit) / limit * (y1 - y0) / 2  # noqa: E731
    err, sig = err[k], sig[k]
    if band:
        d.polygon(pts(np.stack([X, Y(err + 3 * sig)], 1)) + pts(np.stack([X, Y(err - 3 * sig)], 1)[::-1]),
                  fill=col + (70,))
    y = Y(err)
    out = np.abs(err) >= 3 * sig
    for i in range(len(X) - 1):
        d.line((X[i], y[i], X[i + 1], y[i + 1]), fill=(BAD if band and out[i] else col) + (255,), width=3)


def axes(d, box, limit: float, ticks: list[tuple[float, str]]) -> None:
    x0, y0, x1, y1 = box
    d.rectangle(box, fill=PANEL + (255,), outline=EDGE + (255,))
    for v in (-limit / 2, 0, limit / 2):
        y = (y0 + y1) / 2 - v / limit * (y1 - y0) / 2
        d.line((x0, y, x1, y), fill=((200, 208, 220, 255) if v == 0 else (42, 52, 70, 255)), width=2 if v == 0 else 1)
        right_text(d, x0 - 10, y - 12, f"{v:+.0f}°" if v else "0°", font("regular", 20), MUTED + (255,))
    for x, label in ticks:
        d.text((x - d.textlength(label, font=font("regular", 18)) / 2, y1 + 6), label, font=font("regular", 18),
               fill=MUTED + (255,))


def mount_panel(d, data: Data, t: float, t1: float) -> None:
    x0, y0, x1, y1 = 1500, 142, 1890, 410
    d.rounded_rectangle((x0, y0, x1, y1), 12, fill=(15, 20, 30, 235), outline=EDGE + (255,))
    m, s = float(np.interp(t, data.mt, data.mount)), float(np.interp(t, data.mt, data.mount_sigma))
    d.text((x0 + 18, y0 + 12), "IMU against the car", font=font("bold", 22), fill=FG + (255,))
    d.text((x0 + 18, y0 + 42), f"{m:+.2f}° ± {s:.2f}°", font=font("bold", 34), fill=AFTER + (255,))
    bx0, bx1, by0, by1, lim = x0 + 50, x1 - 18, y0 + 96, y1 - 36, 3.0
    Y = lambda v: (by0 + by1) / 2 - np.clip(v, -lim, lim) / lim * (by1 - by0) / 2  # noqa: E731
    final = float(data.mount[-1])
    for v in (-2, 0, 2):
        d.line((bx0, Y(v), bx1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, bx0 - 6, Y(v) - 10, f"{v:+d}°" if v else "0°", font("regular", 16), MUTED + (255,))
    for x in np.arange(bx0, bx1, 14):
        d.line((x, Y(final), x + 7, Y(final)), fill=(255, 255, 255, 170), width=2)
    k = (data.mt >= 0) & (data.mt <= t)
    if k.sum() > 1:
        X = bx0 + data.mt[k] / t1 * (bx1 - bx0)
        lo, hi = Y(data.mount[k] - 3 * data.mount_sigma[k]), Y(data.mount[k] + 3 * data.mount_sigma[k])
        d.polygon(pts(np.stack([X, hi], 1)) + pts(np.stack([X, lo], 1)[::-1]), fill=AFTER + (60,))
        d.line(pts(np.stack([X, Y(data.mount[k])], 1)), fill=AFTER + (255,), width=3)
    d.text((bx0, y1 - 28), "dashed: value at the end of the drive", font=font("regular", 15), fill=MUTED + (255,))


def heading(d, title: str, caption: str) -> None:
    d.text((40, 22), title, font=font("bold", 42), fill=FG + (255,))
    d.text((40, 76), caption, font=font("regular", 26), fill=MUTED + (255,))


def drive_frame(data: Data, scene: dict, k: float) -> Image.Image:
    t = scene["t0"] + k * (scene["t1"] - scene["t0"])
    img = Image.new("RGB", (W, H), BG)
    for x, name, col in ((0, "before", BEFORE), (VW, "after", AFTER)):
        img.paste(view(data, name, t, col), (x, 130))
    d = ImageDraw.Draw(img, "RGBA")
    d.line((VW, 130, VW, 130 + VH), fill=EDGE + (255,), width=3)
    heading(d, scene["title"], scene["caption"])
    rate = (scene["t1"] - scene["t0"]) / scene["length"]
    v = float(np.interp(t, data.rt, data.speed))
    state = "standing still" if v < 0.3 else f"{3.6 * v:.0f} km/h"
    right_text(d, W - 40, 30, f"{state}   ×{rate:.0f} speed", font("bold", 28), FG + (255,))
    for x, name, label, col in ((30, "before", "WITHOUT", BEFORE), (VW + 30, "after", "WITH", AFTER)):
        err, sig = data.arm(name, t)
        d.rounded_rectangle((x - 14, 142, x + 356, 326), 12, fill=(11, 15, 22, 215))
        d.text((x, 146), label, font=font("bold", 30), fill=col + (255,))
        d.text((x, 186), f"{err:+.1f}°", font=font("bold", 64), fill=FG + (255,))
        d.text((x, 262), f"heading error, claimed ±{3 * sig:.1f}° (3σ)", font=font("regular", 22), fill=MUTED + (255,))
        if abs(err) >= 3 * sig:
            d.text((x, 292), "truth is outside", font=font("bold", 24), fill=BAD + (255,))
    if scene["kind"] == "mounting":
        mount_panel(d, data, t, scene["t1"])
    note = f"white: true heading    line: estimate    fan: ±3σ    angles on the road ×{MAG:.0f}"
    d.text((40, 718), note, font=font("regular", 20), fill=(205, 212, 224, 255))
    d.text((40, 760), "Heading error", font=font("bold", 24), fill=FG + (255,))
    limit = 6.0
    step = 30 if scene["t1"] - scene["t0"] > 60 else 10
    x_of = lambda s: STRIP[0] + s / (scene["t1"] - scene["t0"]) * (STRIP[2] - STRIP[0])  # noqa: E731
    axes(d, STRIP, limit, [(x_of(s), f"{s:.0f} s") for s in np.arange(0, scene["t1"] - scene["t0"], step)])
    for name, col in (("before", BEFORE), ("after", AFTER)):
        plot(d, STRIP, data, name, col, scene["t0"], scene["t1"], t, limit, band=False)
    return img


def overview_frame(data: Data, scene: dict, k: float) -> Image.Image:
    t = min(1.0, k / 0.88) * data.end
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    heading(d, scene["title"], scene["caption"])
    for y, name, label, col in ((170, "before", "WITHOUT", BEFORE), (610, "after", "WITH", AFTER)):
        box = (110, y, 1480, y + 360)
        minutes = [(110 + m * 60 / data.end * 1370, f"{m} min") for m in range(0, int(data.end // 60) + 1, 5)]
        axes(d, box, 6.0, minutes)
        plot(d, box, data, name, col, 0.0, data.end, t, 6.0)
        d.text((1530, y + 20), label, font=font("bold", 34), fill=col + (255,))
        d.text((1530, y + 80), f"{data.inside(name, t):.0f} %", font=font("bold", 120), fill=FG + (255,))
        d.text((1530, y + 226), "of the time the truth is", font=font("regular", 26), fill=MUTED + (255,))
        d.text((1530, y + 260), "inside the claimed ±3σ", font=font("regular", 26), fill=MUTED + (255,))
    right_text(d, W - 40, 30, f"×{data.end / (0.88 * scene['length']):.0f} speed", font("bold", 28), FG + (255,))
    d.text((110, 1032), "line: heading error    band: ±3σ    red: truth outside the band", font=font("regular", 20),
           fill=(205, 212, 224, 255))
    return img


def card_frame(data: Data, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre = lambda y, text, f, fill: d.text(((W - d.textlength(text, font=f)) / 2, y), text, font=f, fill=fill)  # noqa: E731
    if scene["kind"] == "intro":
        centre(400, "Which way is the car facing?", font("bold", 84), FG + (255,))
        centre(520, "And how far can you trust the answer?", font("regular", 44), AFTER + (255,))
        centre(640, f"{scene['place']}  ·  GNSS + IMU, no camera", font("regular", 28), MUTED + (255,))
        return img
    centre(90, "One drive, three new options", font("bold", 64), FG + (255,))
    a, b = (data.drift_at_rest(arm, *scene["stop"][:2]) for arm in ("before", "after"))
    rows = [("Heading drift over the stop shown", f"{abs(a):.1f}°", f"{abs(b):.1f}°", "--output-heading-hold"),
            ("Truth inside the claimed ±3σ", f"{data.inside('before'):.0f} %", f"{data.inside('after'):.0f} %",
             "--attitude-yaw-sigma-scaling"),
            ("IMU mounting angle", "taken for 0°", f"{data.mount[-1]:+.2f}°", "--output-mounting-yaw"),
            ("Heading error, 95 % of the time below", f"{data.p95('before'):.1f}°", f"{data.p95('after'):.1f}°",
             "all three")]
    d.text((1090, 215), "without", font=font("bold", 28), fill=BEFORE + (255,))
    d.text((1440, 215), "with", font=font("bold", 28), fill=AFTER + (255,))
    for i, (label, before, after, flag) in enumerate(rows):
        shown = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.5 * i)))
        alpha, y = int(255 * shown), 275 + 155 * i
        d.line((160, y - 12, 1760, y - 12), fill=EDGE + (alpha,), width=2)
        d.text((160, y + 8), label, font=font("bold", 36), fill=FG + (alpha,))
        d.text((160, y + 62), flag, font=font("regular", 26), fill=MUTED + (alpha,))
        d.text((1090, y + 18), before, font=font("bold", 50), fill=BEFORE + (alpha,))
        d.text((1440, y + 18), after, font=font("bold", 50), fill=AFTER + (alpha,))
    centre(930, f"{scene['place']}. A development drive, picked because the effect is easy to see; the options are off by default.",
           font("regular", 24), MUTED + (255,))
    centre(966, f"Vehicle heading; reference corrected by its own mounting angle ({data.reference_mount:+.2f}°).",
           font("regular", 24), MUTED + (255,))
    centre(1010, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    return img


FRAMES = {"intro": card_frame, "end": card_frame, "overview": overview_frame,
          "mounting": drive_frame, "stop": drive_frame}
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
    parser.add_argument("--before", type=Path, required=True)
    parser.add_argument("--after", type=Path, required=True)
    parser.add_argument("--reference-csv", type=Path, required=True)
    parser.add_argument("--place", default="")
    parser.add_argument("--mounting", type=span, required=True)
    parser.add_argument("--stop", type=span, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    data = Data(args)
    drive = lambda kind, s, title, caption: dict(kind=kind, t0=s[0], t1=s[1], length=s[2], title=title, caption=caption)  # noqa: E731
    scenes = [
        dict(kind="intro", length=INTRO_S, place=args.place),
        drive("mounting", args.mounting, "1  The IMU is not mounted straight",
              "Braking and turning show how far it is off. The first minutes are rough, then it settles"),
        drive("stop", args.stop, "2  Waiting at a stop", "Without: the gyro keeps turning a car that stands still"),
        dict(kind="overview", length=OVERVIEW_S, title="3  Saying how sure it is",
             caption="The claimed uncertainty over the whole drive"),
        dict(kind="end", length=END_S, place=args.place, stop=args.stop),
    ]
    _STATE.update(data=data, scenes=scenes)
    if args.still:
        for t in args.still:
            path = args.output.with_name(f"{args.output.stem}_{t:g}.png")
            Image.frombytes("RGB", (W, H), render(int(t * FPS))).save(path)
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
