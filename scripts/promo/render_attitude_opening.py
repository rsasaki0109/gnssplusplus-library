#!/usr/bin/env python3
"""Render the full-screen opening of render_attitude_reel.py: a tunnel, a beam and a drone.

    python3 scripts/promo/render_attitude_opening.py --reference-csv <drive>/reference.csv --road-csv <run>/reference.csv \\
        --before <prefix> --after <prefix> --outage 187943:188003 --beam antenna_pointing.mp4 \\
        --radio <flight> --nav-obs vis.csv --output opening.mp4

The drive is that of render_tunnel_exit.py, the flight that of render_drone_attitude.py, --beam the output of
render_antenna_pointing.py, of which a part is enlarged.  Needs Pillow, NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import csv
import math
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFilter

sys.path.insert(0, str(Path(__file__).resolve().parent))

import render_drone_attitude as rda  # noqa: E402
import render_tunnel_exit as rte  # noqa: E402
from render_lost_heading import FPS, H, W, metres, pts  # noqa: E402
from render_montage import ease, font  # noqa: E402

GOOD, BAD, WHITE = (72, 226, 190), (255, 96, 76), (246, 250, 255)
TUNNEL_S, BEAM_S, DRONE_S = 4.2, 2.0, 3.6
BEAM_FROM, BEAM_CROP = 24.2, (330, 132, 1410, 740)
FLASH_S = 0.16


def bloom(img: Image.Image, strength: float = 0.75) -> Image.Image:
    """Bright parts glow; darker towards the corners."""
    small = img.resize((W // 4, H // 4), Image.BILINEAR).point(lambda v: max(0, v - 70) * 1.35)
    glow = ImageChops.add(small.filter(ImageFilter.GaussianBlur(5)), small.filter(ImageFilter.GaussianBlur(22)))
    img = ImageChops.screen(img, glow.point(lambda v: v * strength).resize((W, H), Image.BICUBIC))
    return ImageChops.multiply(img, VIGNETTE)


def vignette() -> Image.Image:
    y, x = np.mgrid[0:H, 0:W]
    r = np.hypot((x - W / 2) / (W / 2), (y - H / 2) / (H / 2))
    v = np.clip(1.08 - 0.42 * np.clip(r - 0.45, 0, 1) ** 1.3, 0, 1)
    return Image.fromarray((255 * np.repeat(v[..., None], 3, 2)).astype(np.uint8))


VIGNETTE = vignette()
UPPER = Image.fromarray(np.repeat((205 * np.clip((520 - np.arange(H)) / 200, 0, 1)).astype(np.uint8)[:, None], W, 1))  # behind the title


def headline(img: Image.Image, text: str, y: float, size: int, k: float, colour=WHITE, x: float = W / 2) -> Image.Image:
    """Large text with a soft shadow that rises into place while `k` goes from 0 to 1."""
    k = ease(k)
    if k <= 0:
        return img
    f = font("bold", size)
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    at = (x, y + 36 * (1 - k))
    d.text(at, text, font=f, fill=(0, 0, 0, 255), anchor="mm")
    layer = layer.filter(ImageFilter.GaussianBlur(14))
    layer = Image.alpha_composite(layer, layer)
    ImageDraw.Draw(layer).text(at, text, font=f, fill=colour + (255,), anchor="mm")
    layer.putalpha(layer.getchannel("A").point(lambda v: int(v * k)))
    return Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")


def note(img: Image.Image, text: str) -> None:
    ImageDraw.Draw(img).text((W / 2, H - 30), text, font=font("regular", 19), fill=(176, 185, 202), anchor="mm", stroke_width=2, stroke_fill=(8, 10, 16))


def draw_tunnel(data, k: float) -> Image.Image:
    """The three cars in the drawn tunnel, seen from ahead."""
    drive, ss = data["drive"], rte.SS
    t = drive.out[0] + data["span"][0] + (0.45 * k + 0.55 * k * k) * (data["span"][1] - data["span"][0])
    down = np.array([0, 0, rte.ANTENNA_M])
    true, left, right = drive.at(t) - down, drive.estimate("before", t) - down, drive.estimate("after", t) - down
    img = Image.new("RGB", (W * ss, H * ss), (7, 8, 14))
    d = ImageDraw.Draw(img, "RGBA")
    dist = 15.0 + 11.0 * k
    cam = rte.Camera(true + [0, 0, 0.2 - 1.6 * k], dist, drive.true_pose(t)[2] + 180 + 19 - 11 * k)
    for name in ("road", "tunnel"):
        rte.ribbon(d, cam, getattr(drive, name), 4.6, (46, 52, 68, 255) if name == "road" else (74, 26, 38, 255), rte.TUNNEL + (255,))
    line = drive.tunnel
    along = np.gradient(line[:, :2], axis=0)
    along /= np.maximum(np.linalg.norm(along, axis=1), 1e-9)[:, None]
    a = np.linspace(0, math.pi, 61)
    for i in np.argsort(-cam(line)[1]):
        arch = np.column_stack([line[i, 0] - along[i, 1] * 6.2 * np.cos(a), line[i, 1] + along[i, 0] * 6.2 * np.cos(a), line[i, 2] + 6.4 * np.sin(a)])
        q, z = cam(arch)
        if z.min() > 3.0 and z.min() < 260:
            near = float(np.clip(1.25 - z.mean() / 170, 0.12, 1))
            d.line(pts(q), fill=(255, 84, 104, int(235 * near)), width=max(2, round(ss * 150 / z.mean())), joint="curve")
    for p, c in ((left, BAD), (right, GOOD)):
        q, z = cam(np.stack([p, p + [0, 0, 3.4]]))
        if z.min() > 2:
            for w, alpha in ((16, 40), (8, 80), (3, 230)):
                d.line(pts(q), fill=c + (alpha,), width=w * ss)
    for where, name, tint in sorted(((left, "before", BAD), (right, "after", GOOD)), key=lambda c: -cam(c[0])[1]):
        if cam(where)[1] > 3:
            rte.draw_mesh(d, cam, cam.at, where, drive.pose(name, t), 1.0, tint)
    rte.draw_mesh(d, cam, cam.at, true, drive.true_pose(t), 1.0)
    img = bloom(img.resize((W, H), Image.LANCZOS))
    d = ImageDraw.Draw(img)
    for p, name, c in ((left, "before", BAD), (right, "after", GOOD)):
        q, z = cam(p + [0, 0, 3.6])
        off = drive.error(name, t)
        if z > 3 and (name == "after" or off > 6):
            d.text((q[0] / ss, q[1] / ss - 26), metres(off) + " off", font=font("bold", 46 if name == "after" else 54), fill=c, anchor="ms", stroke_width=4, stroke_fill=(8, 8, 14))
    return img


def tunnel_frame(data, k: float) -> Image.Image:
    img = draw_tunnel(data, k)
    img = headline(img, "GNSS is gone.", 880, 104, 1.0)
    img = headline(img, "Only one of them still knows where it is.", 978, 50, (k * TUNNEL_S - 0.9) / 0.4, GOOD)
    note(img, "White: the true car. Red and green: two settings on the same data. Real drive, GNSS taken out on purpose, the tunnel is only drawn.")
    return img


def beam_frame(data, k: float) -> Image.Image:
    i = min(int(k * BEAM_S * FPS), len(data["beam"]) - 1)
    zoom = 1 + 0.10 * k
    img = Image.open(data["beam"][i]).convert("RGB")
    w, h = W / zoom, H / zoom
    x, y = (W - w) * 0.45, (H - h) * 0.35
    img = bloom(img.resize((W, H), Image.LANCZOS, box=(x, y, x + w, y + h)), 0.6)
    img = headline(img, "Know the attitude,", 470, 84, k * BEAM_S / 0.25, x=1400)
    img = headline(img, "hold the beam.", 575, 84, (k * BEAM_S - 0.2) / 0.25, GOOD, x=1400)
    note(img, "Real drive, simulated antenna and beam")
    return img


def drone_frame(data, k: float) -> Image.Image:
    flight = data["flight"]
    t = 9.0 + 5.4 * k
    img = bloom(rda.draw_sky(flight, t, 172 + 46 * k), 0.55)
    dark = ease((k * DRONE_S - 0.5) / 0.5)
    img = Image.composite(Image.new("RGB", (W, H), (6, 9, 16)), img, UPPER.point(lambda v: int(v * dark)))
    img = headline(img, "Which way does it point?", 190, 132, (k * DRONE_S - 0.5) / 0.45)
    img = headline(img, "Roll, pitch and heading from GNSS and an IMU", 312, 52, (k * DRONE_S - 1.0) / 0.45, GOOD)
    note(img, "Simulated flight and signals. Data: PPC-Dataset (MIT, Taro Suzuki). Solved and drawn with libgnss++.")
    return img


SHOTS = ((tunnel_frame, TUNNEL_S), (beam_frame, BEAM_S), (drone_frame, DRONE_S))
_STATE: dict = {}


def render(i: int) -> bytes:
    t = i / FPS
    for shot, (draw, length) in enumerate(SHOTS):
        if t < length - 1e-9:
            break
        t -= length
    img = draw(_STATE, min(1.0, t / length))
    if shot and t < FLASH_S:
        img = Image.blend(img, Image.new("RGB", (W, H), (214, 236, 246)), 0.75 * (1 - t / FLASH_S))
    return img.tobytes()


def directions_of(path: Path) -> dict[str, np.ndarray]:
    """East, north, up of each satellite from `gnss visibility --csv`."""
    directions: dict[str, np.ndarray] = {}
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            a, e = np.radians([float(row["azimuth_deg"]), float(row["elevation_deg"])])
            directions.setdefault(row["satellite"], np.array([np.cos(e) * np.sin(a), np.cos(e) * np.cos(a), np.sin(e)]))
    return directions


def write_video(output: Path, frame, count: int, jobs: int) -> int:
    """Encode `count` frames; `frame` gives the bytes of one."""
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-crf", "17", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(jobs) as pool:
        for raw in pool.imap(frame, range(count), chunksize=2):
            encoder.stdin.write(raw)
    encoder.stdin.close()
    return encoder.wait()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for option in ("--reference-csv", "--road-csv", "--before", "--after", "--beam", "--radio", "--nav-obs", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--outage", type=rte.span, required=True, help="from:to, tow")
    parser.add_argument("--span", type=float, nargs=2, default=(21.6, 47.0), help="seconds of the outage to show")
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    rte.CW, rte.PH, rte.FOCAL, rte.DOWN_DEG = W, H, 1500.0, 13.0
    # The sky of the drone video, full screen: its view is laid out for a panel 1150 wide.
    rda.SKY, view, f = (0, 0, W, H), rda.View, W / 1150
    rda.View = lambda az, el, cx, cy, scale: view(az, el, f * cx, f * cy + 60, f * scale * (1.6 if scale > 400 * rda.SS else 1.0))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames = args.output.with_suffix(".beam")
    frames.mkdir(exist_ok=True)
    x0, y0, x1, y1 = BEAM_CROP
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(BEAM_FROM), "-i", str(args.beam), "-frames:v", str(round(BEAM_S * FPS)), "-vf",
                    f"crop={x1 - x0}:{y1 - y0}:{x0}:{y0},scale={W}:{H}:flags=lanczos", "-q:v", "2", str(frames / "%04d.jpg")], check=True)
    _STATE.update(drive=rte.Drive(args), span=args.span, flight=rda.Flight(args.radio, directions_of(args.nav_obs), True), beam=sorted(frames.glob("*.jpg")))
    if args.still:
        for v in args.still:
            Image.frombytes("RGB", (W, H), render(int(v * FPS))).save(args.output.with_name(f"{args.output.stem}_{v:g}.png"))
        shutil.rmtree(frames)
        return 0
    code = write_video(args.output, render, round(sum(s for _, s in SHOTS) * FPS), args.jobs)
    shutil.rmtree(frames)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
