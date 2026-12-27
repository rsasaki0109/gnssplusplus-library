#!/usr/bin/env python3
"""Render a video of `gnss fuse --output-outage-return`: a drive whose GNSS is taken out for 60 s, with and without.

    python3 scripts/promo/render_outage_return.py --reference-csv <drive>/reference.csv --road-csv <run>/reference.csv \\
        --before <prefix> --after <prefix> --outage 187943:188003 --output outage_return.mp4

The scenes and figures are those of PPC-Dataset tokyo/run1, tow 187843.2 to 188063, the rover observations between
--outage left out.  <prefix>.pos, <prefix>.att.csv and <prefix>.rtk are written by `gnss fuse` (--out, --attitude-csv,
--rtk-pos-out).  It writes nothing without GNSS, so <prefix>.coast.csv holds the state of the output filter every 0.1 s
from a debug print: tow, antenna ECEF x, y, z (m), roll, pitch, yaw (deg), speed (m/s), yaw sigma (deg).  Needs Pillow,
NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
from multiprocessing import get_context
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))

import render_vehicle_attitude as rva  # noqa: E402
from render_lost_heading import FADE_S, FPS, H, TRUTH, W, centre, faded, metres, pts, right_text  # noqa: E402
from render_montage import BG, FG, MUTED, ease, font  # noqa: E402

base = rva.base
base.LABELS.update(before="WITHOUT", after="WITH --output-outage-return")
LABELS, COLOURS, CW, MH, VH, TOP, EDGE = base.LABELS, base.COLOURS, base.CW, base.MH, base.VH, base.TOP, base.EDGE
base.MIN_HALF_M = 90.0
STRIPS = ((130, 890, 930, 1010), (1070, 890, 1870, 1010))
GNSS, DARK = (255, 214, 90), (150, 60, 70)
CREDIT = "Data: PPC-Dataset (Taroz and others), tokyo/run1. GNSS taken out for 60 s on purpose. Solved and drawn with libgnss++."
SKIP_S = 5.0  # as in the 157 tunnels of docs/attitude_ppc_validation.md


def thinned(line: np.ndarray, step_m: float = 4.0) -> np.ndarray:
    """Every point at least step_m from the last kept one: Pillow draws wide lines of tiny pieces ragged."""
    keep = [0]
    for i, p in enumerate(line):
        if np.hypot(*(p - line[keep[-1]])) >= step_m:
            keep.append(i)
    return line[keep]


class Drive(rva.Drive):
    def __init__(self, args) -> None:
        super().__init__(args)
        self.out = tuple(v - self.t0 for v in args.outage)
        road = np.genfromtxt(args.road_csv, delimiter=",", skip_header=1)[:, 5:8]
        road = ((road - self.origin) @ self.to_enu.T)[:, :2]
        k = (self.t >= self.out[0]) & (self.t <= self.out[1])
        self.roads = [(thinned(road), (74, 84, 104, 255), 13), (thinned(self.truth[k][:, :2]), DARK + (255,), 13)]
        self.back = {}
        for name in LABELS:
            stem, arm = getattr(args, name), self.arms[name]
            late = arm["pt"] >= self.out[1] + SKIP_S - 1e-3
            self.back[name] = np.percentile(arm["miss"][late], (50, 95))
            coast = np.genfromtxt(f"{stem}.coast.csv", delimiter=",")
            ct = coast[:, 0] - self.t0
            arm["speed_t"], arm["speed"] = ct, coast[:, 7]
            g = self.t[(self.t > self.out[0] + 0.1) & (self.t < self.out[1] - 0.1)]
            enu = np.stack([np.interp(g, ct, v) for v in ((coast[:, 1:4] - self.origin) @ self.to_enu.T).T], 1)
            turn = np.degrees(np.unwrap(np.radians(coast[:, 6])))
            att = np.stack([np.interp(g, ct, v) for v in (coast[:, 4], coast[:, 5], turn)], 1)
            # The IMU mounting angle that super() took off, at the start of the outage.
            i = np.searchsorted(arm["at"], self.out[0])
            slip = base.wrap(arm["yaw"][i - 1] - (arm["att"][i - 1, 2] - np.interp(arm["at"][i - 1], self.t, self.attitude[:, 2])))
            yaw = base.wrap(att[:, 2] - self.attitude[base.nearest(self.t, g), 2] + slip)
            new = dict(enu=enu, miss=np.linalg.norm(enu - self.truth[base.nearest(self.t, g)], axis=1), pt=g)
            j = np.searchsorted(arm["pt"], g[0])
            for key, rows in new.items():
                arm[key] = np.insert(arm[key], j, rows, axis=0)
            i = np.searchsorted(arm["at"], g[0])
            for key, rows in dict(att=att, yaw=yaw, sigma=np.interp(g, ct, coast[:, 8]), at=g).items():
                arm[key] = np.insert(arm[key], i, rows, axis=0)
            arm["turned"] = np.degrees(np.unwrap(np.radians(arm["yaw"])))
        rtk = np.array([[float(v) for v in line.split()[1:5]] for line in open(f"{args.after}.rtk", encoding="utf-8") if line[0] != "%"])
        self.gnss_t, self.gnss = rtk[:, 0] - self.t0, (rtk[:, 1:4] - self.origin) @ self.to_enu.T


def strip(d, data: Drive, box: tuple, key: str, now: float, t0: float, t1: float) -> None:
    x0, y0, x1, y1 = box
    X = lambda t: x0 + (np.asarray(t) - t0) / (t1 - t0) * (x1 - x0)  # noqa: E731
    d.rectangle(box, fill=base.PANEL + (255,), outline=EDGE + (255,))
    a, b = (float(np.clip(X(v), x0, x1)) for v in data.out)
    if b > a:
        d.rectangle((a, y0, b, y1), fill=DARK + (110,))
        d.text((a + 8, y0 + 26), "no GNSS", font=font("bold", 18), fill=(255, 170, 175, 255))
    if key == "miss":
        ticks = ((1, "1 m"), (30, "30 m"), (1000, "1 km"))
        Y = lambda v: y1 - np.log10(np.clip(v, 0.3, 4000) / 0.3) / np.log10(4000 / 0.3) * (y1 - y0)  # noqa: E731
    else:
        ticks = ((0, "0"), (50, "50"), (100, "100"))
        Y = lambda v: y1 - 8 - np.asarray(v) / 120 * (y1 - y0 - 12)  # noqa: E731
    for v, label in ticks:
        d.line((x0, Y(v), x1, Y(v)), fill=(42, 52, 70, 255), width=1)
        right_text(d, x0 - 10, Y(v) - 11, label, font("regular", 18), MUTED + (255,))
    for v in np.arange(np.ceil((t0 - data.out[1]) / 20) * 20, t1 - data.out[1] - 3, 20):
        centre(d, y1 + 5, f"{v:+.0f} s" if v else "GNSS back", font("regular", 18), MUTED + (255,), float(X(v + data.out[1])))
    series = [(data.t, 3.6 * data.speed, TRUTH, 6)] if key == "speed" else []
    for name, col in COLOURS.items():
        arm = data.arms[name]
        series.append((arm["pt"], arm["miss"], col, 3) if key == "miss" else (arm["speed_t"], 3.6 * arm["speed"], col, 3))
    for times, values, col, width in series:
        k = (times >= t0) & (times <= now)
        if k.sum() > 1:
            d.line(pts(np.stack([X(times[k]), Y(values[k])], 1)), fill=col + (255,), width=width)
    d.line((X(now), y0, X(now), y1), fill=FG + (140,), width=2)


def drive_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    frame = min(int(k * len(scene["times"])), len(scene["times"]) - 1)
    t, rate = float(scene["times"][frame]), (scene["t1"] - scene["t0"]) / scene["length"]
    dark = data.out[0] <= t < data.out[1]
    img = Image.new("RGB", (W, H), BG)
    for i, name in enumerate(LABELS):
        half = float(scene["zoom"][name][frame])
        panel = base.draw_map(data, name, t, half, 200.0)
        dots = ImageDraw.Draw(panel, "RGBA")
        seen = (data.gnss_t <= t) & (data.gnss_t > data.out[1] - 1 if t >= data.out[1] else data.gnss_t > t - 15)
        for x, y in (np.array([CW, MH]) / 2 + (data.gnss[seen][::3, :2] - data.at(t)[:2]) * [CW / 2 / half, -CW / 2 / half]):
            dots.ellipse((x - 3, y - 3, x + 3, y + 3), fill=GNSS + (255,))
        if dark:
            dots.rectangle((0, 0, CW, MH), fill=(60, 8, 16, 70))
        img.paste(panel, (i * CW, TOP))
        img.paste(base.draw_car(data, name, t), (i * CW, TOP + MH))
    d = ImageDraw.Draw(img, "RGBA")
    d.text((40, 14), scene["title"], font=font("bold", 38), fill=FG + (255,))
    d.text((40, 64), [text for since, text in scene["captions"] if t - data.out[1] >= since][-1], font=font("regular", 26), fill=MUTED + (255,))
    right_text(d, W - 40, 22, f"true speed {3.6 * data.speed[data.index(t)]:.0f} km/h   ×{rate:.0f}", font("bold", 28), FG + (255,))
    for i, name in enumerate(LABELS):
        x, arm = i * CW, data.arms[name]
        d.line((x, TOP, x, TOP + MH + VH), fill=EDGE + (255,), width=3)
        d.rounded_rectangle((x + 14, TOP + 12, x + 430, TOP + 178), 12, fill=(11, 15, 22, 215))
        d.text((x + 28, TOP + 16), LABELS[name], font=font("bold", 26), fill=COLOURS[name] + (255,))
        d.text((x + 28, TOP + 50), metres(data.error(name, t)), font=font("bold", 54), fill=FG + (255,))
        d.text((x + 28, TOP + 114), "from the true position", font=font("regular", 19), fill=MUTED + (255,))
        d.text((x + 28, TOP + 142), f"believes {3.6 * np.interp(t, arm['speed_t'], arm['speed']):.0f} km/h", font=font("bold", 22), fill=FG + (255,))
        text, col = ("NO GNSS", (200, 60, 75)) if dark else (f"GNSS BACK FOR {t - data.out[1]:.0f} s", (60, 130, 95)) if t >= data.out[1] else ("GNSS", (60, 130, 95))
        w = d.textlength(text, font=font("bold", 26))
        d.rounded_rectangle((x + CW - w - 50, TOP + 14, x + CW - 16, TOP + 58), 10, fill=col + (255,))
        d.text((x + CW - w - 33, TOP + 20), text, font=font("bold", 26), fill=FG + (255,))
        right_text(d, x + CW - 20, TOP + MH - 34, "ring: truth   dot: estimate   yellow: GNSS   own scale each", font("regular", 18), MUTED + (255,))
    d.line((0, TOP + MH, W, TOP + MH), fill=EDGE + (255,), width=2)
    for box, key, text in zip(STRIPS, ("miss", "speed"), ("3D position error, log scale", "Speed, km/h; white: truth")):
        d.text((box[0], box[1] - 25), text, font=font("bold", 19), fill=FG + (255,))
        strip(d, data, box, key, t, scene["t0"], scene["t1"])
    d.text((40, H - 30), CREDIT, font=font("regular", 17), fill=MUTED + (255,))
    return img


def intro_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 350, "60 seconds without GNSS", font("bold", 88), FG + (255,))
    centre(d, 480, "The signals come back. Does the car?", font("regular", 50), COLOURS["after"] + (255,))
    centre(d, 630, "Tokyo  ·  a real drive, its GNSS taken out for a minute  ·  GNSS + IMU, no camera", font("regular", 28), MUTED + (255,))
    centre(d, H - 46, CREDIT, font("regular", 19), MUTED + (255,))
    return img


def end_frame(data: Drive, scene: dict, k: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    centre(d, 56, "Same files, one more option", font("bold", 60), FG + (255,))
    xs = (1130, 1540)
    for x, name in zip(xs, ("WITHOUT", "WITH")):
        centre(d, 170, name, font("bold", 32), COLOURS[{"WITHOUT": "before", "WITH": "after"}[name]] + (255,), x)
    rows = [("This tunnel: half of the time below", *(metres(data.back[n][0]) for n in LABELS)),
            ("This tunnel: 95 % of the time below", *(metres(data.back[n][1]) for n in LABELS)),
            ("157 such tunnels of 60 s: above 50 m", "23", "9"),
            ("162 such tunnels of 180 s: above 50 m", "37", "12")]
    for i, (label, *values) in enumerate(rows):
        a, y = ease(min(1.0, max(0.0, k * scene["length"] / 0.8 - 0.5 * i))), 230 + 108 * i
        d.line((150, y - 6, 1770, y - 6), fill=faded(EDGE, a), width=2)
        d.text((150, y + 28), label, font=font("bold", 34), fill=faded(FG, a))
        for x, name, value in zip(xs, LABELS, values):
            centre(d, y + 18, value, font("bold", 52), faded(COLOURS[name], a), x)
    centre(d, 690, "Three positions over 2 s that move as their Doppler velocity says: position and speed go there.", font("regular", 30), FG + (255,))
    centre(d, 748, "gnss fuse ... --preset vehicle-attitude --output-outage-return 10", font("bold", 32), FG + (255,))
    for i, text in enumerate((
            f"3D position error from {SKIP_S:.0f} s after the GNSS is back; counts are of the 95 % value. This tunnel was picked because it shows the effect well.",
            "Tuned on these tunnels, not yet tested on new data. Off by default. It does not mend a wrong attitude.")):
        centre(d, 826 + 36 * i, text, font("regular", 24), MUTED + (255,))
    centre(d, 930, "github.com/rsasaki0109/gnssplusplus-library", font("bold", 26), FG + (255,))
    centre(d, H - 60, CREDIT, font("regular", 20), MUTED + (255,))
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


def span(text: str) -> tuple[float, float]:
    a, b = (float(v) for v in text.split(":"))
    return a, b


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
              dict(kind="drive", t0=data.out[0] - 22.0, t1=back + 1.0, length=13.0, title="A stop, then a minute in the dark",
                   captions=[(-1e9, "The car stops with centimetre positions"), (-60, "GNSS is gone. Both sides run on the IMU alone, and are the same"),
                             (-37, "The car pulls away. The filter takes the push for a slope and falls behind")]),
              dict(kind="drive", t0=back - 2.0, t1=data.end, length=23.0, title="GNSS is back",
                   captions=[(-1e9, "Both sides are 470 m from the car"), (0.4, "Good positions arrive, far outside what the filter thinks possible"),
                             (2.2, "Left they are refused and the estimate runs on. Right it goes to them after 2 s"),
                             (24, "Left the positions get through at last and pull the estimate back, slowly")]),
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
         "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    with get_context("fork").Pool(args.jobs) as pool:
        for frame in pool.imap(render, range(round(sum(s["length"] for s in scenes) * FPS)), chunksize=4):
            encoder.stdin.write(frame)
    encoder.stdin.close()
    return encoder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
