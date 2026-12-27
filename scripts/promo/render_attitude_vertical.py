#!/usr/bin/env python3
"""Render the attitude teaser for phones, 1080x1920: a tunnel, a beam and a drone in 15 s.

    python3 scripts/promo/render_attitude_vertical.py --reference-csv <drive>/reference.csv --road-csv <run>/reference.csv \\
        --before <prefix> --after <prefix> --outage 187943:188003 --radio <flight> --nav-obs vis.csv \\
        --output attitude_vertical.mp4 -- <options of render_antenna_pointing.py, one --scene>

Drawn anew for the tall picture, not cut from the wide one.  The drive and the flight are those of
render_attitude_opening.py; the scene is the part of the drive shown behind the beam.  The upper 13 % and the lower
18 % hold no text, as phone apps put theirs there.  Needs Pillow, NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))

import render_lost_heading as rlh  # noqa: E402

rlh.W, rlh.H = 1080, 1920  # before the modules below copy them

import render_antenna_pointing as rap  # noqa: E402
import render_attitude_opening as opening  # noqa: E402
import render_drone_attitude as rda  # noqa: E402
import render_tunnel_exit as rte  # noqa: E402
from render_attitude_opening import FLASH_S, GOOD, bloom, headline  # noqa: E402
from render_lost_heading import FPS, H, W  # noqa: E402
from render_montage import font  # noqa: E402

TUNNEL_S, BEAM_S, DRONE_S = 5.0, 3.0, 7.0
TOP = 330           # first line of text
NOTES = 1510        # first line of the small print
_STATE: dict = {}


def small_print(img: Image.Image, *lines: str) -> None:
    d = ImageDraw.Draw(img)
    for i, text in enumerate(lines):
        d.text((W / 2, NOTES + 34 * i), text, font=font("regular", 25), fill=(196, 204, 218), anchor="mm",
               stroke_width=3, stroke_fill=(8, 10, 16))


def tunnel_frame(k: float) -> Image.Image:
    img = opening.draw_tunnel(_STATE, k)
    s = k * TUNNEL_S
    img = headline(img, "GNSS is gone.", TOP, 132, 1.0)
    img = headline(img, "Only one of them still", TOP + 125, 66, (s - 0.9) / 0.4, GOOD)
    img = headline(img, "knows where it is.", TOP + 205, 66, (s - 0.9) / 0.4, GOOD)
    small_print(img, "White: the true car. Red and green: two settings, same data.",
                "Real drive. GNSS taken out on purpose, the tunnel is only drawn.")
    return img


def beam_frame(k: float) -> Image.Image:
    args = _STATE["beam_args"]
    scene, s = args.scenes[0], k * BEAM_S
    img, _ = rap.sky_view(_STATE["beam"], args, scene["start"] + s * scene["speed"], s + 13.0)
    img = bloom(img, 0.6)
    img = headline(img, "Know the attitude,", TOP, 104, s / 0.25)
    img = headline(img, "hold the beam.", TOP + 120, 104, (s - 0.25) / 0.25, GOOD)
    small_print(img, "Real drive, simulated antenna and beam.", "Orange: steered by the GNSS course alone.")
    return img


def drone_frame(k: float) -> Image.Image:
    s = k * DRONE_S
    img = bloom(rda.draw_sky(_STATE["flight"], 9.0 + 1.5 * s, 172 + 12.5 * s), 0.55)
    last = (s - 4.0) / 0.4
    if last < 0.5:
        out = min(1.0, max(0.0, 1 - 2 * last))
        img = headline(img, "Which way", TOP, 150, min((s - 0.3) / 0.4, out))
        img = headline(img, "does it point?", TOP + 155, 150, min((s - 0.3) / 0.4, out))
        img = headline(img, "Roll, pitch and heading", TOP + 285, 62, min((s - 0.8) / 0.4, out), GOOD)
        img = headline(img, "from GNSS and an IMU", TOP + 360, 62, min((s - 0.8) / 0.4, out), GOOD)
    else:
        img = headline(img, "libgnss++", TOP + 40, 170, 2 * last - 1)
        img = headline(img, "Open source", TOP + 180, 66, 2 * last - 1, GOOD)
        img = headline(img, "github.com/rsasaki0109/gnssplusplus-library", TOP + 275, 44, 2 * last - 1)
    if last < 0.5:
        small_print(img, "Simulated flight and signals.")
    else:
        small_print(img, "Tunnel: a drive picked because it shows the effect well.",
                    "The green setting is experimental, and worse on some drives.",
                    "Data: PPC-Dataset (MIT, Taro Suzuki). Drone simulated.")
    return img


SHOTS = ((tunnel_frame, TUNNEL_S), (beam_frame, BEAM_S), (drone_frame, DRONE_S))


def render(i: int) -> bytes:
    t = i / FPS
    for shot, (draw, length) in enumerate(SHOTS):
        if t < length - 1e-9:
            break
        t -= length
    img = draw(min(1.0, t / length))
    if shot and t < FLASH_S:
        img = Image.blend(img, Image.new("RGB", (W, H), (214, 236, 246)), 0.75 * (1 - t / FLASH_S))
    return img.tobytes()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for option in ("--reference-csv", "--road-csv", "--before", "--after", "--radio", "--nav-obs", "--output"):
        parser.add_argument(option, type=Path, required=True)
    parser.add_argument("--outage", type=rte.span, required=True, help="from:to, tow")
    parser.add_argument("--span", type=float, nargs=2, default=(21.6, 47.0), help="seconds of the outage to show")
    parser.add_argument("--still", type=float, action="append", help="write PNGs at these video times only")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("beam", nargs=argparse.REMAINDER, help="after --: options of render_antenna_pointing.py")
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    beam_args = rap.build_parser().parse_args([v for v in args.beam if v != "--"])
    rte.CW, rte.PH, rte.FOCAL, rte.DOWN_DEG = W, 2130, 1850.0, 13.0  # a taller panel puts the car lower
    rap.W, rap.H, rap.CAM_CX, rap.CAM_CY, rap.CAM_F = W, H, 430.0, 1005.0, 640.0
    rda.SKY, view = (0, 0, W, H), rda.View
    rda.View = lambda az, el, cx, cy, scale: view(az, el, W / 2 * rda.SS, 1215 * rda.SS, scale * (2.0 if scale > 400 * rda.SS else 1.13))
    _STATE.update(drive=rte.Drive(args), span=args.span, beam=rap.Data(beam_args), beam_args=beam_args,
                  flight=rda.Flight(args.radio, opening.directions_of(args.nav_obs), True))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.still:
        for v in args.still:
            Image.frombytes("RGB", (W, H), render(int(v * FPS))).save(args.output.with_name(f"{args.output.stem}_{v:04.1f}.png"))
        return 0
    return opening.write_video(args.output, render, round(sum(s for _, s in SHOTS) * FPS), args.jobs)


if __name__ == "__main__":
    raise SystemExit(main())
