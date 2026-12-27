#!/usr/bin/env python3
"""Render a video of a car keeping an antenna on a geostationary satellite.

The drive, the attitude, the satellite direction and the reception marks are
data; the dish and its beam are simulated.  Two steering laws are compared, as
scored by ``gnss antenna-pointing``: the RTK + IMU attitude, and a level deck
with the GNSS course over ground as heading.

    B=build/apps; D=<PPC-Dataset>/tokyo/run2
    $B/gnss_visibility --obs $D/rover.obs --nav $D/base.nav --csv vis.csv --quiet
    $B/gnss_spp --obs $D/rover.obs --nav $D/base.nav --out spp.pos --quiet
    $B/gnss_vel_d --obs $D/rover.obs --nav $D/base.nav --seed-pos spp.pos --out-csv vel.csv
    python3 scripts/promo/render_antenna_pointing.py --attitude attitude.csv \\
        --reference-csv $D/reference.csv --visibility-csv vis.csv --satellite J07 \\
        --course-velocity-csv vel.csv --level-mount-rpy-deg=-0.992,3.0,0.492 \\
        --scene "16|50|2|Pulling away|The beam waits until the filter has a heading"

The camera stays fixed towards the satellite (with a slow orbit), so the car
turns underneath the beam.  Angles are not exaggerated.  Needs Pillow, NumPy
and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import csv
import math
from multiprocessing import get_context
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFilter

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "apps" / "commands" / "diagnostics"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import gnss_antenna_pointing as ap  # noqa: E402
import gnss_attitude_eval as ae  # noqa: E402
from render_attitude import CAR, LIGHT, rot_body_to_enu  # noqa: E402
from render_montage import BG, FG, MUTED, WARN, ease, font, mix  # noqa: E402

W, H, FPS = 1920, 1080, 30
BEAM = (70, 225, 190)
NIGHT_TOP, NIGHT_LOW, GROUND = (5, 8, 20), (24, 38, 66), (11, 15, 22)
PANEL, EDGE = (15, 20, 30), (48, 56, 70)
SCOPE = (1410, 150, 1880, 620)
SCOPE_RANGE_DEG = 4.0
STRIP = (330, 880, 1880, 1010)
STRIP_FLOOR_DB = 12.0
CAM_CX, CAM_CY, CAM_F = 760.0, 500.0, 445.0
DISH_BODY = np.array([-0.25, 0.0, -2.05])  # above the roof, FRD
LAWS = (("attitude", BEAM), ("course", WARN))


def unit(az_deg, el_deg) -> np.ndarray:
    az, el = np.radians(az_deg), np.radians(el_deg)
    return np.stack([np.cos(el) * np.sin(az), np.cos(el) * np.cos(az), np.sin(el)], -1)


class Data:
    def __init__(self, args) -> None:
        estimates, _ = ae.read_attitude(args.attitude)
        reference = ae.read_reference(args.reference_csv)
        velocity = ap.read_velocity(args.course_velocity_csv) if args.course_velocity_csv else None
        target = ap.read_visibility(args.visibility_csv, args.satellite)
        rows = ap.simulate(estimates, reference, target, 0.02, 1.0, args.beamwidth_deg, 20.0,
                           args.level_mount_rpy_deg, velocity)
        if len(rows) < 2:
            raise SystemExit("fewer than two attitude rows match the reference")
        self.hpbw = args.beamwidth_deg
        self.summary = ap.summarize(rows, args.beamwidth_deg)
        self.t0 = rows[0]["tow"]
        col = lambda k: np.array([r[k] for r in rows], float)  # noqa: E731
        self.t = col("tow") - self.t0
        self.speed, self.yaw_sigma = col("speed"), col("yaw_sigma")
        self.sat = unit(col("sat_az"), col("sat_el"))
        self.beam = {law: unit(col(f"{law}_beam_az"), col(f"{law}_beam_el")) for law, _ in LAWS}
        self.error = {law: col(f"{law}_error") for law, _ in LAWS}
        self.loss = {law: col(f"{law}_loss") for law, _ in LAWS}
        # No beam before the filter has a heading (its yaw is a placeholder until then).
        waiting = self.yaw_sigma >= 30.0
        for table in (self.error, self.loss, self.beam):
            table["attitude"][waiting] = math.nan
        self.true_az = np.degrees(np.unwrap(np.radians(col("true_az"))))
        self.cmd_turn = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(self.true_az)))])

        rt = np.array([r["tow"] for r in reference]) - self.t0
        dt = np.diff(rt, prepend=rt[0])
        self.ref_t = rt
        self.ref_e = np.cumsum([r["ve"] for r in reference] * dt)
        self.ref_n = np.cumsum([r["vn"] for r in reference] * dt)
        self.roll = np.array([r["roll"] for r in reference])
        self.pitch = np.array([r["pitch"] for r in reference])
        self.head = np.unwrap(np.radians([r["heading"] for r in reference]))

        # Received satellites: azimuth/elevation and the epochs with a measurement.
        seen: dict[str, dict[float, tuple[float, float]]] = {}
        with args.visibility_csv.open(newline="", encoding="utf-8") as handle:
            for raw in csv.DictReader(handle):
                seen.setdefault(raw["satellite"], {})[float(raw["tow"]) - self.t0] = (
                    float(raw["azimuth_deg"]), float(raw["elevation_deg"]))
        self.sats = {}
        for name, epochs in seen.items():
            times = np.array(sorted(epochs))
            self.sats[name] = (times, unit(*np.array([epochs[t] for t in times]).T))
        self.target = args.satellite

    def index(self, t: float) -> int:
        return int(np.clip(np.searchsorted(self.t, t + 1e-9, side="right") - 1, 0, len(self.t) - 1))

    def interp(self, t: float, values: np.ndarray) -> np.ndarray:
        """Linear between epochs; NaN if either side is undefined."""
        i = self.index(t)
        j = min(i + 1, len(self.t) - 1)
        k = 0.0 if j == i else min(max((t - self.t[i]) / (self.t[j] - self.t[i]), 0.0), 1.0)
        return values[i] * (1 - k) + values[j] * k

    def received(self, name: str, t: float, half: float = 0.11) -> float:
        """Fraction of the 5 Hz epochs around t at which the receiver measured the satellite."""
        times = self.sats[name][0]
        n = np.searchsorted(times, t + half) - np.searchsorted(times, t - half)
        return min(1.0, n / max(1.0, round(2 * half / 0.2)))


class Camera:
    def __init__(self, azimuth_deg: float) -> None:
        look = math.radians(azimuth_deg)
        pitch = math.radians(14.0)
        self.pos = np.array([-7.0 * math.sin(look), -7.0 * math.cos(look), 2.7])
        fwd = np.array([math.cos(pitch) * math.sin(look), math.cos(pitch) * math.cos(look), math.sin(pitch)])
        right = np.cross(fwd, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        self.basis = np.stack([right, np.cross(right, fwd), fwd])

    def to_px(self, cam: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        z = cam[..., 2]
        safe = np.maximum(z, 0.05)
        return np.stack([CAM_CX + CAM_F * cam[..., 0] / safe, CAM_CY - CAM_F * cam[..., 1] / safe], -1), z

    def point(self, p: np.ndarray):
        return self.to_px((p - self.pos) @ self.basis.T)

    def direction(self, v: np.ndarray):
        return self.to_px(v @ self.basis.T)


def pts(a: np.ndarray) -> list[tuple[float, float]]:
    return [(float(x), float(y)) for x, y in a]


def backdrop(cam: Camera) -> Image.Image:
    horizon = CAM_CY + CAM_F * math.tan(math.radians(14.0))
    y = np.arange(H)[:, None]
    k = np.clip(y / horizon, 0, 1) ** 2.2
    sky = np.array(NIGHT_TOP) * (1 - k) + np.array(NIGHT_LOW) * k
    g = np.clip((y - horizon) / 260, 0, 1)
    ground = np.array(mix(NIGHT_LOW, GROUND, 0.6)) * (1 - g) + np.array(GROUND) * g
    rows = np.where(y < horizon, sky, ground)
    return Image.fromarray(np.broadcast_to(rows[:, None, :], (H, W, 3)).astype(np.uint8).copy())


def ground_lines(d: ImageDraw.ImageDraw, cam: Camera, data: Data, t: float, e: float, n: float) -> None:
    span, step = 60.0, 4.0
    for axis in (0, 1):
        off = -((e, n)[axis] % step)
        for k in np.arange(-span, span + step, step):
            line = np.zeros((61, 3))
            line[:, axis] = k + off
            line[:, 1 - axis] = np.linspace(-span, span, 61)
            px, z = cam.point(line)
            for a in range(60):
                if z[a] > 0.4 and z[a + 1] > 0.4:
                    fade = max(0.0, 1.0 - math.hypot(*line[a, :2]) / span)
                    d.line(pts(px[a:a + 2]), fill=(70, 90, 125, int(120 * fade)), width=2)
    # The driven path around the car (reference velocity, integrated).
    mask = (data.ref_t > t - 25) & (data.ref_t <= t)
    path = np.stack([data.ref_e[mask] - e, data.ref_n[mask] - n, np.zeros(mask.sum())], 1)
    if len(path) >= 2:
        px, z = cam.point(path)
        for a in range(len(px) - 1):
            if z[a] > 0.4 and z[a + 1] > 0.4:
                fade = (a + 1) / len(px)
                width = int(min(26, max(2, 0.28 * CAM_F / z[a])))
                d.line(pts(px[a:a + 2]), fill=(88, 166, 255, int(150 * fade)), width=width)


def draw_sky(d, g, cam: Camera, data: Data, t: float, keep_clear: np.ndarray) -> None:
    for name, (times, vec) in data.sats.items():
        if name == data.target:
            continue
        alpha = data.received(name, t, 1.0)
        if alpha <= 0.05:
            continue
        v = vec[min(int(np.searchsorted(times, t)), len(times) - 1)]
        px, z = cam.direction(v)
        if z < 0.1 or not (0 < px[0] < W and 140 < px[1] < 800):
            continue
        if -60 < px[0] - keep_clear[0] < 340 and abs(px[1] - keep_clear[1]) < 45:  # the target and its label
            continue
        x, y = px
        d.ellipse((x - 4, y - 4, x + 4, y + 4), fill=(170, 195, 235, int(230 * alpha)))
        g.ellipse((x / 2 - 4, y / 2 - 4, x / 2 + 4, y / 2 + 4), fill=mix((0, 0, 0), (90, 120, 180), alpha))
        d.text((x + 9, y - 10), name, font=font("regular", 17), fill=(140, 160, 195, int(200 * alpha)))


def draw_beam(d, g, cam: Camera, origin: np.ndarray, direction: np.ndarray, half_deg: float,
              col: tuple, strength: float, phase: float, solid: bool) -> None:
    """The half-power cone, drawn to true scale; its far end is an angular disc in the sky."""
    dist = np.geomspace(0.25, 4000.0, 48)
    centre, z = cam.point(origin + dist[:, None] * direction)
    if (z <= 0.2).any():
        keep = int(np.argmax(z <= 0.2))
        if keep < 2:
            return
        dist, centre, z = dist[:keep], centre[:keep], z[:keep]
    radius = CAM_F * (0.16 + dist * math.tan(math.radians(half_deg))) / z
    along = np.gradient(centre, axis=0)
    along /= np.maximum(np.linalg.norm(along, axis=1), 1e-6)[:, None]
    normal = np.stack([-along[:, 1], along[:, 0]], 1)
    a, b = centre + normal * radius[:, None], centre - normal * radius[:, None]
    poly = pts(a) + pts(b[::-1])
    if solid:
        d.polygon(poly, fill=col + (int(105 * strength),))
        d.line(pts(centre), fill=mix(col, (255, 255, 255), 0.5) + (int(170 * strength),), width=2)
        g.polygon([(x / 2, y / 2) for x, y in poly], fill=mix((0, 0, 0), col, 0.75 * strength))
        for k in range(4):  # wavefronts climbing the beam
            s = ((phase + k / 4) % 1.0) ** 1.4 * (len(dist) - 1)
            i = min(int(s), len(dist) - 2)
            p, r = centre[i] + (s - i) * (centre[i + 1] - centre[i]), radius[i] * 1.0
            n = normal[i] * r
            d.line(pts(np.array([p - n, p + n])), fill=(255, 255, 255, int(150 * strength)), width=3)
    else:
        d.line(pts(a), fill=col + (int(190 * strength),), width=2)
        d.line(pts(b), fill=col + (int(190 * strength),), width=2)
        d.polygon(poly, fill=col + (int(28 * strength),))
    x, y, r = centre[-1][0], centre[-1][1], radius[-1]
    d.ellipse((x - r, y - r, x + r, y + r), outline=col + (int(255 * strength),), width=3)


def satellite_icon(d, x: float, y: float, s: float, col: tuple) -> None:
    d.rectangle((x - 5 * s, y - 6 * s, x + 5 * s, y + 6 * s), fill=col)
    for side in (-1, 1):
        x0, x1 = sorted((x + side * 7 * s, x + side * 21 * s))
        d.rectangle((x0, y - 4 * s, x1, y + 4 * s), fill=(88, 140, 230, 255), outline=col, width=1)
        d.line((x + side * 5 * s, y, x + side * 7 * s, y), fill=col, width=2)


def draw_car(d, cam: Camera, rot: np.ndarray, aim: np.ndarray | None) -> None:
    polys = []
    for face, col in CAR:
        world = face @ rot.T
        normal = np.cross(world[1] - world[0], world[2] - world[0])
        size = np.linalg.norm(normal)
        if size < 1e-9:
            continue
        normal /= size
        if np.dot(normal, cam.pos - world.mean(0)) <= 0:
            continue
        shade = 0.42 + 0.58 * max(0.0, float(np.dot(normal, LIGHT)))
        px, z = cam.point(world)
        polys.append((float(z.mean()), px, tuple(round(c * shade) for c in col)))
    for _, px, col in sorted(polys, key=lambda p: -p[0]):
        d.polygon(pts(px), fill=col + (255,), outline=mix(col, BG, 0.4) + (255,))
    # Pedestal and dish; the dish faces where the steering law points it.
    base, top = rot @ np.array([-0.25, 0.0, -1.5]), rot @ DISH_BODY
    px, _ = cam.point(np.stack([base, top]))
    d.line(pts(px), fill=(150, 160, 175, 255), width=9)
    n = rot @ np.array([0.0, 0.0, -1.0]) if aim is None else aim
    u = np.cross(n, [0.0, 0.0, 1.0])
    u = u / np.linalg.norm(u) if np.linalg.norm(u) > 1e-6 else np.array([1.0, 0.0, 0.0])
    v = np.cross(n, u)
    ang = np.linspace(0, 2 * math.pi, 40, endpoint=False)
    rim = top + 0.52 * (np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v) + 0.12 * n
    front = float(np.dot(n, cam.pos - top)) > 0
    px, _ = cam.point(rim)
    apex, _ = cam.point(top - 0.06 * n)
    if not front:  # seen from behind: the bowl
        for k in range(40):
            quad = [tuple(px[k]), tuple(px[(k + 1) % 40]), tuple(apex)]
            d.polygon(quad, fill=mix((120, 132, 150), (225, 232, 242), 0.5 + 0.5 * math.sin(ang[k])) + (255,))
    else:
        d.polygon(pts(px), fill=(214, 222, 234, 255))
    d.line(pts(px) + [tuple(px[0])], fill=(245, 248, 252, 255), width=3)


def draw_scope(img: Image.Image, data: Data, t: float) -> None:
    """Sky around the satellite, seen along the line of sight: where each beam really points."""
    x0, y0, x1, y1 = SCOPE
    size = x1 - x0
    layer = Image.new("RGB", (size, size), PANEL)  # RGB, so that the footprints blend
    d = ImageDraw.Draw(layer, "RGBA")
    c, scale = size / 2, (size / 2 - 14) / SCOPE_RANGE_DEG
    for r in range(1, int(SCOPE_RANGE_DEG) + 1):
        d.ellipse((c - r * scale, c - r * scale, c + r * scale, c + r * scale), outline=(42, 52, 70, 255), width=2)
        if r < SCOPE_RANGE_DEG:
            d.text((c + 4, c + r * scale - 22), f"{r}°", font=font("regular", 16), fill=MUTED + (255,))
    d.line((c, 10, c, size - 10), fill=(42, 52, 70, 255), width=1)
    d.line((10, c, size - 10, c), fill=(42, 52, 70, 255), width=1)

    def offset(law: str, when: float) -> tuple[float, float] | None:
        beam, sat = data.interp(when, data.beam[law]), data.interp(when, data.sat)
        if not np.isfinite(beam).all():
            return None
        right = np.cross(sat, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, sat)
        off = np.array([np.dot(beam, right), np.dot(beam, up)])
        norm = np.linalg.norm(off)
        ang = float(data.interp(when, data.error[law]))
        off = off / norm * ang if norm > 1e-9 else off * 0
        return float(off[0]), float(off[1])

    for law, col in reversed(LAWS):
        trail = [offset(law, t - s) for s in np.arange(3.0, -0.01, -0.1) if t - s >= 0]
        for i in range(1, len(trail)):
            a, b = trail[i - 1], trail[i]
            if a and b and math.hypot(*a) < 6 and math.hypot(*b) < 6:
                d.line((c + a[0] * scale, c - a[1] * scale, c + b[0] * scale, c - b[1] * scale),
                       fill=col + (int(200 * i / len(trail)),), width=3)
        now = offset(law, t)
        if now is None:
            continue
        r, dist = data.hpbw / 2 * scale, math.hypot(*now)
        if dist <= SCOPE_RANGE_DEG:
            x, y = c + now[0] * scale, c - now[1] * scale
            d.ellipse((x - r, y - r, x + r, y + r), fill=col + ((85,) if law == "attitude" else (35,)),
                      outline=col + (255,), width=4)
        else:  # off the plot: an arrow at the edge
            ux, uy = now[0] / dist, -now[1] / dist
            ex, ey = c + ux * (size / 2 - 24), c + uy * (size / 2 - 24)
            d.polygon([(ex + ux * 16, ey + uy * 16), (ex - uy * 13, ey + ux * 13), (ex + uy * 13, ey - ux * 13)],
                      fill=col + (255,))
            text = f"{dist:.0f}° off"
            tx = min(max(ex - ux * 60 - 30, 14), size - 90)
            d.text((tx, min(max(ey - uy * 44 - 12, 40), size - 40)), text, font=font("semibold", 20), fill=col + (255,))
    satellite_icon(d, c, c, 1.0, (255, 255, 255, 255))
    d.text((14, 10), "BEAM FOOTPRINTS AROUND THE SATELLITE", font=font("semibold", 18), fill=FG + (255,))
    d.text((14, size - 30), f"circle = half-power beam, {data.hpbw:g}° wide", font=font("regular", 17),
           fill=MUTED + (255,))
    img.paste(layer, (x0, y0))
    ImageDraw.Draw(img).rectangle(SCOPE, outline=EDGE, width=2)


def draw_readout(img: Image.Image, data: Data, t: float) -> None:
    d = ImageDraw.Draw(img)
    x, y = SCOPE[0], SCOPE[3] + 16
    d.text((x + 215, y), "off target", font=font("regular", 19), fill=MUTED)
    d.text((x + 360, y), "signal", font=font("regular", 19), fill=MUTED)
    i = data.index(t)
    for k, ((law, col), name) in enumerate(zip(LAWS, ("RTK + IMU attitude", "GNSS course only"))):
        yy = y + 28 + k * 42
        d.text((x, yy + 3), name, font=font("semibold", 21), fill=col)
        err, loss = data.error[law][i], data.loss[law][i]
        if not math.isfinite(err):
            d.text((x + 215, yy), "no heading yet", font=font("semibold", 22), fill=MUTED)
            continue
        d.text((x + 215, yy), f"{err:5.2f}°" if err < 10 else f"{err:5.1f}°", font=font("mono", 25), fill=FG)
        d.text((x + 345, yy), "< -20 dB" if loss >= 20 else f"{-loss + 0.0:5.1f} dB".replace("-0.0", " 0.0"), font=font("mono", 25), fill=FG)


def draw_strip(img: Image.Image, data: Data, scene: dict, t: float) -> None:
    x0, y0, x1, y1 = STRIP
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer, "RGBA")
    d.rectangle((0, 850, W, H), fill=(9, 12, 19, 225))
    d.rectangle(STRIP, fill=PANEL + (255,))
    a, b = scene["start"], scene["end"]
    xp = lambda s: x0 + (x1 - x0) * (s - a) / (b - a)  # noqa: E731
    yp = lambda v: y0 + 6 + (y1 - y0 - 12) * min(v, STRIP_FLOOR_DB) / STRIP_FLOOR_DB  # noqa: E731
    d.text((40, y0), "SIGNAL vs PERFECT", font=font("semibold", 20), fill=FG + (255,))
    d.text((40, y0 + 26), "POINTING", font=font("semibold", 20), fill=FG + (255,))
    d.text((40, y0 + 60), "simulated beam", font=font("regular", 18), fill=MUTED + (255,))
    for db in (0, 3, 12):
        d.text((x0 - 62, yp(db) - 11), "0 dB" if db == 0 else f"−{db}", font=font("regular", 17), fill=MUTED + (255,))
    for x in np.arange(x0, x1, 16):
        d.line((x, yp(3), x + 8, yp(3)), fill=(90, 100, 118, 255), width=1)
    mask = (data.t >= a) & (data.t <= t)
    for law, col in reversed(LAWS):
        run: list[tuple[float, float]] = []
        for s, v in zip(data.t[mask], data.loss[law][mask]):
            if math.isfinite(v):
                run.append((xp(s), yp(v)))
        if len(run) >= 2:
            d.line(run, fill=col + (255,), width=4 if law == "attitude" else 3, joint="curve")
    # Real reception of the target by the GNSS receiver on the car.
    ry = y1 + 14
    d.text((40, ry - 5), f"{data.target} RECEIVED", font=font("semibold", 18), fill=FG + (255,))
    d.rectangle((x0, ry, x1, ry + 12), fill=(38, 44, 56, 255))
    times = data.sats[data.target][0]
    for s in times[(times >= a) & (times <= t)]:
        d.rectangle((xp(s), ry, min(xp(s + 0.2) + 1, x1), ry + 12), fill=(140, 200, 255, 255))
    d.line((xp(t), y0, xp(t), ry + 12), fill=FG + (255,), width=2)
    img.paste(layer, (0, 0), layer)


def sky_view(data: Data, args, t: float, clock: float) -> tuple[Image.Image, np.ndarray | None]:
    """The car, both beams and the sky, without panels, and where the attitude law aims."""
    sat = data.interp(t, data.sat)
    sat_az = math.degrees(math.atan2(sat[0], sat[1]))
    cam = Camera(sat_az + 24.0 * math.sin(2 * math.pi * clock / 34.0 + 0.5))
    img = backdrop(cam)
    glow = Image.new("RGB", (W // 2, H // 2))
    d, g = ImageDraw.Draw(img, "RGBA"), ImageDraw.Draw(glow)
    e, n = (float(np.interp(t, data.ref_t, v)) for v in (data.ref_e, data.ref_n))
    ground_lines(d, cam, data, t, e, n)
    rot = rot_body_to_enu(float(np.interp(t, data.ref_t, data.roll)), float(np.interp(t, data.ref_t, data.pitch)),
                          math.degrees(float(np.interp(t, data.ref_t, data.head))))
    got = data.received(data.target, t) > 0.0
    spx, _ = cam.direction(sat)
    draw_sky(d, g, cam, data, t, spx)
    x, y = spx
    g.ellipse((x / 2 - 22, y / 2 - 22, x / 2 + 22, y / 2 + 22), fill=(90, 110, 150) if got else (40, 46, 60))
    satellite_icon(d, x, y, 1.5, (255, 255, 255, 255))
    d.text((x + 42, y - 32), args.satellite_label, font=font("semibold", 22), fill=FG + (255,))
    d.text((x + 42, y - 4), "received by the car" if got else "signal not received", font=font("regular", 19),
           fill=((140, 200, 255) if got else MUTED) + (255,))
    origin = rot @ DISH_BODY
    aims = {law: data.interp(t, data.beam[law]) for law, _ in LAWS}
    aim = aims["attitude"] if np.isfinite(aims["attitude"]).all() else None
    if np.isfinite(aims["course"]).all():
        draw_beam(d, g, cam, origin, aims["course"], data.hpbw / 2, WARN, 0.8, 0.0, False)
    if aim is not None:
        draw_beam(d, g, cam, origin, aim, data.hpbw / 2, BEAM, 1.0, clock * 0.55, True)
    draw_car(d, cam, rot, aim)
    # Heading latch: a ring runs out over the ground.
    latched = np.nonzero(data.yaw_sigma < 30.0)[0]
    if latched.size and 0.0 <= t - data.t[latched[0]] < 3.0:
        k = (t - data.t[latched[0]]) / 3.0
        ang = np.radians(np.linspace(0, 360, 160))
        rr = 1.5 + 14.0 * ease(k)
        px, z = cam.point(np.stack([rr * np.sin(ang), rr * np.cos(ang), 0 * ang], 1))
        for i in range(len(px) - 1):
            if z[i] > 0.4 and z[i + 1] > 0.4:
                d.line(pts(px[i:i + 2]), fill=BEAM + (int(255 * (1 - k)),), width=6)
    halo = glow.filter(ImageFilter.GaussianBlur(9)).resize((W, H), Image.Resampling.BILINEAR)
    return ImageChops.add(img, halo), aim


def main_frame(data: Data, args, scene: dict, t: float, clock: float) -> Image.Image:
    img, aim = sky_view(data, args, t, clock)
    draw_strip(img, data, scene, t)
    draw_scope(img, data, t)
    draw_readout(img, data, t)
    d = ImageDraw.Draw(img)
    d.text((40, 28), scene["title"], font=font("bold", 44), fill=FG)
    d.text((40, 84), scene["note"], font=font("regular", 25), fill=(185, 198, 216))
    right = f"{args.dataset} · {float(data.interp(t, data.speed)) * 3.6:.0f} km/h · {scene['speed']:g}× speed"
    d.text((W - 40 - d.textlength(right, font=font("regular", 22)), 42), right, font=font("regular", 22), fill=MUTED)
    turned = data.interp(t, data.cmd_turn) - data.interp(scene["start"], data.cmd_turn)
    big = "WAITING FOR A HEADING" if aim is None else "ON TARGET" if data.interp(
        t, data.error["attitude"]) <= data.hpbw / 2 else "OFF TARGET"
    d.text((40, 716), big, font=font("bold", 34), fill=WARN if big != "ON TARGET" else BEAM)
    d.text((40, 764), f"satellite {float(data.interp(t, data.true_az)) % 360:.0f}° from the nose",
           font=font("regular", 22), fill=FG)
    d.text((40, 794), f"car turned {turned:.0f}° under the beam", font=font("regular", 22), fill=FG)
    d.text((40, H - 26), args.credit, font=font("regular", 16), fill=MUTED)
    return img


def title_card(args, a: float) -> Image.Image:
    img = Image.new("RGB", (W, H), NIGHT_TOP)
    d = ImageDraw.Draw(img)
    for text, fnt, col, y in (
        ("libgnss++", font("semibold", 36), BEAM, 350),
        ("Hold a satellite in a 2.5° beam. From a moving car.".replace("2.5", f"{args.beamwidth_deg:g}"),
         font("bold", 66), FG, 420),
        ("Real drive, real attitude estimate, real satellite direction. Simulated antenna.", font("regular", 34),
         MUTED, 540),
    ):
        d.text(((W - d.textlength(text, font=fnt)) / 2, y + (1 - a) * 24), text, font=fnt, fill=mix(NIGHT_TOP, col, a))
    return img


def end_card(data: Data, args, a: float) -> Image.Image:
    img = Image.new("RGB", (W, H), NIGHT_TOP)
    d = ImageDraw.Draw(img)
    ink = lambda c: mix(NIGHT_TOP, c, a)  # noqa: E731
    new, old = (data.summary["laws"][law] for law, _ in LAWS)
    minutes = data.summary["epochs_scored"] * float(np.median(np.diff(data.t))) / 60
    d.text((120, 110), f"THE WHOLE DRIVE, {minutes:.0f} MINUTES", font=font("semibold", 30), fill=ink(BEAM))
    d.text((120, 152), "Satellite inside the half-power beam", font=font("bold", 58), fill=ink(FG))
    for k, (s, col, name) in enumerate(((new, BEAM, "RTK + IMU attitude"), (old, WARN, "GNSS course only"))):
        y = 290 + k * 130
        grow = ease(min(1.0, a * 1.1))
        d.text((120, y + 20), name, font=font("semibold", 30), fill=ink(col))
        d.rounded_rectangle((480, y, 1500, y + 80), radius=12, fill=ink(PANEL))
        d.rounded_rectangle((480, y, 480 + max(24, 1020 * s["within_3db"] * grow), y + 80), radius=12, fill=ink(col))
        d.text((1530, y + 4), f"{100 * s['within_3db']:.1f} %", font=font("bold", 58), fill=ink(FG))
    y = 580
    for x, text in ((480, "median error"), (780, "95 % of the time below")):
        d.text((x, y), text, font=font("regular", 26), fill=ink(MUTED))
    for k, (s, col) in enumerate(((new, BEAM), (old, WARN))):
        d.text((480, y + 40 + k * 52), f"{s['error_p50_deg']:.2f}°", font=font("bold", 40), fill=ink(col))
        d.text((780, y + 40 + k * 52), f"{s['error_p95_deg']:.1f}°", font=font("bold", 40), fill=ink(col))
    for i, line in enumerate(args.notes):
        d.text((120, 790 + i * 42), line, font=font("regular", 27), fill=ink((175, 186, 202)))
    d.text((120, H - 60), args.credit, font=font("regular", 19), fill=ink(MUTED))
    return img


def parse_scene(text: str) -> dict:
    try:
        start, end, speed, title, note = text.split("|", 4)
        scene = {"start": float(start), "end": float(end), "speed": float(speed), "title": title, "note": note}
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected START_S|END_S|SPEED|TITLE|NOTE") from exc
    if not (0 <= scene["start"] < scene["end"] and scene["speed"] > 0):
        raise argparse.ArgumentTypeError("need 0 <= start < end and speed > 0")
    return scene


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--attitude", type=Path, required=True)
    p.add_argument("--reference-csv", type=Path, required=True)
    p.add_argument("--visibility-csv", type=Path, required=True, help="gnss visibility --csv output")
    p.add_argument("--satellite", default="J07")
    p.add_argument("--satellite-label", default="J07 · geostationary QZSS")
    p.add_argument("--course-velocity-csv", type=Path, help="gnss vel-d --out-csv (default: reference velocity)")
    p.add_argument("--level-mount-rpy-deg", type=ap._rpy, default=(0.0, 0.0, 0.0))
    p.add_argument("--beamwidth-deg", type=ap._positive, default=2.5)
    p.add_argument("--scene", dest="scenes", type=parse_scene, action="append", required=True,
                   metavar="START|END|SPEED|TITLE|NOTE", help="seconds after the first epoch; repeatable")
    p.add_argument("--note", dest="notes", action="append", default=[], help="end-card line; repeatable")
    p.add_argument("--dataset", default="PPC Tokyo run2")
    p.add_argument("--credit", default="Data: PPC-Dataset (MIT, Taro Suzuki) · true beam direction from the "
                                       "Applanix POS LV reference · antenna and beam simulated")
    p.add_argument("--output", type=Path, default=REPO / "output/promo/antenna_pointing.mp4")
    p.add_argument("--still", type=float, action="append", default=[], help="PNG at this video time (s); repeatable")
    p.add_argument("--intro-s", type=float, default=3.0)
    p.add_argument("--outro-s", type=float, default=8.0)
    p.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    return p


STATE: dict = {}


def total_seconds(args) -> float:
    return args.intro_s + sum((s["end"] - s["start"]) / s["speed"] for s in args.scenes) + args.outro_s


def frame_at(clock: float) -> Image.Image:
    data, args = STATE["data"], STATE["args"]
    if clock < args.intro_s:
        return title_card(args, ease(min(clock / 0.6, 1.0)) * ease(min((args.intro_s - clock) / 0.4, 1.0)))
    left = clock - args.intro_s
    for scene in args.scenes:
        length = (scene["end"] - scene["start"]) / scene["speed"]
        if left < length:
            img = main_frame(data, args, scene, scene["start"] + left * scene["speed"], clock)
            a = ease(min(left / 0.4, 1.0)) * ease(min((length - left) / 0.3, 1.0))
            return img if a >= 1.0 else Image.blend(Image.new("RGB", (W, H), NIGHT_TOP), img, a)
        left -= length
    return end_card(data, args, ease(min(left / 0.9, 1.0)))


def frame_bytes(i: int) -> bytes:
    return frame_at(i / FPS).tobytes()


def main() -> None:
    args = build_parser().parse_args()
    STATE.update(data=Data(args), args=args)
    print(ap.format_text({**STATE["data"].summary, "target": args.satellite}))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.still:
        for t in args.still:
            out = args.output.with_name(f"{args.output.stem}_{t:05.1f}s.png")
            frame_at(t).save(out)
            print(out)
        return
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise SystemExit("ffmpeg not found")
    proc = subprocess.Popen(
        [ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
         "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(args.output)], stdin=subprocess.PIPE)
    assert proc.stdin is not None
    # fork: the workers inherit the loaded tables.
    with get_context("fork").Pool(max(1, args.jobs)) as pool:
        for raw in pool.imap(frame_bytes, range(int(round(total_seconds(args) * FPS))), chunksize=4):
            proc.stdin.write(raw)
    proc.stdin.close()
    if proc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    print(args.output)


if __name__ == "__main__":
    main()
