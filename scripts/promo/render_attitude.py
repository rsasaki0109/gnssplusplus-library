#!/usr/bin/env python3
"""Render a video of the RTK + IMU attitude estimate against the reference.

One clip, drawn from two CSVs you pass in, so the video is reproducible:

* a 3D chase view of the vehicle: the estimate as a shaded car, the reference
  (Applanix POS LV) as a wireframe ghost, and the 3-sigma heading
  uncertainty as a fan on the ground -- a full disc while the heading is
  unknown, a narrow wedge once it is latched from the GNSS course;
* an attitude indicator (roll/pitch) and a compass (heading), estimate and
  reference needles;
* roll, pitch and heading-error traces with the filter's +-1 sigma band;
* an end card with the `gnss attitude-eval` figures of the same run.

Inputs (the repository's 40 s PPC Tokyo run1 fixture works out of the box):

    B=build/apps; F=tests/fixtures/realtime_stress
    $B/gnss_convert --input $F/rover.rtcm --format rtcm --gps-week 2324 --obs-out rover.obs --quiet
    $B/gnss_convert --input $F/base.rtcm --format rtcm --gps-week 2324 \\
        --obs-out base.obs --nav-out base.nav --quiet
    $B/gnss_fuse --rover rover.obs --base base.obs --nav base.nav --imu $F/imu.csv \\
        --lever-arm 0.31,0,0.55 --navi776-tc --out fused.pos --attitude-csv attitude.csv
    python3 scripts/promo/render_attitude.py --attitude attitude.csv \\
        --reference-csv $F/reference.csv --output output/promo/attitude.mp4 --gif

Roll and pitch are exaggerated (x5 by default, shown on screen) in the 3D
view only; the instruments and traces show true degrees.  Needs Pillow,
NumPy and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "apps" / "commands" / "diagnostics"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import gnss_attitude_eval as ae  # noqa: E402
from render_montage import ACCENT, BG, FG, GOOD, GRID, MUTED, WARN, ease, font, mix  # noqa: E402

W, H = 1920, 1080
FPS = 30
REF_COL = (230, 236, 242)
SKY = (38, 92, 150)
EARTH = (122, 84, 52)
PANEL = (22, 27, 34)

VIEW = (40, 160, 1240, 700)  # 3D view box
ADI_C, COMPASS_C, INSTR_R = (1440, 330), (1750, 330), 135
TRACE_BOX = (40, 760, W - 40, 1040)


# ---------------------------------------------------------------------------
# data
# ---------------------------------------------------------------------------
class Track:
    """Attitude estimate and reference on a common time base (seconds from the first epoch)."""

    def __init__(self, attitude: Path, reference: Path, tolerance_s: float) -> None:
        estimates, self.has_sigma = ae.read_attitude(attitude)
        ref_rows = ae.read_reference(reference)
        matched = ae.match(estimates, ref_rows, tolerance_s)
        if len(matched) < 2:
            raise SystemExit("fewer than two attitude rows match the reference")
        self.summary = ae.evaluate(matched, 1.0, 5.0)
        self.t0 = matched[0]["tow"]
        col = lambda k: np.array([r.get(k, math.nan) for r in matched], dtype=float)  # noqa: E731
        self.t = col("tow") - self.t0
        self.duration = float(self.t[-1])
        self.speed = col("speed")
        self.roll_est, self.roll_ref = col("roll_est"), col("roll_ref")
        self.pitch_est, self.pitch_ref = col("pitch_est"), col("pitch_ref")
        self.head_est = np.unwrap(np.radians(col("heading_est")))
        self.head_ref = np.unwrap(np.radians(col("heading_ref")))
        self.head_err = col("heading_err")
        nan = np.full_like(self.t, math.nan)
        self.roll_sig = col("roll_sigma") if self.has_sigma else nan
        self.pitch_sig = col("pitch_sigma") if self.has_sigma else nan
        self.head_sig = col("heading_sigma") if self.has_sigma else nan

        # Position along the reference (for the moving ground grid), ENU metres.
        ref_t = np.array([r["tow"] for r in ref_rows]) - self.t0
        ve = np.array([r.get("ve", 0.0) for r in ref_rows])
        vn = np.array([r.get("vn", 0.0) for r in ref_rows])
        dt = np.diff(ref_t, prepend=ref_t[0])
        self.pos_t, self.pos_e, self.pos_n = ref_t, np.cumsum(ve * dt), np.cumsum(vn * dt)

        # Heading latch: first epoch whose yaw sigma drops below 30 deg.
        latched = np.nonzero(self.head_sig < 30.0)[0] if self.has_sigma else np.array([], int)
        self.latch_t = float(self.t[latched[0]]) if latched.size else None
        moving = np.nonzero(self.speed >= 0.3)[0]
        self.move_t = float(self.t[moving[0]]) if moving.size else None
        lock = self.summary["heading_lock"]["tow"]
        self.lock_t = (lock - self.t0) if lock is not None else None

    def smooth_camera(self, window_s: float) -> None:
        """Centered moving average of the reference heading for the chase camera."""
        n = max(1, int(round(window_s / max(np.median(np.diff(self.t)), 1e-3))))
        kernel = np.ones(n) / n
        padded = np.pad(self.head_ref, (n // 2, n - 1 - n // 2), mode="edge")
        self.cam_head = np.convolve(padded, kernel, mode="valid")

    def at(self, t: float) -> dict[str, float]:
        f = lambda a: float(np.interp(t, self.t, a))  # noqa: E731
        e, n = float(np.interp(t, self.pos_t, self.pos_e)), float(np.interp(t, self.pos_t, self.pos_n))
        return {
            "roll_est": f(self.roll_est), "roll_ref": f(self.roll_ref),
            "pitch_est": f(self.pitch_est), "pitch_ref": f(self.pitch_ref),
            "head_est": math.degrees(f(self.head_est)) % 360.0,
            "head_ref": math.degrees(f(self.head_ref)) % 360.0,
            "head_err": ae.wrap_deg(math.degrees(f(self.head_est) - f(self.head_ref))),
            "roll_sig": f(self.roll_sig), "pitch_sig": f(self.pitch_sig), "head_sig": f(self.head_sig),
            "speed": f(self.speed), "e": e, "n": n,
        }


# ---------------------------------------------------------------------------
# 3D
# ---------------------------------------------------------------------------
def rot_body_to_enu(roll: float, pitch: float, heading: float) -> np.ndarray:
    """3-2-1 roll/pitch/heading (deg, FRD -> NED) as a rotation FRD body -> ENU display."""
    r, p, y = np.radians([roll, pitch, heading])
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ned = rz @ ry @ rx
    ned_to_enu = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    return ned_to_enu @ ned


def box(x0, x1, y0, y1, z0, z1, taper=0.0):
    """Faces of a box in body FRD (z down); taper narrows the top face (cabin)."""
    v = np.array([
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],  # bottom (z0 is lower, larger z)
        [x0 + taper, y0 + taper * 0.4, z1], [x1 - taper * 0.6, y0 + taper * 0.4, z1],
        [x1 - taper * 0.6, y1 - taper * 0.4, z1], [x0 + taper, y1 - taper * 0.4, z1],
    ])
    faces = [(0, 1, 2, 3), (4, 7, 6, 5), (0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]
    return [v[list(f)] for f in faces]


def car_mesh() -> list[tuple[np.ndarray, tuple[int, int, int]]]:
    """Low-poly car, body FRD, origin at the ground under the centre."""
    body_col, cabin_col, wheel_col, light_col = ACCENT, (150, 200, 255), (28, 32, 38), (255, 230, 150)
    mesh = [(f, body_col) for f in box(-2.3, 2.3, -0.9, 0.9, -0.35, -1.0)]
    mesh += [(f, cabin_col) for f in box(-1.4, 0.9, -0.85, 0.85, -1.0, -1.5, taper=0.45)]
    for x in (-1.45, 1.45):
        for y in (-0.92, 0.92):
            mesh += [(f, wheel_col) for f in box(x - 0.35, x + 0.35, y - 0.12, y + 0.12, 0.0, -0.7)]
    for y in (-0.6, 0.6):  # headlights on the nose
        mesh += [(f, light_col) for f in box(2.29, 2.33, y - 0.22, y + 0.22, -0.65, -0.85)]
    return mesh


CAR = car_mesh()
CAR_EDGES = [f for f, _ in CAR[:12]]  # body + cabin for the reference ghost


class Camera:
    def __init__(self, box_: tuple[int, int, int, int]) -> None:
        self.box = box_
        self.cx = (box_[0] + box_[2]) / 2
        self.cy = (box_[1] + box_[3]) / 2 + 40
        self.f = 1150.0

    def aim(self, heading_deg: float) -> None:
        """Chase camera behind-left of the given heading, looking at the car."""
        az = math.radians(heading_deg + 205.0)  # behind and to the left
        dist, height = 13.0, 5.2
        self.pos = np.array([dist * math.sin(az), dist * math.cos(az), height])
        target = np.array([0.0, 0.0, 0.6])
        fwd = target - self.pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        self.basis = np.stack([right, np.cross(right, fwd), fwd])

    def project(self, pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        cam = (pts - self.pos) @ self.basis.T
        z = np.maximum(cam[:, 2], 0.1)
        return np.stack([self.cx + self.f * cam[:, 0] / z, self.cy - self.f * cam[:, 1] / z], 1), cam[:, 2]


LIGHT = np.array([-0.4, -0.5, 0.75]) / np.linalg.norm([-0.4, -0.5, 0.75])


def draw_scene(img: Image.Image, cam: Camera, s: dict, track: Track, exaggerate: float, t: float) -> None:
    x0, y0, x1, y1 = cam.box
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer, "RGBA")
    d.rectangle(cam.box, fill=(17, 22, 29, 255))

    # Ground grid, scrolling with the travelled distance.
    span, step = 22, 2.0
    off_e, off_n = -(s["e"] % step), -(s["n"] % step)
    for k in np.arange(-span, span + step, step):
        for a, b in (
            (np.array([k + off_e, -span, 0.0]), np.array([k + off_e, span, 0.0])),
            (np.array([-span, k + off_n, 0.0]), np.array([span, k + off_n, 0.0])),
        ):
            seg = np.linspace(a, b, 24)
            px, z = cam.project(seg)
            keep = z > 0.5
            if keep.sum() >= 2:
                d.line([tuple(p) for p in px[keep]], fill=GRID + (255,), width=2)

    # North arrow on the ground.
    north = np.array([[0.0, 7.5, 0.0], [0.0, 10.5, 0.0], [-0.6, 9.6, 0.0], [0.6, 9.6, 0.0]])
    npx, _ = cam.project(north)
    d.line([tuple(npx[0]), tuple(npx[1])], fill=MUTED + (255,), width=3)
    d.polygon([tuple(npx[1]), tuple(npx[2]), tuple(npx[3])], fill=MUTED + (255,))
    d.text(tuple(npx[1] + [-8, -34]), "N", font=font("semibold", 26), fill=MUTED + (255,))

    # 3-sigma heading fan on the ground around the estimate's heading.
    if math.isfinite(s["head_sig"]):
        half = min(3.0 * s["head_sig"], 180.0)
        radius = 6.0
        angles = np.radians(np.linspace(s["head_est"] - half, s["head_est"] + half, 90))
        ring = np.stack([radius * np.sin(angles), radius * np.cos(angles), np.zeros_like(angles)], 1)
        pts = ring if half >= 179.9 else np.vstack([[0.0, 0.0, 0.0], ring])
        px, _ = cam.project(pts)
        col = WARN if half > 30 else ACCENT
        d.polygon([tuple(p) for p in px], fill=col + (45 if half >= 179.9 else 110,))
        if half >= 179.9:
            d.line([tuple(p) for p in px] + [tuple(px[0])], fill=col + (200,), width=3)
    if track.latch_t is not None and 0.0 <= t - track.latch_t < 1.0:
        k = (t - track.latch_t) / 1.0
        angles = np.radians(np.linspace(0, 360, 120))
        rr = 1.5 + 9.0 * ease(k)
        ring = np.stack([rr * np.sin(angles), rr * np.cos(angles), np.zeros_like(angles)], 1)
        px, _ = cam.project(ring)
        d.line([tuple(p) for p in px], fill=ACCENT + (round(255 * (1 - k)),), width=6)

    # Estimate: shaded car (tilt exaggerated). Reference: wireframe ghost.
    est_r = rot_body_to_enu(exaggerate * s["roll_est"], exaggerate * s["pitch_est"], s["head_est"])
    ref_r = rot_body_to_enu(exaggerate * s["roll_ref"], exaggerate * s["pitch_ref"], s["head_ref"])
    polys = []
    for face, col in CAR:
        world = face @ est_r.T
        normal = np.cross(world[1] - world[0], world[2] - world[0])
        nn = np.linalg.norm(normal)
        if nn < 1e-9:
            continue
        normal /= nn
        center = world.mean(0)
        if np.dot(normal, cam.pos - center) <= 0:  # back face
            continue
        shade = 0.38 + 0.62 * max(0.0, float(np.dot(normal, LIGHT)))
        px, z = cam.project(world)
        polys.append((float(z.mean()), px, tuple(round(c * shade) for c in col)))
    for _, px, col in sorted(polys, key=lambda p: -p[0]):
        d.polygon([tuple(p) for p in px], fill=col + (255,), outline=mix(col, BG, 0.4) + (255,))
    for face in CAR_EDGES:
        px, _ = cam.project(face @ ref_r.T)
        d.line([tuple(p) for p in px] + [tuple(px[0])], fill=REF_COL + (190,), width=2)

    img.paste(layer.crop(cam.box), cam.box[:2], layer.crop(cam.box))
    ImageDraw.Draw(img).rectangle(cam.box, outline=(48, 54, 61), width=2)


# ---------------------------------------------------------------------------
# instruments
# ---------------------------------------------------------------------------
def draw_adi(img: Image.Image, s: dict) -> None:
    cx, cy = ADI_C
    r = INSTR_R
    size = 2 * r
    px_per_deg = 9.0
    face = Image.new("RGB", (size, size), SKY)
    d = ImageDraw.Draw(face)
    roll = math.radians(s["roll_est"])
    # Horizon moves down when the nose pitches up and turns against the roll.
    off = s["pitch_est"] * px_per_deg
    c, sn = math.cos(-roll), math.sin(-roll)

    def tr(x: float, y: float) -> tuple[float, float]:
        return (r + x * c - y * sn, r + x * sn + y * c)

    big = 4 * r
    d.polygon([tr(-big, off), tr(big, off), tr(big, big), tr(-big, big)], fill=EARTH)
    d.line([tr(-big, off), tr(big, off)], fill=FG, width=3)
    for deg in range(-10, 11, 2):
        if deg == 0:
            continue
        y = off - deg * px_per_deg
        half = 34 if deg % 4 == 0 else 18
        d.line([tr(-half, y), tr(half, y)], fill=FG, width=2)
        if deg % 4 == 0:
            d.text(tr(half + 6, y - 11), f"{deg}", font=font("regular", 18), fill=FG)
    # Reference horizon as a dashed line.
    roll_ref = math.radians(s["roll_ref"])
    off_ref = s["pitch_ref"] * px_per_deg
    cr, sr = math.cos(-roll_ref), math.sin(-roll_ref)
    for k in range(-8, 8):
        xa, xb = k * 22, k * 22 + 12
        d.line([(r + xa * cr - off_ref * sr, r + xa * sr + off_ref * cr),
                (r + xb * cr - off_ref * sr, r + xb * sr + off_ref * cr)], fill=(255, 210, 120), width=3)
    # Fixed aircraft symbol.
    d.line([(r - 70, r), (r - 22, r), (r - 12, r + 12), (r, r), (r + 12, r + 12), (r + 22, r), (r + 70, r)],
           fill=(255, 196, 0), width=5)
    mask = Image.new("L", (size, size), 0)
    ImageDraw.Draw(mask).ellipse((0, 0, size - 1, size - 1), fill=255)
    img.paste(face, (cx - r, cy - r), mask)
    dd = ImageDraw.Draw(img)
    dd.ellipse((cx - r - 3, cy - r - 3, cx + r + 3, cy + r + 3), outline=(48, 54, 61), width=5)
    # Roll scale on top.
    for deg in (-30, -20, -10, 0, 10, 20, 30):
        a = math.radians(deg - 90)
        ln = 16 if deg % 30 == 0 else 10
        dd.line([(cx + (r + 6) * math.cos(a), cy + (r + 6) * math.sin(a)),
                 (cx + (r + 6 + ln) * math.cos(a), cy + (r + 6 + ln) * math.sin(a))], fill=MUTED, width=3)
    a = -roll - math.pi / 2
    tip = (cx + (r + 4) * math.cos(a), cy + (r + 4) * math.sin(a))
    dd.polygon([tip, (tip[0] - 9, tip[1] - 16), (tip[0] + 9, tip[1] - 16)], fill=ACCENT)
    label(dd, cx, cy + r + 22, "ROLL / PITCH")


def draw_compass(img: Image.Image, s: dict) -> None:
    cx, cy = COMPASS_C
    r = INSTR_R
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer, "RGBA")
    d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=PANEL + (255,), outline=(48, 54, 61, 255), width=5)
    if math.isfinite(s["head_sig"]):
        half = min(3.0 * s["head_sig"], 180.0)
        col = (WARN if half > 30 else ACCENT) + (110,)
        if half >= 179.9:
            d.ellipse((cx - r + 8, cy - r + 8, cx + r - 8, cy + r - 8), outline=col, width=26)
            fnt = font("semibold", 22)
            for k, line in enumerate(("heading", "unknown")):
                tw = d.textlength(line, font=fnt)
                d.text((cx - tw / 2, cy + 22 + k * 26), line, font=fnt, fill=WARN + (255,))
        else:
            d.pieslice((cx - r + 8, cy - r + 8, cx + r - 8, cy + r - 8),
                       s["head_est"] - half - 90, s["head_est"] + half - 90, fill=col)
    for deg in range(0, 360, 10):
        a = math.radians(deg - 90)
        ln = 16 if deg % 90 == 0 else (10 if deg % 30 == 0 else 6)
        d.line([(cx + (r - 6) * math.cos(a), cy + (r - 6) * math.sin(a)),
                (cx + (r - 6 - ln) * math.cos(a), cy + (r - 6 - ln) * math.sin(a))], fill=MUTED + (255,), width=2)
    for deg, name in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
        a = math.radians(deg - 90)
        fnt = font("bold", 24)
        tw = d.textlength(name, font=fnt)
        d.text((cx + (r - 40) * math.cos(a) - tw / 2, cy + (r - 40) * math.sin(a) - 14), name, font=fnt,
               fill=FG + (255,))

    def needle(deg: float, col: tuple, width: int, length: float) -> None:
        a = math.radians(deg - 90)
        d.line([(cx, cy), (cx + length * math.cos(a), cy + length * math.sin(a))], fill=col, width=width)

    needle(s["head_ref"], REF_COL + (230,), 4, r - 26)
    needle(s["head_est"], ACCENT + (255,), 7, r - 18)
    d.ellipse((cx - 8, cy - 8, cx + 8, cy + 8), fill=FG + (255,))
    img.paste(layer, (0, 0), layer)
    label(ImageDraw.Draw(img), cx, cy + r + 22, "HEADING  (3σ fan)")


def label(d: ImageDraw.ImageDraw, cx: float, y: float, text: str) -> None:
    fnt = font("semibold", 20)
    d.text((cx - d.textlength(text, font=fnt) / 2, y), text, font=fnt, fill=MUTED)


def fmt_sig(v: float) -> str:
    if not math.isfinite(v):
        return "–"
    return "unknown" if v >= 90.0 else f"±{v:.2f}°" if v < 10 else f"±{v:.0f}°"


def draw_readout(img: Image.Image, s: dict) -> None:
    d = ImageDraw.Draw(img)
    x0, y0 = 1300, 528
    head = font("semibold", 20)
    val = font("mono", 26)
    cols = (x0, x0 + 140, x0 + 290, x0 + 440)
    for x, name in zip(cols, ("", "ESTIMATE", "REFERENCE", "1σ")):
        d.text((x, y0), name, font=head, fill=MUTED)
    rows = (
        ("roll", s["roll_est"], s["roll_ref"], s["roll_sig"]),
        ("pitch", s["pitch_est"], s["pitch_ref"], s["pitch_sig"]),
        ("heading", s["head_est"], s["head_ref"], s["head_sig"]),
    )
    for i, (name, est, ref, sig) in enumerate(rows):
        y = y0 + 38 + i * 44
        d.text((cols[0], y), name, font=font("semibold", 26), fill=FG)
        d.text((cols[1], y), f"{est:7.2f}°", font=val, fill=ACCENT)
        d.text((cols[2], y), f"{ref:7.2f}°", font=val, fill=REF_COL)
        d.text((cols[3], y), fmt_sig(sig), font=val, fill=WARN if sig >= 10 else GOOD)
    d.text((x0, y0 + 178), f"speed {s['speed']:4.1f} m/s", font=font("regular", 22), fill=MUTED)


# ---------------------------------------------------------------------------
# traces
# ---------------------------------------------------------------------------
class Traces:
    ROWS = (
        ("ROLL", "roll"),
        ("PITCH", "pitch"),
        ("HEADING ERROR", "head"),
    )

    def __init__(self, track: Track, window_s: float = 0.0, heading_range_deg: float = 15.0) -> None:
        self.heading_range = heading_range_deg
        self.track = track
        self.window_s = window_s if 0.0 < window_s < track.duration else track.duration
        self.t_lo = 0.0
        x0, y0, x1, y1 = TRACE_BOX
        self.x0, self.x1 = x0 + 230, x1
        self.row_h = (y1 - y0) / 3
        self.y0 = y0
        tr = track
        self.series = {
            "roll": (tr.roll_est, tr.roll_ref, tr.roll_sig),
            "pitch": (tr.pitch_est, tr.pitch_ref, tr.pitch_sig),
            "head": (tr.head_err, np.zeros_like(tr.t), tr.head_sig),
        }
        self.ranges = {}
        for key, (est, ref, _) in self.series.items():
            if key == "head":
                self.ranges[key] = (-self.heading_range, self.heading_range)
            else:
                both = np.concatenate([est, ref])
                lo = float(np.nanpercentile(both, 0.5)) - 1.0
                hi = float(np.nanpercentile(both, 99.5)) + 1.0
                self.ranges[key] = (lo, hi)

    def xp(self, t: np.ndarray) -> np.ndarray:
        return self.x0 + (self.x1 - self.x0) * (t - self.t_lo) / max(self.window_s, 1e-9)

    def yp(self, key: str, row: int, v: np.ndarray) -> np.ndarray:
        lo, hi = self.ranges[key]
        top = self.y0 + row * self.row_h + 8
        bottom = self.y0 + (row + 1) * self.row_h - 8
        v = np.clip(v, lo, hi)
        return bottom - (bottom - top) * (v - lo) / (hi - lo)

    def draw(self, img: Image.Image, t: float) -> None:
        layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        d = ImageDraw.Draw(layer, "RGBA")
        tr = self.track
        self.t_lo = min(max(0.0, t - 0.85 * self.window_s), max(0.0, tr.duration - self.window_s))
        i0 = max(0, int(np.searchsorted(tr.t, self.t_lo, side="left")) - 1)
        n = int(np.searchsorted(tr.t, t, side="right"))
        for row, (name, key) in enumerate(self.ROWS):
            top = self.y0 + row * self.row_h + 8
            bottom = self.y0 + (row + 1) * self.row_h - 8
            d.rectangle((self.x0, top, self.x1, bottom), fill=PANEL + (255,))
            d.text((TRACE_BOX[0], (top + bottom) / 2 - 13), name, font=font("semibold", 20), fill=MUTED + (255,))
            lo, hi = self.ranges[key]
            if lo < 0 < hi:
                zy = float(self.yp(key, row, np.array([0.0]))[0])
                d.line([(self.x0, zy), (self.x1, zy)], fill=GRID + (255,), width=1)
            if n < 2:
                continue
            if n - i0 < 2:
                continue
            est, ref, sig = (a[i0:n] for a in self.series[key])
            xs = np.maximum(self.xp(tr.t[i0:n]), self.x0)
            centre = est if key != "head" else est
            if np.isfinite(sig).any():
                upper = self.yp(key, row, centre + sig)
                lower = self.yp(key, row, centre - sig)
                band = [(x, y) for x, y in zip(xs, upper)] + [(x, y) for x, y in zip(xs[::-1], lower[::-1])]
                d.polygon(band, fill=ACCENT + (60,))
            if key != "head":
                d.line(list(zip(xs, self.yp(key, row, ref))), fill=REF_COL + (220,), width=2)
            d.line(list(zip(xs, self.yp(key, row, est))), fill=ACCENT + (255,), width=3)
            if key == "head":
                clipped = np.abs(est) > self.heading_range
                if clipped.any():
                    first = int(np.argmax(clipped))
                    last = int(len(clipped) - 1 - np.argmax(clipped[::-1]))
                    xm = (xs[first] + xs[last]) / 2
                    d.text((xm - 120, top + 4), "off scale: heading unknown", font=font("regular", 18),
                           fill=WARN + (255,))
        for row, (_, key) in enumerate(self.ROWS):
            lo, hi = self.ranges[key]
            top = self.y0 + row * self.row_h + 8
            bottom = self.y0 + (row + 1) * self.row_h - 8
            for v, y in ((hi, top + 2), (lo, bottom - 20)):
                d.text((self.x0 - 50, y), f"{round(v):+d}°".replace("+0°", "0°"), font=font("regular", 16),
                       fill=MUTED + (255,))
        # events
        events = ((tr.move_t, "starts moving", MUTED, "right"), (tr.latch_t, "heading latch", WARN, "left"),
                  (tr.lock_t, "heading error < 5° for good", GOOD, "left"))
        for when, text, col, side in events:
            if when is None or when > t or when < self.t_lo:
                continue
            x = float(self.xp(np.array([when]))[0])
            d.line([(x, self.y0 - 26), (x, TRACE_BOX[3])], fill=col + (200,), width=2)
            fnt = font("semibold", 18)
            tx = x + 6 if side == "left" else x - 6 - d.textlength(text, font=fnt)
            d.text((tx, self.y0 - 28), text, font=fnt, fill=col + (255,))
        x = float(self.xp(np.array([t]))[0])
        d.line([(x, self.y0), (x, TRACE_BOX[3])], fill=FG + (255,), width=2)
        img.paste(layer, (0, 0), layer)


# ---------------------------------------------------------------------------
# frames
# ---------------------------------------------------------------------------
def draw_minimap(img: Image.Image, track: Track, t: float, box: tuple[int, int, int, int]) -> None:
    """Route inset: the whole reference path, the part driven so far, and the car."""
    x0, y0, x1, y1 = box
    e, n = track.pos_e, track.pos_n
    span = max(float(np.ptp(e)), float(np.ptp(n)), 1.0)
    scale = min(x1 - x0 - 24, y1 - y0 - 24) / span
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    me, mn = (float(e.max()) + float(e.min())) / 2, (float(n.max()) + float(n.min())) / 2
    px = np.stack([cx + (e - me) * scale, cy - (n - mn) * scale], 1)
    layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer, "RGBA")
    d.rounded_rectangle(box, radius=12, fill=(13, 17, 23, 215), outline=(48, 54, 61, 255), width=2)
    step = max(1, len(px) // 1500)
    d.line([tuple(p) for p in px[::step]], fill=(70, 78, 88, 255), width=3)
    k = int(np.searchsorted(track.pos_t, t, side="right"))
    if k >= 2:
        d.line([tuple(p) for p in px[:k:step]] + [tuple(px[k - 1])], fill=ACCENT + (255,), width=4)
    here = px[max(k - 1, 0)]
    d.ellipse((here[0] - 7, here[1] - 7, here[0] + 7, here[1] + 7), fill=FG + (255,), outline=ACCENT + (255,), width=3)
    d.text((x0 + 12, y0 + 8), "ROUTE", font=font("semibold", 16), fill=MUTED + (255,))
    img.paste(layer.crop(box), box[:2], layer.crop(box))


def phase_text(track: Track, t: float, s: dict) -> tuple[str, str, tuple]:
    if track.latch_t is None or t < track.latch_t:
        if track.move_t is not None and t >= track.move_t:
            return ("PULLING AWAY", "collecting GNSS course before trusting a heading", WARN)
        return ("PARKED", "roll/pitch from gravity · heading unobservable (no magnetometer)", WARN)
    if track.lock_t is not None and t >= track.lock_t:
        return ("LOCKED", f"heading error {s['head_err']:+.1f}° · 1σ {s['head_sig']:.1f}°", GOOD)
    if args_long_run(track):
        good = abs(s["head_err"]) < 5.0
        return ("TRACKING" if good else "OFF TRACK",
                f"heading error {s['head_err']:+.1f}° · 1σ {s['head_sig']:.1f}° · {s['speed'] * 3.6:.0f} km/h",
                GOOD if good else WARN)
    return ("HEADING LATCHED", "from the GNSS course over ground, then refined by RTK + IMU", ACCENT)


def args_long_run(track: Track) -> bool:
    return track.duration > 120.0


def header(img: Image.Image, title: str, subtitle: str) -> None:
    d = ImageDraw.Draw(img)
    d.text((40, 36), "ATTITUDE ESTIMATION · RTK + IMU", font=font("semibold", 26), fill=ACCENT)
    d.text((40, 66), title, font=font("bold", 48), fill=FG)
    d.text((W - 40 - d.textlength(subtitle, font=font("regular", 24)), 50), subtitle,
           font=font("regular", 24), fill=MUTED)


def main_frame(track: Track, traces: Traces, cam: Camera, t: float, args) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    s = track.at(t)
    # Chase camera follows the reference heading, smoothed so cuts never jump.
    cam.aim(math.degrees(float(np.interp(t, track.t, track.cam_head))))
    draw_scene(img, cam, s, track, args.tilt_exaggeration, t)
    header(img, args.title, f"t = {t:5.1f} s")
    big, small, col = phase_text(track, t, s)
    d = ImageDraw.Draw(img)
    d.text((VIEW[0] + 24, VIEW[1] + 18), big, font=font("bold", 40), fill=col)
    d.text((VIEW[0] + 24, VIEW[1] + 66), small, font=font("regular", 24), fill=FG)
    legend_y = VIEW[3] - 44
    d.rectangle((VIEW[0] + 24, legend_y + 6, VIEW[0] + 50, legend_y + 26), fill=ACCENT)
    d.text((VIEW[0] + 60, legend_y), "estimate", font=font("regular", 22), fill=FG)
    d.rectangle((VIEW[0] + 180, legend_y + 6, VIEW[0] + 206, legend_y + 26), outline=REF_COL, width=2)
    d.text((VIEW[0] + 216, legend_y), "reference (Applanix POS LV)", font=font("regular", 22), fill=FG)
    note = f"roll/pitch ×{args.tilt_exaggeration:g} in this view"
    d.text((VIEW[2] - 24 - d.textlength(note, font=font("regular", 20)), legend_y + 2), note,
           font=font("regular", 20), fill=MUTED)
    if args.minimap:
        draw_minimap(img, track, t, (VIEW[2] - 300, VIEW[1] + 16, VIEW[2] - 16, VIEW[1] + 236))
    draw_adi(img, s)
    draw_compass(img, s)
    draw_readout(img, s)
    traces.draw(img, t)
    d.text((40, 128), args.credit, font=font("regular", 18), fill=MUTED)
    return img


def title_card(args, a: float) -> Image.Image:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    y = 380 + round((1 - a) * 30)
    for text, fnt, col, dy in (
        ("libgnss++", font("semibold", 36), ACCENT, 0),
        ("Which way is the car facing?", font("bold", 84), FG, 60),
        ("Roll, pitch and heading from RTK + IMU, with the filter's own 1σ.", font("regular", 36), MUTED, 180),
    ):
        tw = d.textlength(text, font=fnt)
        d.text(((W - tw) / 2, y + dy), text, font=fnt, fill=mix(BG, col, a))
    return img


def end_card(track: Track, args, a: float) -> Image.Image:
    if args.baseline_summary is not None:
        return compare_card(track, args, a)
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    s = track.summary["axes"]
    lock = None
    if track.lock_t is not None:
        lock = track.lock_t - (track.move_t if track.move_t is not None else 0.0)
    tiles = [
        ("ROLL", f"{s['roll']['std_deg']:.2f}°", f"std · offset {s['roll']['mean_deg']:+.2f}°"),
        ("PITCH", f"{s['pitch']['std_deg']:.2f}°", f"std · offset {s['pitch']['mean_deg']:+.2f}°"),
        ("HEADING", f"{s['heading']['p50_abs_deg']:.1f}°", "median |error| while moving"),
        ("LOCK", f"{lock:.0f} s" if lock is not None else "–", "pulling away → error < 5° for good"),
    ]
    d.text((120, 120), "SAME RUN, SCORED", font=font("semibold", 30), fill=mix(BG, ACCENT, a))
    d.text((120, 165), "gnss attitude-eval against the reference", font=font("bold", 58), fill=mix(BG, FG, a))
    tw = (W - 240 - 3 * 40) / 4
    for i, (name, value, note) in enumerate(tiles):
        x = 120 + i * (tw + 40)
        y = 340 + round((1 - ease(min(1.0, a * 1.2 - i * 0.08))) * 40)
        d.rounded_rectangle((x, y, x + tw, y + 300), radius=18, fill=mix(BG, PANEL, a))
        d.text((x + 30, y + 30), name, font=font("semibold", 28), fill=mix(BG, MUTED, a))
        d.text((x + 30, y + 80), value, font=font("bold", 96), fill=mix(BG, GOOD, a))
        d.text((x + 30, y + 220), note, font=font("regular", 24), fill=mix(BG, MUTED, a))
    lines = [
        "Offsets are the constant IMU-to-reference mounting angle; std is what is left once it is removed.",
        sigma_line(s),
        f"{track.summary['epochs_matched']} epochs, {track.duration:.0f} s of {args.dataset}. "
        "Reproduce: gnss fuse --attitude-csv  →  gnss attitude-eval.",
    ]
    for i, line in enumerate(lines):
        d.text((120, 720 + i * 44), line, font=font("regular", 28), fill=mix(BG, MUTED, a))
    d.text((120, H - 80), args.credit, font=font("regular", 20), fill=mix(BG, MUTED, a))
    return img


def compare_card(track: Track, args, a: float) -> Image.Image:
    """Before/after tiles: the run without and with the boresight correction."""
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    new, old = track.summary["axes"], args.baseline_summary["axes"]
    tiles = [
        ("ROLL RMS", old["roll"]["rms_deg"], new["roll"]["rms_deg"], "°"),
        ("PITCH RMS", old["pitch"]["rms_deg"], new["pitch"]["rms_deg"], "°"),
        ("HEADING |err| p50", old["heading"]["p50_abs_deg"], new["heading"]["p50_abs_deg"], "°"),
        ("HEADING < 5°", 100 * args.baseline_summary["heading_lock"]["moving_fraction_within"],
         100 * track.summary["heading_lock"]["moving_fraction_within"], " %"),
    ]
    d.text((120, 120), args.compare_kicker.upper(), font=font("semibold", 30), fill=mix(BG, ACCENT, a))
    d.text((120, 165), args.compare_headline, font=font("bold", 58), fill=mix(BG, FG, a))
    tw = (W - 240 - 3 * 40) / 4
    for i, (name, before, after, unit) in enumerate(tiles):
        x = 120 + i * (tw + 40)
        y = 340 + round((1 - ease(min(1.0, a * 1.2 - i * 0.08))) * 40)
        d.rounded_rectangle((x, y, x + tw, y + 300), radius=18, fill=mix(BG, PANEL, a))
        d.text((x + 30, y + 30), name, font=font("semibold", 28), fill=mix(BG, MUTED, a))
        fmt = (lambda v: f"{v:.2f}{unit}") if unit == " %" else (lambda v: f"{v:.2f}{unit}")
        d.text((x + 30, y + 80), fmt(after), font=font("bold", 92), fill=mix(BG, GOOD, a))
        d.text((x + 30, y + 220), f"was {fmt(before)}", font=font("regular", 30), fill=mix(BG, MUTED, a))
    for i, line in enumerate(args.compare_notes):
        d.text((120, 720 + i * 44), line, font=font("regular", 28), fill=mix(BG, MUTED, a))
    d.text((120, H - 80), args.credit, font=font("regular", 20), fill=mix(BG, MUTED, a))
    return img


def sigma_line(axes: dict) -> str:
    inside = [axes[k]["sigma"]["inside"]["3sigma"]["observed"] for k in ("roll", "pitch", "heading")
              if "sigma" in axes[k]]
    if len(inside) != 3:
        return ""
    return ("Inside the filter's 3σ (Gaussian 99.7 %): roll {:.0f} %, pitch {:.0f} %, heading {:.0f} % "
            "of epochs.".format(*(100 * v for v in inside)))


def frames(track: Track, args):
    traces = Traces(track, args.trace_window_s, args.heading_range_deg)
    cam = Camera(VIEW)
    intro, outro = args.intro_s, args.outro_s
    start = max(0.0, args.start_s)
    end = min(track.duration, args.end_s) if args.end_s > 0 else track.duration
    play = (end - start) / args.speed
    total = intro + play + outro
    for i in range(int(round(total * FPS))):
        t = i / FPS
        if t < intro:
            a = ease(min(t / 0.6, 1.0)) * ease(min((intro - t) / 0.4, 1.0))
            yield title_card(args, a)
        elif t < intro + play:
            lt = start + (t - intro) * args.speed
            img = main_frame(track, traces, cam, lt, args)
            fade_in = ease(min((t - intro) / 0.4, 1.0))
            yield img if fade_in >= 1.0 else Image.blend(Image.new("RGB", (W, H), BG), img, fade_in)
        else:
            yield end_card(track, args, ease(min((t - intro - play) / 0.8, 1.0)))


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--attitude", type=Path, required=True, help="gnss fuse --attitude-csv output")
    p.add_argument("--reference-csv", type=Path, required=True, help="PPC-format reference.csv")
    p.add_argument("--output", type=Path, default=REPO / "output/promo/attitude.mp4")
    p.add_argument("--gif", action="store_true", help="also write a 960 px GIF preview next to the MP4")
    p.add_argument("--still", type=float, action="append", default=[],
                   help="instead of a video, write a PNG of the main view at this time (s); repeatable")
    p.add_argument("--speed", type=float, default=1.0, help="playback speed (default real time)")
    p.add_argument("--start-s", type=float, default=0.0, help="play from this time (s after the first epoch)")
    p.add_argument("--end-s", type=float, default=0.0, help="play until this time (default: the end)")
    p.add_argument("--trace-window-s", type=float, default=0.0,
                   help="scroll the traces over this many seconds (default: the whole run)")
    p.add_argument("--camera-smooth-s", type=float, default=0.0,
                   help="chase-camera heading smoothing window (default: 1.5 s x max(1, speed/4))")
    p.add_argument("--heading-range-deg", type=float, default=15.0, help="heading-error trace range (+-deg)")
    p.add_argument("--minimap", action="store_true", help="draw a route inset in the 3D view")
    p.add_argument("--baseline-attitude", type=Path,
                   help="attitude CSV of a reference configuration: the end card then compares the two")
    p.add_argument("--compare-kicker", default="Same drive, boresight calibrated on the other runs")
    p.add_argument("--compare-headline", default="Mounting angle removed")
    p.add_argument("--compare-note", dest="compare_notes", action="append", default=[],
                   help="extra line on the comparison end card; repeatable")
    p.add_argument("--intro-s", type=float, default=2.5)
    p.add_argument("--outro-s", type=float, default=5.0)
    p.add_argument("--tilt-exaggeration", type=float, default=5.0)
    p.add_argument("--match-tolerance-s", type=float, default=0.02)
    p.add_argument("--title", default="PPC Tokyo run1 · pulling out of a parking lot")
    p.add_argument("--dataset", default="PPC-Dataset Tokyo run1")
    p.add_argument("--credit", default="Data: PPC-Dataset Tokyo run1 (MIT, Taro Suzuki) · "
                                       "reference: Applanix POS LV · libgnss++ gnss fuse --navi776-tc")
    return p


def main() -> None:
    args = build_parser().parse_args()
    track = Track(args.attitude, args.reference_csv, args.match_tolerance_s)
    track.smooth_camera(args.camera_smooth_s or 1.5 * max(1.0, args.speed / 4.0))
    args.baseline_summary = None
    if args.baseline_attitude is not None:
        args.baseline_summary = Track(args.baseline_attitude, args.reference_csv,
                                      args.match_tolerance_s).summary
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.still:
        traces, cam = Traces(track, args.trace_window_s, args.heading_range_deg), Camera(VIEW)
        for t in args.still:
            out = args.output.with_name(f"{args.output.stem}_{t:05.1f}s.png")
            main_frame(track, traces, cam, t, args).save(out)
            print(out)
        return
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise SystemExit("ffmpeg not found")
    proc = subprocess.Popen(
        [ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "18",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(args.output)],
        stdin=subprocess.PIPE,
    )
    assert proc.stdin is not None
    for img in frames(track, args):
        proc.stdin.write(img.tobytes())
    proc.stdin.close()
    if proc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    print(args.output)
    if args.gif:
        gif = args.output.with_suffix(".gif")
        vf = ("fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
              "[b][p]paletteuse=dither=bayer:bayer_scale=4")
        subprocess.run([ffmpeg, "-v", "error", "-y", "-i", str(args.output), "-vf", vf, str(gif)], check=True)
        print(gif)


if __name__ == "__main__":
    main()
