"""The sky beside a wall: which satellites the robot received, and which the building hides.

What is received comes from the log, what is hidden from a ray cast through the real building
models (city_models.py); neither is fitted to the other. A phase is flagged when its change
over a second (robot minus base) is more than 0.20 m from the Doppler prediction: from the
Doppler at the end of the second ("before") or from the mean of both ends ("after"). First
signal of GPS, QZSS and BeiDou, as the robot's receiver writes it.
"""

import csv
import math
from collections import defaultdict

import numpy as np
from city_models import hit

WAVELENGTH = {"G": 0.190293673, "J": 0.190293673, "C": 0.192039486}
ANTENNA_M, LOWEST_DEG, LIMIT_M = 0.6, 10.0, 0.20


def phases(path, first, last):
    """{second of week: {satellite: (carrier phase, Doppler)}} of a RINEX 3 file, first signal."""
    out, now = {}, None
    with open(path, errors="replace") as f:
        day = None
        for line in f:
            if line[0] == ">" and len(v := line.split()) > 6:
                day = np.datetime64(f"{v[1]}-{int(v[2]):02d}-{int(v[3]):02d}") if day is None else day
                tow = ((int(str((day - np.datetime64("1980-01-06")).astype(int))) % 7) * 86400
                       + float(v[4]) * 3600 + float(v[5]) * 60 + float(v[6]))
                now = round(tow) if abs(tow - round(tow)) < 0.02 and first <= round(tow) <= last else None
                if round(tow) > last:
                    break
                if now is not None:
                    out[now] = {}
            elif now is not None and line[0] in WAVELENGTH:
                try:
                    out[now][line[:3]] = float(line[19:33]), float(line[35:49])
                except ValueError:
                    pass
    return out


def flagged(rover, base, t, sat):
    """(before, after), or None without the phase one second earlier."""
    if any(sat not in side.get(u, {}) for side in (rover, base) for u in (t, t - 1)):
        return None
    w = WAVELENGTH[sat[0]]
    (p1, d1), (p0, d0) = ([rover[u][sat][i] - base[u][sat][i] for i in (0, 1)] for u in (t, t - 1))
    return tuple(int(abs((p1 - p0) * w + d * w) > LIMIT_M) for d in (d1, (d0 + d1) / 2))


def skyline(triangles, start):
    """Elevation of the top of the models every five degrees of azimuth, seen from start."""
    rng = np.random.default_rng(0)
    side = triangles[:, 1:] - triangles[:, :1]
    area = np.linalg.norm(np.cross(side[:, 0], side[:, 1]), axis=1)
    u = rng.random((60000, 2))
    u = np.where(u.sum(1, keepdims=True) > 1, 1 - u, u)
    i = rng.choice(len(triangles), 60000, p=area / area.sum())
    d = triangles[i, 0] + (side[i] * u[:, :, None]).sum(1) - start
    azimuth = np.round(np.degrees(np.arctan2(d[:, 0], d[:, 1])) / 5).astype(int) % 72
    top = np.zeros(72)
    np.maximum.at(top, azimuth, np.degrees(np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1]))))
    return [round(float(v), 1) for v in top]


def sky(visibility, rover, base, truth, triangles, first, last):
    """truth: {second: (east, north, height of the ground)} in the frame of the triangles."""
    seen = defaultdict(dict)
    with open(visibility, newline="") as f:
        for r in csv.DictReader(f):
            seen[r["satellite"]][round(float(r["tow"]))] = math.radians(float(r["azimuth_deg"])), float(r["elevation_deg"])
    rover, base = phases(rover, first - 1, last), phases(base, first - 1, last)
    rows = {t: [] for t in range(first, last + 1)}
    start = {t: np.add(truth[t], (0, 0, ANTENNA_M)) for t in rows}
    for sat, at in sorted(seen.items()):
        k = sorted(at)
        azimuth, elevation = np.unwrap([at[t][0] for t in k]), [at[t][1] for t in k]
        for t in rows:
            if not k[0] <= t <= k[-1] or (el := float(np.interp(t, k, elevation))) < LOWEST_DEG:
                continue
            az, e = float(np.interp(t, k, azimuth)), math.radians(el)
            far = hit(triangles, start[t], np.array([math.sin(az) * math.cos(e), math.cos(az) * math.cos(e), math.sin(e)]))
            got = t in at
            rows[t].append([sat, round(math.degrees(az) % 360, 1), round(el, 1), int(got), far and round(far, 1),
                            *(flagged(rover, base, t, sat) or (0, 0) if got else (0, 0))])
    every = [r for v in rows.values() for r in v]
    share = {side: float(np.mean([r[3] for r in every if (r[4] is not None) == hidden]))
             for side, hidden in (("hidden", True), ("open", False))}
    return {"agree": float(np.mean([(r[4] is None) == bool(r[3]) for r in every])), **share,
            "rows": rows, "skyline": {t: skyline(triangles, start[t]) for t in rows}}
