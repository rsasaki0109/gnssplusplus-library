"""The sky beside a wall, from the log alone: which satellites were received, second by second.

The height of the building is not on the map. It is the one that best explains which
satellites were received and which were not. A phase is flagged when its change over a second
(robot minus base) is more than 0.20 m from the Doppler prediction: from the Doppler at the
end of the second ("before") or from the mean of both ends ("after"). First signal of GPS,
QZSS and BeiDou, as the robot's receiver writes it.
"""

import csv
import math
from collections import defaultdict

import numpy as np
from shapely.geometry import LineString, Point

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


def reach(shape, p, azimuth):
    """Metres from p to the shape in that direction, or None."""
    hit = shape.intersection(LineString([p, (p[0] + 300 * math.sin(azimuth), p[1] + 300 * math.cos(azimuth))]))
    return None if hit.is_empty else max(0.3, Point(p).distance(hit))


def sky(visibility, rover, base, truth, shape, first, last):
    seen = defaultdict(dict)
    with open(visibility, newline="") as f:
        for r in csv.DictReader(f):
            seen[r["satellite"]][round(float(r["tow"]))] = math.radians(float(r["azimuth_deg"])), float(r["elevation_deg"])
    rover, base = phases(rover, first - 1, last), phases(base, first - 1, last)
    rows, crossings = {t: [] for t in range(first, last + 1)}, []
    for sat, at in sorted(seen.items()):
        k = sorted(at)
        azimuth, elevation = np.unwrap([at[t][0] for t in k]), [at[t][1] for t in k]
        for t in rows:
            if not k[0] <= t <= k[-1] or (el := float(np.interp(t, k, elevation))) < LOWEST_DEG:
                continue
            az = float(np.interp(t, k, azimuth))
            far = reach(shape, truth[t], az)
            got = t in at
            if far is not None:
                crossings.append((far * math.tan(math.radians(el)) + ANTENNA_M, got))
            rows[t].append([sat, round(math.degrees(az) % 360, 1), round(el, 1), int(got), far and round(far, 1),
                            *(flagged(rover, base, t, sat) or (0, 0) if got else (0, 0))])
    fit = [(float(np.mean([(z >= h) == got for z, got in crossings])), h) for h in range(3, 61)]
    agree, height = max(fit)
    # The skyline as the robot sees it, every five degrees.
    line = {t: [round(math.degrees(math.atan2(height - ANTENNA_M, d)), 1) if (d := reach(shape, truth[t], math.radians(a))) else 0
                for a in range(0, 360, 5)] for t in rows}
    side = [got for _, got in crossings]
    other = [r[3] for v in rows.values() for r in v if r[4] is None]
    return {"height_m": height, "agree": agree, "toward": float(np.mean(side)), "away": float(np.mean(other)),
            "rows": rows, "skyline": line}
