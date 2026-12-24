#!/usr/bin/env python3
"""Carry the usable track through the stretches GNSS could not solve.

A forward filter and backward smoother over wheel speed and yaw rate, tied to
the epochs graded A by log_diagnosis.py on both sides of each stretch. States:
east, north, heading, gyro bias, wheel scale, antenna offset ahead of the axle
and to the right of its middle. While the vehicle stands, the gyro reads its bias.
Epochs whose 95 % radius is at most 1 m become grade D (bridged) with that
radius; the others keep their grade.

The radius is calibrated without a reference: 40 s windows of A are hidden, the
bridge is compared with them, and the noise is scaled until 95 % are inside. Those
windows lie where GNSS is good, so each run of A between two gaps is then hidden
too, every other one at a time; they lie where GNSS is poor and the ground rough.

    bridge_track.py --graded track_graded.csv --imu imu.csv --out track_bridged.csv
"""

import argparse
import csv
import math

import numpy as np

# The wheel scale walks because slip changes with the ground.
SPEED_SIGMA, GYRO_SIGMA, BIAS_WALK, SCALE_WALK = 0.05, 0.002, 2e-5, 3e-3
A_SIGMA, MAX_RADIUS_M, HIDE_S = 0.05, 1.0, 40.0
RUN_GAP_S, MIN_RUNS = 1.0, 5
# Standing: wheels at zero and a slow gyro for a second. The sigma is per sample.
STILL_RATE, STILL_S, STILL_SIGMA = 0.02, 1.0, 0.004
RADIUS95 = 2.4477  # of a circular 2D Gaussian; applied to the larger axis


def antenna(x):
    """Antenna position of a state, and its derivative by the state."""
    s, c = math.sin(x[2]), math.cos(x[2])
    ahead, right = x[5], x[6]
    return (x[:2] + ahead * np.array([s, c]) + right * np.array([c, -s]),
            np.array([[1, 0, ahead * c - right * s, 0, 0, s, c], [0, 1, -ahead * s - right * c, 0, 0, c, -s]]))


def standing(imu):
    t, rate, speed = np.array(imu).T
    n = max(1, round(STILL_S / float(np.median(np.diff(t)))))
    return np.convolve((speed == 0) & (abs(rate) < STILL_RATE), np.ones(n), "same") > n - 0.5


def smooth(imu, fixes, e_n, scale=1.0):
    """fixes: {imu index: (east, north)}. Returns antenna positions and sigma."""
    keys = sorted(fixes)
    k0 = keys[0]
    k1 = next(k for k in keys if math.dist(fixes[k], fixes[k0]) > 5)
    d = np.subtract(fixes[k1], fixes[k0])
    # Heading at k0: turn the path of wheel and gyro onto the first 5 m between
    # fixes. Its chord alone is wrong for a robot that turns on the spot or reverses.
    h, r = 0.0, np.zeros(2)
    for k in range(k0 + 1, k1 + 1):
        dt = min(imu[k][0] - imu[k - 1][0], 0.5)
        h += imu[k][1] * dt
        r += imu[k][2] * dt * np.array([math.sin(h), math.cos(h)])
    n = len(imu)
    x = np.array([*fixes[k0], math.atan2(d[0], d[1]) - math.atan2(r[0], r[1]), 0, 1, 1.0, 0.0])
    P = np.diag([0.5, 0.5, 0.3, 1e-4, 1e-3, 1.0, 0.25])
    still = standing(imu)
    xs, Ps, xp, Pp, Fs = [None] * n, [None] * n, [None] * n, [None] * n, [None] * n
    for k in range(k0, n):
        t, rate, speed = imu[k]
        F = np.eye(7)
        if k > k0:
            dt = min(t - imu[k - 1][0], 0.5)
            moving = speed != 0
            h = x[2] + 0.5 * (rate - x[3]) * dt
            s, c, v = math.sin(h), math.cos(h), speed * x[4]
            F[0, 2], F[1, 2], F[2, 3] = v * c * dt, -v * s * dt, -dt
            F[0, 4], F[1, 4] = speed * s * dt, speed * c * dt
            x = x + np.array([v * s * dt, v * c * dt, (rate - x[3]) * dt, 0, 0, 0, 0])
            g = np.array([s, c, 0, 0, 0, 0, 0]) * SPEED_SIGMA * moving
            Q = np.outer(g, g) + np.diag([1e-8, 1e-8, GYRO_SIGMA ** 2, BIAS_WALK ** 2, SCALE_WALK ** 2, 0, 0])
            P = F @ P @ F.T + Q * dt * scale ** 2
        xp[k], Pp[k], Fs[k] = x, P, F
        if still[k]:
            K = P[:, 3] / (P[3, 3] + STILL_SIGMA ** 2)
            x = x + K * (rate - x[3])
            P = P - np.outer(K, P[3])
            P = (P + P.T) / 2
        if k in fixes:
            at, H = antenna(x)
            y = np.array(fixes[k]) - at
            S = H @ P @ H.T + np.eye(2) * A_SIGMA ** 2
            K = np.linalg.solve(S, H @ P).T
            x = x + K @ y
            P = (np.eye(7) - K @ H) @ P
            P = (P + P.T) / 2
        xs[k], Ps[k] = x, P
    pos, sig = np.full((n, 2), np.nan), np.full(n, np.nan)
    X, C = xs[-1], Ps[-1]
    for k in range(n - 1, k0 - 1, -1):
        if k < n - 1:
            G = np.linalg.solve(Pp[k + 1], Fs[k + 1] @ Ps[k]).T
            X = xs[k] + G @ (X - xp[k + 1])
            C = Ps[k] + G @ (C - Pp[k + 1]) @ G.T
        pos[k], H = antenna(X)
        sig[k] = math.sqrt(max(np.linalg.eigvalsh(H @ C @ H.T)[-1], 0))
    return pos, sig


def check_runs(imu, fixes, times, e_n, scale):
    """Hide every other run of A in turn. For each: its samples, how far the bridge is
    off (east, north), the 95 % radius there, and the whole bridge without it."""
    keys = sorted(fixes)
    # A log at 1 Hz has its epochs 1 s apart inside a run.
    gap = max(RUN_GAP_S, 1.75 * float(np.median(np.diff([times[k] for k in keys]))))
    runs = []
    for k in keys:
        if runs and times[k] - times[runs[-1][-1]] < gap:
            runs[-1].append(k)
        else:
            runs.append([k])
    found = []
    for turn in (0, 1):
        hidden = {k for run in runs[turn::2] for k in run}
        rest = {k: v for k, v in fixes.items() if k not in hidden}
        if len(rest) < 50 or not any(math.dist(v, rest[min(rest)]) > 5 for v in rest.values()):
            continue
        pos, sig = smooth(imu, rest, e_n, scale)
        for run in runs[turn::2]:
            # Only where the bridge would have been called usable.
            seen = [k for k in run if RADIUS95 * sig[k] <= MAX_RADIUS_M]
            if seen:
                off = np.median([pos[k] - fixes[k] for k in seen], 0)
                found.append((seen, off, RADIUS95 * math.hypot(np.median(sig[seen]), A_SIGMA), pos, sig))
    return found


def load(graded, imu_file):
    """Rows, samples (time, rate, speed), their times, the epochs graded A as metres from the
    first one and their times by sample, and that origin with metres per degree."""
    rows = list(csv.DictReader(open(graded)))
    imu = [(float(r[0]), float(r[7]), float(r[8])) for r in list(csv.reader(open(imu_file)))[1:]]
    it = np.array([r[0] for r in imu])
    first = next(r for r in rows if r["grade"] == "A")
    lat0, lon0 = float(first["lat_deg"]), float(first["lon_deg"])
    m = math.radians(1) * 6378137
    e, n = m * math.cos(math.radians(lat0)) * 1.0011, m * 0.9975
    tol = max(0.011, 0.6 * float(np.median(np.diff(it))))  # the nearest sample
    fixes, times = {}, {}
    for r in rows:
        if r["grade"] == "A":
            t = float(r["gps_tow"])
            k = int(np.argmin(abs(it - t)))
            if abs(it[k] - t) <= tol:
                fixes[k] = ((float(r["lon_deg"]) - lon0) * e, (float(r["lat_deg"]) - lat0) * n)
                times[k] = t
    return rows, imu, it, fixes, times, (lat0, lon0, e, n)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--graded", required=True)
    ap.add_argument("--imu", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows, imu, it, fixes, times, (lat0, lon0, e, n) = load(a.graded, a.imu)

    # Calibration: hide 40 s windows whose epochs are all A, three quarters of
    # a window apart from each other, and see how far the bridge is off there.
    stamps = [float(r["gps_tow"]) for r in rows]
    gap = max(0.35, 1.75 * float(np.median(np.diff(stamps))))
    keys, windows, i = sorted(fixes), [], 0
    while i < len(keys):
        t, j = times[keys[i]], i
        while j + 1 < len(keys) and times[keys[j + 1]] - times[keys[j]] < gap and times[keys[j]] - t < HIDE_S:
            j += 1
        if times[keys[j]] - t >= HIDE_S and i > 0:
            windows.append(keys[i:j])
            while j < len(keys) and times[keys[j]] - t < 1.75 * HIDE_S:
                j += 1
        i = max(j, i + 1)
    hidden = {k for w in windows for k in w}
    moved = [k for k in sorted(hidden) if abs(imu[k][2]) > 0.5]
    scale = 1.0
    if moved:
        pos, sig = smooth(imu, {k: v for k, v in fixes.items() if k not in hidden}, (e, n))
        err = np.array([math.dist(pos[k], fixes[k]) for k in moved])
        scale = float(max(1.0, np.percentile(err / (RADIUS95 * np.sqrt(sig[moved] ** 2 + A_SIGMA ** 2)), 95)))
        print(f"calibration: {len(windows)} hidden windows of {HIDE_S:.0f} s, {len(moved)} moving epochs, "
              f"error median {np.median(err):.2f} / p95 {np.percentile(err, 95):.2f} / max {err.max():.2f} m, noise scale {scale:.2f}")
    if len(moved) < 50:
        print("warning: too few moving epochs to calibrate; the radii rest on the assumed noise alone")
    ratio = [math.hypot(*off) / radius for _, off, radius, *_ in check_runs(imu, fixes, times, (e, n), scale)]
    if len(ratio) >= MIN_RUNS:
        scale *= max(1.0, float(np.percentile(ratio, 95)))
        print(f"calibration: {len(ratio)} hidden runs of A, {np.sum(np.array(ratio) > 1)} outside the radius, noise scale {scale:.2f}")
    pos, sig = smooth(imu, fixes, (e, n), scale)
    count = {}
    for r in rows:
        t = float(r["gps_tow"])
        k = int(np.argmin(abs(it - t)))
        r["radius_m"] = "0" if r["grade"] == "A" else ""
        if r["grade"] != "A" and abs(it[k] - t) <= 0.03 and np.isfinite(sig[k]):
            dt = t - it[k]
            j = min(k + 1, len(it) - 1) if dt > 0 else max(k - 1, 0)
            f = dt / (it[j] - it[k]) if j != k else 0
            q = pos[k] + (pos[j] - pos[k]) * f if np.isfinite(sig[j]) else pos[k]
            radius = RADIUS95 * math.hypot(sig[k], A_SIGMA)
            if radius <= MAX_RADIUS_M:
                r |= {"grade": "D", "lat_deg": f"{lat0 + q[1] / n:.9f}", "lon_deg": f"{lon0 + q[0] / e:.9f}", "radius_m": f"{radius:.3f}"}
        count[r["grade"]] = count.get(r["grade"], 0) + 1
    with open(a.out, "w", newline="") as handle:
        w = csv.DictWriter(handle, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("epochs by grade:", count)


if __name__ == "__main__":
    main()
