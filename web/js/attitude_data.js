// Data of the attitude viewer (attitude.html): the attitude CSV and the
// positions of `gnss fuse`, joined on one clock. No drawing here.

import { gpsSeconds, enuFrame } from './geo.js';

const RAD = Math.PI / 180;
/** Two epochs farther apart than this (s) are a gap, not a motion. */
export const GAP_S = 3;
const ROAD_STEP_M = 1.5;
const MAX_SPEED_MPS = 70;
/** A mounting pitch in the file counts as known once its sigma is this small (deg): about a minute of driving. */
const MOUNT_KNOWN_DEG = 0.3;

export const isAttitudeCsv = (text) => /(^|,)\s*roll_deg\s*,/i.test(text.slice(0, 400));

/** The CSV of `gnss fuse --attitude-csv`; the heading comes back without steps at 360 degrees. */
export function parseAttitudeCsv(name, text) {
  const lines = text.split(/\r?\n/);
  const header = lines[0].split(',').map((c) => c.trim().toLowerCase());
  const col = (key) => header.indexOf(key);
  const need = ['gps_week', 'tow', 'roll_deg', 'pitch_deg', 'yaw_deg'].map(col);
  if (need.some((i) => i < 0)) throw new Error(`${name}: not an attitude CSV of gnss fuse`);
  const sigma = ['roll_sigma_deg', 'pitch_sigma_deg', 'yaw_sigma_deg'].map(col);
  const mount = ['mounting_pitch_deg', 'mounting_pitch_sigma_deg'].map(col);
  const rows = [];
  for (const line of lines.slice(1)) {
    if (!line) continue;
    const f = line.split(',').map(Number);
    const row = [gpsSeconds(f[need[0]], f[need[1]]), f[need[2]], f[need[3]], f[need[4]], ...sigma.map((i) => (i < 0 ? NaN : f[i])), f];
    if (row.slice(0, 4).every(Number.isFinite)) rows.push(row);
  }
  if (!rows.length) throw new Error(`${name}: no attitude epochs found`);
  rows.sort((a, b) => a[0] - b[0]);
  for (let i = 1; i < rows.length; i += 1) rows[i][3] -= 360 * Math.round((rows[i][3] - rows[i - 1][3]) / 360);
  const column = (i) => Float64Array.from(rows, (r) => r[i]);
  // `gnss fuse --attitude-mounting-pitch`: a constant of the car, so its last and best value holds for the whole file
  let mountPitch = null;
  if (mount.every((i) => i >= 0)) {
    const [value, error] = mount.map((i) => rows[rows.length - 1][7][i]);
    mountPitch = { value, sigma: error, known: Number.isFinite(value) && error <= MOUNT_KNOWN_DEG };
  }
  return { name, n: rows.length, t: column(0), roll: column(1), pitch: column(2), yaw: column(3), rollSigma: column(4), pitchSigma: column(5), yawSigma: column(6), mountPitch };
}

/** Index of the last entry of the sorted `t` that is <= x, at least 0. */
export function lastAtOrBefore(t, x) {
  let low = 0;
  let high = t.length;
  while (high - low > 1) {
    const mid = (low + high) >> 1;
    if (t[mid] <= x) low = mid; else high = mid;
  }
  return low;
}

/** Where x lies between two epochs: [i, j, share of j]. */
export function between(t, x) {
  const i = lastAtOrBefore(t, x);
  const j = Math.min(i + 1, t.length - 1);
  return [i, j, j > i ? Math.min(1, Math.max(0, (x - t[i]) / (t[j] - t[i]))) : 0];
}

/** Forward, right and up of the car in east, north, up; roll right side down, pitch nose up, heading from north to east. */
export function bodyAxes(rollDeg, pitchDeg, yawDeg) {
  const [cr, sr] = [Math.cos(rollDeg * RAD), Math.sin(rollDeg * RAD)];
  const [cp, sp] = [Math.cos(pitchDeg * RAD), Math.sin(pitchDeg * RAD)];
  const [cy, sy] = [Math.cos(yawDeg * RAD), Math.sin(yawDeg * RAD)];
  return {
    forward: [sy * cp, cy * cp, sp],
    right: [sy * sp * sr + cy * cr, cy * sp * sr - sy * cr, -cp * sr],
    up: [cy * sr - sy * sp * cr, -sy * sr - cy * sp * cr, cp * cr],
  };
}

/** The driven line for the drawing: pieces of points 1.5 m apart, smoothed over a few metres, without jumps. */
function roads(t, places) {
  const pieces = [];
  let piece = null;
  let last = -1;
  for (let i = 0; i < t.length; i += 1) {
    const p = places[i];
    if (last >= 0) {
      const q = places[last];
      const step = Math.hypot(p[0] - q[0], p[1] - q[1]);
      if (t[i] - t[i - 1] > GAP_S || step > Math.max(6, MAX_SPEED_MPS * (t[i] - t[last]))) piece = null;
      else if (step < ROAD_STEP_M) continue;
    }
    if (!piece) { piece = { t: [], raw: [] }; pieces.push(piece); }
    piece.t.push(t[i]);
    piece.raw.push(p);
    last = i;
  }
  return pieces.filter((r) => r.t.length > 3).map((r) => {
    const n = r.t.length;
    const points = r.raw.map((_, i) => {
      const half = Math.min(4, i, n - 1 - i);
      const sum = [0, 0, 0];
      for (let k = i - half; k <= i + half; k += 1) for (let c = 0; c < 3; c += 1) sum[c] += r.raw[k][c];
      return sum.map((v) => v / (2 * half + 1));
    });
    return { t: Float64Array.from(r.t), points };
  });
}

/** Sort dropped files ([{ name, text }]) into results: each attitude CSV with the position file most alike in name. */
export function pairFiles(files) {
  const alike = (a, b) => { let k = 0; while (k < a.length && a[k] === b[k]) k += 1; return k; };
  const others = files.filter((f) => !isAttitudeCsv(f.text));
  const results = files.filter((f) => isAttitudeCsv(f.text)).map((attitude) => ({ attitude, positions: null }));
  const pairs = results.flatMap((r) => others.map((p) => [alike(r.attitude.name, p.name), r, p])).sort((a, b) => b[0] - a[0]);
  const used = new Set();
  for (const [, r, p] of pairs) if (!r.positions && !used.has(p)) { r.positions = p; used.add(p); }
  return results;
}

/**
 * Join an attitude with the positions of the same run (`solution` of
 * formats.js, or null: then the car stands on the spot). Result: { attitude,
 * start, end, roads, at(time) }, times in GPS seconds. A result laid over
 * another takes its `frame`, so that both share one map.
 */
export function buildDrive(attitude, solution, frame = null) {
  let start = attitude.t[0];
  let end = attitude.t[attitude.n - 1];
  let places = null;
  let track = null;
  let toEnu = frame;
  if (solution) {
    track = solution.t;
    start = Math.max(start, track[0]);
    end = Math.min(end, track[solution.n - 1]);
    if (!(end > start)) throw new Error('times do not overlap');
    const k = lastAtOrBefore(track, start);
    if (!toEnu) toEnu = enuFrame(solution.lat[k], solution.lon[k], solution.h[k]);
    places = Array.from(track, (_, i) => toEnu(solution.x[i], solution.y[i], solution.z[i]));
  }
  const lines = places ? roads(track, places) : [];
  const placeAt = (time) => {
    const [i, j, u] = between(track, time);
    const v = track[j] - track[i] > GAP_S ? 0 : u;
    return places[i].map((a, c) => a + (places[j][c] - a) * v);
  };
  /** km/h over one second. */
  const speedAt = (time) => {
    const a = Math.max(track[0], time - 0.5);
    const b = Math.min(track[track.length - 1], time + 0.5);
    const [p, q] = [placeAt(a), placeAt(b)];
    return b > a ? (3.6 * Math.hypot(q[0] - p[0], q[1] - p[1])) / (b - a) : 0;
  };
  /** Height and slope (degrees, up is +) of the drawn road under a place reached at `time`, or null. */
  const roadUnder = (time, place) => {
    for (const r of lines) {
      if (time < r.t[0] - GAP_S || time > r.t[r.t.length - 1] + GAP_S) continue;
      return onRoad(r, Math.min(lastAtOrBefore(r.t, time), r.points.length - 2), place);
    }
    return null;
  };
  /** The same where the drawn road is nearest to any place. */
  const roadNear = (place) => {
    let best = null;
    for (const r of lines) {
      for (let k = 0; k < r.points.length - 1; k += 1) {
        const d = Math.hypot(place[0] - r.points[k][0], place[1] - r.points[k][1]);
        if (!best || d < best.d) best = { d, r, k };
      }
    }
    return best && onRoad(best.r, best.k, place);
  };
  /** Height and slope between points k and k + 1 of a piece of road. */
  function onRoad(r, k, place) {
    const [a, b] = [r.points[k], r.points[k + 1]];
    const [dx, dy] = [b[0] - a[0], b[1] - a[1]];
    const u = Math.min(1, Math.max(0, ((place[0] - a[0]) * dx + (place[1] - a[1]) * dy) / (dx * dx + dy * dy || 1)));
    const slope = (i) => {
      const [p, q] = [r.points[Math.max(0, i - 2)], r.points[Math.min(r.points.length - 1, i + 2)]];
      return Math.atan2(q[2] - p[2], Math.hypot(q[0] - p[0], q[1] - p[1])) / RAD;
    };
    return { height: a[2] + u * (b[2] - a[2]), slope: slope(k) * (1 - u) + slope(k + 1) * u };
  }
  const at = (time) => {
    const a = attitude;
    const [i, j, u] = between(a.t, time);
    const gap = a.t[j] - a.t[i] > GAP_S;
    const mix = (c) => c[i] + (c[j] - c[i]) * (gap ? 0 : u);
    const place = places ? placeAt(time) : [0, 0, 0];
    const road = places ? roadUnder(time, place) : null;
    if (road) place[2] = road.height;
    return {
      time, gap, place, slope: road ? road.slope : null, speed: places ? speedAt(time) : null, roll: mix(a.roll), pitch: mix(a.pitch), yaw: mix(a.yaw),
      rollSigma: mix(a.rollSigma), pitchSigma: mix(a.pitchSigma), yawSigma: mix(a.yawSigma),
    };
  };
  /** Heading averaged over 3 s, for a camera that does not twitch. */
  const calmYaw = (time) => {
    let sum = 0;
    for (let k = -6; k <= 6; k += 1) sum += at(Math.min(end, Math.max(start, time + k * 0.25))).yaw;
    return sum / 13;
  };
  /** First moment the car moves with a known heading, or the start. */
  const underway = () => {
    for (let i = 0; i < attitude.n; i += 1) {
      const time = attitude.t[i];
      if (time < start || time > end || attitude.yawSigma[i] > 10) continue;
      if (!places || speedAt(time) > 5) return time;
    }
    return start;
  };
  // How the sensor sits in the car: what is left of the tilt on the road, in the middle of all moments driven;
  // the pitch from the file where it holds one.
  let mount = null;
  const driven = [];
  for (let k = 0; lines.length && k < 1500; k += 1) {
    const s = at(start + ((end - start) * k) / 1500);
    if (!s.gap && s.slope !== null && s.speed > 18) driven.push(s);
  }
  if (driven.length >= 50) {
    const middle = (values) => values.sort((a, b) => a - b)[values.length >> 1];
    mount = { roll: middle(driven.map((s) => s.roll)), pitch: middle(driven.map((s) => s.pitch - s.slope)) };
    if (Math.max(Math.abs(mount.roll), Math.abs(mount.pitch)) > 15) mount = null;
  }
  if (attitude.mountPitch?.known) mount = { roll: mount ? mount.roll : 0, pitch: attitude.mountPitch.value };
  return { attitude, solution, mount, frame: toEnu, roadNear, start, end, roads: lines, at, calmYaw, underway };
}

/** How far `other` is from `drive` at a time: metres on the map and degrees, or null where one has no answer. */
export function difference(drive, other, time) {
  if (time < other.start || time > other.end) return null;
  const [a, b] = [drive.at(time), other.at(time)];
  if (a.gap || b.gap) return null;
  const turn = b.yaw - a.yaw;
  return {
    distance: drive.solution && other.solution ? Math.hypot(b.place[0] - a.place[0], b.place[1] - a.place[1]) : null,
    roll: b.roll - a.roll, pitch: b.pitch - a.pitch, yaw: turn - 360 * Math.round(turn / 360),
  };
}
