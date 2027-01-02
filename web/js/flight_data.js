// Data of drone.html: the samples, the CSV of `gnss multi-antenna` and, for the simulated flight, its true attitude. No drawing here.
import { between } from './attitude_data.js';
import { angleBetween, rotation } from './attitude_search.js';

/** Epochs farther apart than this (s) have an attitude missing between them. */
export const GAP_S = 0.35;
const SIDE = 0.2;
/** The simulated flight: tests/fixtures/multi_antenna_flight, as samples/drone_*. */
export const DRONE_SAMPLE = Object.freeze({
  nav: 'signal_sim.nav',
  antennas: [[SIDE, SIDE, 0], [SIDE, -SIDE, 0], [-SIDE, -SIDE, 0], [-SIDE, SIDE, 0]].map((place, i) => ({ obs: `drone_ant${i + 1}.obs`, place })),
});
/** The simulated flight between towers: tests/fixtures/multi_antenna_city, as samples/city_*. */
export const CITY_SAMPLE = Object.freeze({ nav: 'city_sky.nav', antennas: DRONE_SAMPLE.antennas.map(({ place }, i) => ({ obs: `city_ant${i + 1}.obs`, place })) });
/** The real recording: tests/fixtures/multi_antenna_turntable, as samples/turntable_*. */
export const TURN_SAMPLE = Object.freeze({
  nav: 'turntable_igs.nav',
  antennas: [[0, 0, 0], [0.8754, 0, 0.004], [0.8777, -0.315, 0.0023], [0.0007, -0.315, 0.0063], [0.2892, -0.157, 0.0985]].map((place, i) => ({ obs: `turntable_ant${i + 1}.obs`, place })),
});
/** The platform stands still for this long (s) at both ends of the real recording. */
export const STILL_S = 8;

/**
 * Columns tow, roll_deg, pitch_deg, heading_deg and, where the file has them, their sigmas, `fixed` and `satellites`.
 * The heading comes back without steps at 360 degrees; `step` is the usual time between epochs.
 */
export function parseFlight(name, text) {
  const lines = text.split(/\r?\n/).filter(Boolean);
  const header = (lines.shift() || '').split(',').map((c) => c.trim());
  const need = ['tow', 'roll_deg', 'pitch_deg', 'heading_deg'].map((c) => header.indexOf(c));
  if (need.some((i) => i < 0)) throw new Error(`${name}: not an attitude CSV of gnss multi-antenna`);
  const more = ['roll_sigma_deg', 'pitch_sigma_deg', 'heading_sigma_deg', 'fixed', 'satellites'].map((c) => header.indexOf(c));
  const rows = lines.map((line) => { const f = line.split(',').map(Number); return [...need.map((i) => f[i]), ...more.map((i) => (i < 0 ? NaN : f[i]))]; })
    .filter((r) => r.slice(0, 4).every(Number.isFinite)).sort((a, b) => a[0] - b[0]);
  for (let i = 1; i < rows.length; i += 1) rows[i][3] -= 360 * Math.round((rows[i][3] - rows[i - 1][3]) / 360);
  const column = (i) => Float64Array.from(rows, (r) => r[i]);
  const steps = rows.slice(1).map((r, i) => r[0] - rows[i][0]).sort((a, b) => a - b);
  return {
    name, n: rows.length, t: column(0), roll: column(1), pitch: column(2), heading: column(3), rollSigma: column(4), pitchSigma: column(5), headingSigma: column(6),
    fixed: column(7), satellites: column(8), step: steps.length ? steps[steps.length >> 1] : 1,
  };
}

/** The CSV of --reflections-out: satellite -> the tenths of a second after `tow` at which it was left out. */
export function parseLeft(text, tow) {
  const left = new Map();
  for (const line of text.split(/\r?\n/).slice(1).filter(Boolean)) { const [at, name] = line.split(','); if (!left.has(name)) left.set(name, new Set()); left.get(name).add(Math.round(10 * (Number(at) - tow))); }
  return left;
}

/** 'nav', 'obs', 'imu' or null, from the first lines of a file. */
export function kindOf(head) {
  const first = head.split(/\r?\n/)[0];
  if (/RINEX VERSION/.test(first)) { const type = first[20]; if (type === 'O') return 'obs'; return /[NGHLEJCP]/.test(type) ? 'nav' : null; }
  return /acc/i.test(first) && /(ang|gyr)/i.test(first) && first.includes(',') ? 'imu' : null;
}

export const median = (a) => { const s = Array.from(a).filter(Number.isFinite).sort((x, y) => x - y); return s.length ? s[s.length >> 1] : NaN; };
/** Change of heading (deg, + is clockwise) from the first to the last `span` seconds, medians of both. */
export function headingChange(flight, span = STILL_S) {
  const [first, last] = [flight.t[0] + span, flight.t[flight.n - 1] - span]; const of = (test) => median(flight.heading.filter((_, i) => test(flight.t[i])));
  return of((t) => t >= last) - of((t) => t <= first);
}

const turned = (from, to) => ((((to - from) % 360) + 540) % 360) - 180;

/** The attitude at `time`, or null where the file has none within the usual step (at least GAP_S). */
export function attitudeAt(flight, time) {
  if (!flight.n) return null;
  const [i, j, share] = between(flight.t, time); const room = Math.max(GAP_S, 1.5 * flight.step);
  if (time < flight.t[0] - 1e-6 || time > flight.t[flight.n - 1] + 1e-6 || flight.t[j] - flight.t[i] > room) {
    const near = Math.abs(flight.t[i] - time) <= Math.abs(flight.t[j] - time) ? i : j;
    if (Math.abs(flight.t[near] - time) > flight.step / 2) return null;
    return state(flight, near, near, 0);
  }
  return state(flight, i, j, share);
}

function state(f, i, j, share) {
  const mix = (a) => a[i] + (a[j] - a[i]) * share; const near = share < 0.5 ? i : j;
  const [roll, pitch, heading] = [f.roll[i] + turned(f.roll[i], f.roll[j]) * share, mix(f.pitch), mix(f.heading)];
  return { roll, pitch, heading: ((heading % 360) + 360) % 360, R: rotation(roll, pitch, heading), rollSigma: f.rollSigma[near], pitchSigma: f.pitchSigma[near], headingSigma: f.headingSigma[near], fixed: f.fixed[near] === 1, satellites: f.satellites[near] };
}

/** Scored from here on, as in scripts/analysis/compare_drone_attitude.py: the simulated take-off is at 3 s. */
export const START_S = 5;

/** When (s of GPS week) `gnss multi-antenna` found that the IMU does not fit the antennas, from what it printed, or null. */
export function imuWarning(log) { const found = /IMU does not fit the antennas, seen at TOW ([\d.]+\d)/.exec(log); return found ? Number(found[1]) : null; }
/** The angle (deg) between the result and `truth` from START_S on, at every epoch both have: { t, value, p50, p95, max }. */
export function errorSummary(flight, truth) {
  const [t, value] = [[], []];
  for (let i = 0; i < flight.n; i += 1) {
    if (flight.t[i] < truth.t[0] + START_S || flight.t[i] > truth.t[truth.n - 1] - 1e-6) continue;
    const real = attitudeAt(truth, flight.t[i]); if (!real) continue;
    t.push(flight.t[i]); value.push(angleBetween(rotation(flight.roll[i], flight.pitch[i], flight.heading[i]), real.R));
  }
  const sorted = [...value].sort((a, b) => a - b); const part = (q) => { const x = q * (sorted.length - 1), i = Math.floor(x); return sorted[i] + (sorted[Math.min(i + 1, sorted.length - 1)] - sorted[i]) * (x - i); };
  return { t: Float64Array.from(t), value: Float64Array.from(value), p50: part(0.5), p95: part(0.95), max: sorted[sorted.length - 1] };
}
