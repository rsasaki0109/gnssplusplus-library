// Browser twin of apps/commands/diagnostics/gnss_imu_check.py: change both
// (web/test/web_app.test.mjs compares them). Instead of text every item has a
// `why`, a key that the page puts into words, and the numbers behind it.

const G = 9.80665;
export const WINDOW_S = 0.5;
const HIGHPASS_HZ = 5;
export const [CARE_MS2, BAD_MS2] = [30, 60];
const LONGEST_GAP_S = 0.1;
const JITTER_CARE = 0.2;
const [SHIFT_CARE, SHIFT_BAD] = [0.5, 2];
const SLOW_ACCEL = [0.5, 2];
const SLOW_GYRO = [1, 4];
const SHAKES_MS2 = 5;
const REST_S = 2;
const AXES = ['x', 'y', 'z'];
const COLUMNS = [
  ['time', ['gpstows', 'gpstow', 'gpssecondsofweek', 'gpssecondsweek', 'tow', 'tows', 'time', 'times', 'timestamp']],
  ...AXES.map((x) => [`a${x}`, [`acc${x}ms2`, `acc${x}`, `accel${x}`, `acceleration${x}`, `a${x}`]]),
  ...AXES.map((x) => [`w${x}`, [`angrate${x}degs`, `angrate${x}`, `angularrate${x}degs`, `angularrate${x}`, `gyro${x}degs`, `gyro${x}`, `gyr${x}`, `w${x}`]]),
];
const RANKS = ['good', 'care', 'bad'];

/** `key` is what the page explains: column (vars.what), few or numbers (vars.line). */
export class ImuFileError extends Error {
  constructor(key, vars = {}) { super(key); this.key = key; this.vars = vars; }
}

// ---------------------------------------------------------------- reading
/** { time, force: [x, y, z], rate: [x, y, z] }, arrays as written; onProgress gets 0..1. */
export async function readImu(blob, onProgress = () => {}) {
  const out = COLUMNS.map(() => []);
  let picked = null;
  let line = 0;
  const take = (row) => {
    line += 1;
    if (!picked) {
      const names = row.replace(/^\uFEFF/, '').split(',').map((name) => name.toLowerCase().replace(/[^a-z0-9]/g, ''));
      picked = COLUMNS.map(([what, candidates]) => {
        const found = candidates.find((c) => names.includes(c));
        if (!found) throw new ImuFileError('column', { what });
        return names.indexOf(found);
      });
      return;
    }
    if (!row.trim()) return;
    const cells = row.split(',');
    for (let k = 0; k < picked.length; k += 1) {
      const cell = (cells[picked[k]] ?? '').trim();
      const value = cell === '' ? NaN : Number(cell);
      if (!Number.isFinite(value)) throw new ImuFileError('numbers', { line });
      out[k].push(value);
    }
  };
  const reader = blob.stream().getReader();
  const decoder = new TextDecoder();
  let rest = '';
  let read = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    const rows = (rest + decoder.decode(value, { stream: true })).split('\n');
    rest = rows.pop();
    if (!picked && !rows.length && rest.length > 1e5) throw new ImuFileError('column', { what: 'time' }); // no text
    rows.forEach(take);
    read += value.length;
    onProgress(read / blob.size);
  }
  rest += decoder.decode();
  if (rest || !picked) take(rest);
  if (out[0].length < 100) throw new ImuFileError('few');
  const [time, ...others] = out.map((x) => Float64Array.from(x));
  return { time, force: others.slice(0, 3), rate: others.slice(3) };
}

// ---------------------------------------------------------------- numbers
const sum = (x) => x.reduce((a, b) => a + b, 0);
const mean = (x) => sum(x) / x.length;
const norm = (v) => Math.hypot(...v);
const largest = (x) => x.reduce((a, b) => Math.max(a, b), -Infinity);
const means = (columns, [a, b]) => columns.map((x) => mean(x.subarray(a, b)));
const minus = (a, b) => a.map((x, k) => x - b[k]);
const degrees = (cosine) => (Math.acos(Math.min(1, Math.max(-1, cosine))) * 180) / Math.PI;
const worst = (value, care, bad) => (value >= bad ? 'bad' : value >= care ? 'care' : 'good');

/** As np.percentile: between the two nearest values. */
function percentile(x, p) {
  const sorted = Float64Array.from(x).sort();
  const at = ((sorted.length - 1) * p) / 100;
  const low = Math.floor(at);
  return sorted[low] + (at - low) * ((sorted[low + 1] ?? sorted[low]) - sorted[low]);
}
const median = (x) => percentile(x, 50);

/** Halves go to the even number, as in Python. */
function roundEven(x) {
  const r = Math.round(x);
  return Math.abs(x % 1) === 0.5 && r % 2 ? r - 1 : r;
}

/** Largest distance from the median of any axis in windows a to b. */
const spread = (columns, [a, b]) => largest(columns.map((x) => {
  const part = x.subarray(a, b);
  const middle = median(part);
  return largest(part.map((v) => Math.abs(v - middle)));
}));

const item = (name, verdict, why, values = {}) => ({ name, verdict, why, values });

// ---------------------------------------------------------------- the points
function checkTimes(time) {
  const steps = time.subarray(1).map((t, i) => t - time[i]);
  const forward = steps.filter((s) => s > 0);
  const step = forward.length ? median(forward) : 0;
  if (!(step > 0)) return item('times', 'bad', ['still']);
  const gaps = steps.filter((s) => s > 1.5 * step);
  const regular = forward.filter((s) => s <= 1.5 * step);
  const values = {
    rate_hz: Math.round(1e4 / step) / 1e4,
    missing: sum(gaps.map((g) => roundEven(g / step - 1))),
    gaps: gaps.length,
    longest_gap_s: gaps.length ? largest(gaps) : step,
    same: steps.filter((s) => s === 0).length,
    back: steps.filter((s) => s < 0).length,
    jitter: regular.length ? percentile(regular.map((s) => Math.abs(s - step)), 95) / step : 0,
  };
  const lost = values.longest_gap_s >= LONGEST_GAP_S;
  const why = ['rate', values.missing && 'missing', values.same && 'same', values.jitter > JITTER_CARE && 'jitter', values.back && 'back', lost && 'lost'].filter(Boolean);
  return item('times', values.back || lost ? 'bad' : values.missing || values.same || values.jitter > JITTER_CARE ? 'care' : 'good', why, values);
}

/** Windows of WINDOW_S: their start, the means per axis, and the RMS of what is faster than HIGHPASS_HZ. */
function windows(time, columns, step) {
  const n = Math.max(2, roundEven(WINDOW_S / step));
  const smooth = Math.max(1, roundEven(1 / HIGHPASS_HZ / step));
  const half = Math.floor(smooth / 2);
  const count = Math.floor(time.length / n);
  const middle = [];
  const fast = [];
  for (const x of columns) {
    const last = x.length - 1;
    const at = (i) => x[Math.min(last, Math.max(0, i))];
    const [m, f] = [new Float64Array(count), new Float64Array(count)];
    let around = 0;
    for (let i = -half; i < smooth - half; i += 1) around += at(i);
    for (let i = 0; i < count * n; i += 1) {
      const w = Math.floor(i / n);
      m[w] += x[i] / n;
      f[w] += (x[i] - around / smooth) ** 2 / n;
      around += at(i + smooth - half) - at(i - half);
    }
    middle.push(m);
    fast.push(f.map(Math.sqrt));
  }
  return { start: Float64Array.from({ length: count }, (_, w) => time[w * n] - time[0]), middle, fast };
}

/** Windows at rest before, with motors, and after, as [from, to); null without them. */
function findMotors(shake, start, motors) {
  let a;
  let b;
  if (motors) {
    [a, b] = motors.map((s) => { const i = start.findIndex((t) => t >= s); return i < 0 ? start.length : i; });
  } else {
    const floor = median(shake.subarray(0, REST_S / WINDOW_S));
    const limit = Math.max(4 * floor, floor + 0.3);
    const on = [];
    for (let i = 0, from = -1; i <= shake.length; i += 1) {
      const shakes = i < shake.length && shake[i] > limit;
      if (shakes && from < 0) from = i;
      if (!shakes && from >= 0) {
        if (i - from >= 2 / WINDOW_S) on.push([from, i]);
        from = -1;
      }
    }
    if (!on.length) return null;
    [a, b] = [on[0][0], on[on.length - 1][1]];
  }
  const before = Math.max(a - 1, 0);
  return before * WINDOW_S >= REST_S && b - a > 3 ? { before: [0, before], on: [a, b], after: [b + 1, start.length] } : null;
}

function checkUnits(force, rate) {
  const values = { gravity_ms2: norm(force), gyro_dps: norm(rate) };
  values.lean_deg = degrees(force[2] / Math.max(values.gravity_ms2, 1e-9));
  const say = (verdict, why) => item('units and axes', verdict, why, values);
  if (values.gravity_ms2 > 0.9 && values.gravity_ms2 < 1.1) return say('bad', 'inG');
  if (Math.abs(values.gravity_ms2 - G) > 0.5) return say('bad', 'gravity');
  if (values.lean_deg > 150) return say('bad', 'down');
  if (values.lean_deg > 30) return say('bad', 'lean');
  return values.gyro_dps > 5 ? say('care', 'gyro') : say('good', 'fine');
}

function checkVibration(shake, force) {
  let clipped = 0;
  for (const x of force) {
    const edge = x.reduce((a, b) => Math.max(a, Math.abs(b)), 0);
    if (edge > 15) clipped = Math.max(clipped, x.reduce((n, v) => n + (Math.abs(v) >= edge * (1 - 1e-6) ? 1 : 0), 0));
  }
  const values = { level_ms2: percentile(shake, 95), largest_ms2: largest(shake), clipped };
  return clipped >= 5 ? item('vibration', 'bad', 'clipped', values) : item('vibration', worst(values.level_ms2, CARE_MS2, BAD_MS2), 'level', values);
}

function checkShift(rate, force, { before, on, after }, tied) {
  const say = (verdict, why, values) => item('gyro with motors', verdict, why, values);
  if (!tied) return say('unknown', 'flight');
  const zero = means(rate, before);
  const off = minus(means(rate, on), zero);
  const [a, b] = [means(force, before), means(force, on)];
  const seconds = (on[1] - on[0]) * WINDOW_S;
  const values = { shift_dps: norm(off), leaned_deg: degrees(sum(a.map((x, k) => x * b[k])) / norm(a) / norm(b)) };
  if (after[1] - after[0] >= REST_S / WINDOW_S) values.after_dps = norm(minus(means(rate, after), zero));
  if (seconds < 5) return say('unknown', 'brief', values);
  if (values.leaned_deg > 3 && values.leaned_deg > 0.25 * Math.hypot(off[0], off[1]) * seconds) return say('unknown', 'loose', values);
  return say(worst(Math.max(values.shift_dps, values.after_dps || 0), SHIFT_CARE, SHIFT_BAD), 'shift', values);
}

function checkSlow(rate, force, shake, { before, on }, tied) {
  const say = (verdict, why, values) => item('vibration as slow turns', verdict, why, values);
  if (!tied) return say('unknown', 'flight');
  const inner = [on[0] + 1, on[1] - 1];
  const values = { push_ms2: spread(force, inner), turn_dps: spread(rate, inner), level_ms2: largest(shake.subarray(...on)) };
  const judge = (value, limits, x) => RANKS.indexOf(worst(value, ...limits.map((l) => Math.max(l, 1.5 * spread(x, before)))));
  const verdict = RANKS[Math.max(judge(values.push_ms2, SLOW_ACCEL, force), judge(values.turn_dps, SLOW_GYRO, rate))];
  if (verdict !== 'good') return say(verdict, 'false', values);
  return values.level_ms2 < SHAKES_MS2 ? say('unknown', 'calm', values) : say('good', 'none', values);
}

/**
 * Judge a recording of readImu(). tied: the vehicle did not move; motors: [from, to] in seconds or null to find them.
 * Returns { items, seconds, series }; series (null when too short) has per window `start`, `shake` (m/s^2, strongest axis),
 * `turn` (deg/s away from the rest before the motors, largest axis; null without that rest) and `motors` [from, to] or null.
 */
export function checkImu(recording, { tied = false, motors = null } = {}) {
  let { time, force, rate } = recording;
  const items = [checkTimes(time)];
  const seconds = time[time.length - 1] - time[0];
  const step = 1 / items[0].values.rate_hz;
  const end = (why) => ({ items: [...items, item('vibration', 'unknown', why)], seconds, series: null });
  if (!(step <= 0.05)) return end('sparse');
  if (items[0].values.back) {
    const order = Array.from(time.keys()).sort((a, b) => time[a] - time[b] || a - b);
    const sorted = (x) => Float64Array.from(order, (i) => x[i]);
    [time, force, rate] = [sorted(time), force.map(sorted), rate.map(sorted)];
  }
  const { start, middle: push, fast } = windows(time, force, step);
  const { middle: turn } = windows(time, rate, step);
  const first = [0, REST_S / WINDOW_S];
  if (start.length < 2 * first[1]) return end('short');
  const shake = start.map((_, w) => Math.max(fast[0][w], fast[1][w], fast[2][w]));
  const parts = findMotors(shake, start, motors);
  const series = { start, shake, turn: null, motors: null };
  items.push(checkUnits(means(push, first), means(turn, first)));
  if (items[1].values.gravity_ms2 < 2) return { items, seconds, series };
  items.push(checkVibration(parts ? shake.subarray(...parts.on) : shake, force));
  if (!parts) {
    items.push(item('gyro with motors', 'unknown', 'noMotors'), item('vibration as slow turns', 'unknown', 'noMotors'));
    return { items, seconds, series };
  }
  const zero = means(turn, parts.before);
  series.turn = start.map((_, w) => Math.max(...turn.map((x, k) => Math.abs(x[w] - zero[k]))));
  series.motors = [start[parts.on[0]], parts.on[1] < start.length ? start[parts.on[1]] : seconds];
  items.push(checkShift(turn, push, parts, tied), checkSlow(turn, push, shake, parts, tied));
  return { items, seconds, series };
}
