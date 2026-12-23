// Signs of jamming and false signals in a receiver log: the browser twin of
// scripts/report/interference_check.py (same thresholds, same episodes;
// web_app.test.mjs compares the two on tests/fixtures/interference). The motion
// check is left out, it needs a wheel speed.

const C = 299792458;
const MS = C * 1e-3;
const WAVELENGTH = { G: C / 1575.42e6, J: C / 1575.42e6, E: C / 1575.42e6, C: C / 1561.098e6 };
const BAND1 = { G: '1', J: '1', E: '1', C: '2', R: '1' };

const MIN_SATS = 5;
const RANGE_M = 10;
const RANGE_SHARE = 0.3;
const COPY_M = 3000;
const CLOCK_MS = 10;
const DROP_DB = 6;
const DROP_SPREAD_DB = 4;
const REFERENCE_S = 900;
const REFERENCE_PCT = 80;
const WINDOW_S = 10;
const MIN_RANGE_S = 3;
const NOISE_WINDOW_S = 30;
const MIN_NOISE_S = 20;
const MERGE_S = 30;
const COPY_SATS = 3;
const COPY_S = 5;
const PHONE_GAP_S = 10;
const PHONE_JUMP_M = 200;
const PHONE_WINDOW_S = 15;
const PHONE_SATS = 5;
const PHONE_RISE_DB = 8;
const PHONE_BEFORE_S = 30;
const PHONE_AFTER_S = 60;
const PHONE_LEVEL_S = 5;

// ---------------------------------------------------------------- readers
/**
 * Line-by-line reader of a RINEX 3/4 observation file or a GnssLogger text
 * log. Feed line(text), then read `epochs` (Map tow -> Map satellite ->
 * [code, Doppler, C/N0, second band's C/N0]), `phone` and `track`
 * ([{ tow, lat, lon }] of a phone's own GPS fixes).
 */
export class LogReader {
  constructor() {
    this.epochs = new Map();
    this.phone = false;
    this.track = [];
    this.kind = null; // 'rinex' | 'android'
    this.rinexVersion = null;
    this.types = {};
    this.columns = null;
    this.now = null;
    this.names = null;
    this.bias = null;
    this.count = null;
    this.utcOffset = null;
  }

  line(text) {
    if (this.kind === 'rinex') this.rinexLine(text);
    else if (this.kind === 'android') this.androidLine(text);
    else if (text.includes('OBSERVATION DATA') || text.includes('OBS TYPES')) {
      this.kind = 'rinex';
      this.rinexLine(text);
    } else if (text.startsWith('#')) {
      this.androidLine(text);
      if (this.names) { this.kind = 'android'; this.phone = true; }
    }
  }

  rinexLine(text) {
    if (!this.columns) {
      if (text.includes('RINEX VERSION / TYPE')) this.rinexVersion = parseFloat(text);
      if (text.includes('GnssLogger')) this.phone = true;
      if (text.includes('SYS / # / OBS TYPES')) {
        if (text[0] !== ' ') this.system = text[0];
        (this.types[this.system] = this.types[this.system] || []).push(...text.slice(7, 60).split(/\s+/).filter(Boolean));
      } else if (text.includes('END OF HEADER')) {
        this.columns = {};
        for (const [s, t] of Object.entries(this.types)) if (BAND1[s]) this.columns[s] = pickColumns(s, t);
      }
      return;
    }
    if (text[0] === '>') {
      const f = text.slice(1).split(/\s+/).filter(Boolean).map(Number);
      this.now = null;
      if (f.length > 6 && f[6] <= 1) {
        const day = new Date(Date.UTC(f[0], f[1] - 1, f[2])).getUTCDay();
        this.now = this.epoch(Math.round((day * 86400 + f[3] * 3600 + f[4] * 60 + f[5]) * 1000) / 1000);
      }
    } else if (this.now && this.columns[text[0]]) {
      this.now.set(text.slice(0, 3).replaceAll(' ', '0'), this.columns[text[0]].map((i) => (i < 0 ? NaN : number(text.slice(3 + 16 * i, 17 + 16 * i)))));
    }
  }

  androidLine(text) {
    if (text[0] === '#') {
      const plain = text.replaceAll(' ', '').trim();
      if (!this.names && plain.includes('Raw,utcTimeMillis')) this.names = Object.fromEntries(plain.slice(plain.indexOf('Raw')).split(',').map((n, i) => [n, i]));
      return;
    }
    if (text.startsWith('Raw,') && this.names) this.rawRow(text.trimEnd().split(','));
    else if (text.startsWith('Fix,GPS,')) {
      const f = text.split(',');
      if (this.utcOffset !== null && f[2] && f[3] && f[8]) {
        this.track.push({ tow: Number(f[8]) / 1000 - this.utcOffset, lat: Number(f[2]), lon: Number(f[3]) });
      }
    }
  }

  /** One Raw row; nanosecond counts do not fit a double, so they stay BigInt. */
  rawRow(f) {
    const v = (name) => f[this.names[name]] ?? '';
    const system = { 1: 'G', 3: 'R', 4: 'J', 5: 'C', 6: 'E' }[v('ConstellationType')];
    if (!system || !v('FullBiasNanos') || !v('TimeNanos')) return;
    const band = { C: 1561.098e6, R: 1602e6 }[system] || 1575.42e6;
    if (Math.abs((Number(v('CarrierFrequencyHz')) || band) - band) > 5e6) return;
    let ns;
    let sent;
    try {
      if (this.bias === null || v('HardwareClockDiscontinuityCount') !== this.count) {
        this.bias = BigInt(v('FullBiasNanos'));
        this.count = v('HardwareClockDiscontinuityCount');
      }
      ns = BigInt(v('TimeNanos')) - this.bias;
      sent = BigInt(v('ReceivedSvTimeNanos'));
    } catch {
      return; // a cut-off or damaged row
    }
    const state = Number(v('State'));
    const rate = number(v('PseudorangeRateMetersPerSecond'));
    const cn0 = number(v('Cn0DbHz'));
    if (!Number.isFinite(rate) || !Number.isFinite(cn0) || !v('Svid')) return;
    let code = NaN;
    // Code lock and a known time of week.
    if (system !== 'R' && (state & 1) && (state & (8 | 16384))) {
      const week = 604800n * 1000000000n;
      const half = week / 2n;
      code = (Number(((ns - sent + half) % week + week) % week - half) + (Number(v('TimeOffsetNanos')) || 0)) * 1e-9 * C;
    }
    const tow = Number((ns / 1000000n) % 604800000n) / 1000;
    if (this.utcOffset === null) this.utcOffset = Number(v('utcTimeMillis')) / 1000 - tow;
    this.epoch(tow).set(system + v('Svid').padStart(2, '0'), [code, system === 'R' ? NaN : -rate / WAVELENGTH[system], cn0, NaN]);
  }

  epoch(tow) {
    if (!this.epochs.has(tow)) this.epochs.set(tow, new Map());
    return this.epochs.get(tow);
  }
}

function pickColumns(system, types) {
  const band = system === 'C' && !types.some((t) => t.startsWith('C2')) ? '1' : BAND1[system];
  const code = types.find((t) => t.startsWith(`C${band}`) && types.includes(`D${t.slice(1)}`) && types.includes(`S${t.slice(1)}`));
  return [...['C', 'D', 'S'].map((k) => (code ? types.indexOf(k + code.slice(1)) : -1)),
    types.findIndex((t) => /^S[257]/.test(t) && t[1] !== band)];
}

function number(text) {
  const s = text.trim();
  return s ? Number(s) : NaN;
}

// ---------------------------------------------------------------- numbers
const ascending = (a, b) => a - b;

function percentile(sorted, q) {
  const k = ((sorted.length - 1) * q) / 100;
  const i = Math.floor(k);
  return sorted[i] + (sorted[Math.min(i + 1, sorted.length - 1)] - sorted[i]) * (k - i);
}

const median = (values) => percentile([...values].sort(ascending), 50);
/** One decimal, exact halves to even, as Python's round(). */
function round1(v) {
  const quarters = v * 4;
  if (Number.isInteger(quarters) && quarters % 2 !== 0) return (2 * Math.round((v * 10) / 2)) / 10;
  return Number(v.toFixed(1));
}
const offCode = (step) => Math.abs(step - MS * Math.round(step / MS));

function rangeStep(sat, before, after, dt) {
  return after[0] - before[0] + WAVELENGTH[sat[0]] * 0.5 * (after[1] + before[1]) * dt;
}

// ---------------------------------------------------------------- signs per second
function commonDrop(series, seconds) {
  const perSat = new Map();
  for (const s of seconds) {
    for (const [sat, values] of series.get(s) || []) {
      if (!perSat.has(sat)) perSat.set(sat, []);
      perSat.get(sat).push([s, median(values)]);
    }
  }
  const drops = new Map();
  for (const rows of perSat.values()) {
    for (let start = 0; start < rows.length;) {
      const minute = Math.floor(rows[start][0] / 60);
      let end = start;
      while (end < rows.length && Math.floor(rows[end][0] / 60) === minute) end += 1;
      let lo = start;
      let hi = end;
      while (lo > 0 && rows[lo - 1][0] >= minute * 60 - REFERENCE_S) lo -= 1;
      while (hi < rows.length && rows[hi][0] < minute * 60 + 60 + REFERENCE_S) hi += 1;
      if (hi - lo > 30) {
        const usual = percentile(rows.slice(lo, hi).map((r) => r[1]).sort(ascending), REFERENCE_PCT);
        for (const [s, v] of rows.slice(start, end)) {
          if (!drops.has(s)) drops.set(s, []);
          drops.get(s).push(usual - v);
        }
      }
      start = end;
    }
  }
  const out = new Map();
  for (const [s, d] of drops) {
    if (d.length >= MIN_SATS) {
      d.sort(ascending);
      out.set(s, [percentile(d, 20), percentile(d, 75) - percentile(d, 25)]);
    }
  }
  return out;
}

function secondsTable(epochs, times) {
  const t0 = times[0];
  const rows = new Map();
  const cn = [new Map(), new Map()];
  let previous = null;
  for (const t of times) {
    const epoch = epochs.get(t);
    const s = Math.trunc(t - t0 + 1e-6);
    if (!rows.has(s)) rows.set(s, { offShare: 0, copies: new Set(), clockMs: 0, dropDb: null, cn0: [], compared: false });
    const row = rows.get(s);
    for (const [sat, v] of epoch) {
      for (let band = 0; band < 2; band += 1) {
        if (v[2 + band] > 5 && v[2 + band] < 65) {
          if (!cn[band].has(s)) cn[band].set(s, new Map());
          const at = cn[band].get(s);
          if (!at.has(sat)) at.set(sat, []);
          at.get(sat).push(v[2 + band]);
          if (band === 0) row.cn0.push(v[2]);
        }
      }
    }
    if (previous !== null && t - previous <= 1.5) {
      const before = epochs.get(previous);
      const steps = [];
      for (const [sat, v] of epoch) {
        if (!before.has(sat) || !WAVELENGTH[sat[0]]) continue;
        const x = rangeStep(sat, before.get(sat), v, t - previous);
        if (Number.isFinite(x)) steps.push([sat, x]);
      }
      if (steps.length >= MIN_SATS) {
        row.compared = true;
        const common = steps.map((x) => x[1]).sort(ascending)[Math.floor(steps.length / 2)];
        row.offShare = Math.max(row.offShare, steps.filter(([, x]) => Math.abs(x - common) > RANGE_M).length / steps.length);
        for (const [sat, x] of steps) if (offCode(x - common) > COPY_M) row.copies.add(sat);
        row.clockMs = Math.max(row.clockMs, Math.abs(Math.round(common / MS)));
      }
    }
    previous = t;
  }
  const seconds = [...rows.keys()].sort(ascending);
  for (const series of cn) {
    for (const [s, [drop, spread]] of commonDrop(series, seconds)) {
      if (spread <= DROP_SPREAD_DB && drop > (rows.get(s).dropDb || 0)) rows.get(s).dropDb = drop;
    }
  }
  return rows;
}

/** Where a phone changed to stronger signals: [{ start, end, sats: Set, rise }]. */
function takeovers(epochs, times, rows) {
  const t0 = times[0];
  const last = new Map();
  const jumps = [];
  for (const t of times) {
    const s = Math.trunc(t - t0 + 1e-6);
    const steps = [];
    for (const [sat, v] of epochs.get(t)) {
      if (!WAVELENGTH[sat[0]] || !Number.isFinite(v[0]) || !Number.isFinite(v[1])) continue;
      const l = last.get(sat);
      if (l && t - l.t <= PHONE_GAP_S) steps.push([sat, rangeStep(sat, l.v, v, t - l.t)]);
      last.set(sat, { t, v });
    }
    if (steps.length >= MIN_SATS - 1) {
      const common = steps.map((x) => x[1]).sort(ascending)[Math.floor(steps.length / 2)];
      for (const [sat, x] of steps) if (Math.abs(x - common) > PHONE_JUMP_M) jumps.push([s, sat]);
    }
  }
  const groups = [];
  for (const [s] of jumps) {
    const inside = jumps.filter((j) => j[0] >= s && j[0] < s + PHONE_WINDOW_S);
    const sats = new Set(inside.map((j) => j[1]));
    if (sats.size < PHONE_SATS) continue;
    const end = inside[inside.length - 1][0];
    const g = groups[groups.length - 1];
    if (g && s <= g.end) {
      g.end = Math.max(g.end, end);
      for (const sat of sats) g.sats.add(sat);
    } else groups.push({ start: s, end, sats });
  }
  const level = [...rows].filter(([, r]) => r.cn0.length).map(([s, r]) => [s, median(r.cn0)]).sort((a, b) => a[0] - b[0]);
  const out = [];
  for (const g of groups) {
    const before = level.filter(([s]) => s >= g.start - PHONE_BEFORE_S && s < g.start).map((x) => x[1]);
    const after = level.filter(([s]) => s > g.end && s <= g.end + PHONE_AFTER_S).map((x) => x[1]);
    if (Math.min(before.length, after.length) < PHONE_LEVEL_S) continue;
    const rise = median(after) - median(before);
    if (rise < PHONE_RISE_DB) continue;
    let weak = 0;
    let end = g.end;
    let seen = end;
    for (const [s, v] of level.filter((x) => x[0] > g.end)) {
      weak = v >= median(before) + rise / 2 ? 0 : weak + 1;
      if (weak > PHONE_WINDOW_S || s - seen > PHONE_AFTER_S) break;
      seen = s;
      if (!weak) end = s;
    }
    out.push({ ...g, end, rise });
  }
  return out;
}

/** The marked seconds that lie in a window with at least `needed` marked ones. */
function dense(marked, needed, window = WINDOW_S) {
  const out = new Set();
  for (const s of marked) {
    for (let a = s - window + 1; a <= s; a += 1) {
      let n = 0;
      for (let k = a; k < a + window; k += 1) n += marked.has(k);
      if (n >= needed) { out.add(s); break; }
    }
  }
  return out;
}

// ---------------------------------------------------------------- episodes
/**
 * Check a log. Returns { start_tow, duration_s, phone, episodes } as the
 * Python tool writes them, plus `seconds`: [{ s, cn0 }] for the chart (median
 * over the satellites) and `tested`: the seconds with enough satellites to
 * compare ranges with Doppler, and with a C/N0.
 */
export function checkInterference(epochs, phone = false) {
  const times = [...epochs.keys()].sort(ascending);
  if (!times.length) throw new Error('no observation epochs');
  const rows = secondsTable(epochs, times);
  const seconds = [...rows.keys()].sort(ascending);
  const taken = phone ? takeovers(epochs, times, rows) : [];
  if (phone) for (const r of rows.values()) Object.assign(r, { offShare: 0, copies: new Set(), clockMs: 0 });
  const marked = (test) => new Set(seconds.filter((s) => test(rows.get(s))));
  const ranges = marked((r) => r.offShare > RANGE_SHARE);
  const noise = taken.length ? new Set() : marked((r) => (r.dropDb || 0) >= DROP_DB);
  const clock = marked((r) => r.clockMs >= CLOCK_MS);
  const keptRanges = dense(ranges, MIN_RANGE_S);
  const suspicious = new Set([...keptRanges, ...dense(noise, MIN_NOISE_S, NOISE_WINDOW_S), ...clock]);
  for (const { start, end } of taken) for (let s = start; s <= end; s += 1) suspicious.add(s);
  const spans = [];
  for (const s of [...suspicious].sort(ascending)) {
    if (spans.length && s - spans[spans.length - 1][1] <= MERGE_S) spans[spans.length - 1][1] = s;
    else spans.push([s, s]);
  }
  const episodes = spans.map(([a, b]) => {
    const inside = seconds.filter((s) => s >= a && s <= b);
    const copies = new Set(inside.flatMap((s) => [...rows.get(s).copies]));
    const copyS = inside.filter((s) => rows.get(s).copies.size).length;
    const over = taken.filter((x) => x.start >= a && x.start <= b);
    const most = (values) => values.reduce((x, y) => Math.max(x, y), 0);
    const signs = {
      ranges_s: inside.filter((s) => ranges.has(s)).length,
      noise_s: inside.filter((s) => noise.has(s)).length,
      copies_s: copyS,
      copies_satellites: [...copies].sort(),
      clock_step_ms: most(inside.filter((s) => clock.has(s)).map((s) => rows.get(s).clockMs)),
      takeover_satellites: [...new Set(over.flatMap((x) => [...x.sats]))].sort(),
      takeover_rise_db: round1(most(over.map((x) => x.rise))),
      largest_common_drop_db: round1(most(inside.map((s) => rows.get(s).dropDb || 0))),
    };
    const fake = (copies.size >= COPY_SATS && copyS >= COPY_S) || signs.clock_step_ms || signs.takeover_satellites.length;
    const suspicion = fake ? 'false_signals' : inside.some((s) => keptRanges.has(s)) ? 'interference' : 'weak_signals';
    return { suspicion, start_s: a, end_s: b + 1, duration_s: b + 1 - a, start_tow: round1(times[0] + a), signs };
  });
  return {
    start_tow: times[0],
    duration_s: seconds[seconds.length - 1] + 1,
    phone,
    episodes,
    seconds: seconds.map((s) => ({ s, cn0: rows.get(s).cn0.length ? median(rows.get(s).cn0) : null })),
    tested: {
      ranges: seconds.filter((s) => rows.get(s).compared).length,
      cn0: seconds.filter((s) => rows.get(s).cn0.length).length,
    },
  };
}

/** Read a Blob line by line without holding it as one string. */
export async function readLog(blob, onProgress) {
  const reader = new LogReader();
  const stream = blob.stream().getReader();
  const decoder = new TextDecoder();
  let rest = '';
  let done = 0;
  for (;;) {
    const { value, done: end } = await stream.read();
    const lines = (rest + (value ? decoder.decode(value, { stream: true }) : '')).split('\n');
    rest = lines.pop();
    for (const l of lines) reader.line(l);
    if (end) break;
    done += value.length;
    if (onProgress) onProgress(done / blob.size);
  }
  if (rest) reader.line(rest);
  return reader;
}
