// Data of live.html: the rows of `gnss multi-antenna-live` as they arrive, in the shape of flight_data.js. No drawing here.
import { lastAtOrBefore } from './attitude_data.js';

const FIELDS = { roll: 'roll_deg', pitch: 'pitch_deg', heading: 'heading_deg', rollSigma: 'roll_sigma_deg', pitchSigma: 'pitch_sigma_deg', headingSigma: 'heading_sigma_deg', fixed: 'fixed', satellites: 'satellites', antennas: 'antennas', latency: 'latency_ms', age: 'epoch_age_s' };
/** The longest the picture stays behind the data (s) to bridge rows that come unevenly. */
export const MOST_DELAY_S = 0.4;

export class LiveFlight {
  /** `keep`: seconds of rows to hold; `speed`: times real time. */
  constructor({ keep = 40, speed = 1 } = {}) { this.keep = keep; this.speed = speed; this.begin([]); }

  /** A new run with these columns. */
  begin(columns) {
    this.at = Object.fromEntries(Object.entries({ t: 'tow', ...FIELDS }).map(([key, name]) => [key, columns.indexOf(name)]));
    for (const key of ['t', ...Object.keys(FIELDS)]) this[key] = [];
    this.first = null; this.step = 0.1; this.offset = null; this.delay = 0.1; this.late = [];
  }

  get n() { return this.t.length; }

  /** `now`: seconds on the clock of the page. Rows not later than the last are left out. */
  add(row, now) {
    const t = row[this.at.t]; if (!Number.isFinite(t) || (this.n && t <= this.t[this.n - 1])) return false;
    if (this.first === null) this.first = t;
    this.t.push(t);
    for (const key of Object.keys(FIELDS)) this[key].push(this.at[key] < 0 ? NaN : row[this.at[key]]);
    const h = this.heading, n = this.n; if (n > 1) h[n - 1] -= 360 * Math.round((h[n - 1] - h[n - 2]) / 360);
    const steps = this.t.slice(-12).map((x, i, a) => x - a[i - 1]).slice(1).sort((a, b) => a - b); if (steps.length) this.step = steps[steps.length >> 1];
    if (this.t[0] < t - 1.5 * this.keep) { const from = this.t.findIndex((x) => x >= t - this.keep); for (const key of ['t', ...Object.keys(FIELDS)]) this[key].splice(0, from); }
    // The row that came soonest after its time sets the clock; the others say how far to stay behind.
    const ahead = t - now * this.speed; this.offset = this.offset === null ? ahead : Math.max(this.offset, ahead);
    this.late.push(this.offset - ahead); if (this.late.length > 60) this.late.shift();
    return true;
  }

  /** The time of the data to show, or null before the first row. It goes on when no rows come. */
  time(now, dt = 0) {
    if (this.offset === null) return null;
    const wish = Math.min(MOST_DELAY_S * Math.max(1, this.speed), this.step + Math.max(0, ...this.late) + 0.01);
    this.delay += Math.max(-0.1, Math.min(0.5, wish - this.delay)) * Math.min(1, 4 * dt);
    return now * this.speed + this.offset - this.delay;
  }

  /** The columns of the last row at or before `time`, or null. */
  rowAt(time) {
    if (!this.n || time < this.t[0]) return null; const i = lastAtOrBefore(this.t, time);
    return { t: this.t[i], satellites: this.satellites[i], antennas: this.antennas[i], latency: this.latency[i], age: this.age[i] };
  }
}

/** Value below which `share` of the numbers are. */
export function quantile(values, share) { const s = [...values].sort((a, b) => a - b); return s.length ? s[Math.min(s.length - 1, Math.floor(share * s.length))] : NaN; }
