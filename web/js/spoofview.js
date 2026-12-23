// GPS spoofing demo views (docs/spoofing.md): the verdict of the receiver's
// spoofing checks, where the receiver thinks it is, the C/N0 of every
// channel, and one channel's acquisition correlation with the real and the
// spoofed peak.

import { enuFrame, llhToEcef } from './geo.js';

const DEG = Math.PI / 180;

/** Great-circle-free local distance (m) and bearing (deg) from a to b ([lat, lon, h]). */
export function offsetBetween(a, b) {
  const [e, n, u] = enuFrame(a[0], a[1], a[2] ?? 0)(...llhToEcef(b[0], b[1], b[2] ?? 0));
  const bearing = ((Math.atan2(e, n) / DEG) + 360) % 360;
  return { east: e, north: n, up: u, horizontal: Math.hypot(e, n), bearing };
}

/** What the receiver's checks found (`gnss signal-rx --summary-json`). */
export function spoofVerdict(rxSummary) {
  const s = rxSummary.spoofing || {};
  const channels = rxSummary.channels || [];
  return {
    alarm: Boolean(s.alarm),
    duplicate: Boolean(s.duplicate_alarm),
    duplicatePrns: s.duplicate_prns || [],
    power: Boolean(s.power_alarm),
    cn0Mean: s.cn0_mean_dbhz ?? null,
    cn0Std: s.cn0_std_db ?? null,
    channels: channels.length,
  };
}

/** What the receiver saw of a jammer (`interference` of the same summary). */
export function jammingVerdict(rxSummary) {
  const i = rxSummary.interference || {};
  return {
    detected: Boolean(i.detected),
    excessDb: i.excess_power_db ?? 0,
    peakKhz: (i.peak_frequency_hz ?? 0) / 1e3,
    notch: Boolean(i.notch),
    synced: (rxSummary.channels || []).filter((c) => c.frame_synced).length,
  };
}

/**
 * The spectra of `gnss signal-rx --spectrum-json` in dB over the thermal
 * noise: the gain control and the sample scale of the simulator taken out.
 */
export function spectrumOverNoise(spectrum, simSummary) {
  const scale = simSummary.scale || 1;
  const offset = (simSummary.agc_gain_drop_db || 0) - 10 * Math.log10(2 * scale * scale);
  const shift = (values) => (values || []).map((v) => v + offset);
  return {
    khz: (spectrum.input_db || []).map((_, k) => (spectrum.first_hz + k * spectrum.step_hz) / 1e3),
    input: shift(spectrum.input_db),
    notched: spectrum.notched_db ? shift(spectrum.notched_db) : null,
  };
}

/** The channel to plot: the first with a second peak, else the strongest. */
export function featuredChannel(rxSummary) {
  const channels = rxSummary.channels || [];
  const second = channels.filter((c) => c.second_peak).sort((a, b) => b.second_peak_to_noise - a.second_peak_to_noise);
  if (second.length) return second[0].prn;
  const strongest = [...channels].sort((a, b) => b.peak_to_noise - a.peak_to_noise)[0];
  return strongest ? strongest.prn : null;
}

function prepare(canvas, size = {}) {
  const dpr = size.scale || window.devicePixelRatio || 1;
  const width = size.width || canvas.clientWidth || 480;
  const height = size.height || canvas.clientHeight || 240;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width, height };
}

/**
 * Acquisition correlation over the code phase (chips), over the noise
 * floor: the main (tracked) peak and the second one, if any, marked.
 */
export function drawCorrelation(canvas, profile, channel, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const c = opts.colors || {};
  ctx.fillStyle = c.bg || '#0b1020';
  ctx.fillRect(0, 0, width, height);
  if (!profile || !profile.profile || profile.profile.length === 0) return;
  const p = profile.profile;
  const spc = opts.samplesPerChip || 2.002;
  const pad = { l: 40, r: 10, t: 12, b: 26 };
  const max = Math.max(...p) * 1.08;
  const px = (k) => pad.l + (k / p.length) * (width - pad.l - pad.r);
  const py = (v) => height - pad.b - (v / max) * (height - pad.t - pad.b);
  ctx.strokeStyle = c.grid || 'rgba(255,255,255,0.12)';
  ctx.fillStyle = c.muted || '#94a3b8';
  ctx.font = '10px system-ui, sans-serif';
  for (const chip of [0, 256, 512, 768, 1023]) {
    const x = px(chip * spc);
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, height - pad.b); ctx.stroke();
    ctx.fillText(String(chip), x - 8, height - 10);
  }
  ctx.fillText(opts.xLabel || 'code phase (chips)', width / 2 - 40, height - 1);
  ctx.save();
  ctx.translate(11, height / 2 + 30);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText(opts.yLabel || 'power / noise', 0, 0);
  ctx.restore();
  // Noise floor.
  ctx.strokeStyle = c.muted || '#94a3b8';
  ctx.setLineDash([3, 3]);
  ctx.beginPath(); ctx.moveTo(pad.l, py(1)); ctx.lineTo(width - pad.r, py(1)); ctx.stroke();
  ctx.setLineDash([]);

  ctx.strokeStyle = c.line || '#e2e8f0';
  ctx.lineWidth = 1;
  ctx.beginPath();
  p.forEach((v, k) => (k ? ctx.lineTo(px(k), py(v)) : ctx.moveTo(px(k), py(v))));
  ctx.stroke();

  const mark = (k, color, label) => {
    const v = p[Math.round(k) % p.length];
    const x = px(k);
    const y = py(v);
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI); ctx.fill();
    ctx.font = 'bold 12px system-ui, sans-serif';
    const tw = ctx.measureText(label).width;
    ctx.fillText(label, Math.min(width - pad.r - tw, Math.max(pad.l, x - tw / 2)), Math.max(pad.t + 10, y - 9));
  };
  if (channel) {
    if (channel.second_peak) mark(channel.second_code_phase_samples, c.second || '#22c55e', opts.secondLabel || 'second peak');
    mark(channel.acq_code_phase_samples, c.main || '#f43f5e', opts.mainLabel || 'tracked');
  }
}

/**
 * Spectrum of the received samples over the thermal noise (dB), before and
 * after the notch, with the level of one satellite's signal below it.
 * `opts.size` ({ width, height, scale }) draws on a canvas off the page.
 */
export function drawSpectrum(canvas, spectrum, opts = {}) {
  const { ctx, width, height } = prepare(canvas, opts.size);
  const c = opts.colors || {};
  const labels = opts.labels || {};
  ctx.fillStyle = c.bg || '#0b1020';
  ctx.fillRect(0, 0, width, height);
  if (!spectrum || !spectrum.input.length) return;
  const { khz, input, notched } = spectrum;
  const pad = { l: 34, r: 10, t: 14, b: 28 };
  const lo = -25;
  const hi = Math.max(20, Math.ceil((Math.max(...input) + 4) / 10) * 10);
  const px = (f) => pad.l + ((f - khz[0]) / (khz[khz.length - 1] - khz[0])) * (width - pad.l - pad.r);
  const py = (v) => height - pad.b - ((Math.max(lo, Math.min(hi, v)) - lo) / (hi - lo)) * (height - pad.t - pad.b);
  ctx.font = '10px system-ui, sans-serif';
  ctx.strokeStyle = c.grid || 'rgba(255,255,255,0.12)';
  ctx.fillStyle = c.muted || '#94a3b8';
  for (let v = -20; v <= hi; v += 20) {
    ctx.beginPath(); ctx.moveTo(pad.l, py(v)); ctx.lineTo(width - pad.r, py(v)); ctx.stroke();
    ctx.fillText(String(v), 6, py(v) + 3);
  }
  for (const f of [-1000, -500, 0, 500, 1000]) ctx.fillText(String(f), px(f) - 10, height - 14);
  const xl = labels.x || 'kHz from L1';
  ctx.fillText(xl, (width - ctx.measureText(xl).width) / 2, height - 2);
  const line = (values, color, fill) => {
    ctx.beginPath();
    values.forEach((v, k) => (k ? ctx.lineTo(px(khz[k]), py(v)) : ctx.moveTo(px(khz[k]), py(v))));
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.lineWidth = 1;
    if (fill) {
      ctx.lineTo(px(khz[khz.length - 1]), py(lo)); ctx.lineTo(px(khz[0]), py(lo)); ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
    }
  };
  line(input, c.input || '#f43f5e', 'rgba(244, 63, 94, 0.18)');
  if (notched) line(notched, c.notched || '#22c55e');
  const level = (v, color, label) => {
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = color;
    ctx.beginPath(); ctx.moveTo(pad.l, py(v)); ctx.lineTo(width - pad.r, py(v)); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = color;
    ctx.fillText(label, pad.l + 4, py(v) + 12);
  };
  level(0, c.noise || '#cbd5e1', labels.noise || 'thermal noise');
  // The C/A code spreads the carrier power over about 1 MHz.
  if (Number.isFinite(opts.cn0)) level(opts.cn0 - 60.1, c.signal || '#facc15', labels.signal || 'one satellite');
}

/** Tracked C/N0 per PRN, with the C/N0 the real signal arrives with as a tick. */
export function drawCn0Bars(canvas, rxSummary, simSummary, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const c = opts.colors || {};
  ctx.fillStyle = c.bg || '#0b1020';
  ctx.fillRect(0, 0, width, height);
  const channels = [...(rxSummary.channels || [])].sort((a, b) => a.prn - b.prn);
  if (!channels.length) return;
  const real = new Map((simSummary.satellites || []).map((s) => [s.prn, s]));
  const pad = { l: 34, r: 8, t: 10, b: 30 };
  const lo = 30;
  const hi = 55;
  const bw = (width - pad.l - pad.r) / channels.length;
  const py = (v) => height - pad.b - ((Math.min(hi, Math.max(lo, v)) - lo) / (hi - lo)) * (height - pad.t - pad.b);
  ctx.fillStyle = c.muted || '#94a3b8';
  ctx.strokeStyle = c.grid || 'rgba(255,255,255,0.12)';
  ctx.font = '10px system-ui, sans-serif';
  for (let v = lo; v <= hi; v += 5) {
    ctx.beginPath(); ctx.moveTo(pad.l, py(v)); ctx.lineTo(width - pad.r, py(v)); ctx.stroke();
    ctx.fillText(String(v), 6, py(v) + 3);
  }
  channels.forEach((ch, i) => {
    const x = pad.l + i * bw;
    ctx.fillStyle = ch.second_peak ? (c.flag || '#f43f5e') : (c.bar || '#38bdf8');
    ctx.fillRect(x + bw * 0.18, py(ch.cn0_dbhz), bw * 0.64, py(lo) - py(ch.cn0_dbhz));
    const r = real.get(ch.prn);
    if (r && r.cn0_dbhz) {
      ctx.strokeStyle = c.real || '#facc15';
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(x + bw * 0.08, py(r.cn0_dbhz)); ctx.lineTo(x + bw * 0.92, py(r.cn0_dbhz)); ctx.stroke();
      ctx.lineWidth = 1;
    }
    ctx.fillStyle = c.ink || '#e5e7eb';
    ctx.fillText(`G${String(ch.prn).padStart(2, '0')}`, x + bw / 2 - 10, height - 12);
  });
}

/**
 * Where the receiver is and where it thinks it is, in kilometres east /
 * north of the truth. state: { fixes: [[e, n]], fake: [e, n] | null, colors, labels }.
 * Returns { tiles }: what the map background painter returned (null without one).
 */
export function drawSpoofMap(canvas, state) {
  const { ctx, width, height } = prepare(canvas);
  const c = state.colors || {};
  ctx.fillStyle = c.bg || '#0b1020';
  ctx.fillRect(0, 0, width, height);
  const pts = [[0, 0], ...(state.fixes || [])];
  if (state.fake) pts.push(state.fake);
  const reach = Math.max(200, ...pts.map(([e, n]) => Math.hypot(e, n))) * 1.25;
  const scale = Math.min(width, height) / 2 / reach;
  const cx = width / 2;
  const cy = height / 2;
  const px = (e, n) => [cx + e * scale, cy - n * scale];
  const tiles = state.tiles ? state.tiles(ctx, { x0: -width / 2 / scale, x1: width / 2 / scale, y0: -height / 2 / scale, y1: height / 2 / scale }, { width, height }, { px: (e) => cx + e * scale, py: (n) => cy - n * scale }) : null;

  // Range rings.
  const step = [100, 200, 500, 1e3, 2e3, 5e3, 1e4, 2e4, 5e4, 1e5, 2e5].find((v) => v >= reach / 2.5) || reach / 2;
  ctx.strokeStyle = c.grid || 'rgba(255,255,255,0.15)';
  ctx.fillStyle = c.muted || '#94a3b8';
  ctx.font = '10px system-ui, sans-serif';
  for (let r = step; r < reach * 1.5; r += step) {
    ctx.beginPath(); ctx.arc(cx, cy, r * scale, 0, 2 * Math.PI); ctx.stroke();
    ctx.fillText(r >= 1000 ? `${r / 1000} km` : `${r} m`, cx + r * scale * 0.71 + 3, cy - r * scale * 0.71);
  }
  if (state.fake && Math.hypot(...state.fake) > 1) {
    const [x, y] = px(...state.fake);
    ctx.strokeStyle = c.fake || '#f43f5e';
    ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(x, y); ctx.stroke();
    ctx.setLineDash([]);
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(x - 7, y - 7); ctx.lineTo(x + 7, y + 7); ctx.moveTo(x + 7, y - 7); ctx.lineTo(x - 7, y + 7); ctx.stroke();
    ctx.lineWidth = 1;
    ctx.fillStyle = c.fake || '#f43f5e';
    ctx.font = 'bold 12px system-ui, sans-serif';
    if (state.labels && state.labels.fake) ctx.fillText(state.labels.fake, x + 10, y - 8);
  }
  ctx.fillStyle = c.fix || '#facc15';
  for (const [e, n] of state.fixes || []) {
    const [x, y] = px(e, n);
    ctx.beginPath(); ctx.arc(x, y, 4, 0, 2 * Math.PI); ctx.fill();
  }
  ctx.strokeStyle = c.truth || '#22c55e';
  ctx.lineWidth = 3;
  ctx.beginPath(); ctx.arc(cx, cy, 8, 0, 2 * Math.PI); ctx.stroke();
  ctx.lineWidth = 1;
  ctx.fillStyle = c.truth || '#22c55e';
  ctx.font = 'bold 12px system-ui, sans-serif';
  if (state.labels && state.labels.truth) ctx.fillText(state.labels.truth, cx + 12, cy + 16);
  ctx.fillStyle = c.ink || '#e5e7eb';
  ctx.fillText('N ↑', width - 34, 18);
  return { tiles };
}
