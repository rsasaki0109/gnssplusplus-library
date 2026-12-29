// Numbers and drawings of simulator.html: the true track against the fixes.

import { Q } from './formats.js';
import { ecefToLlh, gpsSeconds } from './geo.js';
import { toLocal } from './skymap.js';

/** `gnss signal-sim --truth-csv` -> [{ s (from the start), e, n }] in the grid's frame. */
export function parseTruthCsv(csv, grid) {
  const rows = csv.trim().split('\n').slice(1).map((line) => line.split(',').map(Number));
  if (!rows.length || rows.some((r) => r.length < 5 || !r.every(Number.isFinite))) throw new Error('not a truth CSV');
  const t0 = gpsSeconds(rows[0][1], rows[0][0]);
  return rows.map(([tow, week, lat, lon]) => {
    const [e, n] = toLocal(grid, lat, lon);
    return { s: gpsSeconds(week, tow) - t0, e, n };
  });
}

/**
 * Fixes of a parseSolution() result (null: none) against the truth (every
 * 0.1 s). start: { week, tow } of the first sample.
 * Returns { fixes: [{ s, e, n, error }], stats: { n, mean, max } | null }.
 */
export function compareTracks(truth, solution, start, grid) {
  const fixes = [];
  const t0 = gpsSeconds(start.week, start.tow);
  for (let i = 0; solution && i < solution.n; i += 1) {
    const s = solution.t[i] - t0;
    const [lat, lon] = ecefToLlh(solution.x[i], solution.y[i], solution.z[i]);
    const [e, n] = toLocal(grid, lat, lon);
    const p = truth[Math.max(0, Math.min(truth.length - 1, Math.round(s * 10)))];
    fixes.push({ s, e, n, error: Math.hypot(e - p.e, n - p.n), q: solution.q?.[i] });
  }
  if (!fixes.length) return { fixes, stats: null };
  const errors = fixes.map((f) => f.error);
  return { fixes, stats: { n: fixes.length, mean: errors.reduce((a, b) => a + b, 0) / fixes.length, max: Math.max(...errors) } };
}

/** An ambiguity-fixed position further off than this is a wrong fix. A right one is within centimetres. */
export const WRONG_FIX_M = 0.3;

/**
 * How often RTK fixes along the drive. runs: the positions (compareTracks) of
 * runs over the same drive; run i started `late` * i epochs late.
 * Returns { cells: [{ s, share, wrong, e, n }] per epoch, rate, wrongRate, mean }:
 * share and wrong are the parts of the runs under way with a right and with a
 * wrong fix there, e and n where one of them (the more frequent kind) is; rate and
 * wrongRate their means over the drive, mean the error of the right fixes (m).
 */
export function rtkStats(runs, epochs, interval, late = 0) {
  const cells = [];
  let [sum, rights] = [0, 0];
  for (let k = 1; k <= epochs; k += 1) {
    const s = k * interval;
    const here = runs.flatMap((fixes) => fixes.filter((f) => f.q === Q.FIX && Math.abs(f.s - s) < interval / 2));
    const right = here.filter((f) => f.error <= WRONG_FIX_M);
    const wrong = here.filter((f) => f.error > WRONG_FIX_M);
    sum += right.reduce((a, f) => a + f.error, 0);
    rights += right.length;
    const active = runs.filter((_, i) => late * i < k).length;
    const shown = (wrong.length > right.length ? wrong : right)[0] || {};
    cells.push({ s, share: right.length / active, wrong: wrong.length / active, e: shown.e, n: shown.n });
  }
  const average = (key) => cells.reduce((a, c) => a + c[key], 0) / epochs;
  return { cells, rate: average('share'), wrongRate: average('wrong'), mean: rights ? sum / rights : null };
}

export const RTK_COLORS = { fix: '#38bdf8', wrong: '#ef4444', none: '#334155' };

/** Light blue for a certain fix, darker the fewer runs fix; red where wrong fixes prevail; grey without any. */
export function rtkColor({ share, wrong }) {
  if (wrong > share) return RTK_COLORS.wrong;
  if (!share) return RTK_COLORS.none;
  const mix = [[0x1b, 0x3f, 0x5c], [0x38, 0xbd, 0xf8]];
  return `rgb(${mix[0].map((v, i) => Math.round(v + (mix[1][i] - v) * share)).join(',')})`;
}

/** Bars of the error at every fix; gaps are times without a fix. map: a second set of fixes, drawn as a line. rtk: [{ label, cells }] of rtkStats(), a strip each above the time axis. */
export function drawErrorChart(canvas, fixes, { duration, at = null, map = null, rtk = [] }) {
  const dpr = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 400;
  const height = canvas.clientHeight || 220;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#0b1020';
  ctx.fillRect(0, 0, width, height);
  const [left, right, top, bottom] = [rtk.length ? 52 : 46, 10, 14, height - 24 - (rtk.length ? 4 + 16 * rtk.length : 0)];
  const worst = Math.max(...fixes.map((f) => f.error));
  const tick = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find((v) => worst / v <= 4) || worst / 4;
  const max = Math.max(tick, Math.ceil(worst / tick) * tick);
  const px = (s) => left + (s / duration) * (width - left - right);
  const py = (v) => bottom - (v / max) * (bottom - top);
  ctx.font = '11px system-ui, sans-serif';
  ctx.strokeStyle = 'rgba(255,255,255,0.12)';
  ctx.lineWidth = 1;
  for (let v = 0; v <= max + 1e-9; v += tick) {
    ctx.beginPath(); ctx.moveTo(left, py(v)); ctx.lineTo(width - right, py(v)); ctx.stroke();
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'right';
    ctx.fillText(`${Number(v.toPrecision(3))} m`, left - 6, py(v) + 4);
  }
  ctx.textAlign = 'center';
  for (let s = 0; s <= duration; s += 5) ctx.fillText(`${s} s`, Math.min(px(s), width - 14), height - 8);
  ctx.textAlign = 'left';
  const bar = Math.max(2, ((width - left - right) / duration) * 0.5 - 2);
  ctx.fillStyle = '#facc15';
  for (const f of fixes) ctx.fillRect(px(f.s) - bar / 2, py(f.error), bar, Math.max(1, bottom - py(f.error)));
  if (map?.length) {
    ctx.strokeStyle = '#f472b6';
    ctx.lineWidth = 2;
    ctx.beginPath();
    map.forEach((f, i) => {
      const [x, y] = [px(f.s), py(Math.min(f.error, max))];
      if (i && f.s - map[i - 1].s < 0.8) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
    });
    ctx.stroke();
    ctx.lineWidth = 1;
  }
  rtk.forEach(({ label, cells }, i) => {
    const y = bottom + 7 + 16 * i;
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'right';
    ctx.fillText(label, left - 6, y + 10);
    ctx.fillStyle = 'rgba(255,255,255,0.06)';
    ctx.fillRect(left, y, width - left - right, 12);
    for (const c of cells) {
      ctx.fillStyle = rtkColor(c);
      ctx.fillRect(px(c.s) - bar / 2, y, bar, 12);
    }
    ctx.textAlign = 'left';
  });
  if (at !== null) {
    ctx.strokeStyle = '#f8fafc';
    ctx.beginPath(); ctx.moveTo(px(at), top); ctx.lineTo(px(at), rtk.length ? bottom + 3 + 16 * rtk.length : bottom); ctx.stroke();
  }
}
