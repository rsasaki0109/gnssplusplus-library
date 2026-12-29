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
 * runs that started 0, 1, 2... epochs late. An epoch is 'often' when half the
 * runs under way have a right fix there, 'some' when any has, 'wrong' when wrong
 * fixes outnumber the right ones, else 'none'.
 */
export function rtkStats(runs, epochs, interval) {
  const cells = [];
  let [sum, rights, wrongs] = [0, 0, 0];
  for (let k = 1; k <= epochs; k += 1) {
    const s = k * interval;
    const here = runs.flatMap((fixes) => fixes.filter((f) => f.q === Q.FIX && Math.abs(f.s - s) < interval / 2));
    const right = here.filter((f) => f.error <= WRONG_FIX_M);
    const wrong = here.length - right.length;
    sum += right.reduce((a, f) => a + f.error, 0);
    rights += right.length;
    wrongs += wrong;
    const share = right.length / runs.filter((_, late) => late < k).length;
    const kind = wrong > right.length ? 'wrong' : share >= 0.5 ? 'often' : share > 0 ? 'some' : 'none';
    const shown = (kind === 'wrong' ? here.find((f) => f.error > WRONG_FIX_M) : right[0]) || {};
    cells.push({ s, kind, share, e: shown.e, n: shown.n });
  }
  const part = (kind) => cells.filter((c) => c.kind === kind).length / epochs;
  return { cells, often: part('often'), some: part('some'), wrong: rights + wrongs ? wrongs / (rights + wrongs) : 0, mean: rights ? sum / rights : null };
}

export const RTK_COLORS = { often: '#38bdf8', some: '#1e6a94', wrong: '#ef4444', none: '#334155' };

/** Bars of the error at every fix; gaps are times without a fix. map: a second set of fixes, drawn as a line. rtk: rtkStats(), a strip above the time axis. */
export function drawErrorChart(canvas, fixes, { duration, at = null, map = null, rtk = null }) {
  const dpr = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 400;
  const height = canvas.clientHeight || 220;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#0b1020';
  ctx.fillRect(0, 0, width, height);
  const [left, right, top, bottom] = [46, 10, 14, height - (rtk ? 44 : 24)];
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
  if (rtk) {
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'right';
    ctx.fillText('RTK', left - 6, bottom + 17);
    ctx.fillStyle = 'rgba(255,255,255,0.06)';
    ctx.fillRect(left, bottom + 7, width - left - right, 12);
    for (const c of rtk.cells) {
      ctx.fillStyle = RTK_COLORS[c.kind];
      ctx.fillRect(px(c.s) - bar / 2, bottom + 7, bar, 12);
    }
    ctx.textAlign = 'left';
  }
  if (at !== null) {
    ctx.strokeStyle = '#f8fafc';
    ctx.beginPath(); ctx.moveTo(px(at), top); ctx.lineTo(px(at), rtk ? bottom + 19 : bottom); ctx.stroke();
  }
}
