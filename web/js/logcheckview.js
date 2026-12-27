// Drawings of logcheck.html: signal strength over time with the suspicious
// spans, and the track with the same spans in colour.

export const SPAN_COLORS = { false_signals: '#f43f5e', interference: '#f59e0b', weak_signals: '#60a5fa' };
const TRACK = '#22c55e';

function prepare(canvas, size = {}) {
  const dpr = size.scale || window.devicePixelRatio || 1;
  const width = size.width || canvas.clientWidth || 480;
  const height = size.height || canvas.clientHeight || 240;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#0b1020';
  ctx.fillRect(0, 0, width, height);
  return { ctx, width, height };
}

/** 75 -> "1:15", 3675 -> "1:01:15". */
export function clock(seconds) {
  const s = Math.max(0, Math.round(seconds));
  const two = (v) => String(v).padStart(2, '0');
  const h = Math.floor(s / 3600);
  return h ? `${h}:${two(Math.floor(s / 60) % 60)}:${two(s % 60)}` : `${Math.floor(s / 60)}:${two(s % 60)}`;
}

export function episodeAt(episodes, s) {
  return episodes.find((e) => s >= e.start_s && s < e.end_s) || null;
}

const LEFT = 38;
const RIGHT = 10;

/** The second under a horizontal position on the timeline. */
export function secondAt(x, width, duration) {
  return Math.max(0, Math.min(duration, ((x - LEFT) / (width - LEFT - RIGHT)) * duration));
}

/** state: { report, at: second | null, labels: { suspicion: text }, yLabel, until: last second to draw }. */
export function drawTimeline(canvas, { report, at = null, labels = {}, yLabel = '', until = Infinity }, size = {}) {
  const { ctx, width, height } = prepare(canvas, size);
  const top = 40;
  const bottom = height - 24;
  const duration = Math.max(1, report.duration_s);
  const px = (s) => LEFT + (s / duration) * (width - LEFT - RIGHT);
  const values = report.seconds.map((r) => r.cn0).filter((v) => v !== null);
  const lo = Math.floor(values.reduce((a, b) => Math.min(a, b), 20) / 10) * 10;
  const hi = Math.ceil(values.reduce((a, b) => Math.max(a, b), 50) / 10) * 10;
  const py = (v) => bottom - ((v - lo) / (hi - lo)) * (bottom - top);

  let free = 0;
  for (const e of report.episodes) {
    const x = px(e.start_s);
    const w = Math.max(3, px(e.end_s) - x);
    ctx.fillStyle = SPAN_COLORS[e.suspicion];
    ctx.globalAlpha = 0.22;
    ctx.fillRect(x, top, w, bottom - top);
    ctx.globalAlpha = 1;
    ctx.fillRect(x, top - 4, w, 4);
    ctx.font = 'bold 12px system-ui, sans-serif';
    const label = labels[e.suspicion] || '';
    const long = ctx.measureText(label).width;
    const lx = Math.min(x, width - RIGHT - long);
    if (lx >= free) { ctx.fillText(label, lx, top - 10); free = lx + long + 10; }
  }

  ctx.font = '11px system-ui, sans-serif';
  ctx.strokeStyle = 'rgba(255,255,255,0.12)';
  ctx.fillStyle = '#94a3b8';
  for (let v = lo; v <= hi; v += 10) {
    ctx.beginPath(); ctx.moveTo(LEFT, py(v)); ctx.lineTo(width - RIGHT, py(v)); ctx.stroke();
    ctx.fillText(String(v), 14, py(v) + 4);
  }
  ctx.fillText(yLabel, 4, 13);
  const step = [10, 30, 60, 120, 300, 600, 1200, 1800, 3600, 7200, 14400, 43200].find((v) => (v / duration) * (width - LEFT - RIGHT) > 64) || 86400;
  for (let s = 0; s <= duration; s += step) {
    const text = clock(s);
    ctx.fillText(text, Math.min(px(s) - ctx.measureText(text).width / 2, width - ctx.measureText(text).width - 2), height - 8);
  }

  ctx.strokeStyle = '#e5e7eb';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  let last = null;
  for (const { s, cn0 } of report.seconds) {
    if (s > until) break;
    if (cn0 === null) { last = null; continue; }
    if (last === null || s - last > 5) ctx.moveTo(px(s), py(cn0)); else ctx.lineTo(px(s), py(cn0));
    last = s;
  }
  ctx.stroke();
  if (at !== null) {
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(px(at), top); ctx.lineTo(px(at), bottom); ctx.stroke();
  }
}

/** The middle of the track and its half size in metres, for a view with some room around it. */
export function trackView(points) {
  const xs = points.map((p) => p.e);
  const ys = points.map((p) => p.n);
  const range = (v) => v.reduce(([a, b], x) => [Math.min(a, x), Math.max(b, x)], [Infinity, -Infinity]);
  const [x0, x1] = range(xs);
  const [y0, y1] = range(ys);
  return { e: (x0 + x1) / 2, n: (y0 + y1) / 2, halfE: Math.max(60, ((x1 - x0) / 2) * 1.2), halfN: Math.max(60, ((y1 - y0) / 2) * 1.2) };
}

/** state: { points: [{ s, e, n }], episodes, at, tiles, startLabel, view (trackView of the points) }. Returns { tiles } as the painter did. */
export function drawTrack(canvas, { points, episodes, at = null, tiles = null, startLabel = '', view = null }) {
  const { ctx, width, height } = prepare(canvas);
  const v = view || trackView(points);
  const scale = Math.min(width / 2 / v.halfE, height / 2 / v.halfN);
  const px = (e) => width / 2 + (e - v.e) * scale;
  const py = (n) => height / 2 - (n - v.n) * scale;
  const painted = tiles ? tiles(ctx, {
    x0: v.e - width / 2 / scale, x1: v.e + width / 2 / scale, y0: v.n - height / 2 / scale, y1: v.n + height / 2 / scale,
  }, { width, height }, { px, py }) : null;
  ctx.strokeStyle = 'rgba(255,255,255,0.35)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  points.forEach((p, i) => (i ? ctx.lineTo(px(p.e), py(p.n)) : ctx.moveTo(px(p.e), py(p.n))));
  ctx.stroke();
  // Suspicious points last and smaller, so that both show where they share a place.
  const colored = points.map((p) => [p, episodeAt(episodes, p.s)]).sort((a, b) => Boolean(a[1]) - Boolean(b[1]));
  for (const [p, e] of colored) {
    ctx.fillStyle = e ? SPAN_COLORS[e.suspicion] : TRACK;
    ctx.beginPath(); ctx.arc(px(p.e), py(p.n), e ? 4 : 6.5, 0, 2 * Math.PI); ctx.fill();
  }
  ctx.font = 'bold 12px system-ui, sans-serif';
  // Outlined, to stay readable on a light map.
  const label = (text, x, y) => {
    ctx.strokeStyle = '#0b1020';
    ctx.lineWidth = 3.5;
    ctx.lineJoin = 'round';
    ctx.strokeText(text, x, y);
    ctx.fillStyle = '#e5e7eb';
    ctx.fillText(text, x, y);
  };
  label(startLabel, px(points[0].e) + 9, py(points[0].n) + 16);
  const now = at === null ? null : points.reduce((a, b) => (Math.abs(b.s - at) < Math.abs(a.s - at) ? b : a));
  if (now && Math.abs(now.s - at) < 5) {
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 3;
    ctx.beginPath(); ctx.arc(px(now.e), py(now.n), 9, 0, 2 * Math.PI); ctx.stroke();
  }
  const bar = [10, 20, 50, 100, 200, 500, 1e3, 2e3, 5e3, 1e4, 2e4, 5e4, 1e5, 2e5].find((m) => m * scale > 50) || 5e5;
  ctx.fillStyle = '#0b1020';
  ctx.fillRect(12, height - 18, bar * scale + 4, 7);
  ctx.fillStyle = '#e5e7eb';
  ctx.fillRect(14, height - 16, bar * scale, 3);
  label(bar >= 1000 ? `${bar / 1000} km` : `${bar} m`, 14, height - 23);
  label('N ↑', width - 34, 18);
  return { tiles: painted, px, py };
}
