// Street-level visibility map views (docs/city_visibility.md): the
// `gnss city-visibility` grid as a heat map over the buildings, the skyline
// and satellites of one point, and the day's hour-by-hour bar chart.

const DEG = Math.PI / 180;

/** Parse a `gnss city-visibility --out` JSON. */
export function parseCityGrid(text) {
  const json = typeof text === 'string' ? JSON.parse(text) : text;
  const n = json.n;
  if (!Number.isInteger(n) || n < 1 || json.cells.length !== n * n) throw new Error('not a city-visibility grid');
  const half = (n - 1) / 2;
  return {
    ...json,
    half,
    cells: Int8Array.from(json.cells),
    los: json.los.map((row) => Int16Array.from(row)),
    pdop: json.pdop_x10.map((row) => Int16Array.from(row, (v) => v)),
  };
}

/** Parse a `gnss city-visibility --point-json` JSON. */
export function parseCityPoint(text) {
  return typeof text === 'string' ? JSON.parse(text) : text;
}

/** Grid index of the cell nearest to (east, north) metres, or -1 outside. */
export function cellIndex(grid, east, north) {
  const ix = Math.round(east / grid.step_m) + grid.half;
  const iy = Math.round(north / grid.step_m) + grid.half;
  if (ix < 0 || iy < 0 || ix >= grid.n || iy >= grid.n) return -1;
  return iy * grid.n + ix;
}

/** Metres east / north of the grid centre for a latitude / longitude. */
export function toLocal(grid, lat, lon) {
  const mLat = 111320;
  const mLon = 111320 * Math.cos(grid.center.lat * DEG);
  return [(lon - grid.center.lon) * mLon, (lat - grid.center.lat) * mLat];
}

/** Latitude / longitude of a point metres east / north of the grid centre. */
export function toLatLon(grid, east, north) {
  const mLat = 111320;
  const mLon = 111320 * Math.cos(grid.center.lat * DEG);
  return [grid.center.lat + north / mLat, grid.center.lon + east / mLon];
}

/** Local clock time "HH:MM" of a UTC ISO string at `offsetHours` (JST: 9). */
export function localClock(utc, offsetHours = 9) {
  const t = new Date(Date.parse(utc) + offsetHours * 3600e3);
  return `${String(t.getUTCHours()).padStart(2, '0')}:${String(t.getUTCMinutes()).padStart(2, '0')}`;
}

/** Index of the time step whose local hour is `hour` (or the nearest). */
export function timeIndexForHour(grid, hour, offsetHours = 9) {
  let best = 0;
  let bestDiff = Infinity;
  grid.times.forEach((t, k) => {
    const h = (new Date(Date.parse(t.utc)).getUTCHours() + offsetHours) % 24;
    const diff = Math.min(Math.abs(h - hour), 24 - Math.abs(h - hour));
    if (diff < bestDiff) { bestDiff = diff; best = k; }
  });
  return best;
}

/**
 * Visibility classes for line-of-sight satellite counts:
 * fewer than 4 satellites give no fix at all.
 */
export const LOS_CLASSES = Object.freeze([
  { min: 0, color: '#4c0519', ja: '測位不能', en: 'no fix' },
  { min: 4, color: '#be123c', ja: 'かなり少ない', en: 'very few' },
  { min: 8, color: '#f97316', ja: '少ない', en: 'few' },
  { min: 12, color: '#facc15', ja: 'ふつう', en: 'moderate' },
  { min: 18, color: '#84cc16', ja: '多い', en: 'many' },
  { min: 26, color: '#06b6d4', ja: 'とても多い', en: 'very many' },
]);
export const PDOP_CLASSES = Object.freeze([
  { max: 1.5, color: '#06b6d4', ja: '〜1.5', en: '≤ 1.5' },
  { max: 2, color: '#84cc16', ja: '〜2', en: '≤ 2' },
  { max: 3, color: '#facc15', ja: '〜3', en: '≤ 3' },
  { max: 5, color: '#f97316', ja: '〜5', en: '≤ 5' },
  { max: 10, color: '#be123c', ja: '〜10', en: '≤ 10' },
  { max: Infinity, color: '#4c0519', ja: '10超 / 不能', en: '> 10 / none' },
]);

/** The counts of class i as text: "4–7", and "26+" for the last one. */
export function losRange(i) {
  const next = LOS_CLASSES[i + 1];
  return next ? `${LOS_CLASSES[i].min}–${next.min - 1}` : `${LOS_CLASSES[i].min}+`;
}

export function losClass(count) {
  let found = LOS_CLASSES[0];
  for (const c of LOS_CLASSES) if (count >= c.min) found = c;
  return found;
}

export function pdopClass(pdopX10) {
  if (!(pdopX10 > 0)) return PDOP_CLASSES[PDOP_CLASSES.length - 1];
  return PDOP_CLASSES.find((c) => pdopX10 / 10 <= c.max);
}

/** Per time step: mean LOS fraction and the share of open ground with no fix (< 4 LOS). */
export function timeStats(grid) {
  return grid.times.map((t, k) => {
    let open = 0;
    let noFix = 0;
    let sum = 0;
    const row = grid.los[k];
    for (let c = 0; c < grid.cells.length; c += 1) {
      if (grid.cells[c] !== 0) continue;
      open += 1;
      sum += row[c];
      if (row[c] < 4) noFix += 1;
    }
    return {
      utc: t.utc,
      satellites: t.satellites,
      meanLos: open ? sum / open : 0,
      losFraction: grid.mean_los_fraction ? grid.mean_los_fraction[k] : (open && t.satellites ? sum / open / t.satellites : 0),
      noFixShare: open ? noFix / open : 0,
    };
  });
}

/** Indices of the best and worst time steps by mean LOS fraction. */
export function bestAndWorst(stats) {
  let best = 0;
  let worst = 0;
  stats.forEach((s, k) => {
    if (s.losFraction > stats[best].losFraction) best = k;
    if (s.losFraction < stats[worst].losFraction) worst = k;
  });
  return { best, worst };
}

function prepare(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 480;
  const height = canvas.clientHeight || width;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width, height };
}

/**
 * The map: heat map of time step k under the building outlines, north up.
 * opts: { metric: 'los' | 'pdop', point: [east, north] | null, colors, tiles(ctx, view, rect, t) }
 * Returns the view transform { px, py, toLocal(x, y) } for click handling.
 */
export function drawSkyMap(canvas, grid, k, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const c = opts.colors || {};
  const span = grid.radius_m * 1.04;
  const scale = Math.min(width, height) / (2 * span);
  const cx = width / 2;
  const cy = height / 2;
  const t = {
    px: (e) => cx + e * scale,
    py: (n) => cy - n * scale,
    toLocal: (x, y) => [(x - cx) / scale, (cy - y) / scale],
  };
  ctx.fillStyle = c.bg || '#0b1020';
  ctx.fillRect(0, 0, width, height);
  if (opts.tiles) {
    const view = { x0: -width / 2 / scale, x1: width / 2 / scale, y0: -height / 2 / scale, y1: height / 2 / scale };
    opts.tiles(ctx, view, { width, height }, t);
  }

  // Heat map cells.
  const cell = grid.step_m * scale;
  const metric = opts.metric || 'los';
  const row = metric === 'pdop' ? grid.pdop[k] : grid.los[k];
  ctx.globalAlpha = opts.tiles ? 0.72 : 1;
  for (let iy = 0; iy < grid.n; iy += 1) {
    for (let ix = 0; ix < grid.n; ix += 1) {
      const i = iy * grid.n + ix;
      if (grid.cells[i] !== 0) continue;
      const v = row[i];
      ctx.fillStyle = metric === 'pdop' ? pdopClass(v).color : losClass(v).color;
      const x = t.px((ix - grid.half) * grid.step_m) - cell / 2;
      const y = t.py((iy - grid.half) * grid.step_m) - cell / 2;
      ctx.fillRect(Math.floor(x), Math.floor(y), Math.ceil(cell) + 1, Math.ceil(cell) + 1);
    }
  }
  ctx.globalAlpha = 1;

  // Buildings: shade by height.
  const maxTop = Math.max(1, ...grid.buildings.map((b) => b.height_m));
  for (const b of grid.buildings) {
    if (!b.ring.length) continue;
    const shade = Math.min(1, b.height_m / Math.max(60, maxTop));
    ctx.fillStyle = opts.tiles ? `rgba(15, 23, 42, ${0.25 + 0.45 * shade})` : `rgb(${Math.round(51 + 64 * shade)}, ${Math.round(61 + 72 * shade)}, ${Math.round(80 + 82 * shade)})`;
    ctx.strokeStyle = c.buildingEdge || 'rgba(255,255,255,0.35)';
    ctx.lineWidth = 0.6;
    ctx.beginPath();
    b.ring.forEach(([e, n], j) => (j ? ctx.lineTo(t.px(e), t.py(n)) : ctx.moveTo(t.px(e), t.py(n))));
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  }

  // Edge of the computed area.
  ctx.strokeStyle = c.ring || 'rgba(255,255,255,0.5)';
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.arc(cx, cy, grid.radius_m * scale, 0, 2 * Math.PI);
  ctx.stroke();
  ctx.setLineDash([]);

  if (opts.point) {
    const [x, y] = [t.px(opts.point[0]), t.py(opts.point[1])];
    ctx.strokeStyle = '#ffffff';
    ctx.fillStyle = '#e11d48';
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(x, y, 7, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  }

  // Scale bar and north arrow.
  const bar = 50;
  ctx.fillStyle = c.ink || '#fff';
  ctx.strokeStyle = c.ink || '#fff';
  ctx.font = '12px system-ui, sans-serif';
  ctx.fillRect(14, height - 18, bar * scale, 3);
  ctx.fillText(`${bar} m`, 14, height - 24);
  ctx.fillText('N ↑', width - 34, 20);
  return t;
}

export const SYSTEM_COLORS = { G: '#3b82f6', R: '#ef4444', E: '#22c55e', C: '#f59e0b', J: '#a855f7' };

/**
 * Skyplot of one point at time step k: the buildings' skyline shaded and
 * every satellite, filled when in line of sight.
 */
export function drawPointSky(canvas, point, k, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const c = opts.colors || {};
  const r0 = Math.min(width, height) / 2 - 16;
  const cx = width / 2;
  const cy = height / 2;
  const pos = (az, el) => {
    const r = r0 * (90 - el) / 90;
    return [cx + r * Math.sin(az * DEG), cy - r * Math.cos(az * DEG)];
  };
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = c.sky || '#0f172a';
  ctx.beginPath(); ctx.arc(cx, cy, r0, 0, 2 * Math.PI); ctx.fill();

  // Buildings: between the horizon and the skyline.
  const sky = point.skyline_deg;
  ctx.fillStyle = c.building || 'rgba(148, 163, 184, 0.85)';
  ctx.beginPath();
  for (let i = 0; i <= sky.length; i += 1) {
    const az = (i % sky.length) * 360 / sky.length;
    const [x, y] = pos(az, Math.min(90, sky[i % sky.length]));
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  for (let i = sky.length; i >= 0; i -= 1) ctx.lineTo(...pos((i % sky.length) * 360 / sky.length, 0));
  ctx.closePath();
  ctx.fill('evenodd');

  ctx.strokeStyle = c.grid || 'rgba(255,255,255,0.25)';
  ctx.lineWidth = 1;
  for (const el of [0, 30, 60]) {
    ctx.beginPath(); ctx.arc(cx, cy, r0 * (90 - el) / 90, 0, 2 * Math.PI); ctx.stroke();
  }
  ctx.fillStyle = c.ink || '#e5e7eb';
  ctx.font = '11px system-ui, sans-serif';
  ctx.fillText('N', cx - 4, cy - r0 - 3);

  const entry = point.sky[k];
  for (const s of entry ? entry.satellites : []) {
    const [x, y] = pos(s.az, s.el);
    const color = SYSTEM_COLORS[s.id[0]] || '#9ca3af';
    ctx.lineWidth = 2;
    ctx.strokeStyle = color;
    ctx.fillStyle = s.los ? color : 'rgba(0,0,0,0.0)';
    ctx.beginPath(); ctx.arc(x, y, 5.5, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    if (!s.los) {
      ctx.beginPath(); ctx.moveTo(x - 4, y - 4); ctx.lineTo(x + 4, y + 4); ctx.stroke();
    }
  }
}

/** Hour-by-hour bars of the mean LOS fraction, the current step highlighted. */
export function drawDayBars(canvas, stats, k, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const c = opts.colors || {};
  const { best, worst } = bestAndWorst(stats);
  ctx.clearRect(0, 0, width, height);
  const pad = 18;
  const bw = (width - 2 * pad) / stats.length;
  const lo = Math.min(...stats.map((s) => s.losFraction)) * 0.9;
  const hi = Math.max(...stats.map((s) => s.losFraction));
  stats.forEach((s, i) => {
    const f = hi > lo ? (s.losFraction - lo) / (hi - lo) : 1;
    const h = 8 + f * (height - pad - 18);
    ctx.fillStyle = i === k ? (c.current || '#e11d48') : i === best ? '#06b6d4' : i === worst ? '#be123c' : (c.bar || '#64748b');
    ctx.fillRect(pad + i * bw + 1, height - pad - h, Math.max(1, bw - 2), h);
  });
  ctx.fillStyle = c.ink || '#e5e7eb';
  ctx.font = '10px system-ui, sans-serif';
  stats.forEach((s, i) => {
    if (i % 3 === 0) ctx.fillText(localClock(s.utc, opts.offsetHours ?? 9).slice(0, 2), pad + i * bw + 1, height - 5);
  });
}
