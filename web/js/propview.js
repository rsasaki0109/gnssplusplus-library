// GNSS radio propagation views (prop.html, docs/city_propagation.md): the
// rays of `gnss city-visibility --paths` at one street point in a 3D view of
// the PLATEAU buildings, the position error that tracking the NLOS
// reflections gives, and the hour-by-hour bars of that error.

import { drawCity } from './prop_city.js';
import { SYSTEM_COLORS } from './skymap.js';

const DEG = Math.PI / 180;
export const STATE_COLORS = Object.freeze({ los: '#22c55e', nlos: '#f59e0b', blocked: '#ef4444' });

/** Satellites of one time step of a --paths point, limited to the systems letters. */
export function satellitesFor(point, k, systems = 'GRECJ') {
  const step = point && point.sky ? point.sky[k] : null;
  if (!step) return [];
  return step.satellites.filter((s) => s.state && systems.includes(s.id[0]));
}

/** Counts of satellites by state ({ los, nlos, blocked }). */
export function stateCounts(sats) {
  const out = { los: 0, nlos: 0, blocked: 0 };
  for (const s of sats) out[s.state] += 1;
  return out;
}

/** Unit ENU direction to a satellite of azimuth / elevation in degrees. */
export function direction(az, el) {
  const a = az * DEG;
  const e = el * DEG;
  return [Math.cos(e) * Math.sin(a), Math.cos(e) * Math.cos(a), Math.sin(e)];
}

/**
 * Position error (ENU m) of a least-squares fix from the satellites that
 * reach the antenna: line of sight unbiased, NLOS biased by their shortest
 * reflection's excess path; one receiver clock per constellation. Null
 * without enough satellites. Mirrors biasError() of gnss_city_visibility.
 */
export function nlosError(sats) {
  const used = sats.filter((s) => s.state === 'los' || (s.state === 'nlos' && s.reflections.length));
  const systems = [...new Set(used.map((s) => s.id[0]))];
  const p = 3 + systems.length;
  if (used.length < p) return null;
  const n = Array.from({ length: p }, () => new Float64Array(p));
  const b = new Float64Array(p);
  for (const s of used) {
    const [e, nn, u] = direction(s.az, s.el);
    const row = new Float64Array(p);
    row[0] = -e; row[1] = -nn; row[2] = -u;
    row[3 + systems.indexOf(s.id[0])] = 1;
    const bias = s.state === 'nlos' ? s.reflections[0].excess_m : 0;
    for (let i = 0; i < p; i += 1) {
      b[i] += row[i] * bias;
      for (let j = 0; j < p; j += 1) n[i][j] += row[i] * row[j];
    }
  }
  // Gauss-Jordan with partial pivoting.
  for (let c = 0; c < p; c += 1) {
    let piv = c;
    for (let r = c + 1; r < p; r += 1) if (Math.abs(n[r][c]) > Math.abs(n[piv][c])) piv = r;
    if (Math.abs(n[piv][c]) < 1e-9) return null;
    [n[c], n[piv]] = [n[piv], n[c]];
    [b[c], b[piv]] = [b[piv], b[c]];
    for (let r = 0; r < p; r += 1) {
      if (r === c) continue;
      const f = n[r][c] / n[c][c];
      if (!f) continue;
      for (let j = c; j < p; j += 1) n[r][j] -= f * n[c][j];
      b[r] -= f * b[c];
    }
  }
  const dx = [b[0] / n[0][0], b[1] / n[1][1], b[2] / n[2][2]];
  return { east: dx[0], north: dx[1], up: dx[2], horizontal: Math.hypot(dx[0], dx[1]), used: used.length };
}

/** The horizontal NLOS error of every time step (null where there is no fix). */
export function errorSeries(point, systems = 'GRECJ') {
  return point.sky.map((_, k) => {
    const e = nlosError(satellitesFor(point, k, systems));
    return e ? e.horizontal : null;
  });
}

/**
 * Buildings within `radius` m of the point, relative to the antenna
 * (east, north, up = 0 at the antenna).
 */
export function localScene(grid, point, radius = 150) {
  const x0 = point.east_m;
  const y0 = point.north_m;
  const z0 = point.antenna_up_m;
  const buildings = [];
  for (const b of grid.buildings) {
    if (b.ring.length < 3) continue;
    const near = b.ring.some(([e, n]) => Math.hypot(e - x0, n - y0) < radius);
    if (!near) continue;
    buildings.push({
      ring: b.ring.map(([e, n]) => [e - x0, n - y0]),
      bottom: b.top_m - b.height_m - z0,
      top: b.top_m - z0,
    });
  }
  return { buildings, ground: -(grid.antenna_height_m ?? 1.5), radius, origin: [x0, y0, z0] };
}

/** A perspective camera orbiting the antenna. view: { yaw, pitch (deg), zoom } */
export function makeCamera(view, width, height) {
  const yaw = view.yaw * DEG;
  const pitch = view.pitch * DEG;
  const dist = 430 / (view.zoom || 1);
  const target = [0, 0, 12];
  const eye = [
    target[0] + dist * Math.cos(pitch) * Math.sin(yaw),
    target[1] + dist * Math.cos(pitch) * Math.cos(yaw),
    target[2] + dist * Math.sin(pitch),
  ];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => { const l = Math.hypot(...a); return [a[0] / l, a[1] / l, a[2] / l]; };
  const f = norm(sub(target, eye));
  const r = norm(cross(f, [0, 0, 1]));
  const u = cross(r, f);
  const focal = height / (2 * Math.tan(25 * DEG));
  const near = 1;
  const toCam = (p) => { const d = sub(p, eye); return [dot(d, r), dot(d, u), dot(d, f)]; };
  const screen = (c) => [width / 2 + focal * c[0] / c[2], height / 2 - focal * c[1] / c[2]];
  // The same basis in WebGL column-major order. Clip w is forward depth,
  // with the near plane at -w and an infinite far plane.
  const origin = toCam([0, 0, 0]);
  const sx = 2 * focal / width;
  const sy = 2 * focal / height;
  const projection = new Float32Array([
    sx * r[0], sy * u[0], f[0], f[0],
    sx * r[1], sy * u[1], f[1], f[1],
    sx * r[2], sy * u[2], f[2], f[2],
    sx * origin[0], sy * origin[1], origin[2] - 2 * near, origin[2],
  ]);
  return {
    projection,
    toCam,
    screen,
    near,
    /** Screen point of a world point, or null behind the camera. */
    project(p) { const c = toCam(p); return c[2] > near ? screen(c) : null; },
    /** Screen segment of a world segment clipped to the near plane, or null. */
    segment(a, b) {
      let ca = toCam(a);
      let cb = toCam(b);
      if (ca[2] <= near && cb[2] <= near) return null;
      const clip = (p, q) => { const t = (near - p[2]) / (q[2] - p[2]); return [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]), near]; };
      if (ca[2] <= near) ca = clip(ca, cb);
      if (cb[2] <= near) cb = clip(cb, ca);
      return [screen(ca), screen(cb)];
    },
  };
}

function prepare(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 640;
  const height = canvas.clientHeight || Math.round(width * 0.75);
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width, height };
}

/** Canvas fallback for browsers without WebGL 2. */
function drawCity2d(ctx, scene, cam, line) {
  const g = scene.ground;
  const R = scene.radius;
  for (let v = -R; v <= R + 1e-6; v += 25) {
    const h = Math.sqrt(Math.max(0, R * R - v * v));
    line([v, -h, g], [v, h, g], 'rgba(148,163,184,0.16)');
    line([-h, v, g], [h, v, g], 'rgba(148,163,184,0.16)');
  }
  // Building faces, far to near.
  const faces = [];
  const light = [0.55, 0.35, 0.76];
  for (const b of scene.buildings) {
    const ring = b.ring;
    for (let i = 0; i < ring.length; i += 1) {
      const [x1, y1] = ring[i];
      const [x2, y2] = ring[(i + 1) % ring.length];
      const len = Math.hypot(x2 - x1, y2 - y1);
      if (len < 0.05) continue;
      const nx = (y2 - y1) / len;
      const ny = -(x2 - x1) / len;
      faces.push({ pts: [[x1, y1, b.bottom], [x2, y2, b.bottom], [x2, y2, b.top], [x1, y1, b.top]], shade: 0.42 + 0.33 * Math.abs(nx * light[0] + ny * light[1]) });
    }
    faces.push({ pts: ring.map(([x, y]) => [x, y, b.top]), shade: 0.88, roof: true });
  }
  // Faces nearer than the antenna fade out, so the street stays in view.
  const antennaDepth = Math.hypot(...cam.toCam([0, 0, 0]));
  const drawn = [];
  for (const f of faces) {
    const cams = f.pts.map(cam.toCam);
    if (cams.some((c) => c[2] <= cam.near)) continue;
    const depth = cams.reduce((s, c) => s + Math.hypot(...c), 0) / cams.length;
    drawn.push({ f, pts: cams.map(cam.screen), depth });
  }
  drawn.sort((a, b) => b.depth - a.depth);
  for (const { f, pts, depth } of drawn) {
    const v = f.shade;
    const fade = Math.max(0.22, Math.min(1, (depth - antennaDepth * 0.55) / (antennaDepth * 0.35)));
    ctx.fillStyle = `rgba(${Math.round(70 + 110 * v)}, ${Math.round(82 + 112 * v)}, ${Math.round(110 + 110 * v)}, ${(f.roof ? 0.94 : 0.86) * fade})`;
    ctx.strokeStyle = 'rgba(15,23,42,0.55)';
    ctx.lineWidth = 0.7;
    ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p)));
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  }
}

/** Place each label next to its point, favouring the least overlap. */
function drawLabels(ctx, labels, occupied, width, height) {
  ctx.font = '600 12px system-ui, sans-serif';
  for (const { p: [x, y], text, color } of labels) {
    if (!text || x < 0 || x > width || y < 0 || y > height) continue;
    const w = ctx.measureText(text).width + 6;
    const choices = [[x + 9, y - 8], [x - w - 9, y - 8], [x - w / 2, y - 25], [x - w / 2, y + 9]];
    let best;
    let minArea = Infinity;
    for (const [u, v] of choices) {
      const left = Math.max(0, Math.min(u, width - w));
      const top = Math.max(0, Math.min(v, height - 16));
      let area = 0;
      for (const [l, t, dx, dy] of occupied) {
        const overlap = Math.min(left + w, l + dx) - Math.max(left, l);
        if (overlap > 0) area += overlap * Math.max(0, Math.min(top + 16, t + dy) - Math.max(top, t));
      }
      if (area < minArea) {
        best = [left, top, w, 16];
        minArea = area;
      }
      if (!area) break;
    }
    occupied.push(best);
    ctx.fillStyle = 'rgba(2,6,23,0.78)';
    ctx.fillRect(...best);
    ctx.fillStyle = color;
    ctx.fillText(text, best[0] + 3, best[1] + 12);
  }
}

/**
 * The 3D view: buildings around the antenna and every satellite's rays.
 * opts: { view: {yaw, pitch, zoom}, highlight: id | null, echoes: bool,
 *         error: {east, north, up} | null, fixes: [{ east, north, color, label }],
 *         labels: false for none }
 */
export function drawScene(canvas, scene, sats, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const cam = makeCamera(opts.view || { yaw: 30, pitch: 32, zoom: 1 }, width, height);
  const sky = ctx.createLinearGradient(0, 0, 0, height);
  sky.addColorStop(0, '#070e27');
  sky.addColorStop(0.27, '#1e2c55');
  sky.addColorStop(0.4, '#39385f');
  sky.addColorStop(0.64, '#121e39');
  sky.addColorStop(1, '#060d20');
  ctx.fillStyle = sky;
  ctx.fillRect(0, 0, width, height);

  const line = (a, b, color, w = 1, dash = null) => {
    const s = cam.segment(a, b);
    if (!s) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = w;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    ctx.moveTo(...s[0]);
    ctx.lineTo(...s[1]);
    // Two translucent strokes give the paths a halo without a blur per ray.
    if (color === STATE_COLORS.los || color === STATE_COLORS.nlos || color === STATE_COLORS.blocked) {
      const opacity = ctx.globalAlpha;
      ctx.globalAlpha = opacity * 0.08;
      ctx.lineWidth = w + 7;
      ctx.stroke();
      ctx.globalAlpha = opacity * 0.18;
      ctx.lineWidth = w + 3;
      ctx.stroke();
      ctx.globalAlpha = opacity;
      ctx.lineWidth = w;
    }
    ctx.stroke();
    ctx.setLineDash([]);
  };

  const g = scene.ground;
  const R = scene.radius;
  // Compass letters first: the buildings in front of one hide it.
  ctx.font = '600 13px system-ui, sans-serif';
  ctx.fillStyle = 'rgba(226,232,240,0.75)';
  if (opts.labels !== false) for (const [label, e, n] of [['N', 0, R + 12], ['E', R + 12, 0], ['S', 0, -R - 12], ['W', -R - 12, 0]]) {
    const p = cam.project([e, n, g]);
    if (p) ctx.fillText(label, p[0] - 4, p[1] + 4);
  }
  if (!drawCity(ctx, scene, cam, width, height)) drawCity2d(ctx, scene, cam, line);

  // Rays: drawn over the buildings so every path stays visible.
  const L = 230;
  const hl = opts.highlight || null;
  const alpha = (s) => (!hl || hl === s.id ? 1 : 0.18);
  const width0 = (s) => (hl === s.id ? 3.2 : 1.6);
  const labels = [];
  const dots = [];
  for (const s of sats) {
    const d = direction(s.az, s.el);
    const far = [L * d[0], L * d[1], L * d[2]];
    ctx.globalAlpha = alpha(s);
    if (s.state === 'los') {
      line([0, 0, 0], far, STATE_COLORS.los, width0(s));
      if (opts.echoes || hl === s.id) {
        for (const r of s.reflections) {
          const p = [r.at[0] - scene.origin[0], r.at[1] - scene.origin[1], r.at[2] - scene.origin[2]];
          line([p[0] + L * d[0], p[1] + L * d[1], p[2] + L * d[2]], p, 'rgba(245,158,11,0.45)', 1, [4, 3]);
          line(p, [0, 0, 0], 'rgba(245,158,11,0.45)', 1, [4, 3]);
        }
      }
    } else if (s.state === 'nlos') {
      const r = s.reflections[0];
      const p = [r.at[0] - scene.origin[0], r.at[1] - scene.origin[1], r.at[2] - scene.origin[2]];
      line([p[0] + L * d[0], p[1] + L * d[1], p[2] + L * d[2]], p, STATE_COLORS.nlos, width0(s));
      line(p, [0, 0, 0], STATE_COLORS.nlos, width0(s) + 0.6);
      const q = cam.project(p);
      if (q) {
        dots.push({ p: q, s, reflection: true });
        if (hl === s.id) labels.push({ p: q, text: `+${r.excess_m.toFixed(1)} m`, color: '#fde68a' });
      }
    } else {
      line([0, 0, 0], far, STATE_COLORS.blocked, Math.max(1, width0(s) - 0.4), [5, 5]);
    }
    const end = cam.project(far);
    if (end) {
      dots.push({ p: end, s });
      if (!hl || hl === s.id) labels.push({ p: end, text: s.id, color: '#e2e8f0' });
    }
  }
  // Keep points above crossing rays, including their halos.
  for (const { p, s, reflection } of dots) {
    const radius = reflection ? (hl === s.id ? 4.5 : 3) : (hl === s.id ? 7 : 5);
    ctx.globalAlpha = alpha(s);
    ctx.fillStyle = reflection ? '#fff7ed' : SYSTEM_COLORS[s.id[0]] || '#e2e8f0';
    ctx.strokeStyle = reflection ? '#8a4a0d' : '#fff';
    ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.arc(...p, radius, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  }
  ctx.globalAlpha = 1;

  const occupied = dots.map(({ p }) => [p[0] - 6, p[1] - 6, 12, 12]);

  // Where the fix lands: the NLOS error, and signal-level fixes.
  const marker = (e0, n0, color, label, ring = false) => {
    // Beyond the scene: at its edge, in the right direction.
    const k = Math.min(1, (R * 0.96) / Math.max(1e-9, Math.hypot(e0, n0)));
    const e = e0 * k;
    const n = n0 * k;
    line([0, 0, g], [e, n, g], color, 1.6, [6, 4]);
    const p = cam.project([e, n, g]);
    if (!p) return;
    ctx.fillStyle = color;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.2;
    ctx.beginPath(); ctx.arc(p[0], p[1], 6, 0, 2 * Math.PI);
    if (ring) ctx.stroke(); else ctx.fill();
    occupied.push([p[0] - 7, p[1] - 7, 14, 14]);
    labels.push({ p, text: label, color });
  };
  if (opts.error && opts.error.horizontal > 0.5) {
    marker(opts.error.east, opts.error.north, '#facc15', opts.errorLabel || '', true);
  }
  for (const fx of opts.fixes || []) marker(fx.east, fx.north, fx.color, fx.label);

  // A spoofing transmitter near the street: one beam carries every fake signal.
  if (opts.spoofer) {
    const [e, n, u] = opts.spoofer.at;
    line([e, n, g], [e, n, u], '#f43f5e', 2.4);
    for (const w of [7, 3.2]) line([e, n, u], [0, 0, 0], w > 5 ? 'rgba(244,63,94,0.28)' : '#f43f5e', w, w > 5 ? null : [8, 5]);
    const p = cam.project([e, n, u]);
    if (p) {
      ctx.fillStyle = '#f43f5e';
      ctx.beginPath(); ctx.moveTo(p[0], p[1] - 9); ctx.lineTo(p[0] - 7, p[1] + 5); ctx.lineTo(p[0] + 7, p[1] + 5); ctx.closePath(); ctx.fill();
      occupied.push([p[0] - 8, p[1] - 9, 16, 16]);
      labels.push({ p, text: opts.spoofer.label || 'spoofer', color: '#fda4af' });
    }
  }

  // The antenna.
  const a = cam.project([0, 0, 0]);
  const b = cam.project([0, 0, g]);
  if (a && b) {
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(...b); ctx.lineTo(...a); ctx.stroke();
    ctx.fillStyle = '#e11d48';
    ctx.beginPath(); ctx.arc(a[0], a[1], 6, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  }

  if (a) occupied.push([a[0] - 9, a[1] - 9, 18, 18]);
  if (opts.labels !== false) drawLabels(ctx, labels, occupied, width, height);
  return cam;
}

/** Bars of the horizontal NLOS error per time step; k highlighted. */
export function drawErrorBars(canvas, series, k, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const labels = opts.labels || [];
  const max = Math.max(10, ...series.filter((v) => v !== null));
  const n = series.length;
  const bw = (width - 30) / n;
  const base = height - 18;
  ctx.font = '11px system-ui, sans-serif';
  series.forEach((v, i) => {
    const x = 26 + i * bw;
    if (v === null) {
      ctx.fillStyle = '#475569';
      ctx.fillText('×', x + bw / 2 - 3, base - 4);
    } else {
      const h = (base - 8) * (v / max);
      ctx.fillStyle = i === k ? '#facc15' : v > 10 ? '#f97316' : '#64748b';
      ctx.fillRect(x + 1, base - h, Math.max(1, bw - 2), h);
    }
    if (labels[i] && i % 3 === 0) {
      ctx.fillStyle = '#94a3b8';
      ctx.fillText(labels[i], x, height - 4);
    }
  });
  ctx.fillStyle = '#94a3b8';
  ctx.fillText(`${Math.round(max)} m`, 0, 12);
  ctx.fillText('0', 12, base);
}

/**
 * A route run (`gnss city-visibility --track-json`) for the page: per point
 * the distance along the route (m), heading (deg from north) and, for
 * `systems`, the satellites and the NLOS fix error (null indoors or without
 * a fix). Returns { points, dist, heading, sats, errors, stats } where stats
 * = { length, mean, max, over10 (fraction of outdoor points off by > 10 m),
 * indoor (points inside buildings) }.
 */
export function routeRun(track, systems = 'GRECJ') {
  const points = track.points;
  const dist = [0];
  const heading = [];
  for (let i = 1; i < points.length; i += 1) {
    const de = points[i].east_m - points[i - 1].east_m;
    const dn = points[i].north_m - points[i - 1].north_m;
    dist.push(dist[i - 1] + Math.hypot(de, dn));
  }
  for (let i = 0; i < points.length; i += 1) {
    const a = points[Math.max(0, i - 2)];
    const b = points[Math.min(points.length - 1, i + 2)];
    heading.push(((Math.atan2(b.east_m - a.east_m, b.north_m - a.north_m) / DEG) + 360) % 360);
  }
  const sats = points.map((p) => (p.indoor ? [] : satellitesFor(p, 0, systems)));
  const errors = points.map((p, i) => (p.indoor ? null : nlosError(sats[i])));
  const outdoor = errors.filter((e) => e !== null);
  const h = outdoor.map((e) => e.horizontal);
  const stats = {
    length: dist[dist.length - 1],
    mean: h.length ? h.reduce((a, b) => a + b, 0) / h.length : null,
    max: h.length ? Math.max(...h) : null,
    over10: h.length ? h.filter((v) => v > 10).length / h.length : null,
    indoor: points.filter((p) => p.indoor).length,
  };
  return { points, dist, heading, sats, errors, stats };
}

/** Horizontal NLOS error along a route (m) against distance; point i marked. */
export function drawRouteProfile(canvas, run, i, opts = {}) {
  const { ctx, width, height } = prepare(canvas);
  const pad = { l: 34, r: 8, t: 10, b: 20 };
  const length = Math.max(1, run.stats.length);
  const max = Math.max(10, ...run.errors.filter(Boolean).map((e) => e.horizontal));
  const px = (d) => pad.l + ((width - pad.l - pad.r) * d) / length;
  const py = (v) => height - pad.b - ((height - pad.t - pad.b) * Math.min(v, max)) / max;
  ctx.font = '11px system-ui, sans-serif';
  ctx.strokeStyle = 'rgba(148,163,184,0.18)';
  ctx.fillStyle = '#94a3b8';
  for (const v of [0, 10, max]) {
    ctx.beginPath(); ctx.moveTo(pad.l, py(v)); ctx.lineTo(width - pad.r, py(v)); ctx.stroke();
    // Label the 10 m line only where it clears the others.
    if (v !== 10 || (py(0) - py(10) > 14 && py(10) - py(max) > 14)) ctx.fillText(`${Math.round(v)} m`, 0, py(v) + 4);
  }
  ctx.fillText(opts.distLabel ? opts.distLabel(length) : `${Math.round(length)} m`, width - pad.r - 40, height - 4);
  // Indoor stretches grey, the error as an area: orange where over 10 m.
  run.errors.forEach((e, k) => {
    if (k === 0) return;
    const x0 = px(run.dist[k - 1]);
    const x1 = px(run.dist[k]);
    if (e === null || run.errors[k - 1] === null) {
      ctx.fillStyle = run.points[k].indoor ? 'rgba(71,85,105,0.45)' : 'rgba(0,0,0,0)';
      ctx.fillRect(x0, pad.t, x1 - x0 + 0.5, height - pad.t - pad.b);
      return;
    }
    const v = e.horizontal;
    ctx.fillStyle = v > 10 ? 'rgba(249,115,22,0.75)' : 'rgba(100,116,139,0.8)';
    ctx.beginPath();
    ctx.moveTo(x0, py(0)); ctx.lineTo(x0, py(run.errors[k - 1].horizontal)); ctx.lineTo(x1, py(v)); ctx.lineTo(x1, py(0));
    ctx.closePath(); ctx.fill();
  });
  if (i >= 0 && i < run.points.length) {
    const x = px(run.dist[i]);
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, height - pad.b); ctx.stroke();
    const e = run.errors[i];
    if (e) {
      ctx.fillStyle = '#facc15';
      ctx.beginPath(); ctx.arc(x, py(e.horizontal), 4, 0, 2 * Math.PI); ctx.fill();
    }
  }
}
