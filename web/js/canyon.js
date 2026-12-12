// Urban canyon demo views: the street seen from above with the SPP and
// map-aided fixes, and a skyplot with the street's skyline and every
// satellite's simulated propagation (docs/signal_simulation.md).

import { enuFrame } from './geo.js';

const DEG = Math.PI / 180;

/** Horizontal errors [e, n] (m) of a parsed solution against the scene point. */
export function canyonErrors(sol, scene) {
  const toEnu = enuFrame(scene.lat, scene.lon, scene.height);
  const out = [];
  for (let i = 0; i < sol.n; i += 1) {
    const [e, n] = toEnu(sol.x[i], sol.y[i], sol.z[i]);
    out.push([e, n]);
  }
  return out;
}

/** 2D RMS of [e, n] errors, or null without any. */
export function rms2d(errors) {
  if (!errors || errors.length === 0) return null;
  return Math.sqrt(errors.reduce((s, [e, n]) => s + e * e + n * n, 0) / errors.length);
}

/**
 * Elevation (deg) of the wall top seen from the antenna toward `azimuthDeg`,
 * as the simulator's canyon model has it: the near wall `halfWidth -/+
 * offset` across the street, `height` above the antenna.
 */
export function skylineElevation(street, azimuthDeg) {
  const s = Math.sin((azimuthDeg - street.azimuth) * DEG);
  if (Math.abs(s) < 1e-6) return 0;
  const dNear = street.halfWidth - (s > 0 ? street.offset : -street.offset);
  return Math.atan2(street.height * Math.abs(s), dNear) / DEG;
}

function prepare(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const width = canvas.clientWidth || 360;
  const height = canvas.clientHeight || width;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width, height };
}

function niceStep(span) {
  const raw = span / 4;
  const p = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].map((m) => m * p).find((v) => v >= raw) || raw;
}

/**
 * Top view, north up, the true antenna at the centre.
 * state: { street: { azimuth, halfWidth, offset }, mapStreet (same, optional),
 *          spp: [[e, n]], map: [[e, n]], colors: { ... } }
 */
export function drawStreetView(canvas, state) {
  const { ctx, width, height } = prepare(canvas);
  const c = state.colors;
  const all = [...state.spp, ...state.map];
  const reach = Math.max(30, ...all.map(([e, n]) => Math.hypot(e, n) * 1.15));
  const scale = Math.min(width, height) / 2 / reach;
  const cx = width / 2;
  const cy = height / 2;
  const px = (e, n) => [cx + e * scale, cy - n * scale];

  ctx.fillStyle = c.bg;
  ctx.fillRect(0, 0, width, height);

  // Buildings either side of the street (true geometry), then the map's walls.
  const { street } = state;
  const along = [Math.sin(street.azimuth * DEG), Math.cos(street.azimuth * DEG)];
  const right = [Math.cos(street.azimuth * DEG), -Math.sin(street.azimuth * DEG)];
  const far = reach * 3;
  const band = (centre, ax, rx, from, to) => {
    const pts = [[-far, from], [far, from], [far, to], [-far, to]].map(([a, r]) => px(
      centre[0] + a * ax[0] + r * rx[0], centre[1] + a * ax[1] + r * rx[1]));
    ctx.beginPath();
    pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    ctx.closePath();
  };
  // Street centre line point relative to the antenna: -offset * right.
  const centre = [-street.offset * right[0], -street.offset * right[1]];
  ctx.fillStyle = c.building;
  band(centre, along, right, street.halfWidth, far);
  ctx.fill();
  band(centre, along, right, -far, -street.halfWidth);
  ctx.fill();

  // Grid.
  const step = niceStep(reach * 2);
  ctx.strokeStyle = c.grid;
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let v = -Math.floor(reach / step) * step; v <= reach; v += step) {
    const [x] = px(v, 0);
    const [, y] = px(0, v);
    ctx.moveTo(x, 0); ctx.lineTo(x, height);
    ctx.moveTo(0, y); ctx.lineTo(width, y);
  }
  ctx.stroke();

  if (state.mapStreet) {
    const m = state.mapStreet;
    const ma = [Math.sin(m.azimuth * DEG), Math.cos(m.azimuth * DEG)];
    const mr = [Math.cos(m.azimuth * DEG), -Math.sin(m.azimuth * DEG)];
    ctx.strokeStyle = c.mapWall;
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.5;
    for (const side of [-1, 1]) {
      const a = px(centre[0] - far * ma[0] + side * m.halfWidth * mr[0], centre[1] - far * ma[1] + side * m.halfWidth * mr[1]);
      const b = px(centre[0] + far * ma[0] + side * m.halfWidth * mr[0], centre[1] + far * ma[1] + side * m.halfWidth * mr[1]);
      ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke();
    }
    ctx.setLineDash([]);
  }

  const dots = (points, color) => {
    ctx.fillStyle = color;
    for (const [e, n] of points) {
      const [x, y] = px(e, n);
      ctx.beginPath(); ctx.arc(x, y, 4, 0, 2 * Math.PI); ctx.fill();
    }
  };
  dots(state.spp, c.spp);
  dots(state.map, c.map);

  // True antenna.
  const [tx, ty] = px(0, 0);
  ctx.strokeStyle = c.ink;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(tx - 7, ty); ctx.lineTo(tx + 7, ty);
  ctx.moveTo(tx, ty - 7); ctx.lineTo(tx, ty + 7);
  ctx.stroke();

  // Scale bar and north.
  ctx.fillStyle = c.ink;
  ctx.font = '12px system-ui, sans-serif';
  const barPx = step * scale;
  ctx.fillRect(12, height - 16, barPx, 3);
  ctx.fillText(`${step} m`, 12, height - 22);
  ctx.fillText('N ↑', width - 34, 18);
}

/**
 * Skyplot: the skyline of the walls and every simulated satellite, coloured
 * by its propagation. state: { street, satellites: [{ prn, el, az, kind }], colors }
 */
export function drawCanyonSky(canvas, state) {
  const { ctx, width, height } = prepare(canvas);
  const c = state.colors;
  const r0 = Math.min(width, height) / 2 - 18;
  const cx = width / 2;
  const cy = height / 2;
  const pos = (az, el) => {
    const r = r0 * (90 - el) / 90;
    return [cx + r * Math.sin(az * DEG), cy - r * Math.cos(az * DEG)];
  };
  ctx.fillStyle = c.bg;
  ctx.fillRect(0, 0, width, height);

  // Sky hidden by the walls: between the horizon and the skyline.
  ctx.fillStyle = c.building;
  ctx.beginPath();
  for (let az = 0; az <= 360; az += 2) {
    const [x, y] = pos(az, skylineElevation(state.street, az));
    if (az === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  for (let az = 360; az >= 0; az -= 2) ctx.lineTo(...pos(az, 0));
  ctx.closePath();
  ctx.fill('evenodd');

  ctx.strokeStyle = c.grid;
  ctx.lineWidth = 1;
  for (const el of [0, 30, 60]) {
    ctx.beginPath(); ctx.arc(cx, cy, r0 * (90 - el) / 90, 0, 2 * Math.PI); ctx.stroke();
  }
  ctx.fillStyle = c.muted;
  ctx.font = '11px system-ui, sans-serif';
  ctx.fillText('N', cx - 4, cy - r0 - 4);

  ctx.font = '11px system-ui, sans-serif';
  for (const s of state.satellites) {
    const [x, y] = pos(s.az, s.el);
    ctx.fillStyle = c.kind[s.kind] || c.muted;
    ctx.beginPath(); ctx.arc(x, y, 7, 0, 2 * Math.PI); ctx.fill();
    ctx.fillStyle = c.ink;
    ctx.fillText(`G${String(s.prn).padStart(2, '0')}`, x + 9, y + 4);
  }
}
