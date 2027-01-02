// 3D scene and charts of the attitude viewer (attitude.html): a plain scale
// model in daylight, the same car as in scripts/promo/model/scenes.js.

import * as THREE from '../vendor/three/three.min.js';
import { bodyAxes, lastAtOrBefore } from './attitude_data.js';

const RAD = Math.PI / 180;
const GROUND = 0xe6e1d7;
/** East, north, up (m) to the axes of the drawing: x east, y up, z south. */
const enu = (v) => new THREE.Vector3(v[0], v[2], -v[1]);
const smooth = (x, a, b) => { const u = Math.min(1, Math.max(0, (x - a) / (b - a))); return u * u * (3 - 2 * u); };
const flat = (color, more = {}) => new THREE.MeshLambertMaterial({ color, side: THREE.DoubleSide, ...more });

// ---------------------------------------------------------------- car
/** Smooth curve through stations [x, value, ...]. */
function along(stations, x) {
  let i = 0;
  while (i < stations.length - 2 && x > stations[i + 1][0]) i += 1;
  const [a, b, c, d] = [stations[Math.max(0, i - 1)], stations[i], stations[i + 1], stations[Math.min(stations.length - 1, i + 2)]];
  const h = c[0] - b[0];
  const u = (x - b[0]) / h;
  return b.map((_, k) => {
    if (!k) return x;
    const m0 = ((c[k] - a[k]) / (c[0] - a[0])) * h;
    const m1 = ((d[k] - b[k]) / (d[0] - b[0])) * h;
    return (2 * u ** 3 - 3 * u * u + 1) * b[k] + (u ** 3 - 2 * u * u + u) * m0 + (3 * u * u - 2 * u ** 3) * c[k] + (u ** 3 - u * u) * m1;
  });
}

/** Skin over cross sections of `m` points each, closed at both ends. */
function loft(sections, m) {
  const pos = sections.flat(2);
  const index = [];
  for (let i = 0; i < sections.length - 1; i += 1) {
    for (let j = 0; j < m; j += 1) {
      const [a, b] = [i * m + j, i * m + ((j + 1) % m)];
      index.push(a, a + m, b, b, a + m, b + m);
    }
  }
  for (const [k, first] of [[0, true], [sections.length - 1, false]]) {
    const centre = pos.length / 3;
    pos.push(...[0, 1, 2].map((c) => sections[k].reduce((sum, p) => sum + p[c] / m, 0)));
    for (let j = 0; j < m; j += 1) {
      const [a, b] = [k * m + j, k * m + ((j + 1) % m)];
      index.push(centre, ...(first ? [a, b] : [b, a]));
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(index);
  g.computeVertexNormals();
  const n = g.attributes.normal;
  for (let i = 0; i < n.count; i += 1) if (!(n.getX(i) ** 2 + n.getY(i) ** 2 + n.getZ(i) ** 2 > 0.5)) n.setXYZ(i, 0, 1, 0);
  return g;
}

const BODY = [[-2.2, 0.66, 0.42, 0.86], [-2.12, 0.78, 0.32, 1], [-1.75, 0.86, 0.24, 1.04], [-1, 0.89, 0.2, 1], [0, 0.895, 0.2, 0.97], [0.95, 0.89, 0.2, 0.94],
  [1.55, 0.875, 0.22, 0.89], [2, 0.82, 0.27, 0.82], [2.15, 0.74, 0.33, 0.75], [2.22, 0.62, 0.4, 0.68]]; // x, half width, bottom, top
const ROOF = [[-1.95, 0], [-1.55, 0.24], [-1.05, 0.44], [-0.5, 0.5], [0, 0.485], [0.35, 0.42], [0.75, 0.22], [1.15, 0]]; // x, height over the body

/** Colours of the result shown and of those laid over it. */
export const COLORS = ['#26282b', '#c2491d', '#00897b'];

/** A car 4.4 m long: x forward, y up, z right, the road at y = 0. */
export function makeCar(color = 0xfafafa, opacity = 1) {
  const car = new THREE.Group();
  const ring = 48;
  const steps = 48;
  const curve = (v, power) => Math.sign(v) * Math.abs(v) ** power;
  const body = Array.from({ length: steps + 1 }, (_, i) => {
    const x = -2.2 + (4.42 * i) / steps;
    const [, w, low, high] = along(BODY, x);
    return Array.from({ length: ring }, (__, j) => {
      const a = (2 * Math.PI * j) / ring;
      const y = (low + high) / 2 + (curve(Math.sin(a), 2 / 4.6) * (high - low)) / 2;
      return [x, y, curve(Math.cos(a), 2 / 4.6) * w * (1 - 0.06 * smooth(y, 0.62, 1.05))];
    });
  });
  const cabin = Array.from({ length: steps + 1 }, (_, i) => {
    const x = -1.95 + (3.1 * i) / steps;
    const h = Math.max(0.004, along(ROOF, x)[1]);
    return Array.from({ length: ring }, (__, j) => {
      const a = (Math.PI * j) / (ring - 1);
      const y = 0.93 + Math.abs(Math.sin(a)) ** (2 / 3.4) * h;
      return [x, y, curve(Math.cos(a), 2 / 3.4) * (0.8 - (0.19 * (y - 0.93)) / 0.5)];
    });
  });
  const material = (c, roughness, more = {}) => new THREE.MeshPhysicalMaterial({
    color: c, roughness, side: THREE.DoubleSide, transparent: opacity < 1, opacity, ...more,
  });
  const add = (geometry, m, at) => {
    const x = new THREE.Mesh(geometry, m);
    if (at) x.position.set(...at);
    x.castShadow = true;
    x.receiveShadow = true;
    car.add(x);
  };
  const paint = material(color, 0.42, { clearcoat: 0.6, clearcoatRoughness: 0.25 });
  add(loft(body, ring), paint);
  const top = loft(cabin, ring);
  const [n, q, rgb] = [top.attributes.normal, top.attributes.position, []];
  for (let i = 0; i < n.count; i += 1) { // roof in the colour of the body, the rest glass
    const roof = smooth(Math.abs(n.getY(i)), 0.86, 0.9) * smooth(q.getY(i), 1.28, 1.33);
    const c = new THREE.Color(color).lerp(new THREE.Color(0x20262c), 1 - roof);
    rgb.push(c.r, c.g, c.b);
  }
  top.setAttribute('color', new THREE.Float32BufferAttribute(rgb, 3));
  add(top, material(0xffffff, 0.22, { vertexColors: true, clearcoat: 0.5 }));
  const disc = (r, width, m, at) => { const c = new THREE.CylinderGeometry(r, r, width, 36); c.rotateX(Math.PI / 2); add(c, m, at); };
  const ball = (size, m, at) => { const b = new THREE.SphereGeometry(1, 20, 12); b.scale(...size); add(b, m, at); };
  const [arch, tyre, rim] = [material(0x191b1d, 0.95), material(0x24272a, 0.8), material(0xc9cdd0, 0.35, { metalness: 0.3 })];
  for (const s of [-1, 1]) {
    for (const x of [-1.36, 1.36]) {
      disc(0.38, 0.05, arch, [x, 0.36, s * 0.872]);
      disc(0.325, 0.2, tyre, [x, 0.325, s * 0.81]);
      disc(0.215, 0.21, rim, [x, 0.325, s * 0.812]);
    }
    ball([0.1, 0.055, 0.17], material(0xfffdf5, 0.2, { emissive: 0xfff4da, emissiveIntensity: 0.5 }), [2.07, 0.7, s * 0.58]);
    ball([0.05, 0.05, 0.2], material(0xb03028, 0.3), [-2.17, 0.86, s * 0.52]);
    ball([0.09, 0.07, 0.1], paint, [0.72, 1, s * 0.93]);
  }
  car.matrixAutoUpdate = false;
  return car;
}

// ---------------------------------------------------------------- road
/** Pull a cross section [[to the right, height], ...] along the points of a line. */
function sweep(points, section) {
  const pos = [];
  const index = [];
  const m = section.length;
  points.forEach((p, i) => {
    const [a, b] = [points[Math.max(0, i - 1)], points[Math.min(points.length - 1, i + 1)]];
    const d = b.clone().sub(a).setY(0).normalize();
    for (const [s, h] of section) pos.push(p.x - d.z * s, p.y + h, p.z + d.x * s);
    if (i) for (let j = 0, k = (i - 1) * m; j < m - 1; j += 1) index.push(k + j, k + j + 1, k + j + m, k + j + 1, k + j + m + 1, k + j + m);
  });
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(index);
  const facets = g.toNonIndexed();
  facets.computeVertexNormals();
  return facets;
}

const HALF_LANE = 1.75;
/** The dash pattern may not slide along when the road is rebuilt, so dashes hang on the point number. */
function roadMeshes(points, first) {
  const w = HALF_LANE + 1.5;
  const out = [
    [sweep(points, [[-w - 0.7, -0.4], [-w - 0.7, 0.1], [-w, 0.1], [-w, 0], [w, 0], [w, 0.1], [w + 0.7, 0.1], [w + 0.7, -0.4]]), 0xf4f2ee],
    [sweep(points, [[-w, 0.015], [w, 0.015]]), 0x8d8f90],
  ];
  for (const s of [-HALF_LANE, HALF_LANE]) {
    const dashes = [];
    for (let i = (6 - (first % 6)) % 6; i < points.length - 3; i += 6) dashes.push(points.slice(i, i + 4));
    for (const d of dashes) out.push([sweep(d, [[s - 0.06, 0.03], [s + 0.06, 0.03]]), 0xf6f5f1]);
  }
  return out;
}

// ---------------------------------------------------------------- scene
const VIEWS = { behind: [180, 17, 13], side: [90, 6, 9], front: [0, 8, 9], above: [180, 62, 34] }; // degrees from the nose, elevation, distance

export function makeScene(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(GROUND);
  scene.fog = new THREE.Fog(GROUND, 60, 260);
  const camera = new THREE.PerspectiveCamera(32, 1, 1.5, 700);
  scene.add(new THREE.HemisphereLight(0xffffff, 0xd8cfc2, 1.9));
  const sun = new THREE.DirectionalLight(0xfff3e0, 2.1);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -11, right: 11, top: 11, bottom: -11, near: 5, far: 70 });
  sun.shadow.bias = -0.0006;
  sun.shadow.normalBias = 0.05;
  sun.shadow.radius = 3;
  scene.add(sun, sun.target);
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(1600, 1600), new THREE.MeshBasicMaterial({ color: GROUND }));
  ground.rotation.x = -Math.PI / 2;
  scene.add(ground);
  const stand = new THREE.Mesh(new THREE.CylinderGeometry(4.2, 4.2, 0.12, 96), flat(0xf4f2ee));
  stand.receiveShadow = true;
  scene.add(stand);
  const car = makeCar();
  const others = COLORS.slice(1).map((c) => makeCar(new THREE.Color(c), 0.62));
  scene.add(car, ...others);
  const links = COLORS.slice(1).map((color) => { // from car to car on the road
    const m = new THREE.Mesh(new THREE.BoxGeometry(1, 0.02, 1), new THREE.MeshBasicMaterial({ color }));
    scene.add(m);
    return m;
  });
  const road = new THREE.Group();
  scene.add(road);

  let drive = null;
  let built = null; // [road piece, first point, last point] now drawn
  let view = { az: 180, el: 17, dist: 13 };
  let exaggerate = 1;
  let fit = true;

  function buildRoad(time) {
    const piece = drive.roads.findIndex((r) => time >= r.t[0] - 3 && time <= r.t[r.t.length - 1] + 3);
    if (piece < 0) {
      if (built) road.clear();
      built = null;
      return;
    }
    const { t, points } = drive.roads[piece];
    const k = lastAtOrBefore(t, time);
    if (built && built[0] === piece && (k - built[1] > 60 || !built[1]) && (built[2] - k > 60 || built[2] === points.length)) return;
    for (const m of road.children) { m.geometry.dispose(); m.material.dispose(); }
    road.clear();
    const [from, to] = [Math.max(0, k - 180), Math.min(points.length, k + 180)];
    for (const [g, color] of roadMeshes(points.slice(from, to).map(enu), from)) {
      const m = new THREE.Mesh(g, flat(color));
      m.receiveShadow = true;
      road.add(m);
    }
    built = [piece, from, to];
  }

  /** Put a car at a place in the drawing, tilted as in `s`, on a road of this slope. */
  function pose(model, s, at, slope) {
    const { roll: roll0, pitch: pitch0 } = (drive && drive.mount) || { roll: 0, pitch: 0 };
    const { forward, right, up } = bodyAxes((s.roll - roll0) * exaggerate, slope + (s.pitch - pitch0 - slope) * exaggerate, s.yaw);
    const [f, r, u] = [enu(forward), enu(right), enu(up)];
    // a body tilted against the road stands on its lowest wheel
    let lift = -1;
    for (const x of [-1.36, 1.36]) for (const z of [-0.85, 0.85]) lift = Math.max(lift, x * Math.sin(slope * RAD) - (x * f.y + z * r.y));
    model.matrix.set(f.x, u.x, r.x, at.x, f.y, u.y, r.y, at.y + 0.02 + lift, f.z, u.z, r.z, at.z, 0, 0, 0, 1);
  }

  /** Draw the moment `s` of drive.at(), with up to two others ([state or null, ...]); `calmYaw` turns the camera. `film`: { size, top, right, bottom }, the pixels
   *  to draw instead of the canvas' own and how many of them along the edges are written over. */
  function draw(s, calmYaw, over = [], film = null) {
    const [width, height] = film?.size || [canvas.clientWidth, canvas.clientHeight];
    const ratio = film ? 1 : Math.min(2, window.devicePixelRatio || 1);
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      renderer.setPixelRatio(ratio);
      renderer.setSize(width, height, false);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
    }
    const { top, right, bottom } = film || { top: 0, right: 0, bottom: 0 };
    camera.setViewOffset(width, height, right / 2, (bottom - top) / 2, width, height); // the middle of what stays free
    if (drive) buildRoad(s.time);
    const at = enu(s.place);
    pose(car, s, at, s.slope ?? 0);
    const shown = [];
    others.forEach((model, i) => {
      const o = over[i];
      model.visible = Boolean(o);
      links[i].visible = false;
      if (!o) return;
      const near = drive.roadNear(o.place);
      const to = near ? enu([o.place[0], o.place[1], near.height]) : enu(o.place);
      pose(model, o, to, near ? near.slope : 0);
      shown.push(to);
      const flatWay = Math.hypot(to.x - at.x, to.z - at.z);
      if (flatWay < 5) return; // the cars touch: no room for a line
      const way = to.clone().sub(at);
      links[i].visible = true;
      links[i].position.copy(at).addScaledVector(way, 0.5).add(new THREE.Vector3(0, 0.12, 0));
      links[i].rotation.set(0, 0, 0);
      links[i].lookAt(to.clone().add(new THREE.Vector3(0, 0.12, 0)));
      links[i].scale.set(1, 1, way.length()); // the width follows the camera below
    });
    stand.visible = !drive || !drive.roads.length;
    stand.position.set(at.x, at.y - 0.06, at.z);
    ground.position.set(at.x, at.y - 9, at.z);
    const look = at.clone().add(new THREE.Vector3(0, 0.75, 0));
    // step back until the cars laid over fit; from 120 m on they would be dots, so come back to the white car
    let apart = 0;
    if (fit) for (const p of shown) { 
      const away = p.distanceTo(at);
      const share = 1 - smooth(away, 120, 200);
      if (away * share > apart) { apart = away * share; look.copy(at).lerp(p, 0.5 * share); look.y += 0.75; }
    }
    const wide = smooth(apart, 4, 60);
    const a = (calmYaw + view.az + 35 * wide) * RAD;
    const e = (view.el + (Math.max(view.el, 38) - view.el) * wide) * RAD;
    // a tall picture needs a longer distance to hold the car
    const d = Math.max(view.dist, 6 + apart * 1.55) * Math.max(1, 1.25 / camera.aspect)
      * (width > height ? 1 + wide * (height / (height - top - bottom) - 1) : 1);
    for (const l of links) l.scale.x = 0.006 * d;
    camera.position.copy(look).add(new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(d));
    camera.lookAt(look);
    scene.fog.near = 50 + d * 2;
    scene.fog.far = 230 + d * 3;
    sun.position.copy(at).add(new THREE.Vector3(12, 27, 15));
    sun.target.position.copy(at);
    renderer.render(scene, camera);
  }

  return {
    draw,
    car, // things added to it move along (scripts/promo/mounting_pitch)
    camera,
    setDrive(next) { drive = next; built = null; road.clear(); },
    setView(name) { const [az, el, dist] = VIEWS[name]; view = { az, el, dist }; },
    setFit(on) { fit = on; },
    setExaggeration(times) { exaggerate = times; },
    turn(dx, dy) { view.az -= dx * 0.4; view.el = Math.min(85, Math.max(2, view.el + dy * 0.3)); },
    zoom(factor) { view.dist = Math.min(90, Math.max(5, view.dist * factor)); },
    get view() { return view; },
  };
}

// ---------------------------------------------------------------- charts
const INK = '#5d5f60';
const GRID = '#e3dfd6';

/** Step of the value axis: 1, 2 or 5 times a power of ten, about three lines. */
export function niceStep(range) {
  const p = 10 ** Math.floor(Math.log10(range / 3));
  return [1, 2, 5, 10].map((k) => k * p).find((s) => range / s <= 3.5);
}

/**
 * Lines over the whole drive with the moment shown. Each of `series` is
 * { t, value, sigma, color, now }: sigma (or null) draws a 1-sigma band, now is the value
 * at `time` or null.
 */
export function drawChart(canvas, { series, start, end, time, clock, unit = '°', floor = null, gap = (every) => 3 + every, mark = null }) {
  const ratio = Math.min(2, window.devicePixelRatio || 1);
  const [w, h] = [canvas.clientWidth, canvas.clientHeight];
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const box = { left: 48, right: w - 8, top: 8, bottom: h - 18 };
  let [low, high] = [Infinity, -Infinity];
  const lines = series.map((s) => {
    const [from, to] = [lastAtOrBefore(s.t, start), lastAtOrBefore(s.t, end)];
    for (let i = from; i <= to; i += 1) {
      // room for the band, but a heading not known yet (180 deg) must not flatten the lines
      const band = s.sigma && s.sigma[i] > 0 ? Math.min(s.sigma[i], 2) : 0;
      low = Math.min(low, s.value[i] - band);
      high = Math.max(high, s.value[i] + band);
    }
    // long files: one point per half pixel is enough for the line, all points count for the axis
    const every = Math.max(1, Math.floor((to - from) / (2 * (box.right - box.left))));
    const spans = [];
    for (let i = from, last = -1; i <= to; i += every) {
      if (last < 0 || s.t[i] - s.t[last] > gap(every)) spans.push([]);
      spans[spans.length - 1].push(i);
      last = i;
    }
    return { ...s, spans };
  });
  const pad = Math.max(0.5, (high - low) * 0.12);
  low = floor === null ? low - pad : floor;
  high += pad;
  const x = (at) => box.left + ((at - start) / (end - start)) * (box.right - box.left);
  const y = (v) => box.bottom - ((v - low) / (high - low)) * (box.bottom - box.top);
  ctx.font = '11px system-ui, sans-serif';
  ctx.fillStyle = INK;
  ctx.strokeStyle = GRID;
  ctx.lineWidth = 1;
  const step = niceStep(high - low);
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (let v = Math.ceil(low / step) * step; v <= high; v += step) {
    ctx.beginPath();
    ctx.moveTo(box.left, y(v));
    ctx.lineTo(box.right, y(v));
    ctx.stroke();
    ctx.fillText(`${Number(v.toFixed(3))}${unit}`, box.left - 6, y(v));
  }
  ctx.textBaseline = 'alphabetic';
  ctx.textAlign = 'left';
  ctx.fillText(clock(0), box.left, h - 4);
  ctx.textAlign = 'right';
  ctx.fillText(clock(end - start), box.right, h - 4);
  if (mark) { // { at, label }: a moment to point at
    ctx.strokeStyle = INK;
    ctx.lineWidth = 1.5;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(x(mark.at), box.top);
    ctx.lineTo(x(mark.at), box.bottom);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.strokeStyle = '#8b8a86';
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.moveTo(x(time), box.top);
  ctx.lineTo(x(time), box.bottom);
  ctx.stroke();
  ctx.save();
  ctx.beginPath();
  ctx.rect(box.left, box.top, box.right - box.left, box.bottom - box.top);
  ctx.clip();
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  for (const { t, value, sigma, color, spans } of lines) {
    ctx.fillStyle = color;
    ctx.strokeStyle = color;
    for (const s of spans) {
      if (sigma && s.every((i) => Number.isFinite(sigma[i]))) {
        ctx.globalAlpha = 0.15;
        ctx.beginPath();
        s.forEach((i) => ctx.lineTo(x(t[i]), y(value[i] + sigma[i])));
        [...s].reverse().forEach((i) => ctx.lineTo(x(t[i]), y(value[i] - sigma[i])));
        ctx.fill();
        ctx.globalAlpha = 1;
      }
      ctx.beginPath();
      s.forEach((i) => ctx.lineTo(x(t[i]), y(value[i])));
      ctx.stroke();
    }
  }
  ctx.restore();
  if (mark) {
    const left = x(mark.at) > (box.left + box.right) / 2; // the label on the wider side, on a patch over the lines
    ctx.font = '700 12px system-ui, sans-serif';
    ctx.textAlign = left ? 'right' : 'left';
    const at = x(mark.at) + (left ? -6 : 6), wide = ctx.measureText(mark.label).width;
    ctx.globalAlpha = 0.85;
    ctx.fillStyle = '#fffdf8';
    ctx.fillRect(left ? at - wide - 3 : at - 3, box.top, wide + 6, 17);
    ctx.globalAlpha = 1;
    ctx.fillStyle = INK;
    ctx.fillText(mark.label, at, box.top + 13);
  }
  for (const { color, now } of lines) {
    if (now === null) continue;
    ctx.fillStyle = color;
    ctx.strokeStyle = '#fffdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(x(time), y(now), 5, 0, 7);
    ctx.fill();
    ctx.stroke();
  }
  return box;
}
