// Film of `gnss fuse --output-outage-vertical`: PPC-Dataset Tokyo run1, 180 s without rover epochs.
// The road is drawn straight, x = distance driven; heights are to scale and come from the results.
import * as THREE from '/web/vendor/three/three.min.js';
import { makeCar } from '/web/js/attitudeview.js';

const D = await (await fetch('/data/film.json')).json();
const FPS = 30, END = 32; // seconds
const ORANGE = '#c2491d', TEAL = '#00897b', INK = '#26282b', SOFT = '#5d5f60', PAPER = '#fffdf8', SKY = 0xe9e5dc;
const N = D.s.length, LAST = D.end - D.begin;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const ease = (x) => { const u = clamp(x, 0, 1); return u * u * (3 - 2 * u); };
const mix = (a, b, u) => a + (b - a) * u;
// heights of the road by distance, a little smoothed
const S0 = -160, S1 = D.s[N - 1] + 160, STEP = 1;
const roadH = (() => {
  const raw = []; let i = 0;
  for (let s = S0; s <= S1; s += STEP) { while (i < N - 2 && D.s[i + 1] < s) i += 1; const u = clamp((s - D.s[i]) / Math.max(1e-6, D.s[i + 1] - D.s[i]), 0, 1); raw.push(mix(D.h[i], D.h[i + 1], u)); }
  return raw.map((_, k) => { const a = raw.slice(Math.max(0, k - 6), k + 7); return a.reduce((x, y) => x + y) / a.length; });
})();
const road = (s) => { const k = clamp((s - S0) / STEP, 0, roadH.length - 1.001); const i = Math.floor(k); return mix(roadH[i], roadH[i + 1], k - i); };
// ground beside the bridge: the straight line between the feet of its ramps
const [B0, B1] = [930, 1345];
const ground = (s) => (s > B0 && s < B1 ? Math.min(road(s), mix(road(B0), road(B1), (s - B0) / (B1 - B0))) : road(s));
const BASE = 24;
const at = (t) => { // seconds from the begin of the outage
  const k = clamp((t + D.begin - D.t0) / D.dt, 0, N - 1.001), i = Math.floor(k), u = k - i;
  const m = (c) => mix(c[i], c[i + 1], u); const near = (c) => c[t < LAST ? Math.min(Math.round(k), Math.floor((D.end - D.t0) / D.dt) - 1) : Math.ceil(k) + 1];
  const back = t >= LAST || t < 0 || t > LAST - 2 * D.dt;
  return { s: m(D.s), v: m(D.v), without: back ? near(D.without) : m(D.without), with: back ? near(D.with) : m(D.with) };
};
// film second -> second of the outage: hook | begin, faster and faster, bridge, fast, end
const KEYS = [[4, -3, 1], [8, 1, 1], [13.5, 96, 3], [20, 115.5, 3], [22.5, 175.5, 1], [END + 1, 175.5 + END + 1 - 22.5, 1]];
const when = (f) => {
  if (f < 4) return 143.5 + f;
  const i = KEYS.findIndex((k, n) => f < KEYS[n + 1][0]); const [a, b] = [KEYS[i], KEYS[i + 1]]; const h = b[0] - a[0], u = (f - a[0]) / h;
  return (2 * u ** 3 - 3 * u * u + 1) * a[1] + (u ** 3 - 2 * u * u + u) * h * a[2] + (3 * u * u - 2 * u ** 3) * b[1] + (u ** 3 - u * u) * h * b[2];
};
const rateAt = (f) => (when(f + 0.02) - when(f)) / 0.02;

// ---------------------------------------------------------------- scene
const gl = document.createElement('canvas');
const renderer = new THREE.WebGLRenderer({ canvas: gl, antialias: true, preserveDrawingBuffer: true });
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene(); scene.background = new THREE.Color(SKY); scene.fog = new THREE.Fog(SKY, 70, 260);
const camera = new THREE.PerspectiveCamera(30, 16 / 9, 1, 600);
scene.add(new THREE.HemisphereLight(0xffffff, 0xd8cfc2, 1.75));
const sun = new THREE.DirectionalLight(0xfff0d8, 2.3); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -60, right: 60, top: 45, bottom: -45, near: 5, far: 180 }); sun.shadow.bias = -0.0005; sun.shadow.normalBias = 0.06;
scene.add(sun, sun.target);
const mat = (c, more = {}) => new THREE.MeshLambertMaterial({ color: c, side: THREE.DoubleSide, ...more });
const put = (g, m, cast = true) => { const x = new THREE.Mesh(g, m); x.castShadow = cast; x.receiveShadow = true; scene.add(x); return x; };
/** A strip along the road between two lines (s) => [height, z], from a to b, only where keep(s). */
function strip(p, q, material, a = S0, b = S1, keep = () => true, step = 2, cast = false) {
  const pos = [], index = []; let n = 0, was = false;
  for (let s = a; s <= b; s += step) {
    const on = keep(s); const [y0, z0] = p(s), [y1, z1] = q(s); pos.push(s, y0, z0, s, y1, z1);
    if (on && was) index.push(n - 2, n - 1, n, n, n - 1, n + 1); n += 2; was = on;
  }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(index);
  const flat = g.toNonIndexed(); flat.computeVertexNormals(); return put(flat, material, cast);
}
const EDGE = 2.3, FAR = -6.2; // z of the cut face and of the far kerb; the car with the option drives at z = 0
const air = (s) => road(s) - ground(s) > 1.9; // open under the deck
const deck = 1.1;
strip((s) => [road(s), EDGE], (s) => [road(s), FAR], mat(0x8b8d8f));
for (const z of [EDGE - 0.45, FAR + 0.35]) strip((s) => [road(s) + 0.02, z], (s) => [road(s) + 0.02, z - 0.13], mat(0xf6f5f1));
strip((s) => [road(s) + 0.02, -1.9], (s) => [road(s) + 0.02, -2.03], mat(0xf6f5f1), S0, S1, (s) => ((Math.floor(s) % 10) + 10) % 10 < 5, 1);
strip((s) => [road(s) + 0.16, FAR], (s) => [road(s) + 0.16, FAR - 2.6], mat(0xf1eee7)); strip((s) => [road(s), FAR], (s) => [road(s) + 0.16, FAR], mat(0xdcd8cf));
strip((s) => [road(s) + 0.16, FAR - 2.6], (s) => [ground(s) - 0.05, FAR - 2.7 - 1.3 * (road(s) - ground(s)) * (air(s) ? 0 : 1)], mat(0xe4dfd3), S0, S1, (s) => !air(s));
strip((s) => [ground(s) - 0.05, air(s) ? EDGE : FAR - 2.5], (s) => [ground(s) - 0.05, -140], mat(0xe6e2d8));
strip((s) => [road(s) - deck, EDGE], (s) => [road(s) - deck, FAR - 2.6], mat(0xd8d3c8), S0, S1, air);
strip((s) => [road(s) + 0.16, FAR - 2.6], (s) => [road(s) - deck, FAR - 2.6], mat(0xe9e5dc), S0, S1, air);
// the cut face: road, then layers of earth
strip((s) => [road(s), EDGE], (s) => [road(s) - 0.35, EDGE], mat(0x6d6f71));
strip((s) => [road(s) - 0.35, EDGE], (s) => [road(s) - deck, EDGE], mat(0xf0ece3), S0, S1, air);
const LAYERS = [[0.35, 0xe3cfae], [2.4, 0xd6b98f], [5.2, 0xc6a276], [8.4, 0xb58d63], [12, 0xa27a54], [99, 0]];
const wave = (s, d, k) => (d < 1 || d > 90 ? 0 : 0.35 * Math.sin(s / (17 + 3 * k) + k) + 0.18 * Math.sin(s / 6.1 + 2 * k));
for (let k = 0; k < LAYERS.length - 1; k += 1) {
  const [d0, color] = LAYERS[k], [d1] = LAYERS[k + 1];
  const top = (s) => { const y = ground(s) - d0 - wave(s, d0, k); return k ? y : air(s) ? ground(s) : road(s) - 0.35; };
  strip((s) => [top(s), EDGE], (s) => [Math.max(BASE, ground(s) - d1 - wave(s, d1, k + 1)), EDGE], mat(color));
}
strip(() => [BASE, EDGE], () => [BASE, 200], mat(0xe6e1d7));
let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
/** Copies of one shape as a single mesh: list of [place, size, colour]. */
function many(shape, list, color, cast = true) {
  const g0 = shape.index ? shape.toNonIndexed() : shape; const [q, m] = [g0.attributes.position, g0.attributes.normal]; const n = q.count;
  const [pos, nor, col] = [new Float32Array(3 * n * list.length), new Float32Array(3 * n * list.length), new Float32Array(3 * n * list.length)]; let o = 0;
  for (const [p, k, c] of list) {
    const rgb = new THREE.Color(c ?? color);
    for (let i = 0; i < n; i += 1, o += 3) {
      const u = [m.getX(i) / k[0], m.getY(i) / k[1], m.getZ(i) / k[2]], l = Math.hypot(...u);
      pos.set([q.getX(i) * k[0] + p[0], q.getY(i) * k[1] + p[1], q.getZ(i) * k[2] + p[2]], o); nor.set([u[0] / l, u[1] / l, u[2] / l], o); col.set([rgb.r, rgb.g, rgb.b], o);
    }
  }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  return put(g, new THREE.MeshLambertMaterial({ color: 0xffffff, vertexColors: true }), cast);
}
{ // stones in the earth
  const list = [];
  for (let i = 0; i < 700; i += 1) { const s = mix(S0, S1, rnd()), r = 0.05 + 0.13 * rnd() ** 2; list.push([[s, ground(s) - 1.2 - 13 * rnd(), EDGE], [r * 1.4, r, 0.05], [0xefe0c6, 0xb99467, 0x94704c][i % 3]]); }
  many(new THREE.SphereGeometry(1, 12, 8), list, 0, false);
}
{ // piers, rail, lamps, trees, houses: made up
  for (let s = B0; s < B1; s += 24) if (road(s) - ground(s) > 2.2) { const h = road(s) - deck - ground(s) + 0.1; const p = put(new THREE.BoxGeometry(1.5, h, 7), mat(0xdfdacf)); p.position.set(s, ground(s) + h / 2, -2.4); }
  const rail = mat(0xf7f5f0); strip((s) => [road(s) + 1.1, FAR - 2.5], (s) => [road(s) + 0.98, FAR - 2.5], rail, S0, S1, air, 2, true); strip((s) => [road(s) + 0.7, FAR - 2.5], (s) => [road(s) + 0.62, FAR - 2.5], rail, S0, S1, air, 2, true);
  const pole = [], arm = [], trunk = [], crown = [], house = [], win = [], posts = [];
  for (let s = S0; s < S1; s += 32) { const y = road(s) + 0.16; pole.push([[s, y + 3.2, FAR - 0.5], [0.075, 6.4, 0.075]]); arm.push([[s, y + 6.4, FAR + 0.5], [0.24, 0.1, 2.1]]); }
  for (let s = S0; s < S1; s += 2) if (air(s)) posts.push([[s, road(s) + 0.6, FAR - 2.5], [0.05, 1, 0.05]]);
  for (let s = S0; s < S1; s += 8 + 9 * rnd()) if (road(s) - ground(s) < 0.6) { const y = road(s) + 0.1, r = 1.3 + 0.8 * rnd(); trunk.push([[s, y + 1.1, FAR - 1.7], [0.12, 2.2, 0.12]]); crown.push([[s, y + 2.2 + r * 0.8, FAR - 1.7], [r, r * 1.1, r], [0xa9bf95, 0xb7c9a2, 0x9bb48a][Math.floor(3 * rnd())]]); }
  for (let row = 0; row < 3; row += 1) for (let s = S0; s < S1;) {
    const w = 11 + 15 * rnd(), h = (6 + 15 * rnd() ** 1.6) * (1 + 0.45 * row), d = 10 + 7 * rnd(), z = FAR - 9 - row * 24 - d / 2 - 3 * rnd(); const g = ground(s + w / 2);
    if (row || road(s) - ground(s) < 1 && road(s + w) - ground(s + w) < 1) {
      house.push([[s + w / 2, g + h / 2 - 0.3, z], [w, h, d], [0xfaf7f0, 0xf3ede1, 0xeee9df, 0xf6efe6][Math.floor(4 * rnd())]]);
      if (row < 2) for (let y = 1.9; y < h - 1.6; y += 3.1) for (let x = 1.7; x < w - 1.4; x += 2.7) win.push([[s + x, g + y, z + d / 2], [1.35, 1.5, 0.12]]);
    }
    s += w + 2 + 5 * rnd();
  }
  const cube = new THREE.BoxGeometry(1, 1, 1), tube = new THREE.CylinderGeometry(1, 1, 1, 10);
  many(tube, pole, 0xb9b8b3); many(cube, arm, 0xb9b8b3); many(tube, trunk, 0x9b8468); many(new THREE.SphereGeometry(1, 18, 12), crown); many(cube, house); many(cube, win, 0xb8c4c9, false); many(cube, posts, 0xf7f5f0);
}
// the two cars and where they have been
const cars = { without: makeCar(new THREE.Color(ORANGE)), with: makeCar(new THREE.Color(TEAL)) };
const LANE = { without: EDGE + 0.25, with: 0 };
scene.add(cars.without, cars.with);
const trails = {};
for (const [n, color, z] of [['without', ORANGE, EDGE + 0.07], ['with', TEAL, EDGE + 0.09]]) {
  const pos = [], index = [], times = []; const W2 = 0.11;
  for (let t = 0; t < LAST - 0.2; t += 0.2) { const p = at(t), y = road(p.s) + p[n]; const k = times.length; pos.push(p.s, y - W2, z, p.s, y + W2, z); if (k) index.push(2 * k - 2, 2 * k - 1, 2 * k, 2 * k, 2 * k - 1, 2 * k + 1); times.push(t); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(index);
  const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide })); m.frustumCulled = false; scene.add(m); trails[n] = [m, times];
}
const slope = (s) => Math.atan2(road(s + 1.5) - road(s - 1.5), 3);
function pose(car, s, y, z) { const a = slope(s), [c, k] = [Math.cos(a), Math.sin(a)]; car.matrix.set(c, -k, 0, s, k, c, 0, y + 0.03, 0, 0, 1, z, 0, 0, 0, 1); }
const gauge = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial({ color: ORANGE })); scene.add(gauge);
const capT = gauge.clone(), capB = gauge.clone(); scene.add(capT, capB);

function shoot(f, W, H, pad) {
  const t = when(f), p = at(t), y = road(p.s);
  pose(cars.without, p.s, y + p.without, LANE.without); pose(cars.with, p.s, y + p.with, LANE.with);
  // side by side while they are equal: the orange one comes to the cut as it sinks
  for (const [m, times] of Object.values(trails)) { const n = t < 0 ? 0 : t >= LAST ? times.length : times.findIndex((q) => q > t); m.geometry.setDrawRange(0, 6 * Math.max(0, (n < 0 ? times.length : n) - 1)); }
  const drop = -p.without; const show = drop > 1.2; gauge.visible = capT.visible = capB.visible = show;
  const gx = p.s + 3.1; const lw = 0.09;
  if (show) { const top = road(gx), low = y + p.without; gauge.scale.set(lw, top - low, lw); gauge.position.set(gx, (top + low) / 2, EDGE + 0.5); capT.scale.set(1, lw, lw); capT.position.set(gx, top, EDGE + 0.5); capB.scale.set(1, lw, lw); capB.position.set(gx, low, EDGE + 0.5); }
  const c = cam(f, t); const look = new THREE.Vector3(p.s + c.ahead, y + c.up, 0);
  const [a, e] = [c.az * Math.PI / 180, c.el * Math.PI / 180];
  camera.aspect = W / H; camera.setViewOffset(W, H, 0, (pad[1] - pad[0]) / 2, W, H); camera.updateProjectionMatrix();
  camera.position.copy(look).add(new THREE.Vector3(Math.cos(a) * Math.cos(e), Math.sin(e), Math.sin(a) * Math.cos(e)).multiplyScalar(c.dist)); camera.lookAt(look);
  sun.target.position.set(p.s, y - 3, 0); sun.position.set(p.s + 26, y + 58, 48);
  renderer.render(scene, camera); return { t, p, y, gx };
}
/** Camera by film second: [f, azimuth (90 looks straight at the cut), elevation, least distance]; it steps back until both cars fit. */
const CAM = [[0, 58, 7, 20], [4, 72, 8, 20], [4.0001, 52, 10, 17], [8, 66, 9, 18], [13.5, 78, 8, 26], [17, 62, 7, 30], [20, 72, 8, 30], [22.5, 84, 8, 30], [32, 62, 8, 30]];
function cam(f, t) {
  const i = Math.max(0, CAM.findIndex((k, n) => n === CAM.length - 1 || f < CAM[n + 1][0])); const [a, b] = [CAM[i], CAM[Math.min(CAM.length - 1, i + 1)]]; const u = ease((f - a[0]) / Math.max(1e-6, b[0] - a[0])); const m = a.map((x, k) => mix(x, b[k], u));
  const p = at(clamp(t, 0, LAST - 0.15)); const [low, high] = [Math.min(0, p.without) - 1.5, Math.max(0, p.with) + 1.9];
  return { az: m[1], el: m[2], dist: Math.max(m[3], ((high - low) * 1080) / 575 / 0.536), up: (high + low) / 2, ahead: 1.2 };
}

// ---------------------------------------------------------------- writing
const FONT = '"IPAPGothic","IPAGothic",sans-serif'; let ctx;
const write = (text, x, y, size, { color = INK, bold = false, align = 'left', max } = {}) => { ctx.font = `${size}px Inter,${FONT}`; ctx.fillStyle = color; ctx.textAlign = align; if (bold) { ctx.strokeStyle = color; ctx.lineWidth = size * 0.035; ctx.lineJoin = 'round'; ctx.strokeText(text, x, y, max); } ctx.fillText(text, x, y, max); };
const card = (x, y, w, h, r = 22) => { ctx.save(); ctx.shadowColor = 'rgba(60,50,30,.18)'; ctx.shadowBlur = 24; ctx.shadowOffsetY = 6; ctx.fillStyle = PAPER; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); };
const metres = (v) => `${v < -0.05 ? '−' : v > 0.05 ? '+' : ''}${Math.abs(v).toFixed(1)} m`;
const TEXT = {
  ja: {
    captions: [['衛星が途絶えると、計算上の車は沈んでいく', '高さのずれは実寸'], ['同じ走行を、2つの設定で計算', '衛星が届く間は、どちらも道の上'],
      ['センサーだけで進むと、高さがずれていく', ''], ['橋を越えても、ずれは戻らない', ''], ['衛星なしで、3分', ''], ['衛星が戻ると、元の高さへ', '']],
    seconds: (n) => `${n}秒`, begin: '途絶', lost: (n) => `衛星 途絶 ${n}秒`, received: '衛星 受信中', rate: (n) => `${n}倍速`,
    error: '道からの高さのずれ', without: '設定なし', with: '高さを保つ設定',
    check: '180秒の途絶 139か所での、高さのずれ（中央値）', note: ['ほかの18走行で判定した結果。', 'この動画は、効果が大きい例です'],
    foot: ['途絶は、衛星データを抜いて人工的に作ったもの。車は2台とも正しい水平位置に描画（計算の水平位置は、どちらも最大11 mずれる）。',
      '道はまっすぐに伸ばし、街・橋脚・地面の中は模型。  データ: PPC-Dataset 東京 run1（© 2025 Taro Suzuki、MIT）を libgnss++ で計算'],
  },
  en: {
    captions: [['Without satellites, the computed car sinks', 'Height errors are to scale'], ['One drive, computed with two settings', 'With satellites, both stay on the road'],
      ['On its sensors alone, the height drifts', ''], ['The error stays after the bridge', ''], ['Three minutes without satellites', ''], ['Satellites return, and so does the height', '']],
    seconds: (n) => `${n} s`, begin: 'lost', lost: (n) => `Satellites lost ${n} s`, received: 'Satellites received', rate: (n) => `${n}× speed`,
    error: 'Height error against the road', without: 'without option', with: 'with option',
    check: 'Median height error in 139 outages of 180 s', note: ['Measured on 18 other drives.', 'This film shows a large effect.'],
    foot: ['The outage is artificial: satellite data taken out of the recording. Both cars are drawn at the true horizontal position; the results are up to 11 m off there.',
      'Road drawn straight; town, piers and earth are made up.  Data: PPC-Dataset Tokyo run1 (© 2025 Taro Suzuki, MIT), solved with libgnss++'],
  },
}[new URLSearchParams(window.location.search).get('lang') || 'ja'];
const CAPTIONS = [[0, 4], [4, 8], [8, 13.5], [13.5, 22.8], [22.8, 27], [27, 99]].map((c, i) => [...c, ...TEXT.captions[i]]);
function chart(x, y, w, h, t) {
  const [a, b, lo, hi] = [0, LAST, 30, 48.5]; const X = (q) => x + ((q - a) / (b - a)) * w, Y = (v) => y + h - 34 - ((v - lo) / (hi - lo)) * (h - 44);
  for (const m of [0, 60, 120, 180]) { ctx.strokeStyle = '#e8e4da'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(X(m), y + 6); ctx.lineTo(X(m), y + h - 34); ctx.stroke(); write(m ? TEXT.seconds(m) : TEXT.begin, X(m), y + h - 4, 24, { color: SOFT, align: m === 180 ? 'right' : m ? 'center' : 'left' }); }
  const line = (fn, until, color, width) => { ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = 'round'; ctx.beginPath(); for (let q = 0; q <= Math.min(until, LAST - 0.11); q += 0.5) ctx.lineTo(X(q), Y(fn(at(q)))); ctx.stroke(); };
  line((p) => road(p.s), LAST, '#a5a6a5', 9); const u = clamp(t, 0, LAST - 0.11);
  if (t > 0) for (const [n, c] of [['without', ORANGE], ['with', TEAL]]) { line((p) => road(p.s) + p[n], u, c, 5); const p = at(u); ctx.fillStyle = c; ctx.beginPath(); ctx.arc(X(u), Y(road(p.s) + p[n]), 9, 0, 7); ctx.fill(); }
}
let acc, actx;
export function frame(i, W = 1920, H = 1080) {
  const f = i / FPS, out = document.querySelector('#c');
  if (out.width !== W) { out.width = W; out.height = H; acc = new OffscreenCanvas(W, H); actx = acc.getContext('2d'); renderer.setPixelRatio(1); renderer.setSize(W, H, false); }
  ctx = out.getContext('2d'); const pad = [190, 310];
  const rate = rateAt(f), speed = at(when(f)).v * rate; const n = clamp(Math.ceil(speed / 9), 1, 10); let r;
  for (let k = 0; k < n; k += 1) { r = shoot(f + ((k / n) * 0.55) / FPS, W, H, pad); actx.globalAlpha = 1 / (k + 1); actx.drawImage(gl, 0, 0); }
  ctx.globalAlpha = 1; ctx.drawImage(acc, 0, 0); const { t, p, y, gx } = r;
  const spot = (x, yy, z) => { const q = new THREE.Vector3(x, yy, z).project(camera); return [(q.x + 1) / 2 * W, (1 - q.y) / 2 * H]; };
  if (-p.without > 1.2) { // the depth, at the gauge
    const [gx1, gy1] = spot(gx, y + p.without / 2, EDGE + 0.5); const text = `${(-p.without).toFixed(1)} m`; const size = 62; ctx.font = `${size}px Inter,${FONT}`; const w = ctx.measureText(text).width; card(gx1 + 26, gy1 - 48, w + 40, 88, 16); write(text, gx1 + 46, gy1 + 18, size, { color: ORANGE, bold: true });
  }
  { const g = ctx.createLinearGradient(0, 0, 0, 250); g.addColorStop(0, 'rgba(233,229,220,.96)'); g.addColorStop(0.6, 'rgba(233,229,220,.72)'); g.addColorStop(1, 'rgba(233,229,220,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 250); }
  const [from, to, l1, l2] = CAPTIONS.find((c) => f >= c[0] && f < c[1]);
  ctx.globalAlpha = Math.min(f < 0.5 ? 1 : ease((f - from) / 0.35), to > 90 ? 1 : ease((to - f) / 0.3)); write(l1, 70, 116, 62, { bold: true }); if (l2) write(l2, 72, 178, 38, { color: SOFT }); ctx.globalAlpha = 1;
  // state of the satellites
  const lost = t >= 0 && t < LAST; const label = lost ? TEXT.lost(Math.floor(t)) : TEXT.received; ctx.font = `36px Inter,${FONT}`; const lw = ctx.measureText(TEXT.lost(180)).width + 110; card(W - lw - 50, 58, lw, 74, 37); ctx.fillStyle = lost ? '#b3261e' : '#3b8f4f'; ctx.beginPath(); ctx.arc(W - lw - 8, 95, 12, 0, 7); ctx.fill(); write(label, W - lw + 18, 108, 36, { bold: true, color: lost ? '#b3261e' : INK });
  if (rate > 1.6) write(TEXT.rate(Math.round(rate)), W - 60, 184, 34, { align: 'right', color: SOFT, bold: true });
  // card
  const [cx, cy, cw, ch] = [40, H - 312, W - 80, 224]; const stats = ease((f - 28) / 0.5); card(cx, cy, cw, ch);
  ctx.globalAlpha = 1 - stats;
  if (stats < 1) {
    write(TEXT.error, cx + 40, cy + 46, 28, { color: SOFT });
    for (const [k, n2, c, name] of [[0, 'without', ORANGE, TEXT.without], [1, 'with', TEAL, TEXT.with]]) { const yy = cy + 112 + 78 * k; ctx.fillStyle = c; ctx.beginPath(); ctx.roundRect(cx + 40, yy - 32, 14, 42, 5); ctx.fill(); write(name, cx + 72, yy, 34); write(metres(p[n2]), cx + 590, yy + 8, 68, { bold: true, color: c, align: 'right' }); }
    chart(cx + 680, cy + 16, cw - 730, ch - 28, t);
  }
  if (stats > 0) {
    ctx.globalAlpha = stats; write(TEXT.check, cx + 50, cy + 54, 34, { color: SOFT });
    write('2.9 m', cx + 330, cy + 172, 108, { bold: true, color: ORANGE, align: 'center' }); write('→', cx + 620, cy + 164, 76, { color: SOFT, align: 'center' }); write('0.6 m', cx + 900, cy + 172, 108, { bold: true, color: TEAL, align: 'center' });
    write(TEXT.note[0], cx + 1160, cy + 122, 32, { color: SOFT }); write(TEXT.note[1], cx + 1160, cy + 168, 32, { color: SOFT });
  }
  ctx.globalAlpha = 1; ctx.fillStyle = 'rgba(233,229,220,.9)'; ctx.fillRect(0, H - 76, W, 76);
  TEXT.foot.forEach((line, k) => write(line, W / 2, H - 45 + 31 * k, 23, { color: SOFT, align: 'center', max: W - 60 }));
  const veil = Math.max(0, 1 - Math.abs(f - 4) / 0.3); if (veil) { ctx.globalAlpha = veil; ctx.fillStyle = '#e9e5dc'; ctx.fillRect(0, 0, W, H); ctx.globalAlpha = 1; }
  return out.toDataURL('image/jpeg', 0.95);
}
window.frame = frame; window.ready = true;
