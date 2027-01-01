// Vertical film: a drone tied down whose computed attitude tilts because its IMU takes vibration for a turn, and web/imu.html, which finds that IMU.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Recordings and attitudes come from make_data.py, pictures of the page from page_shots.cjs.
// Only the shaking is drawn larger; the computed attitude is drawn as it is.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { makeCityscape, SUN } from '../../../web/js/cityscape.js';
import { makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['固定したドローンの', 'モーターを回す'], ['動いていないのに', '「傾いた」と出る'], ['別のIMUなら', '機体に重なる'], ['見分け方は', 'CSVを置くだけ'], ['替えたIMUも', 'すぐ確かめる']],
    tag: 'シミュレーション', fast: '10倍速・揺れは強調', real: ['実際の速さ・揺れは強調', '同じ時間をもう一度'],
    shake: '揺れの強さ', shakeUnit: 'm/s²', most: '最大', off: '計算した姿勢のずれ', names: ['瞬間の値を出すIMU', '平均の値を出すIMU'],
    legend: '線の枠＝計算した姿勢（アンテナ4本＋IMU）　機体＝本当の姿勢',
    foot: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。屋上・窓・道路・車・木と周囲の街は想像',
    page: '実際のページの画面。ファイルを選び「固定していた」に印', end: ['その IMU、', '姿勢計算に使える？'],
    bars: ['揺れを回転と間違えるIMUを見抜いた数', '問題ないIMUを「良い」とした数'], of: '24機中', note: ['模擬飛行体24機、揺れ 15 m/s²。実物のドローンでは未確認', 'プロペラを付けて回すのは、確実に固定し、人がいない場所だけで'],
    free: 'ブラウザで動く。ファイルは外に送りません', url: 'rsasaki0109.github.io/gnssplusplus-library/app/imu.html',
  },
  en: {
    heads: [['Tie a drone down,', 'run its motors'], ['It does not move,', 'yet it “tilts”'], ['With another IMU:', 'right on the drone'], ['To tell them apart,', 'just drop the CSV'], ['Another IMU?', 'Check it, too']],
    tag: 'Simulated', fast: '10x speed, shaking exaggerated', real: ['Real speed, shaking exaggerated', 'The same seconds again'],
    shake: 'Vibration', shakeUnit: 'm/s²', most: 'At most', off: 'Computed attitude off by', names: ['IMU that gives moments', 'IMU that gives means'],
    legend: 'Line frame: computed (4 antennas + IMU). Drone: true attitude',
    foot: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Roof, windows, streets, cars, trees and the town around are made up',
    page: 'The real page: choose the file, tick “tied down”', end: ['Is your IMU fit', 'for attitude?'],
    bars: ['IMUs that take vibration for turns, caught', 'IMUs without that fault, found good'], of: 'of 24', note: ['24 simulated drones, vibration 15 m/s². No real drone yet', 'Propellers on: only where it surely holds and nobody is near'],
    free: 'Runs in the browser. Your file is not sent anywhere', url: 'rsasaki0109.github.io/gnssplusplus-library/app/imu.html',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30];
const [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'];
const FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const D = await (await fetch('/data/tied.json')).json();
const CUTS = [0, 3.6, 8.6, 12.6, 16.2], END = 18.6, LENGTH = 22.4; // s of the film where a part starts
const [FROM, TO] = [34.2, 38.8]; // s of the recording shown at real speed
const COLORS = [RED, RED, TEAL, RED, TEAL];

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H });
const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) {
  ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`;
  const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`;
  ctx.fillText(words, x, y); ctx.restore();
}
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }
const path = (points) => { ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); };
const load = (src) => new Promise((ok, no) => { const i = new Image(); i.onload = () => ok(i); i.onerror = no; i.src = src; });
const PAGE = Object.fromEntries(await Promise.all(['empty', 'moments', 'means'].map(async (n) => [n, await load(`/data/page_${n}_${lang}.png`)])));

// ---------------------------------------------------------------- scene: x east, y up, z south
const canvas = document.querySelector('#scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false);
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(38, W / H, 0.2, 3000), HOME = new THREE.Vector3(40, 60, 10); // above a low roof between the towers
const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json();
const town = makeCityscape(renderer, scene, buildings, [[HOME.x, -HOME.z, HOME.y]]);
const fill = new THREE.DirectionalLight(0xffffff, 0.45); scene.add(fill, fill.target); // from the viewer, for the side in the shade
const drone = makeDetailedDrone(D.places, ANTENNA_COLORS), discs = whirl(drone); drone.group.traverse((o) => { o.receiveShadow = false; }); scene.add(drone.group);
const R0 = D.stands, FLOOR = HOME.y - 0.171; // under the rubber of the skids
const world = ([f, l, u], R = R0) => new THREE.Vector3(R[0] * f + R[1] * l + R[2] * u, R[6] * f + R[7] * l + R[8] * u, -(R[3] * f + R[4] * l + R[5] * u)).add(HOME);
const YAW = Math.atan2(R0[0], R0[3]); // heading, from north to east

const still = new THREE.Group(); // what the drone is tied to
const solid = (geometry, color, roughness = 0.9, more = {}) => { const m = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, roughness, envMapIntensity: 0.6, ...more })); still.add(m); return m; };
function paint(size, draw) { const c = document.createElement('canvas'); c.width = c.height = size; draw(c.getContext('2d'), size); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 16; return t; }
let seed = 11; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const concrete = paint(4096, (c, n) => { // 8 m: slabs of 2 m, stains, grit, a painted ring
  c.fillStyle = '#a5a198'; c.fillRect(0, 0, n, n); const m = n / 8;
  for (let i = 0; i < 420; i += 1) { const [x, y, r] = [rnd() * n, rnd() * n, 60 + 420 * rnd() ** 2], g = c.createRadialGradient(x, y, 0, x, y, r), dark = rnd() < 0.55; g.addColorStop(0, dark ? 'rgba(92,88,80,.10)' : 'rgba(206,202,192,.10)'); g.addColorStop(1, 'rgba(120,116,108,0)'); c.fillStyle = g; c.fillRect(x - r, y - r, 2 * r, 2 * r); }
  for (let i = 0; i < 190000; i += 1) { const v = Math.floor(70 + 150 * rnd()); c.fillStyle = `rgba(${v},${v - 4},${v - 12},${0.1 + 0.25 * rnd()})`; const s = 1 + 3 * rnd() ** 3; c.fillRect(rnd() * n, rnd() * n, s, s); }
  c.strokeStyle = 'rgba(214,178,70,.72)'; c.lineWidth = 0.07 * m; c.beginPath(); c.arc(n / 2, n / 2, 0.95 * m, 0, 7); c.stroke();
  for (let i = 0; i < 6000; i += 1) { const a = rnd() * 6.283, r = (0.95 + 0.09 * (rnd() - 0.5)) * m; c.fillStyle = 'rgba(160,156,146,.8)'; c.fillRect(n / 2 + r * Math.cos(a), n / 2 + r * Math.sin(a), 2 + 5 * rnd(), 2 + 4 * rnd()); }
  for (let i = 0; i <= 4; i += 1) for (const [w, color] of [[9, 'rgba(60,57,51,.75)'], [2, 'rgba(210,206,196,.35)']]) { c.fillStyle = color; c.fillRect(i * 2 * m - w / 2 + (w < 5 ? 7 : 0), 0, w, n); c.fillRect(0, i * 2 * m - w / 2 + (w < 5 ? 7 : 0), n, w); }
});
const deck = solid(new THREE.PlaneGeometry(8, 8), '#ffffff', 0.97, { map: concrete }); deck.rotation.x = -Math.PI / 2; deck.position.set(HOME.x, FLOOR, HOME.z); deck.rotation.z = -YAW + 0.25;
for (let k = 0; k < 4; k += 1) { // a parapet with a coping around the roof
  const a = -YAW + 0.25 + (k * Math.PI) / 2, put = (m, y, r = 4) => { m.position.set(HOME.x + r * Math.cos(a), FLOOR + y, HOME.z - r * Math.sin(a)); m.rotation.y = a; };
  put(solid(new THREE.BoxGeometry(0.2, 0.12, 8.2), '#b3aea3'), 0.06); put(solid(new THREE.BoxGeometry(0.28, 0.04, 8.3), '#8b877d'), 0.14);
}
const bar = (a, b, r, color, roughness = 0.6) => { const d = b.clone().sub(a), m = solid(new THREE.CylinderGeometry(r, r, d.length(), 14), color, roughness); m.position.copy(a).addScaledVector(d, 0.5); m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()); return m; };
/** A ring that stands upright, its axis turned by `turn` from north to east. */
function ringOf(at, r, thick, color, turn, rough) { const p = (k) => at.clone().add(new THREE.Vector3(r * Math.cos(k) * Math.cos(turn), r * Math.sin(k), r * Math.cos(k) * Math.sin(turn))); for (let k = 0; k < 20; k += 1) bar(p((k * Math.PI) / 10), p(((k + 1.15) * Math.PI) / 10), thick, color, rough); }
function strap(a, b, width, color) { // flat webbing from a to b
  const d = b.clone().sub(a), long = d.length(), m = solid(new THREE.BoxGeometry(width, 0.003, long), color, 0.95); m.position.copy(a).addScaledVector(d, 0.5); m.lookAt(b); return m;
}
for (const [f, l] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) { // skid to ring bolt, a ratchet on the way
  const skid = world([0.085 * f, 0.101 * l, -0.160]), bolt = world([0.34 * f, 0.36 * l, -0.155]); strap(skid, bolt, 0.024, '#d9641f');
for (const d of [-0.007, 0, 0.007]) ringOf(world([0.085 * f + d, 0.101 * l, -0.162]), 0.0115, 0.0045, '#d9641f', YAW + Math.PI / 2, 0.95); // around the skid
  const at = skid.clone().lerp(bolt, 0.55), ratchet = solid(new THREE.BoxGeometry(0.034, 0.014, 0.062), '#8f9499', 0.5); ratchet.position.copy(at).add(new THREE.Vector3(0, 0.006, 0)); ratchet.lookAt(bolt);
  const side = new THREE.Vector3(1, 0, 0).applyQuaternion(ratchet.quaternion); bar(at.clone().addScaledVector(side, -0.022).add(new THREE.Vector3(0, 0.012, 0)), at.clone().addScaledVector(side, 0.022).add(new THREE.Vector3(0, 0.012, 0)), 0.006, '#3a3e42');
  const plate = solid(new THREE.CylinderGeometry(0.034, 0.034, 0.008, 28), '#7d8287', 0.55); plate.position.copy(bolt).setY(FLOOR + 0.004);
  ringOf(bolt.clone().setY(FLOOR + 0.018), 0.016, 0.0042, '#7d8287', YAW + f * l * 0.7, 0.5);
}
scene.add(still);
{ // The shadow of drone and straps: flattened onto the deck along the sun, seen from above, softened.
  const size = 2.4, from = new THREE.OrthographicCamera(-size / 2, size / 2, size / 2, -size / 2, 0.1, 10), flat = new THREE.Scene(), n = 1536, target = new THREE.WebGLRenderTarget(n, n);
  from.position.set(HOME.x, FLOOR + 5, HOME.z); from.up.set(0, 0, -1); from.lookAt(HOME.x, FLOOR, HOME.z); from.updateMatrixWorld();
  placeDrone(drone.group, R0, HOME); discs.forEach((m) => { m.visible = false; });
  const [sx, sz] = [SUN.x / SUN.y, SUN.z / SUN.y], squash = drone.group.matrix.clone().set(1, -sx, 0, FLOOR * sx, 0, 0.0001, 0, FLOOR, 0, -sz, 1, FLOOR * sz, 0, 0, 0, 1);
  const holder = new THREE.Group(); holder.matrixAutoUpdate = false; holder.matrix.copy(squash); holder.add(drone.group.clone(true)); flat.add(holder);
  flat.overrideMaterial = new THREE.MeshBasicMaterial({ color: '#ffffff', side: THREE.DoubleSide }); flat.background = new THREE.Color('#000000');
  flat.traverse((o) => { o.frustumCulled = false; });
  renderer.setRenderTarget(target); renderer.render(flat, from); const px = new Uint8Array(4 * n * n); renderer.readRenderTargetPixels(target, 0, 0, n, n, px); renderer.setRenderTarget(null);
  const [a, b] = [0, 1].map(() => { const c = document.createElement('canvas'); c.width = c.height = n; return c; }), im = new ImageData(n, n);
  for (let y = 0; y < n; y += 1) for (let x = 0; x < n; x += 1) im.data[4 * ((n - 1 - y) * n + x) + 3] = px[4 * (y * n + x)] > 100 ? 255 : 0;
  a.getContext('2d').putImageData(im, 0, 0); const g = b.getContext('2d'); g.filter = 'blur(4px)'; g.drawImage(a, 0, 0); g.filter = 'blur(38px)'; g.globalAlpha = 0.5; g.drawImage(a, 0, 0);
  const shade = new THREE.Mesh(new THREE.PlaneGeometry(size, size), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(b), color: '#15181f', transparent: true, opacity: 0.62, depthWrite: false })); shade.rotation.x = -Math.PI / 2; shade.position.set(HOME.x, FLOOR + 0.002, HOME.z); scene.add(shade);
}

function look(way, el, far, up) { // what it looks at is `up` metres above the middle of the drone
  camera.position.copy(HOME).add(new THREE.Vector3(Math.sin(way) * Math.cos(el), Math.sin(el), -Math.cos(way) * Math.cos(el)).multiplyScalar(far)); camera.lookAt(HOME.x, HOME.y + up, HOME.z); camera.updateMatrixWorld();
  fill.position.copy(camera.position); fill.target.position.copy(HOME); fill.target.updateMatrixWorld();
}
const screen = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
const value = (times, list, t) => { let [a, b] = [0, times.length - 1]; while (b - a > 1) { const m = (a + b) >> 1; if (times[m] <= t) a = m; else b = m; } return [a, b, clamp((t - times[a]) / (times[b] - times[a]))]; };
const number = (times, list, t) => { const [a, b, u] = value(times, list, t); return mix(list[a], list[b], u); };
const solved = (run, t) => { const r = D.runs[run], [a, b, u] = value(r.t, r.R, t); return r.R[a].map((x, k) => mix(x, r.R[b][k], u)); }; // less than a degree apart
const spinAt = (t) => (t >= 4 && t < 44 ? mix(25, 120, (t - 4) / 40) : 0);
/** Drone at second t of the recording, shaken as strongly as the recording says, drawn larger. */
function drawDrone(t, n) {
  const size = number(D.means.t, D.means.shake, t - 0.25) / 15 * 0.0055, r = (k) => Math.sin(n * (2.1 + 0.53 * k) + 1.7 * k); // it moves much too fast for 30 pictures a second
  const a = 1.6 * size * r(1), b = 1.6 * size * r(2), R = R0.slice(); for (const k of [0, 3, 6]) { const [f, l, u] = R0.slice(k, k + 3); R[k] = f - u * b; R[k + 1] = l + u * a; R[k + 2] = u + f * b - l * a; }
  placeDrone(drone.group, R, HOME.clone().add(new THREE.Vector3(size * 0.5 * r(3), size * 0.25 * (1 + r(4)), size * 0.5 * r(5))));
  const spin = spinAt(t); discs.forEach((m, i) => { m.visible = spin > 0; drone.rotors[i].userData.blades.visible = !spin; m.material.opacity = mix(0.5, 1, spin / 120); m.rotation.z = (i % 2 ? -1 : 1) * n * (0.6 + 0.17 * i); });
}

// ---------------------------------------------------------------- what all parts share
function header(part, since, extra) {
  const paper = '241,237,229', g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, `rgba(${paper},1)`); g.addColorStop(0.68, `rgba(${paper},0.92)`); g.addColorStop(1, `rgba(${paper},0)`); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const h = part ? ease(since / 0.3) : 1; TEXT.heads[part].forEach((words, n) => write(words, 70, 206 + 114 * n + 24 * (1 - h), 92, { weight: 800, alpha: h, color: n ? COLORS[part] : INK, max: W - 120 }));
  const x = tag(TEXT.tag, 70, 364, '#5b5f63'); if (extra) tag(extra, x, 364, '#5b5f63');
}
function footer() { ctx.fillStyle = 'rgba(241,237,229,0.9)'; ctx.fillRect(0, 1850, W, 70); write(TEXT.foot, 60, 1893, 24, { weight: 500, color: MUTED, max: W - 120 }); }
function axes(x, y, w, h, from, to, high, marks, unit = '') {
  const X = (v) => x + (w * (v - from)) / (to - from), Y = (v) => y + h - (h * v) / high;
  marks.forEach((v) => { ctx.strokeStyle = '#e5e0d5'; ctx.lineWidth = 2; path([[x, Y(v)], [x + w, Y(v)]]); write(`${v}${unit}`, x - 16, Y(v) + 10, 28, { align: 'right', weight: 600, color: MUTED }); });
  return [X, Y];
}
function curve(points, X, Y, color, dot) { if (!points.length) return; ctx.strokeStyle = color; ctx.lineWidth = 6; path(points.map(([a, b]) => [X(a), Y(b)])); if (dot) { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(X(points.at(-1)[0]), Y(points.at(-1)[1]), 11, 0, 7); ctx.fill(); } }

// ---------------------------------------------------------------- 1: the motors run up, ten times as fast
function drawRun(s, n) {
  const t = 3 + 31.2 * clamp(s / (CUTS[1] - 0.05)); drawDrone(t, n); look(YAW + 0.62 + 0.13 * s, mix(0.15, 0.13, ease(s / 3)), mix(1.78, 1.95, ease(s / 3.6)), 0.07); town.render(camera, t); ctx.drawImage(canvas, 0, 0); ctx.lineCap = ctx.lineJoin = 'round';
  header(0, s, TEXT.fast); footer(); panel(50, 1420, W - 100, 408, 44, 'rgba(255,254,250,0.97)');
  const now = number(D.moments.t, D.moments.shake, t - 0.25); write(TEXT.shake, 100, 1500, 36, { weight: 600, color: MUTED, max: 380 }); write(now.toFixed(0), 94, 1650, 150, { weight: 800 }); ctx.font = `800 150px ${FONT}`; write(TEXT.shakeUnit, 112 + ctx.measureText(now.toFixed(0)).width, 1650, 50, { color: MUTED });
  write(`${t.toFixed(0)} ${lang === 'ja' ? '秒' : 's'}`, 100, 1750, 40, { weight: 600, color: MUTED });
  const [X, Y] = axes(580, 1470, 400, 290, 3, 35, 25, [0, 10, 20]); curve(D.moments.t.map((v, i) => [v + 0.25, D.moments.shake[i]]).filter(([v]) => v >= 3 && v <= t).concat([[t, now]]), X, Y, INK, true);
}

// ---------------------------------------------------------------- 2 and 3: the same seconds with both IMUs
function drawTied(part, s, n) {
  const since = Math.max(0, s - CUTS[part]), t = Math.min((part === 2 ? FROM + 0.6 : FROM) + since, TO), run = ['moments', 'means'][part - 1], color = COLORS[part];
  drawDrone(t, n); look(YAW + 1.1 + 0.05 * since + 0.1 * (part - 1), 0.2, 1.9, 0.1); town.render(camera, t); ctx.drawImage(canvas, 0, 0); ctx.lineCap = ctx.lineJoin = 'round';
  const R = solved(run, t), line = (...points) => path(points.map((p) => screen(world(p, R))));
  for (const [c, w] of [['rgba(255,255,255,0.92)', 15], [color, 9]]) { ctx.strokeStyle = c; ctx.lineWidth = w; line(...D.places, D.places[0]); line([0, 0, 0], [0.38, 0, 0]); line([0.335, 0.03, 0], [0.38, 0, 0], [0.335, -0.03, 0]); line([0, 0, 0], [0, 0, 0.22]); }
  header(part, since, TEXT.real[part - 1]); footer(); panel(50, 1380, W - 100, 448, 44, 'rgba(255,254,250,0.97)');
  const series = (name) => D.runs[name].t.map((v, i) => [v, D.runs[name].off[i]]), now = number(D.runs[run].t, D.runs[run].off, t);
  write(TEXT.off, 100, 1450, 34, { weight: 600, color: MUTED, max: 400 }); write(`${now.toFixed(1)}°`, 94, 1596, 150, { weight: 800, color, max: 380 }); write(TEXT.names[part - 1], 100, 1654, 32, { weight: 700, max: 380 });
  const most = Math.max(now, ...series(run).filter(([v]) => v >= FROM && v <= t).map(([, v]) => v)); write(`${TEXT.most} ${most.toFixed(1)}°`, 100, 1712, 42, { weight: 800, color, max: 380 });
  const [X, Y] = axes(580, 1430, 400, 286, FROM, TO, 5, [0, 2, 4], '°');
  if (part === 2) { ctx.globalAlpha = 0.4; curve(series('moments').filter(([v]) => v >= FROM && v <= TO), X, Y, RED); ctx.globalAlpha = 1; }
  curve(series(run).filter(([v]) => v >= FROM && v < t).concat([[t, now]]), X, Y, color, true); write(TEXT.legend, 100, 1786, 28, { weight: 500, color: MUTED, max: 880 });
}

// ---------------------------------------------------------------- 4 and 5: the page
function drawPage(part, s) {
  const since = Math.max(0, s - CUTS[part]), name = ['moments', 'means'][part - 3], before = PAGE[part === 3 ? 'empty' : 'moments'];
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); header(part, since);
  const w = 810, k = w / before.width, [x, y] = [(W - w) / 2, 478], h = 765 * 2 * k, drop = 0.75;
  panel(x - 14, y - 14, w + 28, h + 28, 40, '#0f172a', 0.35); ctx.save(); ctx.beginPath(); ctx.roundRect(x, y, w, h, 28); ctx.clip();
  const show = (image) => ctx.drawImage(image, x, y, w, image.height * k);
  show(before); ctx.globalAlpha = ease((since - drop - 0.1) / 0.25); show(PAGE[name]); ctx.restore();
  const u = ease(since / drop), gone = ease((since - drop) / 0.2); if (gone < 1) { // the file on its way into the box
    const [cx, cy] = [mix(W + 120, x + w / 2, u), mix(1250, y + 138, u) - 130 * Math.sin(Math.PI * u)], z = 1 - 0.35 * gone; ctx.save(); ctx.globalAlpha = 1 - gone; ctx.translate(cx, cy); ctx.scale(z, z); ctx.rotate(0.12 * (1 - u)); panel(-95, -120, 190, 240, 18, '#fffefa', 0.45);
    ctx.fillStyle = part === 3 ? RED : TEAL; ctx.beginPath(); ctx.roundRect(-95, 46, 190, 74, [0, 0, 18, 18]); ctx.fill(); write('imu.csv', 0, 95, 38, { color: '#fff', align: 'center' }); ctx.strokeStyle = '#8d9297'; ctx.lineWidth = 7; ctx.lineCap = 'round'; for (let i = 0; i < 4; i += 1) path([[-62, -80 + 30 * i], [[62, 44, 62, 20][i], -80 + 30 * i]]); ctx.restore();
  }
  write(TEXT.page, W / 2, 1886, 30, { weight: 500, color: MUTED, align: 'center', max: W - 120 });
}

function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 260 + 124 * i, 106, { weight: 800, color: i ? TEAL : INK, max: W - 130 })); panel(50, 480, W - 100, 720, 44, '#fffefa');
  TEXT.bars.forEach((words, n) => { // 24 drones each, 23 of them right
    const y = 575 + 330 * n; write(words, 100, y, 38, { weight: 700, max: 880 }); for (let i = 0; i < 24; i += 1) { const u = ease((s - 0.1 - 0.02 * i - 0.15 * n) / 0.2); ctx.fillStyle = i < 23 ? TEAL : '#d5cfc2'; ctx.globalAlpha = i < 23 ? u : 1; ctx.beginPath(); ctx.arc(120 + (i % 12) * 44, y + 75 + 52 * Math.floor(i / 12), 16, 0, 7); ctx.fill(); ctx.globalAlpha = 1; }
    if (lang === 'ja') { write(TEXT.of, 670, y + 122, 38, { weight: 600, color: MUTED }); write('23', 980, y + 140, 130, { weight: 800, color: TEAL, align: 'right' }); } else { write('23', 680, y + 140, 130, { weight: 800, color: TEAL }); write(TEXT.of, 980, y + 140, 42, { weight: 600, color: MUTED, align: 'right' }); }
  });
  TEXT.note.forEach((words, i) => write(words, 70, 1300 + 58 * i, 34, { weight: 500, color: MUTED }));
  panel(50, 1470, W - 100, 220, 44, INK, 0.2); write(TEXT.free, W / 2, 1552, 38, { color: '#d8dcdf', weight: 600, align: 'center', max: W - 180 }); write(TEXT.url, W / 2, 1632, 40, { color: '#fff', align: 'center', max: W - 170 });
}

const draw = (s, n) => { const part = CUTS.findLastIndex((c) => s >= c); if (!part) drawRun(s, n); else if (part < 3) drawTied(part, s, n); else drawPage(part, s); };
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END) / 0.35 + 0.5); if (u < 1) draw(Math.min(s, END + 0.2), n);
  if (u > 0 && u < 1) { const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); drawEnd(0); ctx.globalAlpha = 1 - u; ctx.drawImage(copy, 0, 0); ctx.globalAlpha = 1; } else if (u >= 1) drawEnd(s - END - 0.175);
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { verdicts: [D.moments.verdicts, D.means.verdicts], motors: D.moments.motors };
window.ready = true;
