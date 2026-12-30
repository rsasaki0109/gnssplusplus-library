// Vertical film about the connection check of gnss attitude-view: two antenna cables are swapped, the check says so, they are put right.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every number comes from the run of make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { angleBetween, apply } from '../../../web/js/attitude_search.js';
import { makeDrone, placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { attitudeAt, parseFlight } from '../../../web/js/flight_data.js';
import { judge } from '../../../web/js/live_check.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['配線を間違えた。', '姿勢が出ない'], ['24通りの並びを', '全部ためす'], ['見つけた。', '1番と2番が逆'], ['2本を', '差し直す'], ['姿勢が出た。', 'すべて正常'], ['傾けても', 'ぴったり追う']],
    tag: 'シミュレーション', fast: '待ち時間は早送り', clock: (s) => `接続から ${s} 秒`, receiver: '受信機', tiles: '並びごとの、姿勢が決まった回数（100回中）', check: '接続チェック', bad: '確認してください', wait: '準備中です', good: 'すべて正常です',
    swapped: (a, b) => `アンテナ${a}と${b}が入れ替わっているようです`, out: '差し直し中', none: 'データなし', sats: (n) => `衛星${n}機`, antenna: (n) => `アンテナ${n}`, roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', error: '本当の姿勢との差', legend: '緑の枠が、計算した姿勢。機体は本当の姿勢',
    end: ['つないだら、', 'まず接続チェック'], list: ['ケーブルの入れ違い', '位置の間違い', '弱い電波・足りない衛星', '届いていないデータ'], cmd: '$ gnss attitude-view --demo --swapped', sub: ['受信機がなくても、自分のPCで試せる', '電波と受信機は模擬。判定と姿勢は実際に計算した結果'], repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['Wired wrongly:', 'no attitude'], ['It tries all', '24 orders'], ['Found: 1 and 2', 'are swapped'], ['Put the two', 'right'], ['An attitude.', 'All good'], ['Tilt it, and', 'it follows']],
    tag: 'Simulated', fast: 'waiting times shortened', clock: (s) => `${s} s after connecting`, receiver: 'Receiver ', tiles: 'Attitudes found with each order, of 100', check: 'Connections', bad: 'Please check', wait: 'Getting ready', good: 'All good',
    swapped: (a, b) => `Antennas ${a} and ${b} seem to be swapped`, out: 'cables out', none: 'no data', sats: (n) => `${n} satellites`, antenna: (n) => `Antenna ${n}`, roll: 'Roll', pitch: 'Pitch', heading: 'Heading', error: 'Off the truth by', legend: 'Green frame: computed attitude. Drone: true attitude',
    end: ['Connected?', 'Check first'], list: ['Swapped cables', 'Wrong places', 'Weak signals, few satellites', 'Data that do not arrive'], cmd: '$ gnss attitude-view --demo --swapped', sub: ['Try it on your own PC, without receivers', 'Signals and receivers are simulated; check and attitude are computed'], repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const PLACES = [[0.2, 0.15, 0], [0.2, -0.15, 0], [-0.2, -0.24, 0], [-0.2, 0.24, 0]]; // as in make_data.py
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;

const text = async (name) => (await fetch(`/data/${name}`)).text();
const [live, truth] = [parseFlight('live.csv', await text('live.csv')), parseFlight('truth.csv', await text('truth.csv'))]; const zero = truth.t[0];
const status = (await text('status.jsonl')).trim().split('\n').map((l) => JSON.parse(l)).filter((l) => l.tow !== null); const orders = JSON.parse(await text('orders.json'));
const found = status.find((l) => l.orders.length).tow - zero, clean = status.find((l) => judge(l).ready).tow - zero;

// Seconds of the film and of the run: between these points time passes evenly. The tilting is at real speed.
const CUTS = [0, 2.8, 7.0, 9.8, 12.2, 14.2], END = 19.0, LENGTH = 22.4, FADE = 0.5;
const CLOCK = [[0, 2], [CUTS[1], 4.8], [CUTS[2], found], [CUTS[3], 14], [CUTS[4] - 0.3, 16.5], [CUTS[4], clean], [CUTS[5], 23.6], [END + 1, 23.6 + END + 1 - CUTS[5]]];
const runAt = (s) => { const i = Math.max(1, CLOCK.findIndex(([at]) => s < at)); const [[a, p], [b, q]] = [CLOCK[i - 1], CLOCK[i]]; return mix(p, q, (s - a) / (b - a)); };

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }

// The bench: x forward of the drone (left in the picture), y up, z to its right (away from the camera).
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false);
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene(); scene.background = new THREE.Color('#e9e4d8'); scene.fog = new THREE.Fog('#e9e4d8', 2.6, 6);
const camera = new THREE.PerspectiveCamera(38, W / H, 0.02, 30); scene.add(new THREE.HemisphereLight(0xffffff, 0xd8c9b4, 1.7));
const sun = new THREE.DirectionalLight(0xfff0d8, 2.5); sun.position.set(1.3, 2.6, -1.1); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -1.1, right: 1.1, top: 1.1, bottom: -1.1, near: 0.5, far: 6 }); sun.shadow.bias = -0.0005; sun.shadow.normalBias = 0.004; scene.add(sun);
const gloss = (color, roughness = 0.45) => new THREE.MeshPhysicalMaterial({ color, roughness, clearcoat: 0.4, clearcoatRoughness: 0.4 });
const add = (g, m, p = [0, 0, 0], to = scene) => { const x = new THREE.Mesh(g, m); x.position.set(...p); x.castShadow = true; x.receiveShadow = true; to.add(x); return x; };
const paint = document.createElement('canvas'); paint.width = 1024; paint.height = 1024; { // planks
  const c = paint.getContext('2d'); let seed = 5; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  for (let i = 0; i < 8; i += 1) { c.fillStyle = ['#d8b88f', '#d2b088', '#dcbf98', '#cfab81'][i % 4]; c.fillRect(0, i * 128, 1024, 128); for (let k = 0; k < 46; k += 1) { c.strokeStyle = `rgba(120,80,40,${0.04 + 0.08 * rnd()})`; c.lineWidth = 1 + 2 * rnd(); const y = i * 128 + 128 * rnd(), a = 5 * rnd(); c.beginPath(); c.moveTo(0, y); c.bezierCurveTo(340, y + a, 680, y - a, 1024, y); c.stroke(); } c.fillStyle = 'rgba(80,50,25,0.35)'; c.fillRect(0, i * 128, 1024, 2); }
}
// 1000: RepeatWrapping, which the vendored three.js does not name.
const wood = new THREE.CanvasTexture(paint); wood.colorSpace = 'srgb'; wood.wrapS = 1000; wood.wrapT = 1000; wood.repeat.set(3, 3); wood.anisotropy = 8;
const table = add(new THREE.PlaneGeometry(8, 8), new THREE.MeshLambertMaterial({ map: wood })); table.rotation.x = -Math.PI / 2; table.castShadow = false;
const middle = new THREE.Vector3(0, 0.36, 0.06), drone = makeDrone(PLACES, ANTENNA_COLORS); scene.add(drone.group);
add(new THREE.CylinderGeometry(0.1, 0.11, 0.016, 64), gloss('#33373b'), [0, 0.008, middle.z]); add(new THREE.CylinderGeometry(0.011, 0.013, 0.27, 32), gloss('#9aa0a4', 0.3), [0, 0.14, middle.z]); add(new THREE.SphereGeometry(0.021, 32, 20), gloss('#33373b'), [0, 0.278, middle.z]);
const SLOTS = [0.33, 0.11, -0.11, -0.33], ROW = -0.36; const lamps = SLOTS.map((x) => {
  add(new THREE.BoxGeometry(0.15, 0.012, 0.115), gloss('#1f5f73'), [x, 0.012, ROW]); add(new THREE.BoxGeometry(0.052, 0.008, 0.046), gloss('#c9cdd0', 0.3), [x + 0.012, 0.022, ROW - 0.012]); add(new THREE.BoxGeometry(0.03, 0.012, 0.02), gloss('#a7acb0', 0.3), [x - 0.045, 0.024, ROW - 0.047]);
  add(new THREE.BoxGeometry(0.024, 0.02, 0.018), gloss('#d9b45a', 0.3), [x, 0.026, ROW + 0.052]); return add(new THREE.SphereGeometry(0.0065, 16, 12), new THREE.MeshBasicMaterial({ color: '#888' }), [x + 0.055, 0.022, ROW - 0.04]);
});
const cables = PLACES.map((_, k) => ({ line: add(new THREE.BufferGeometry(), gloss(ANTENNA_COLORS[k], 0.5)), plug: add(new THREE.CylinderGeometry(0.0095, 0.0095, 0.034, 20), gloss('#e0bb5e', 0.25)), sleeve: add(new THREE.CylinderGeometry(0.0115, 0.0085, 0.03, 20), gloss(ANTENNA_COLORS[k], 0.5)) }));
const world = (R, p) => { const [e, n, u] = apply(R, p); return new THREE.Vector3(e, u, -n).add(middle); };

/** A round cable through the points (Catmull-Rom). */
function tube(points, radius, each = 18, sides = 12) {
  const all = [points[0].clone().multiplyScalar(2).sub(points[1]), ...points, points.at(-1).clone().multiplyScalar(2).sub(points.at(-2))], line = [];
  for (let i = 1; i < all.length - 2; i += 1) for (let k = 0; k < each || (i === all.length - 3 && k === each); k += 1) {
    const u = k / each, [a, b, c, d] = all.slice(i - 1, i + 3), at = (x) => 0.5 * (2 * b[x] + (c[x] - a[x]) * u + (2 * a[x] - 5 * b[x] + 4 * c[x] - d[x]) * u * u + (3 * b[x] - a[x] - 3 * c[x] + d[x]) * u ** 3); line.push(new THREE.Vector3(at('x'), at('y'), at('z')));
  }
  const rings = []; let side = new THREE.Vector3(1, 0.3, 0.2);
  line.forEach((p, i) => { const along = line[Math.min(i + 1, line.length - 1)].clone().sub(line[Math.max(0, i - 1)]).normalize(); side = side.clone().addScaledVector(along, -side.dot(along)).normalize(); const other = along.clone().cross(side); rings.push(Array.from({ length: sides + 1 }, (_, k) => { const a = (2 * Math.PI * k) / sides, n = side.clone().multiplyScalar(Math.cos(a)).addScaledVector(other, Math.sin(a)); return [p.clone().addScaledVector(n, radius), n]; })); });
  const [pos, nor] = [[], []]; for (let i = 0; i + 1 < rings.length; i += 1) for (let k = 0; k < sides; k += 1) for (const [p, n] of [rings[i][k], rings[i][k + 1], rings[i + 1][k], rings[i + 1][k], rings[i][k + 1], rings[i + 1][k + 1]]) { pos.push(p.x, p.y, p.z); nor.push(n.x, n.y, n.z); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); return g;
}

/** Where the plug of cable k is, `u` from swapped (0) to right (1): out of the socket, over, and in. */
function plugAt(k, u) {
  if (k > 1) return new THREE.Vector3(SLOTS[k], 0.028, ROW + 0.082);
  const [from, to] = [SLOTS[1 - k], SLOTS[k]], pull = ease(u / 0.22) * ease((1 - u) / 0.22), over = ease((u - 0.2) / 0.6);
  return new THREE.Vector3(mix(from, to, over), 0.028 + pull * (k ? 0.15 : 0.06), ROW + 0.082 + pull * (k ? 0.03 : 0.09));
}
function drawBench(R, solved, s, plugged) {
  placeDrone(drone.group, R, middle); const [shot, wide] = [ease((s - 0.3) / 2.4), ease((s - CUTS[4] + 0.6) / 1.6)], near = ease((s - CUTS[2] + 0.4) / 0.9) * (1 - wide), k = Math.max(1 - shot, near);
  const turn = 0.14 * Math.sin(s / 3.3) - 0.1, dist = mix(mix(2.52, 2.42, wide), 1.3, k), look = new THREE.Vector3(mix(0, 0.2, k), mix(mix(0.17, 0.24, wide), 0.07, k), mix(-0.1, -0.24, k)), el = mix(mix(0.52, 0.44, wide), 0.6, k);
  camera.setViewOffset(W, H, 0, mix(100, 90, k), W, H);
  camera.position.copy(look).add(new THREE.Vector3(Math.sin(turn) * Math.cos(el), Math.sin(el), -Math.cos(turn) * Math.cos(el)).multiplyScalar(dist)); camera.lookAt(look); camera.updateMatrixWorld();
  cables.forEach((c, i) => {
    const p = PLACES[i], plug = plugAt(i, plugged), far = p[1] < 0, top = world(R, [p[0], p[1], -0.022]), arm = world(R, [p[0] * 0.8, p[1] * (far ? 0.72 : 1.12), -0.075]);
    const path = [top, arm, new THREE.Vector3(mix(arm.x, plug.x, 0.45), far ? 0.13 : 0.17, far ? -0.02 : -0.17), new THREE.Vector3(mix(arm.x, plug.x, 0.88), 0.022 + (plug.y - 0.028) * 0.5 + (i === 1 ? 0.016 : 0), plug.z + 0.108), plug.clone().add(new THREE.Vector3(0, 0, 0.045)), plug];
    c.line.geometry.dispose(); c.line.geometry = tube(path, 0.0062);
    c.plug.position.copy(plug).add(new THREE.Vector3(0, 0, -0.006)); c.plug.rotation.set(Math.PI / 2, 0, 0); c.sleeve.position.copy(plug).add(new THREE.Vector3(0, 0, 0.024)); c.sleeve.rotation.set(-Math.PI / 2, 0, 0);
  });
  renderer.render(scene, camera); ctx.drawImage(canvas, 0, 0);
  const spot = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
  if (solved) {
    const path = (...points) => { ctx.beginPath(); points.map((p) => spot(world(solved, p))).forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.stroke(); };
    ctx.save(); ctx.strokeStyle = '#00a08c'; ctx.lineWidth = 9; ctx.lineJoin = 'round'; ctx.lineCap = 'round'; ctx.shadowColor = 'rgba(255,255,255,0.9)'; ctx.shadowBlur = 8; path(...PLACES, PLACES[0]); path([0, 0, 0], [0.36, 0, 0]); path([0.32, 0.025, 0], [0.36, 0, 0], [0.32, -0.025, 0]); path([0, 0, 0], [0, 0, 0.17]); ctx.restore();
  }
  return { spot, closeness: k };
}
function pill(words, [x, y], color, size = 34) { ctx.font = `800 ${size}px ${FONT}`; const w = Math.max(size * 1.6, ctx.measureText(words).width + size * 0.9), h = size * 1.6; panel(x - w / 2, y - h / 2, w, h, h / 2, color, 0.25); write(words, x, y + size * 0.36, size, { color: '#fff', align: 'center', weight: 800 }); }

const [PX, PY, PW, PH] = [50, 1262, W - 100, 560];
function drawTiles(s) {
  write(TEXT.tiles, PX + 40, PY + 62, 32, { weight: 600, color: MUTED, max: PW - 80 }); const u = (s - CUTS[1] - 0.25) / 2.9;
  // the fitting one comes last, whatever its place in the list
  const right = orders.findIndex((o) => o.fixed > 50), sequence = orders.map((_, i) => i).filter((i) => i !== right); sequence.push(right);
  sequence.forEach((which, n) => {
    const { order, fixed } = orders[which], [w, h] = [140, 106], x = PX + 40 + (n % 6) * (w + 12), y = PY + 86 + Math.floor(n / 6) * (h + 9), done = clamp(u * 24 - n, 0, 1), good = fixed > 50 && done >= 1;
    const pop = good ? 1 + 0.12 * Math.sin(Math.PI * clamp((u * 24 - n - 1) / 6)) : 1; ctx.save(); ctx.translate(x + w / 2, y + h / 2); ctx.scale(pop, pop); ctx.translate(-w / 2, -h / 2);
    panel(0, 0, w, h, 16, good ? TEAL : done ? '#e6e1d6' : '#f3efe6', good ? 0.3 : 0); ctx.globalAlpha = done >= 1 && !good ? 0.55 : 1;
    order.forEach((place, i) => { const [fx, fy] = PLACES[place]; ctx.fillStyle = good ? '#fff' : ANTENNA_COLORS[i]; ctx.beginPath(); ctx.arc(44 - fy * 105, 53 - fx * 130, 14, 0, 7); ctx.fill(); write(String(i + 1), 44 - fy * 105, 53 - fx * 130 + 8, 21, { align: 'center', color: good ? TEAL : '#fff', weight: 800 }); });
    if (done) write(String(Math.round(fixed * done)), w - 9, good ? 63 : 66, good ? 28 : 38, { align: 'right', weight: 800, color: good ? '#fff' : MUTED }); ctx.restore();
  });
}
function drawCheck(line, s) {
  const { antennas, findings, ready } = judge(line), swapped = findings.find((f) => f.key === 'swapped'), out = line.antennas.some((a) => !a.satellites.length), color = ready ? TEAL : swapped || out ? RED : '#8a5a00';
  write(TEXT.check, PX + 40, PY + 66, 34, { weight: 600, color: MUTED }); write(ready ? TEXT.good : out ? TEXT.out : swapped ? TEXT.bad : TEXT.wait, PX + (lang === 'ja' ? 268 : 270), PY + 70, 48, { weight: 800, color });
  if (swapped && !out) write(TEXT.swapped(...swapped.pairs[0]), PX + 40, PY + 142, 40, { weight: 700, max: PW - 80 });
  antennas.forEach((a, i) => {
    const w = 212, x = PX + 40 + i * (w + 17), y = PY + 178, h = 330, bad = a.state === 'bad' || (swapped && swapped.pairs[0].includes(i + 1)); panel(x, y, w, h, 24, bad ? '#fbeae3' : '#f5f2ea', 0); if (bad) { ctx.strokeStyle = RED; ctx.lineWidth = 5 + 2 * Math.sin(8 * s); ctx.beginPath(); ctx.roundRect(x, y, w, h, 24); ctx.stroke(); }
    ctx.fillStyle = ANTENNA_COLORS[i]; ctx.beginPath(); ctx.arc(x + 32, y + 44, 13, 0, 7); ctx.fill(); write(TEXT.antenna(i + 1), x + 54, y + 55, 29, { max: w - 66 });
    const satellites = [...line.antennas[i].satellites].sort((p, q) => p[0].localeCompare(q[0])); satellites.forEach(([, cn0], n) => { const tall = clamp((cn0 - 15) / 35) * 170; ctx.fillStyle = TEAL; ctx.beginPath(); ctx.roundRect(x + 20 + n * 17.4, y + 258 - tall, 13, tall, [4, 4, 0, 0]); ctx.fill(); }); ctx.fillStyle = 'rgba(40,36,28,0.25)'; ctx.fillRect(x + 20, y + 258, w - 40, 2);
    write(satellites.length ? TEXT.sats(satellites.length) : TEXT.none, x + 20, y + 304, 28, { weight: 600, color: bad ? RED : MUTED, max: w - 40 });
  });
}
const signed = (v) => `${v <= -0.5 ? '−' : v >= 0.5 ? '+' : ''}${Math.abs(v).toFixed(0)}°`;
function drawAngles(solved, error) {
  ['roll', 'pitch', 'heading'].forEach((key, i) => { const x = PX + 50 + 310 * i; write(TEXT[key], x, PY + 82, 34, { weight: 600, color: MUTED }); write(key === 'heading' ? `${Math.round(solved.heading) % 360}°` : signed(solved[key]), x, PY + 190, 104, { weight: 800, color: TEAL }); });
  write(TEXT.error, PX + 50, PY + 318, 40, { weight: 600, color: MUTED }); write(`${error.toFixed(1)}°`, PX + (lang === 'ja' ? 400 : 400), PY + 326, 84, { weight: 800 });
  panel(PX + 40, PY + 382, PW - 80, 78, 39, TEAL, 0); write(`✓ ${TEXT.good}`, W / 2, PY + 435, 42, { color: '#fff', align: 'center', weight: 800 }); write(TEXT.legend, PX + 50, PY + 518, 32, { weight: 500, color: MUTED, max: PW - 100 });
}
const shown = []; { let last = null; for (let k = 0; k < truth.n; k += 1) { const a = attitudeAt(live, truth.t[k]); if (a && Math.min(...Array.from(live.t.slice(Math.max(0, k - 200), k + 1), (x) => Math.abs(x - truth.t[k]))) < 2e-3) last = angleBetween(a.R, attitudeAt(truth, truth.t[k]).R); shown.push(last); } }

function drawTake(s) {
  const run = runAt(s), t = zero + run, step = CUTS.findLastIndex((at) => s >= at), real = attitudeAt(truth, t), solved = run >= clean - 0.05 ? attitudeAt(live, t) : null;
  const plugged = clamp((s - CUTS[3] - 0.2) / (CUTS[4] - 0.5 - CUTS[3] - 0.2)), line = status.findLast((l) => l.tow - zero <= run + 0.02) || status[0];
  lamps.forEach((lamp, i) => lamp.material.color.set(line.antennas[i].satellites.length ? '#35d06a' : '#7a2a1a')); const { spot, closeness } = drawBench(real.R, solved && solved.R, s, plugged);
  PLACES.forEach((p, i) => { const [x, y] = spot(world(real.R, p)); pill(String(i + 1), [x, y - 54], ANTENNA_COLORS[i], 32); });
  if (step < 5) PLACES.forEach((p, i) => { const [x, y] = spot(plugAt(i, plugged).add(new THREE.Vector3(0, 0.012, 0.07))); pill(String(i + 1), [x + 44, y], ANTENNA_COLORS[i], 26); });
  SLOTS.forEach((x, i) => { const wrong = i < 2 && step === 2; pill(`${TEXT.receiver}${i + 1}`, spot(new THREE.Vector3(x, 0.02, ROW - 0.012)), wrong && Math.sin(11 * s) > -0.2 ? RED : INK, 25 + 9 * closeness); });
  const g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, 'rgba(241,237,229,1)'); g.addColorStop(0.74, 'rgba(241,237,229,0.95)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const u = step ? ease((s - CUTS[step]) / 0.25) : 1; TEXT.heads[step].forEach((words, i) => write(words, 70, 226 + 116 * i + 26 * (1 - u), 96, { weight: 800, alpha: u, color: (step === 0 && i) || (step === 2 && i) ? RED : step === 4 && !i ? TEAL : INK }));
  const next = tag(TEXT.tag, 70, 388, RED); tag(step === 5 ? TEXT.clock(run.toFixed(0)) : `${TEXT.clock(run.toFixed(0))} · ${TEXT.fast}`, next, 388, '#5b5f63');
  panel(PX, PY, PW, PH, 44, 'rgba(255,254,250,0.97)'); if (step === 1) drawTiles(s); else if (step === 5) drawAngles(solved, shown[Math.min(shown.length - 1, Math.floor(run * 10 + 1e-6))]); else drawCheck(line, s);
}
function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 330 + 128 * i, 112, { weight: 800 })); panel(70, 560, W - 140, 640, 44, '#fffefa');
  TEXT.list.forEach((words, i) => { const u = ease((s - 0.15 - 0.16 * i) / 0.3), y = 684 + 142 * i; ctx.save(); ctx.globalAlpha = u; ctx.fillStyle = TEAL; ctx.beginPath(); ctx.arc(158, y - 14, 38, 0, 7); ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 9; ctx.lineCap = 'round'; ctx.lineJoin = 'round'; ctx.beginPath(); ctx.moveTo(141, y - 14); ctx.lineTo(153, y - 1); ctx.lineTo(176, y - 28); ctx.stroke(); ctx.restore(); write(words, 226, y + 6, 58, { alpha: u, max: 740 }); });
  panel(70, 1290, W - 140, 130, 30, INK, 0.2); ctx.save(); ctx.font = '600 37px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.fillText(TEXT.cmd, 116, 1368); ctx.restore(); TEXT.sub.forEach((words, i) => write(words, 70, 1500 + 56 * i, 38, { weight: 500, color: MUTED })); panel(70, 1640, W - 140, 104, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1706, 38, { color: '#fff', align: 'center', max: W - 200 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END + FADE / 2) / FADE);
  if (u <= 0) drawTake(s); else if (u >= 1) drawEnd(s - END);
  else { const both = [() => drawTake(s), () => drawEnd(Math.max(0, s - END))].map((draw) => { draw(); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; }); ctx.drawImage(both[0], -u * W, 0); ctx.drawImage(both[1], (1 - u) * W, 0); }
  return out.toDataURL('image/jpeg', 0.95);
};
const during = shown.slice(Math.round(runAt(CUTS[5]) * 10), Math.round(runAt(END) * 10)); window.info = { found, clean, worst: Math.max(...during), fits: orders.filter((o) => o.fixed).map((o) => [o.order.join(''), o.fixed]) };
window.ready = true;
