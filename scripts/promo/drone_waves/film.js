// Film of `gnss multi-antenna`: a simulated drone, the waves of the satellites at true scale and the attitude found from their phases.
// x = east, y = up, z = south, metres. The flight, the signals and the results come from drone.json; the town is that of antennas.html.
import * as THREE from '/web/vendor/three/three.min.js';
import { makeCityscape } from '/web/js/cityscape.js';
import { makeDetailedDrone } from '/web/js/dronedetail.js';
import { geometry, placeDrone, rnd } from '/web/js/dronemodel.js';

const D = await (await fetch('/data/drone.json')).json();
const FPS = 30, LAMBDA = 0.190293672798, HOLD = D.cand.t; // the moment the film stops the time
const TEAL = '#00897b', INK = '#26282b', SOFT = '#5d5f60', PAPER = '#fffdf8', ORANGE = '#c2491d';
const CAPS = ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e']; // the four antennas
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const ease = (x) => { const u = clamp(x, 0, 1); return u * u * (3 - 2 * u); };
const mix = (a, b, u) => a + (b - a) * u;
const enu = (v) => new THREE.Vector3(v[0], v[2], -v[1]);
const START = new THREE.Vector3(49, 225, 327); // the start of the flight, above every roof: nothing blocks the simulated signals
const turned = (R, p) => [0, 1, 2].map((i) => R[3 * i] * p[0] + R[3 * i + 1] * p[1] + R[3 * i + 2] * p[2]);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const row = (name, t) => { const k = clamp((t - D.t0) / D.dt, 0, D.pos.length - 1.001), i = Math.floor(k); return D[name][i].map((v, n) => mix(v, D[name][i + 1][n], k - i)); };
const SATS = Object.keys(D.sats);
const state = (t) => { let i = D.obs_t.findIndex((x) => x > t + 1e-6) - 1; if (i < 0) i = D.obs_t.length - 1; return D.state[i]; };
const tilt = (R) => Math.acos(clamp(R[8], -1, 1)) * 180 / Math.PI;
const apart = (A, B) => 2 * Math.asin(clamp(Math.sqrt(A.reduce((s, v, i) => s + (v - B[i]) ** 2, 0) / 8), 0, 1)) * 180 / Math.PI; // holds for small angles too
// film second -> second of the flight, with the rate there
const KEYS = [[0, 12.45, 0.62], [4.4, HOLD, 0], [17.2, HOLD, 0], [18.8, HOLD + 0.8, 1], [40, HOLD + 22, 1]];
const when = (f) => {
  const i = Math.max(0, KEYS.findIndex((k, n) => n === KEYS.length - 2 || f < KEYS[n + 1][0])); const [a, b] = [KEYS[i], KEYS[i + 1]]; const h = b[0] - a[0], u = (f - a[0]) / h;
  return (2 * u ** 3 - 3 * u * u + 1) * a[1] + (u ** 3 - 2 * u * u + u) * h * a[2] + (3 * u * u - 2 * u ** 3) * b[1] + (u ** 3 - u * u) * h * b[2];
};

// ---------------------------------------------------------------- town and drone
const gl = document.createElement('canvas');
const renderer = new THREE.WebGLRenderer({ canvas: gl, antialias: true, preserveDrawingBuffer: true });
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(34, 16 / 9, 0.2, 3000);
const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json();
const town = makeCityscape(renderer, scene, buildings, D.pos.filter((_, i) => i % 25 === 0).map((p) => [START.x + p[0], -START.z + p[1], START.y + p[2]]));
const { group: drone, rotors: props } = makeDetailedDrone(D.places, CAPS); drone.traverse((o) => { o.receiveShadow = false; }); scene.add(drone); // the shadows of the town are too coarse for it
const fill = new THREE.DirectionalLight(0xffffff, 0.45); scene.add(fill, fill.target); // from the viewer, for the side in the shade
const whirl = props.map((rotor) => { // blades too quick to see
  const c = document.createElement('canvas'); c.width = c.height = 256; const x = c.getContext('2d'), g = x.createRadialGradient(128, 128, 12, 128, 128, 126); for (const [at, a] of [[0, 0.3], [0.5, 0.2], [0.9, 0.17], [0.97, 0.3], [1, 0]]) g.addColorStop(at, `rgba(28,30,34,${a})`); x.fillStyle = g; x.fillRect(0, 0, 256, 256);
  const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false, side: THREE.DoubleSide }));
  m.rotation.x = -Math.PI / 2; m.scale.setScalar(0.238 * rotor.userData.blades.scale.x); m.position.copy(rotor.position); m.position.y += 0.002; m.renderOrder = 1; drone.add(m); return m;
});
const bright = (more = {}) => new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, fog: false, side: THREE.DoubleSide, ...more });
const layer = (material, order) => { const m = new THREE.Mesh(new THREE.BufferGeometry(), material); m.frustumCulled = false; m.renderOrder = order; scene.add(m); return m; };
const waves = layer(bright(), 2), ghosts = layer(bright({ depthWrite: true }), 1), frameMesh = layer(bright({ depthTest: false }), 4);
const redo = (mesh, pos, col) => { mesh.geometry.dispose(); mesh.geometry = geometry(pos, col, true); mesh.visible = pos.length > 0; };
const rgb = (c) => { const k = new THREE.Color(c); return [k.r, k.g, k.b]; };
const [cTeal, cOrange, cArm] = [rgb('#04bfa5'), rgb('#ff5a24'), rgb('#ffffff')], cFrame = rgb('#12e6b8');
const across = (u) => { const a = new THREE.Vector3(0, 1, 0).cross(u).normalize(); return [a, u.clone().cross(a).normalize()]; };
const quad = (pos, col, a, b, c, d, k) => { for (const [p, q] of [[a, k[0]], [b, k[1]], [c, k[2]], [c, k[2]], [b, k[1]], [d, k[3]]]) { pos.push(p.x, p.y, p.z); col.push(...q); } };
/** Fronts of one satellite: true spacing, moving down with `shift` metres; half = half the width of a front. */
function fronts(pos, col, at, u, shift, near, far, half, color, alpha, rim) {
  const [a, b] = across(u); const facing = 1 - ease((camera.position.clone().sub(at).normalize().dot(u) - 0.45) / 0.3); if (!facing) return; const P = (r, x, y) => at.clone().addScaledVector(u, r).addScaledVector(a, x).addScaledVector(b, y);
  for (let n = Math.ceil((near + shift) / LAMBDA); n * LAMBDA - shift < far; n += 1) {
    const r = n * LAMBDA - shift; const e = facing * clamp((r - near) / 0.25, 0, 1) * clamp((far - r) / (0.35 * (far - near)), 0, 1); if (e <= 0) continue; const k = [...color, alpha * e], w = [...color, Math.min(1, rim * e)];
    quad(pos, col, P(r, -half, -half), P(r, half, -half), P(r, -half, half), P(r, half, half), [k, k, k, k]); const l = Math.max(0.0022, half * 0.014), h = half;
    for (const s of [-1, 1]) { quad(pos, col, P(r, -h, s * h - l), P(r, h, s * h - l), P(r, -h, s * h + l), P(r, h, s * h + l), [w, w, w, w]); quad(pos, col, P(r, s * h - l, -h), P(r, s * h - l, h), P(r, s * h + l, -h), P(r, s * h + l, h), [w, w, w, w]); }
  }
}
// a simple drone for the candidates: four arms and four caps
const PART = (() => {
  const out = []; const add = (g, m, color) => { const q = (g.index ? g.toNonIndexed() : g).attributes; for (let i = 0; i < q.position.count; i += 1) out.push([m(q.position.getX(i), q.position.getY(i), q.position.getZ(i)), 0.8 + 0.2 * Math.abs(q.normal.getY(i)), color]); };
  const r = Math.hypot(0.2, 0.2); D.places.forEach((p, n) => { const [c, s] = [p[0] / r, p[1] / r]; add(new THREE.BoxGeometry(r, 0.0076, 0.0114), (x, y, z) => [c * (x + r / 2) - s * z, s * (x + r / 2) + c * z, y], null); add(new THREE.CylinderGeometry(0.02, 0.02, 0.015, 14), (x, y, z) => [p[0] + x, p[1] + z, y], rgb(CAPS[n])); });
  return out;
})();
function ghost(pos, col, at, R, size, color, alpha, arms) { for (const [p, shade, cap] of PART) { const k = color === cOrange ? color : cap || cArm, dim = cap ? 1 : arms; const v = enu(turned(R, p)); pos.push(at.x + v.x * size, at.y + v.y * size, at.z + v.z * size); col.push(k[0] * shade, k[1] * shade, k[2] * shade, alpha * dim); } }
// candidates: [film second they come in, satellites used]
const STAGES = [[10.4, 2], [12.4, 3], [13.8, 4], [15.1, 5]]; const setOf = (n) => D.cand.cand[n].map((m) => m.flat());
const stageSets = STAGES.map(([, n]) => setOf(n));
stageSets.forEach((set, k) => { const next = stageSets[k + 1]; set.kept = set.map((R) => !next || next.some((Q) => apart(R, Q) < 9)); set.order = set.map(() => rnd()); });

// ---------------------------------------------------------------- one picture
/** Camera by film second: [f, compass direction from the drone to the camera, elevation, distance, look up by] */
const CAM = [[0, 104, 1, 1.75, 0.07], [2.4, 112, 6, 2.0, 0.09], [4.4, 118, 11, 2.45, 0.06], [10, 134, 13, 2.55, 0.05], [12.2, 146, 12, 2.4, 0.06], [17.2, 180, 12, 2.35, 0.06], [20, 194, 11, 2.6, 0.08], [25, 214, 10, 2.7, 0.08], [29, 230, 11, 2.7, 0.08], [34, 246, 13, 2.9, 0.08]];
const camAt = (f) => { // smooth through the keys
  const i = clamp(CAM.findIndex((k, n) => n === CAM.length - 2 || f < CAM[n + 1][0]), 0, CAM.length - 2); const [a, b] = [CAM[i], CAM[i + 1]], [z, c] = [CAM[Math.max(0, i - 1)], CAM[Math.min(CAM.length - 1, i + 2)]]; const h = b[0] - a[0], u = (f - a[0]) / h;
  return a.map((_, k) => { const [m0, m1] = [(b[k] - z[k]) / (b[0] - z[0]) * h, (c[k] - a[k]) / (c[0] - a[0]) * h]; return (2 * u ** 3 - 3 * u * u + 1) * a[k] + (u ** 3 - 2 * u * u + u) * m0 + (3 * u * u - 2 * u ** 3) * b[k] + (u ** 3 - u * u) * m1; });
};
const ONE = 'G20'; // the satellite whose waves are shown alone
const waveShift = (f) => (f < 4.4 ? 0.9 * f : 0.9 * 4.4 + 0.07 * (f - 4.4) + (f > 17.2 ? 0.83 * (f - 17.2) : 0)); // slowed down
function shoot(f, W, H, pad, quick) { // quick: 0 the blades are seen, 1 only their blur
  const t = when(f), R = row('rot', t), E = row('est', t), at = enu(row('pos', t)).add(START); const seen = state(t);
  placeDrone(drone, R, at);
  props.forEach((p, i) => { p.rotation.y = (i % 2 ? -1 : 1) * (t * 170 + i); p.userData.blades.visible = quick < 1; whirl[i].visible = quick > 0; whirl[i].material.opacity = quick; });
  const c = camAt(f), [a, e] = [c[1] * Math.PI / 180, c[2] * Math.PI / 180]; const look = at.clone().add(new THREE.Vector3(0, c[4], 0));
  camera.aspect = W / H; camera.setViewOffset(W, H, 0, (pad[1] - pad[0]) / 2, W, H); camera.updateProjectionMatrix();
  camera.position.copy(look).add(new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(c[3])); camera.lookAt(look); camera.updateMatrixWorld();
  fill.position.copy(camera.position); fill.target.position.copy(look);
  // waves
  const [pos, col] = [[], []]; const s = waveShift(f); const alone = ease((f - 4.4) / 0.8) * (1 - ease((f - 10) / 0.6)), search = ease((f - 10.2) / 0.5) * (1 - ease((f - 16.6) / 0.6));
  const used = D.cand.names.slice(0, (STAGES.filter(([b]) => f >= b).at(-1) || [0, 0])[1]);
  for (const n of SATS) {
    const u = enu(D.sats[n]); const level = seen[n]; const full = level === 4; const color = full ? cTeal : cOrange; if (!level) continue;
    const others = (1 - alone) * (1 - search); if (others > 0.01) fronts(pos, col, at, u, s, 0.3, 3.4, 0.085, color, 0.27 * others, others);
    if (search > 0.01 && used.includes(n)) { const k = search * ease((f - STAGES.find(([, q]) => D.cand.names.indexOf(n) < q)[0]) / 0.4); fronts(pos, col, at, u, s, 0.28, 2.4, 0.1, cTeal, 0.3 * k, k); }
  }
  if (alone > 0.01) fronts(pos, col, at, enu(D.sats[ONE]), s, -0.6, 1.7, 0.42, cTeal, 0.17 * alone, alone);
  redo(waves, pos, col);
  // candidates
  const [gp, gc] = [[], []];
  STAGES.forEach(([b], k) => {
    const end = k + 1 < STAGES.length ? STAGES[k + 1][0] : 99, set = stageSets[k]; if (f < b || f > end + 0.7 || k === STAGES.length - 1) return;
    set.forEach((Q, i) => { const go = ease((f - end - 0.25 * set.order[i]) / 0.4), come = ease((f - b - (k ? 0 : 0.7 * set.order[i])) / 0.3); if (!come || go >= 1) return; ghost(gp, gc, at, Q, k ? 1 : 0.6 + 0.4 * come, go > 0 && !set.kept[i] ? cOrange : cTeal, come * (1 - go) * [0.8, 0.95, 0.95][k], k ? 0.85 : 0.1); /* hundreds of arms would hide the drone */ });
  });
  redo(ghosts, gp, gc);
  // the computed attitude: a square through its four antennas and a line to the bow
  const [fp, fc] = [[], []]; const on = ease((f - 15.1) / 0.4);
  if (on > 0) {
    const Q = f < 17.2 ? stageSets.at(-1)[0] : E; const P = (p) => at.clone().add(enu(turned(Q, p))); const k = [...cFrame, on];
    const line = (p, q, w) => { const d = q.clone().sub(p), side = d.clone().cross(camera.position.clone().sub(p)).normalize().multiplyScalar(w); quad(fp, fc, p.clone().add(side), q.clone().add(side), p.clone().sub(side), q.clone().sub(side), [k, k, k, k]); };
    D.places.forEach((p, i) => line(P(p), P(D.places[(i + 1) % 4]), 0.005)); line(P([0, 0, 0]), P([0.36, 0, 0]), 0.005); line(P([0.36, 0, 0]), P([0.32, 0.025, 0]), 0.005); line(P([0.36, 0, 0]), P([0.32, -0.025, 0]), 0.005); line(P([0, 0, 0]), P([0, 0, 0.26]), 0.005);
  }
  redo(frameMesh, fp, fc);
  town.render(camera, t); return { t, R, E, at, seen, s, alone, search, on };
}

// ---------------------------------------------------------------- writing
const FONT = '"IPAPGothic","IPAGothic",sans-serif'; let ctx;
const write = (text, x, y, size, { color = INK, bold = false, align = 'left', max } = {}) => { ctx.font = `${size}px Inter,${FONT}`; ctx.fillStyle = color; ctx.textAlign = align; if (bold) { ctx.strokeStyle = color; ctx.lineWidth = size * 0.035; ctx.lineJoin = 'round'; ctx.strokeText(text, x, y, max); } ctx.fillText(text, x, y, max); };
const card = (x, y, w, h, r = 22) => { ctx.save(); ctx.shadowColor = 'rgba(60,50,30,.18)'; ctx.shadowBlur = 24; ctx.shadowOffsetY = 6; ctx.fillStyle = PAPER; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); };
const TEXTS = {
  ja: {
    captions: [['衛星の電波だけで、ドローンの傾きがわかる', 'アンテナ4つ。磁気センサーもジャイロも使わない'], ['時間を止めると、電波は19 cmごとの波', '波の間隔も機体も実寸の比率'], ['傾いていると、波の届き方が4つでずれる', 'ただし分かるのは、波1つの中の位置だけ'],
      ['衛星2機では、ずれに合う姿勢は無数にある', ''], ['衛星を増やすと、合わない姿勢が消えていく', ''], ['残るのは、1つ', '緑の枠が、計算した姿勢'], ['これを毎秒10回、飛びながら', '緑の枠が計算、機体が正解'], ['大きく傾いても、姿勢を見失わない', '']],
    phase: ['各アンテナに届いた波の位置', '1周 = 波1つ = 19 cm'], antenna: (n) => `アンテナ${n}`, late: (v) => (v < 0.5 ? '最初に届く' : `${v.toFixed(0)} cm 遅れ`),
    fits: 'ずれに合う姿勢の数', endless: '無数', sats: (n) => `衛星 ${n}機`, off: '正解とのずれ', tilt: '機体の傾き', computed: '計算', truth: '正解', all: ['4つ全部で受信', '一部のアンテナだけ', '受信なし'],
    end: '40秒の飛行で、正解とのずれ（95%がこの値以内）', only: 'アンテナ4つだけ', imu: 'ジャイロと加速度計も使うと', slow: 'スロー再生', stop: '時間停止',
    foot: ['飛行も電波もシミュレーション（実機ではない）。GPS L1の電波を波形から作り、ソフトウェア受信機で受けて、libgnss++ の gnss multi-antenna で計算',
      '波の速さは大幅に遅く描画。姿勢の数は、位相のずれが8 mm（RMS）以内に収まる答えを、裏返しを除いて数えた。建物：国土交通省 PLATEAU（東京都新宿区）を加工、CC BY 4.0。窓・道路・車・木は想像'],
  },
  en: {
    captions: [['A drone finds its tilt from satellite signals alone', 'Four antennas. No compass, no gyro'], ['Stop the time: the signal is a wave every 19 cm', 'Wave spacing and drone are to the same scale'], ['Tilted, the antennas get the wave one by one', 'But only the position within one wave is known'],
      ['With two satellites, endless attitudes fit', ''], ['Each added satellite rules out more of them', ''], ['One is left', 'Green frame: the computed attitude'], ['Ten times a second, in flight', 'Green frame: computed. Drone: truth'], ['It holds the attitude in steep turns', '']],
    phase: ['Wave at each antenna', 'One turn = one wave = 19 cm'], antenna: (n) => `Antenna ${n}`, late: (v) => (v < 0.5 ? 'first' : `${v.toFixed(0)} cm later`),
    fits: 'Attitudes that fit', endless: '∞', sats: (n) => `${n} satellites`, off: 'Error', tilt: 'Tilt of the drone', computed: 'solved', truth: 'truth', all: ['on all four antennas', 'on some antennas', 'not received'],
    end: 'Error over the 40 s flight (95 % of the time within)', only: 'Four antennas only', imu: 'With gyro and accelerometer', slow: 'Slow motion', stop: 'Time stopped',
    foot: ['Flight and signals are simulated, no real drone. GPS L1 made as raw samples, tracked by a software receiver and solved with gnss multi-antenna of libgnss++',
      'Waves drawn far slower than real. Attitudes counted: least-squares answers within 8 mm RMS, not upside down. Buildings: PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0; the rest of the town is made up'],
  },
}; let TEXT, CAPTIONS;
const speak = (lang) => { TEXT = TEXTS[lang]; CAPTIONS = [[0, 4.4], [4.4, 7.2], [7.2, 10.2], [10.2, 12.4], [12.4, 15.1], [15.1, 17.4], [17.4, 22], [22, 99]].map((c, i) => [...c, ...TEXT.captions[i]]); };
const spot = (v, W, H) => { const q = v.clone().project(camera); return [(q.x + 1) / 2 * W, (1 - q.y) / 2 * H]; };
const CHART = [HOLD, HOLD + 14];
function chart(x, y, w, h, t) {
  const top = 60; const X = (q) => x + (q - CHART[0]) / (CHART[1] - CHART[0]) * w, Y = (v) => y + h - v / top * h;
  for (const v of [0, 30, 60]) { ctx.strokeStyle = '#e8e4da'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(x, Y(v)); ctx.lineTo(x + w, Y(v)); ctx.stroke(); write(`${v}°`, x - 12, Y(v) + 8, 24, { color: SOFT, align: 'right' }); }
  for (const [n, c, lw] of [['rot', '#b3b4b1', 11], ['est', TEAL, 4]]) { ctx.strokeStyle = c; ctx.lineWidth = lw; ctx.lineJoin = ctx.lineCap = 'round'; ctx.beginPath(); for (let q = CHART[0]; q <= Math.min(t, CHART[1]); q += 0.04) ctx.lineTo(X(q), Y(tilt(row(n, q)))); ctx.stroke(); }
  if (t < CHART[1]) { ctx.fillStyle = TEAL; ctx.beginPath(); ctx.arc(X(t), Y(tilt(row('est', t))), 9, 0, 7); ctx.fill(); }
}
let acc, actx, last = null; // the last picture, for the other language
export function frame(i, W = 1920, H = 1080, lang = 'ja') {
  speak(lang);
  const f = i / FPS, out = document.querySelector('#c');
  if (out.width !== W) { out.width = W; out.height = H; last = null; acc = new OffscreenCanvas(W, H); actx = acc.getContext('2d'); renderer.setPixelRatio(1); renderer.setSize(W, H, false); }
  ctx = out.getContext('2d'); const pad = [170, f < 4 ? 80 : 80 + 230 * ease((f - 4) / 0.8)];
  const rate = (when(f + 0.01) - when(f - 0.01)) / 0.02; const quick = ease((rate - 0.3) / 0.25), n = rate > 0.02 && quick < 1 ? 5 : 1; let r = last && last.i === i ? last.r : null;
  if (!r) for (let k = 0; k < n; k += 1) { r = shoot(f + (k / n - 0.5) * 0.5 / FPS, W, H, pad, quick); actx.globalAlpha = 1 / (k + 1); actx.drawImage(gl, 0, 0); }
  last = { i, r }; ctx.globalAlpha = 1; ctx.drawImage(acc, 0, 0); const { t, at, seen, s, alone, search, on } = r; const live = ease((f - 17) / 0.4), stats = ease((f - 28.4) / 0.5);
  { const g = ctx.createLinearGradient(0, 0, 0, 250); g.addColorStop(0, 'rgba(228,230,226,.96)'); g.addColorStop(0.6, 'rgba(228,230,226,.72)'); g.addColorStop(1, 'rgba(228,230,226,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 250); }
  // names of the satellites at the end of their rows of waves
  const tags = []; const tag = (name, far, alpha, color) => { let [x, y] = spot(at.clone().addScaledVector(enu(D.sats[name]), far), W, H); const dir = enu(D.sats[name]); if (camera.position.clone().sub(at).normalize().dot(dir) > 0.85 || x < 60 || x > W - 60 || y < 225 || y > H - 330) return; while (tags.some(([a, b]) => Math.abs(a - x) < 86 && Math.abs(b - y) < 42)) y -= 4; tags.push([x, y]); ctx.globalAlpha = alpha; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x - 40, y - 20, 80, 38, 19); ctx.fill(); write(name, x, y + 9, 25, { color: PAPER, bold: true, align: 'center' }); ctx.globalAlpha = 1; };
  if (search > 0.05) for (const name of D.cand.names.slice(0, (STAGES.filter(([b]) => f >= b).at(-1) || [0, 0])[1])) tag(name, 0.6, search, TEAL);
  if (live > 0.05) for (const name of SATS) tag(name, 0.6, live * (1 - 0) * (seen[name] ? 1 : 0.55), seen[name] === 4 ? TEAL : seen[name] ? ORANGE : '#85898a');
  const [from, to, l1, l2] = CAPTIONS.find((c) => f >= c[0] && f < c[1]);
  ctx.globalAlpha = Math.min(f < 0.5 ? 1 : ease((f - from) / 0.35), to > 90 ? 1 : ease((to - f) / 0.3)); write(l1, 70, 116, 62, { bold: true }); if (l2) write(l2, 72, 178, 38, { color: SOFT }); ctx.globalAlpha = 1;
  if (rate < 0.9) { const text = rate > 0.02 ? TEXT.slow : TEXT.stop; ctx.font = `34px Inter,${FONT}`; const w = ctx.measureText(text).width + 60; card(W - w - 50, 62, w, 66, 33); write(text, W - 80, 107, 34, { align: 'right', bold: true, color: rate > 0.02 ? SOFT : ORANGE }); }
  const [cx, cy, cw, ch] = [40, H - 312, W - 80, 224]; const shown = ease((f - 4.4) / 0.6); ctx.globalAlpha = shown; if (shown) card(cx, cy + 40 * (1 - shown), cw, ch);
  // the phase of the one satellite at each antenna
  const Rn = row('rot', t), u = D.sats[ONE]; const path = D.places.map((p) => dot(turned(Rn, p), u)), first = Math.max(...path);
  if (alone > 0 && shown) {
    ctx.globalAlpha = alone; write(TEXT.phase[0], cx + 44, cy + 92, 34, { bold: true, max: 420 }); write(TEXT.phase[1], cx + 44, cy + 142, 28, { color: SOFT });
    D.places.forEach((_, k) => {
      const x = cx + 590 + 325 * k, y = cy + 112, turn = ((((path[k] + s) / LAMBDA) % 1) + 1) % 1, a = 2 * Math.PI * turn - Math.PI / 2; ctx.lineWidth = 9; ctx.strokeStyle = '#e8e4da'; ctx.beginPath(); ctx.arc(x, y, 72, 0, 7); ctx.stroke();
      ctx.strokeStyle = CAPS[k]; ctx.lineCap = 'round'; ctx.beginPath(); ctx.arc(x, y, 72, -Math.PI / 2, a); ctx.stroke(); ctx.lineWidth = 6; ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + 56 * Math.cos(a), y + 56 * Math.sin(a)); ctx.stroke(); ctx.fillStyle = CAPS[k]; ctx.beginPath(); ctx.arc(x, y, 8, 0, 7); ctx.fill();
      write(TEXT.antenna(k + 1), x + 96, y - 10, 30, { bold: true }); write(TEXT.late(100 * (first - path[k])), x + 96, y + 32, 28, { color: SOFT });
      // a mark on the antenna itself, a flash as a front passes
      const [px, py] = spot(at.clone().add(enu(turned(Rn, D.places[k]))), W, H); const flash = Math.exp(-turn / 0.16); ctx.strokeStyle = CAPS[k]; ctx.lineWidth = 4 + 5 * flash; ctx.globalAlpha = alone * (0.35 + 0.65 * flash); ctx.beginPath(); ctx.arc(px, py, 30 + 34 * (1 - flash) * (turn < 0.5 ? 1 : 0), 0, 7); ctx.stroke(); ctx.globalAlpha = alone;
      ctx.fillStyle = CAPS[k]; ctx.beginPath(); ctx.arc(px, py - 58, 21, 0, 7); ctx.fill(); write(String(k + 1), px, py - 47, 30, { color: PAPER, bold: true, align: 'center' });
    });
  }
  const count = ease((f - 10.2) / 0.5) * (1 - ease((f - 16.9) / 0.3));
  if (count > 0) {
    ctx.globalAlpha = count; write(TEXT.fits, cx + 44, cy + 92, 34, { bold: true });
    STAGES.forEach(([b, k], j) => { const v = ease((f - b) / 0.4); if (!v) return; ctx.globalAlpha = count * v; const now = j === STAGES.length - 1 || f < STAGES[j + 1][0]; const x = cx + 620 + 330 * j; write(j ? String(stageSets[j].length) : TEXT.endless, x, cy + 128, 112, { bold: true, align: 'center', color: now ? TEAL : '#a9aaa7' }); write(TEXT.sats(k), x, cy + 186, 32, { align: 'center', color: now ? INK : SOFT }); if (j) write('→', x - 165, cy + 112, 52, { align: 'center', color: '#a9aaa7' }); });
  }
  if (live > 0 && stats < 1) {
    ctx.globalAlpha = live * (1 - stats); const now = D.obs_t.filter((q) => q <= t + 1e-6).at(-1); const [A, B] = [row('est', now), row('rot', now)];
    write(TEXT.off, cx + 44, cy + 54, 30, { color: SOFT }); write(`${apart(A, B).toFixed(1)}°`, cx + 44, cy + 166, 104, { bold: true, color: TEAL });
    write(TEXT.tilt, cx + 390, cy + 54, 30, { color: SOFT }); write(TEXT.computed, cx + 390, cy + 112, 30, { color: TEAL, bold: true }); write(`${tilt(A).toFixed(0)}°`, cx + 590, cy + 114, 54, { bold: true, color: TEAL, align: 'right' }); write(TEXT.truth, cx + 390, cy + 182, 30, { color: SOFT, bold: true }); write(`${tilt(B).toFixed(0)}°`, cx + 590, cy + 184, 54, { bold: true, color: '#85898a', align: 'right' });
    chart(cx + 720, cy + 34, 660, ch - 68, t);
    const c = [0, 0, 0]; for (const name of SATS) c[seen[name] === 4 ? 0 : seen[name] ? 1 : 2] += 1; TEXT.all.forEach((name, k) => { const y = cy + 62 + 58 * k; ctx.fillStyle = [TEAL, ORANGE, '#85898a'][k]; ctx.beginPath(); ctx.arc(cx + 1440, y - 11, 11, 0, 7); ctx.fill(); write(name, cx + 1466, y, 27, { max: 290 }); write(String(c[k]), cx + cw - 36, y + 3, 40, { bold: true, align: 'right' }); });
  }
  if (stats > 0) {
    ctx.globalAlpha = stats; write(TEXT.end, cx + 50, cy + 56, 34, { color: SOFT });
    write(TEXT.only, cx + 50, cy + 160, 36); write(`${D.p95.antennas.toFixed(1)}°`, cx + 400, cy + 178, 112, { bold: true, color: TEAL }); write(TEXT.imu, cx + 860, cy + 160, 36); write(`${D.p95.imu.toFixed(1)}°`, cx + 1390, cy + 178, 112, { bold: true, color: TEAL });
  }
  ctx.globalAlpha = 1; ctx.fillStyle = 'rgba(228,230,226,.9)'; ctx.fillRect(0, H - 76, W, 76); TEXT.foot.forEach((line, k) => write(line, W / 2, H - 45 + 31 * k, 23, { color: SOFT, align: 'center', max: W - 60 }));
  return out.toDataURL('image/jpeg', 0.95);
}
speak('ja'); window.frame = frame; window.ready = true;
