// Vertical film: five real antennas on a turning board, its heading from the radio waves of the satellites alone.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. The data come from make_data.sh: the recording of
// Kapralov and Kozlov (docs/multi_antenna_attitude.md) solved by `gnss multi-antenna`. The board is drawn as computed: there is no true attitude.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { apply, rotation } from '../../../web/js/attitude_search.js';
import { parseFlight, TURN_SAMPLE } from '../../../web/js/flight_data.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['この板の向き、', '衛星の電波だけで出した'], ['カメラも、コンパスも、', 'ジャイロも使わない'], ['電波の波は、1つ19cm。', '届き方の差で向きがわかる'], ['2時間で6回まわす。', '6回とも、答えに出た']],
    real: '本物の記録', fast: '3倍速', idea: 'しくみの図', slow: '波の動きは大幅に遅くしています', hours: '2時間を5秒で', heading: '向き', phase: 'アンテナごとの、波のどこにいるか', chart: '計算した向き（1点が1回の計算）',
    legend: ['板は、計算した向きと傾きのとおりに描いた図です', '板は、計算した向きと傾きのとおりに描いた図です（回転は遅く表示）'],
    end: ['本物の電波で、', '動いた'], results: [['89.7〜90.2°', '90°の回転6回を、計算するとこうなった'], ['98%', '静止していた約2時間で、答えが出た割合'], ['0回', 'そのうち、10°を超えて飛んだ回数']],
    sub: ['地上の板での記録で、ドローンの飛行ではありません', '正解の記録がなく、正確な誤差は不明。左右の傾きは2〜4°ずれることがある', '記録：F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761（CC BY 4.0、間引いて使用）'],
  },
  en: {
    heads: [['Which way is it facing?', 'Satellite signals only'], ['No camera, no compass,', 'no gyro'], ['One radio wave: 19 cm.', 'Its timing gives the heading'], ['Six turns in two hours,', 'all six came out']],
    real: 'Real recording', fast: '3x speed', idea: 'How it works', slow: 'waves slowed down a lot', hours: 'Two hours in 5 s', heading: 'Heading', phase: 'Where in the wave each antenna is', chart: 'Computed heading (one dot, one solution)',
    legend: ['The board is drawn with the heading and tilt that were computed', 'The board is drawn with the heading and tilt that were computed (turns slower)'],
    end: ['It works on', 'real signals'], results: [['89.7–90.2°', 'what six turns of 90° came out as'], ['98 %', 'of about two hours at rest had an answer'], ['0', 'of those jumped by more than 10°']],
    sub: ['A board on the ground, not a drone in flight', 'No true attitude was recorded, so the error is unknown; roll can be 2–4° off', 'Recording: F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0, thinned out)'],
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30]; const [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'];
const COLORS = ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e', '#4f7d2f'];
const FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)); const ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }; const mix = (a, b, u) => a + (b - a) * u;
const [IDEA, HOURS, END, LENGTH] = [6.5, 11.3, 16.7, 20.7]; // s of the film at which its parts begin
const [TURN_FROM, SPEED] = [331599.5, 3]; // GPS time of week at the start of the film
const LAMBDA = 0.1903;
// Satellites above 10 degrees at that time, from `gnss_visibility`: azimuth, elevation.
const SATELLITES = { G05: [240.5, 18.5], G07: [98, 27.2], G13: [271, 65.8], G14: [156.4, 73.4], G15: [300.8, 36.2], G23: [337.4, 11.6], G30: [101.3, 55.8], E04: [164.3, 35.9], E05: [309.1, 27], E09: [245.4, 66.6], E13: [37.7, 11], E24: [224.7, 14.9], E31: [203.7, 62.8] };
// Labels of G13 and G23 are left out: they would lie on that of E09.
const WAVE = 'G15';
const direction = ([az, el]) => { const [a, e] = [(az * Math.PI) / 180, (el * Math.PI) / 180]; return [Math.sin(a) * Math.cos(e), Math.cos(a) * Math.cos(e), Math.sin(e)]; };
const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');

const load = async (name) => parseFlight(name, await (await fetch(`/data/${name}.csv`)).text());
const turns = await Promise.all([0, 1, 2, 3, 4, 5].map((n) => load(`t${n}`))); const all = await load('all');
const middle = (list) => { const s = [...list].sort((a, b) => a - b); return s[s.length >> 1]; };
/** Median of the solutions within `room` seconds; between two of them where there is none. */
function pose(run, t, room = 0.5) {
  let near = []; for (let i = 0; i < run.n; i += 1) if (Math.abs(run.t[i] - t) <= room) near.push(i);
  if (near.length) { const [roll, pitch, heading] = [run.roll, run.pitch, run.heading].map((a) => middle(near.map((i) => a[i]))); return { roll, pitch, heading, solved: true }; }
  let j = run.t.findIndex((x) => x > t); if (j < 0) j = run.n - 1; const i = Math.max(0, j - 1), u = clamp((t - run.t[i]) / Math.max(1e-6, run.t[j] - run.t[i])); const at = (a) => mix(a[i], a[j], u); return { roll: at(run.roll), pitch: at(run.pitch), heading: at(run.heading), solved: false };
}
// The two hours: each turn slowly, the standstills between them quickly.
const SPANS = [[330551, 330586], [331595, 331621], [332793, 332824], [334473, 334492], [335539, 335557], [336532, 336549]];
const plan = [[0, 330500]]; for (const [a, b] of SPANS) { const s = plan.at(-1)[0]; plan.push([s + 0.16, a], [s + 0.16 + 0.62, b]); } plan.push([plan.at(-1)[0] + 0.5, 337560]);
const clockAt = (s) => { const k = clamp(plan.findIndex(([at]) => at > s) - 1, 0, plan.length - 2) + 0; if (s >= plan.at(-1)[0]) return plan.at(-1)[1]; const [[a, p], [b, q]] = [plan[k], plan[k + 1]]; return mix(p, q, (s - a) / (b - a)); };
const stairs = []; { let last = null; for (let i = 0; i < all.n; i += 1) { let h = ((all.heading[i] % 360) + 360) % 360; if (h < 200 && last !== null && last > 280) h += 360; else if (last !== null) h += 360 * Math.round((last - h) / 360); if (all.t[i] < 330400) { h = 333 + ((((h - 333) % 360) + 540) % 360) - 180; } last = h; stairs.push([all.t[i], h]); } }

// ---- the scene: metres, x east, y up, z south ----
const gl = document.createElement('canvas'); const renderer = new THREE.WebGLRenderer({ canvas: gl, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene(); scene.background = new THREE.Color(PAPER); scene.fog = new THREE.Fog(PAPER, 5, 11); const camera = new THREE.PerspectiveCamera(30, W / H, 0.05, 60);
scene.add(new THREE.HemisphereLight(0xffffff, 0xe9e4dc, 1.25)); const sun = new THREE.DirectionalLight(0xfff6ea, 2.0); sun.position.set(2.6, 5, 1.6); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096); Object.assign(sun.shadow.camera, { left: -1.4, right: 1.4, top: 1.4, bottom: -1.4, near: 1, far: 9 }); sun.shadow.bias = -0.0005; sun.shadow.normalBias = 0.004; scene.add(sun, sun.target);
const enu = (v) => new THREE.Vector3(v[0], v[2], -v[1]);
const gloss = (color, roughness = 0.45, more = {}) => new THREE.MeshPhysicalMaterial({ color, roughness, clearcoat: 0.35, clearcoatRoughness: 0.4, ...more });
const put = (g, m, to, p = [0, 0, 0]) => { const x = new THREE.Mesh(g, m); x.position.set(...p); x.castShadow = true; x.receiveShadow = true; to.add(x); return x; };
const picture = (w, h, paint) => { const c = document.createElement('canvas'); Object.assign(c, { width: w, height: h }); paint(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = 'srgb'; t.anisotropy = 8; return t; };
let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const wood = picture(2048, 768, (c) => {
  c.fillStyle = '#c99a63'; c.fillRect(0, 0, 2048, 768);
  for (let plank = 0; plank < 4; plank += 1) { const y = plank * 192; c.fillStyle = `rgba(${plank % 2 ? '90,50,15' : '255,225,170'},${0.05 + 0.08 * rnd()})`; c.fillRect(0, y, 2048, 192); for (let i = 0; i < 110; i += 1) { const [q, k, p] = [y + 192 * rnd(), 4 * rnd(), 7 * rnd()]; c.strokeStyle = `rgba(${rnd() < 0.7 ? '104,62,24' : '240,205,150'},${0.05 + 0.13 * rnd()})`; c.lineWidth = 0.6 + 2 * rnd(); c.beginPath(); for (let x = 0; x <= 2048; x += 64) c.lineTo(x, clamp(q + k * Math.sin(x / 260 + p), y + 1, y + 191)); c.stroke(); } c.fillStyle = 'rgba(70,40,14,0.55)'; c.fillRect(0, y - 1.5, 2048, 3); }
});
const DROP = 0.42; const floor = -DROP;
const ground = put(new THREE.CircleGeometry(14, 96), new THREE.MeshBasicMaterial({ color: PAPER }), scene, [0, floor - 0.03, 0]); ground.rotation.x = -Math.PI / 2; ground.castShadow = false;
const rose = picture(2048, 2048, (c) => {
  c.fillStyle = '#fbf8f0'; c.fillRect(0, 0, 2048, 2048); c.translate(1024, 1024); c.textAlign = 'center'; c.textBaseline = 'middle';
  for (let d = 0; d < 360; d += 5) { c.save(); c.rotate((d * Math.PI) / 180); const big = d % 90 === 0, some = d % 30 === 0; c.fillStyle = big ? INK : '#8f8a7e'; c.fillRect(big ? -5 : -2, -1000, big ? 10 : 4, big ? 90 : some ? 60 : 32); if (some) { c.font = `${big ? 800 : 600} ${big ? 104 : 52}px ${FONT}`; c.fillStyle = d === 0 ? RED : big ? INK : '#8f8a7e'; c.fillText(big ? 'NESW'[d / 90] : `${d}`, 0, big ? -838 : -900); } c.restore(); }
  c.strokeStyle = '#d8d0c0'; c.lineWidth = 4; c.beginPath(); c.arc(0, 0, 740, 0, 7); c.stroke();
});
put(new THREE.CylinderGeometry(0.84, 0.86, 0.03, 160), gloss(0xe4dccd, 0.7), scene, [0, floor - 0.0155, 0]); const dial = put(new THREE.CircleGeometry(0.82, 160), new THREE.MeshLambertMaterial({ map: rose }), scene, [0, floor + 0.001, 0]); dial.rotation.x = -Math.PI / 2; dial.castShadow = false;
put(new THREE.CylinderGeometry(0.1, 0.13, 0.03, 64), gloss(0x3a3d40), scene, [0, floor + 0.016, 0]); put(new THREE.CylinderGeometry(0.03, 0.035, DROP - 0.1, 48), gloss(0x85898c, 0.3), scene, [0, floor / 2 - 0.03, 0]);
const PLACES = TURN_SAMPLE.antennas.map((a) => a.place); const CENTRE = [0.44, -0.157, -0.02]; const local = PLACES.map((p) => p.map((v, i) => v - CENTRE[i])); const model = ([x, y, z]) => [x, z, -y];
const board = new THREE.Group(); board.matrixAutoUpdate = false; scene.add(board); const TOP = -0.035;
const plain = gloss(0xa9763f, 0.7), top = gloss(0xffffff, 0.65, { map: wood }); put(new THREE.BoxGeometry(0.99, 0.032, 0.43), [plain, plain, top, plain, plain, plain], board, [0, TOP - 0.016, 0]);
put(new THREE.CylinderGeometry(0.075, 0.075, 0.02, 48), gloss(0x3a3d40), board, [0, TOP - 0.042, 0]);
local.forEach((p, i) => { // antenna: foot, rod, ground plane, coloured ring, dome
  const [x, y, z] = model(p); const steel = gloss(0xb9bec2, 0.3); put(new THREE.CylinderGeometry(0.024, 0.027, 0.008, 40), gloss(0x3a3d40), board, [x, TOP + 0.004, z]); const rod = Math.max(0.004, y - 0.012 - TOP); put(new THREE.CylinderGeometry(0.009, 0.009, rod, 24), steel, board, [x, TOP + rod / 2, z]);
  put(new THREE.CylinderGeometry(0.056, 0.056, 0.005, 64), steel, board, [x, y - 0.012, z]); put(new THREE.CylinderGeometry(0.0475, 0.05, 0.013, 64), gloss(COLORS[i], 0.4), board, [x, y - 0.003, z]); put(new THREE.SphereGeometry(0.0465, 48, 24, 0, 2 * Math.PI, 0, Math.PI / 2), gloss(0xfdfcf8, 0.35), board, [x, y + 0.003, z]).scale.set(1, 0.62, 1);
});
const glass = (more) => new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, fog: false, side: THREE.DoubleSide, ...more }); const layer = (m) => { const x = new THREE.Mesh(new THREE.BufferGeometry(), m); x.frustumCulled = false; scene.add(x); return x; }; const waves = layer(glass({})), arrow = layer(glass({}));
const rgb = (c) => { const k = new THREE.Color(c); return [k.r, k.g, k.b]; };
const fill = (mesh, pos, col) => { mesh.geometry.dispose(); const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(col, 4)); mesh.geometry = g; mesh.visible = pos.length > 0; };
const quad = (pos, col, [a, b, c, d], k) => { for (const p of [a, b, c, c, b, d]) { pos.push(p.x, p.y, p.z); col.push(...k); } };
/** Square wave fronts, one wavelength apart, on their way down from one satellite. */
function fronts(pos, col, dir, shift, near, far, half, alpha, rim) {
  const u = enu(dir), a = new THREE.Vector3(0, 1, 0).cross(u).normalize(), b = u.clone().cross(a).normalize(), k = rgb('#00897b'), l = Math.max(0.002, half * 0.012); const P = (r, x, y) => u.clone().multiplyScalar(r).addScaledVector(a, x).addScaledVector(b, y);
  for (let n = Math.ceil((near + shift) / LAMBDA); n * LAMBDA - shift < far; n += 1) { const r = n * LAMBDA - shift, e = clamp((r - near) / 0.2) * clamp((far - r) / (0.4 * (far - near))); if (e <= 0) continue; const g = (x0, x1, y0, y1, q) => quad(pos, col, [P(r, x0, y0), P(r, x1, y0), P(r, x0, y1), P(r, x1, y1)], [...k, q * e]);
    g(-half, half, -half, half, alpha); for (const s of [-1, 1]) { g(-half, half, s * half - l, s * half + l, rim); g(s * half - l, s * half + l, -half, half, rim); } }
}
const behind = (at) => enu(direction(at)).dot(camera.position.clone().normalize()) < 0.2 || at[1] > 50; // the others would hide the board
const spot = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };

function write(text, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 120 } = {}) {
  ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.textBaseline = 'alphabetic'; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(text).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(text, x, y); ctx.restore();
}
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function pill(text, x, y, color) { ctx.font = `700 34px ${FONT}`; const w = ctx.measureText(text).width + 48; panel(x, y, w, 58, 29, color, 0); write(text, x + 24, y + 41, 34, { color: '#fff' }); return x + w + 14; }
function tag(text, [x, y], color, r) { ctx.font = `700 ${1.15 * r}px ${FONT}`; const w = Math.max(2 * r, ctx.measureText(text).width + 1.1 * r); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x - w / 2, y - r, w, 2 * r, r); ctx.fill(); write(text, x, y + 0.42 * r, 1.15 * r, { color: '#fff', align: 'center' }); }

function draw3d(now, s, idea, sky = true) {
  const R = rotation(now.roll, now.pitch, now.heading); const [f, l, u] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((v) => enu(apply(R, v))); const r = l.clone().multiplyScalar(-1);
  board.matrix.set(f.x, u.x, r.x, 0, f.y, u.y, r.y, 0, f.z, u.z, r.z, 0, 0, 0, 0, 1); board.matrixWorldNeedsUpdate = true;
  const [az, el, dist] = [((mix(172, 209, idea) + 4 * Math.sin(s / 4)) * Math.PI) / 180, (mix(31, 13, idea) * Math.PI) / 180, mix(4.75, 4.3, idea)]; const look = new THREE.Vector3(0, mix(-0.24, -0.3, idea), 0);
  camera.position.set(Math.sin(az) * Math.cos(el), Math.sin(el), -Math.cos(az) * Math.cos(el)).multiplyScalar(dist).add(look); camera.lookAt(look); camera.updateMatrixWorld();
  const [pos, col] = [[], []]; const shift = s * (idea > 0.5 ? 0.13 : 0.3); // the waves come down, metres
  if (sky && idea < 1) for (const [, at] of Object.entries(SATELLITES)) if (behind(at)) fronts(pos, col, direction(at), shift, 0.3, 1.5, 0.045, 0.16 * (1 - idea), 0.75 * (1 - idea));
  if (idea > 0) fronts(pos, col, direction(SATELLITES[WAVE]), shift, -0.62, 1.7, 0.46, 0.13 * idea, 0.8 * idea);
  fill(waves, pos, col);
  { const [p, c] = [[], []]; const tip = f.clone().multiplyScalar(0.78).setY(floor + 0.012), side = new THREE.Vector3(-tip.z, 0, tip.x).normalize(), at = (d, w) => f.clone().setY(0).normalize().multiplyScalar(d).addScaledVector(side, w).setY(floor + 0.006); const k = [...rgb(TEAL), 1]; quad(p, c, [at(0.15, -0.012), at(0.15, 0.012), at(0.62, -0.012), at(0.62, 0.012)], k); quad(p, c, [at(0.61, -0.05), at(0.61, 0.05), at(0.73, 0), at(0.73, 0)], k); fill(arrow, p, c); }
  renderer.render(scene, camera); ctx.drawImage(gl, 0, 0);
  if (sky && idea < 1) { ctx.save(); ctx.globalAlpha = 1 - idea; for (const [name, at] of Object.entries(SATELLITES)) if (behind(at) && !['G13', 'G23'].includes(name)) { const [x, y] = spot(enu(direction(at)).multiplyScalar(at[1] > 50 ? 0.5 : 0.78)); if (y > 420 && y < 1300 && x > 60 && x < W - 60) tag(name, [x, y], TEAL, 19); } ctx.restore(); }
  const phases = local.map((p) => { const v = apply(R, p), d = direction(SATELLITES[WAVE]); const x = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2] + shift) / LAMBDA; return x - Math.floor(x); });
  local.forEach((p, i) => { const xy = spot(enu(apply(R, p))); tag(`${i + 1}`, [xy[0], xy[1] - 58], COLORS[i], 23); if (idea > 0.5) { const flash = Math.exp(-phases[i] / 0.2); ctx.strokeStyle = COLORS[i]; ctx.globalAlpha = flash; ctx.lineWidth = 9; ctx.beginPath(); ctx.arc(xy[0], xy[1], 30 + 60 * phases[i], 0, 7); ctx.stroke(); ctx.globalAlpha = 1; } });
  return phases;
}
function top3(step, since, tags) {
  const g = ctx.createLinearGradient(0, 0, 0, 500); g.addColorStop(0, PAPER); g.addColorStop(0.7, 'rgba(241,237,229,0.9)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 500);
  const u = step ? ease(since / 0.25) : 1; TEXT.heads[step].forEach((line, i) => write(line, 60, 170 + 108 * i + 22 * (1 - u), 90, { weight: 800, alpha: u })); let x = 60; for (const [text, color] of tags) x = pill(text, x, 330, color);
}
const COLUMN = [150, W - 90, 1622, 1788];
function dots(points, [a, b], [lo, hi], until, lines, r) {
  const [left, right, up, down] = COLUMN, x = (t) => left + ((t - a) / (b - a)) * (right - left), y = (h) => down - ((h - lo) / (hi - lo)) * (down - up);
  for (const h of lines) { ctx.fillStyle = 'rgba(40,36,28,0.14)'; ctx.fillRect(left, y(h) - 1, right - left, 2); write(`${Math.round(h) % 360}°`, left - 14, y(h) + 10, 28, { align: 'right', weight: 600, color: MUTED }); }
  ctx.fillStyle = TEAL; let last = null; for (const [t, h] of points) if (t >= a && t <= Math.min(b, until)) { ctx.beginPath(); ctx.arc(x(t), y(h), r, 0, 7); ctx.fill(); last = [t, h]; } if (last) { ctx.beginPath(); ctx.arc(x(until), y(last[1]), 14, 0, 7); ctx.fill(); }
}
function readout(now, legend) {
  panel(40, 1340, W - 80, 530, 44, 'rgba(255,254,250,0.96)'); write(TEXT.heading, 90, 1470, 50, { weight: 600, color: MUTED }); const value = `${(((now.heading % 360) + 360) % 360).toFixed(1)}°`; write(value === '360.0°' ? '0.0°' : value, W - 90, 1510, 190, { align: 'right', weight: 800, color: TEAL }); write(TEXT.chart, 90, 1586, 30, { weight: 600, color: MUTED }); write(legend, 90, 1842, 27, { weight: 500, color: MUTED, max: W - 180 });
}

const first = turns[1]; const points = Array.from(first.t, (t, i) => [t, first.heading[i]]);
const still = pose(first, 331630, 6);
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS; ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H);
  if (s < IDEA) {
    const t = TURN_FROM + SPEED * s, now = pose(first, t); draw3d(now, s, 0); const step = s < 3.2 ? 0 : 1; top3(step, s - 3.2, [[TEXT.real, RED], [TEXT.fast, INK]]);
    readout(now, TEXT.legend[0]); dots(points, [331590, TURN_FROM + SPEED * IDEA], [55, 160], t, [63, 108, 153], 4);
  } else if (s < HOURS) {
    const idea = ease((s - IDEA) / 0.6) * (1 - ease((s - HOURS + 0.3) / 0.3)); const phases = draw3d(still, s, idea); top3(2, s - IDEA, [[TEXT.idea, TEAL], [TEXT.slow, MUTED]]);
    panel(40, 1340, W - 80, 530, 44, 'rgba(255,254,250,0.96)'); write(TEXT.phase, W / 2, 1424, 42, { align: 'center', weight: 600, color: MUTED, max: W - 180 });
    phases.forEach((p, i) => { const [x, y, r] = [150 + 195 * i, 1590, 78], a = -Math.PI / 2 + 2 * Math.PI * p; ctx.fillStyle = `${COLORS[i]}2a`; ctx.beginPath(); ctx.arc(x, y, r, 0, 7); ctx.fill(); ctx.fillStyle = COLORS[i]; ctx.beginPath(); ctx.moveTo(x, y); ctx.arc(x, y, r, -Math.PI / 2, a); ctx.closePath(); ctx.fill(); tag(`${i + 1}`, [x, y + 146], COLORS[i], 28); });
  } else if (s < END) {
    const t = clockAt(s - HOURS), k = SPANS.findIndex(([a, b]) => t >= a - 40 && t <= b + 6); const now = k >= 0 ? pose(turns[k], clamp(t, turns[k].t[0], turns[k].t[turns[k].n - 1])) : pose(all, t, 20); draw3d(now, s, 0, false); // the satellites move during two hours
    top3(3, s - HOURS, [[TEXT.real, RED], [TEXT.hours, INK]]);
    readout(now, TEXT.legend[1]); dots(stairs, [330200, 337560], [315, 620], t, [333, 423, 513, 603], 3);
  } else {
    const e = s - END; TEXT.end.forEach((line, i) => write(line, 70, 250 + 128 * i, 116, { weight: 800 }));
    TEXT.results.forEach(([big, small], i) => { const u = ease((e - 0.1 - 0.2 * i) / 0.4), y = 460 + 316 * i; ctx.save(); ctx.globalAlpha = u; panel(70, y, W - 140, 280, 40, '#fffefa'); write(big, 120, y + 158, 142, { weight: 800, color: TEAL, max: W - 240 }); write(small, 122, y + 232, 40, { weight: 600, color: MUTED, max: W - 244 }); ctx.restore(); });
    TEXT.sub.forEach((line, i) => write(line, 70, 1478 + 62 * i, 38 - 3 * i, { weight: i ? 500 : 700, color: i ? MUTED : INK, max: W - 140 })); panel(70, 1690, W - 140, 110, 40, TEAL, 0.2); write('github.com/rsasaki0109/gnssplusplus-library', W / 2, 1759, 40, { color: '#fff', align: 'center', max: W - 200 });
  }
  const flash = Math.max(0, ...[HOURS, END].map((at) => (s >= at ? 1 - (s - at) / 0.2 : 0))); if (flash > 0) { ctx.fillStyle = `rgba(255,254,250,${0.9 * flash})`; ctx.fillRect(0, 0, W, H); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { still: still.heading, plan: plan.at(-1), stairs: [Math.min(...stairs.filter(([t]) => t > 330200).map((x) => x[1])), Math.max(...stairs.map((x) => x[1]))] };
window.ready = true;
