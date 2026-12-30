// Vertical film about the places of the antennas (gnss antenna-layout): a drone aims a beam at a target 50 m away by the attitude
// computed from its antennas, with five layouts on the same part of one simulated flight.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every hit and number comes from make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { buildVillage, makeDrone, placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['アンテナが近いと', '的を外す'], ['離して置くと', '当たりが寄る'], ['1本減らすと', '少し広がる'], ['2本だけだと', '姿勢が出ない'], ['3本＋IMUなら', 'ほぼ真ん中']],
    names: ['4本・間隔は半分', '4本・四隅', '3本・角', '2本・対角', '3本・角 ＋ IMU'], tag: 'シミュレーション', fast: '同じ飛行を3倍速', aim: '計算した姿勢をたよりに、50 m先の的を狙う', error: '姿勢の誤差（12回の飛行の95 %がこれ以内）', off: (m) => `50 m先で 約${m} m`, none: '決まらない', noneWhy: 'IMUなしでは3本いる', imu: 'IMUなし', imu1: 'IMUあり',
    end: ['組む前に、', '置き方を比べる'], sub: ['前後50 cm × 左右40 cm の機体、12回の模擬飛行', '実機の誤差はこれより大きいはず。比べる目安に'], cmd: '$ gnss antenna-layout --size 0.5x0.4', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['Antennas close:', 'it misses'], ['Farther apart,', 'the hits close in'], ['One less,', 'a little wider'], ['With only two,', 'no attitude'], ['Three and an IMU:', 'near the middle']],
    names: ['4, half as far apart', '4 corners', '3 corners', '2, diagonal', '3 corners + IMU'], tag: 'Simulated', fast: 'the same flight, 3x speed', aim: 'Aiming at a target 50 m away by the computed attitude', error: 'Attitude error (95 % within, 12 flights)', off: (m) => `about ${m} m at 50 m`, none: 'unknown', noneWhy: 'three are needed without an IMU', imu: 'no IMU', imu1: 'with IMU',
    end: ['Compare layouts', 'before you build'], sub: ['A frame of 50 cm by 40 cm, 12 simulated flights', 'Expect larger errors on a real one: use it to compare'], cmd: '$ gnss antenna-layout --size 0.5x0.4', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
// The vendored three.js does not name these two.
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor;
const D = await (await fetch('/data/layout.json')).json();
const CUTS = [0, 3.3, 6.5, 9.7, 12.0], END = 15.6, LENGTH = 20, FADE = 0.45, SPEED = 3, FROM = 15.5, FAR = 50, BOARD = 4.6; // FROM: second of the flight at which each layout starts

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140, to = ctx } = {}) { to.save(); to.globalAlpha *= alpha; to.textAlign = align; to.fillStyle = color; to.font = `${weight} ${size}px ${FONT}`; const w = to.measureText(words).width; if (w > max) to.font = `${weight} ${(size * max) / w}px ${FONT}`; to.fillText(words, x, y); to.restore(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }

// ---------------------------------------------------------------- scene: x east, y up, z south
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene(); scene.background = new THREE.Color('#dfe6e6'); scene.fog = new THREE.Fog('#dfe6e6', 60, 330);
const camera = new THREE.PerspectiveCamera(38, W / H, 0.05, 500); scene.add(new THREE.HemisphereLight(0xffffff, 0xd8cfc2, 1.7));
const HOME = new THREE.Vector3(-26, 19, 58), AIM = HOME.clone().add(new THREE.Vector3(0, 0, -FAR));
const sun = new THREE.DirectionalLight(0xffeccf, 2.4); sun.position.copy(HOME).add(new THREE.Vector3(34, 70, 40)); sun.target.position.copy(HOME).add(new THREE.Vector3(0, -8, -28)); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -45, right: 45, top: 45, bottom: -45, near: 5, far: 220 }); sun.shadow.bias = -0.0003; sun.shadow.normalBias = 0.02; scene.add(sun, sun.target); buildVillage(scene);
const lamp = new THREE.DirectionalLight(0xffffff, 0.5); lamp.position.set(0, 4, 10); scene.add(lamp);
const face = document.createElement('canvas'); face.width = face.height = 1024; const draw = face.getContext('2d'), skin = new THREE.CanvasTexture(face); skin.colorSpace = 'srgb'; skin.anisotropy = 8;
const board = new THREE.Mesh(new THREE.CircleGeometry(BOARD, 96), new THREE.MeshBasicMaterial({ map: skin, fog: false })); board.position.copy(AIM); scene.add(board);
const back = new THREE.Mesh(new THREE.CylinderGeometry(BOARD + 0.12, BOARD + 0.12, 0.3, 96), new THREE.MeshLambertMaterial({ color: '#8b6b4a' })); back.rotation.x = Math.PI / 2; back.position.copy(AIM).add(new THREE.Vector3(0, 0, -0.2)); back.castShadow = true; scene.add(back);
for (const s of [-1, 1]) { const post = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.26, AIM.y + 1, 16), new THREE.MeshLambertMaterial({ color: '#8b6b4a' })); post.position.set(AIM.x + s * 2.6, (AIM.y - 1) / 2, AIM.z - 0.5); post.castShadow = true; scene.add(post); }

// The drone has its four arms in every layout; its antennas move along them. makeDrone() adds nine parts per arm, the last four are the antenna.
const CORNERS = [[0.25, 0.2, 0], [0.25, -0.2, 0], [-0.25, -0.2, 0], [-0.25, 0.2, 0]], drone = makeDrone(CORNERS, ANTENNA_COLORS); scene.add(drone.group);
const antennas = CORNERS.map((_, k) => drone.group.children.slice(1 + 9 * k + 5, 1 + 9 * k + 9)); antennas.flat().forEach((m) => { m.userData.home = m.position.clone(); m.userData.scale = m.scale.clone(); });
/** Where antenna k is in each layout: [share of the arm, there or not]. */
const SPOTS = D.shots.map(({ places }) => CORNERS.map((c) => { const p = places.find((q) => Math.sign(q[0]) === Math.sign(c[0]) && Math.sign(q[1]) === Math.sign(c[1])); return p ? [p[0] / c[0], 1] : [1, 0]; }));

// ---------------------------------------------------------------- the flight and what was computed
const matrix = (R) => new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1), spin = (R) => new Quaternion().setFromRotationMatrix(matrix(R));
function at(series, t) { // attitude at t, or null where none was computed near it
  let [a, b] = [0, series.t.length - 1]; if (b < 0 || t < series.t[0] || t > series.t[b]) return null; while (b - a > 1) { const m = (a + b) >> 1; if (series.t[m] <= t) a = m; else b = m; }
  return series.t[b] - series.t[a] > 0.25 ? null : spin(series.R[a]).slerp(spin(series.R[b]), (t - series.t[a]) / (series.t[b] - series.t[a]));
}
const unit = new THREE.Vector3(0, 1, 0); // to the target: north
/** Where the beam meets the target (m, right and up of its middle). It is aimed with the computed attitude, and the vehicle has the true one. */
function hit(shot, t) { const [real, found] = [at(D, t), at(shot, t)]; if (!found) return null; const d = unit.clone().applyQuaternion(found.invert()).applyQuaternion(real); return [(FAR * d.x) / d.y, (FAR * d.z) / d.y]; }
const HITS = D.shots.map((shot, i) => { const last = FROM + SPEED * ((CUTS[i + 1] ?? END) - CUTS[i] + FADE); return shot.t.filter((t) => t >= FROM && t <= last).map((t) => [t, hit(shot, t)]).filter(([, p]) => p); });
const stepAt = (s) => CUTS.findLastIndex((c) => s >= c);
const poseIn = (i, s) => at(D, FROM + SPEED * (s - CUTS[i]));
const rows = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };

function paintBoard(i, t, fresh) {
  const k = 512 / BOARD, ring = (r, color) => { draw.fillStyle = color; draw.beginPath(); draw.arc(512, 512, r * k, 0, 7); draw.fill(); };
  ring(9, '#fffdf7'); [[4, '#f3d9cc'], [3, '#fffdf7'], [2, '#eaa58a'], [1, '#fffdf7'], [0.35, '#c2491d']].forEach(([r, c]) => ring(r, c));
  draw.strokeStyle = 'rgba(70,50,40,0.35)'; draw.lineWidth = 3; [1, 2, 3, 4].forEach((r) => { draw.beginPath(); draw.arc(512, 512, r * k, 0, 7); draw.stroke(); }); [1, 2, 3, 4].forEach((r) => write(`${r} m`, 512, 512 + r * k - 14, 34, { to: draw, align: 'center', color: 'rgba(70,50,40,0.75)', weight: 800 }));
  HITS[i].forEach(([when, [x, y]]) => { if (when > t) return; draw.fillStyle = '#0b5bd3'; draw.strokeStyle = '#fff'; draw.lineWidth = 3; draw.globalAlpha = fresh; draw.beginPath(); draw.arc(512 + x * k, 512 - y * k, 13, 0, 7); draw.fill(); draw.stroke(); draw.globalAlpha = 1; });
  if (!D.shots[i].t.length) write('?', 512, 700, 540, { to: draw, align: 'center', color: 'rgba(37,40,44,0.8)', weight: 800 }); skin.needsUpdate = true;
}

function drawTake(s) {
  const i = stepAt(s), since = s - CUTS[i], t = FROM + SPEED * since, shot = D.shots[i], change = i ? ease(since / 0.45) : 1;
  let pose = poseIn(i, s); if (i && change < 1) pose = poseIn(i - 1, s).slerp(pose, change); // back to the start of the same part of the flight
  const place = HOME.clone().add(new THREE.Vector3(0.05 * Math.sin(1.3 * s), 0.035 * Math.sin(1.9 * s + 1), 0)), R = rows(pose); placeDrone(drone.group, R, place); drone.rotors.forEach((r, n) => { r.rotation.y = (n % 2 ? -1 : 1) * (s * 61 + n); });
  antennas.forEach((parts, k) => { const [to, from] = [SPOTS[i][k], SPOTS[Math.max(0, i - 1)][k]], share = mix(from[0], to[0], change), there = mix(from[1], to[1], change); parts.forEach((m) => { m.position.copy(m.userData.home).add(new THREE.Vector3(CORNERS[k][0] * (share - 1), 0.25 * (1 - there), -CORNERS[k][1] * (share - 1))); m.scale.copy(m.userData.scale).multiplyScalar(Math.max(there, 1e-3)); m.visible = there > 0.02; }); });
  paintBoard(i, t, 1);
  const near = 1 - ease(s / 2.4), side = 0.2 * Math.sin(s / 3.1 - 0.6), back = mix(2.25, 1.75, near), high = mix(0.31, 0.27, near), down = 0.062;
  camera.position.copy(HOME).add(new THREE.Vector3(side, high, back)); camera.lookAt(camera.position.x - side * 0.6, camera.position.y - 10 * down, camera.position.z - 10); camera.updateMatrixWorld(); renderer.render(scene, camera); ctx.drawImage(canvas, 0, 0);
  const spot = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; }, body = (p, q = pose) => { const v = new THREE.Vector3(...p).applyQuaternion(q); return new THREE.Vector3(v.x, v.z, -v.y).add(place); };
  const point = change >= 1 ? hit(shot, t) : null;
  if (point) { // the beam
    const [a, b] = [spot(body([0.12, 0, -0.07])), spot(AIM.clone().add(new THREE.Vector3(point[0], point[1], 0.05)))]; ctx.save(); ctx.lineCap = 'round'; for (const [w, c] of [[26, 'rgba(20,110,255,0.16)'], [13, 'rgba(20,110,255,0.35)'], [5, '#e9f3ff']]) { ctx.strokeStyle = c; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); }
    const glow = ctx.createRadialGradient(...b, 2, ...b, 46); glow.addColorStop(0, '#fff'); glow.addColorStop(0.3, 'rgba(40,130,255,0.85)'); glow.addColorStop(1, 'rgba(40,130,255,0)'); ctx.fillStyle = glow; ctx.beginPath(); ctx.arc(...b, 46, 0, 7); ctx.fill(); ctx.restore();
  }
  const g = ctx.createLinearGradient(0, 0, 0, 540); g.addColorStop(0, 'rgba(241,237,229,1)'); g.addColorStop(0.78, 'rgba(241,237,229,0.95)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 540);
  const u = i ? ease(since / 0.25) : 1, bad = i === 0 || i === 3; TEXT.heads[i].forEach((words, n) => write(words, 70, 206 + 116 * n + 26 * (1 - u), 96, { weight: 800, alpha: u, color: n ? (bad ? RED : i === 4 || i === 1 ? TEAL : INK) : INK })); tag(TEXT.fast, tag(TEXT.tag, 70, 364, RED), 364, '#5b5f63');
  drawPanel(i, shot, since);
}
function diagram(i, x, y, size) { // from above, front up
  const at2 = ([a, b]) => [x - (b / 0.25) * size, y - (a / 0.25) * size]; ctx.save(); ctx.strokeStyle = '#cfc9bc'; ctx.lineWidth = 9; ctx.lineCap = 'round'; for (const n of [0, 1]) { ctx.beginPath(); ctx.moveTo(...at2(CORNERS[n])); ctx.lineTo(...at2(CORNERS[n + 2])); ctx.stroke(); } ctx.fillStyle = '#cfc9bc'; ctx.beginPath(); ctx.moveTo(x, y - size * 1.12); ctx.lineTo(x + 14, y - size * 0.86); ctx.lineTo(x - 14, y - size * 0.86); ctx.fill();
  SPOTS[i].forEach(([share, there], k) => { const [a, b] = at2([CORNERS[k][0] * share, CORNERS[k][1] * share]); ctx.beginPath(); ctx.arc(a, b, size * 0.2, 0, 7); if (there) { ctx.fillStyle = ANTENNA_COLORS[k]; ctx.fill(); } else { ctx.setLineDash([7, 7]); ctx.lineWidth = 4; ctx.fillStyle = '#fffefa'; ctx.fill(); ctx.stroke(); ctx.setLineDash([]); } }); ctx.restore();
}
const metres = (p95) => (FAR * Math.tan((p95 * Math.PI) / 180)).toFixed(1);
function drawPanel(i, shot, since) {
  panel(50, 1466, W - 100, 366, 44, 'rgba(255,254,250,0.97)'); diagram(i, 205, 1640, 104); const u = i ? ease(since / 0.3) : 1; ctx.save(); ctx.globalAlpha = u;
  write(TEXT.names[i], 370, 1548, 50, { weight: 800, max: 440 }); const chip = shot.imu ? TEXT.imu1 : TEXT.imu; ctx.font = `700 28px ${FONT}`; const w = ctx.measureText(chip).width + 36; panel(990 - w, 1510, w, 48, 24, shot.imu ? TEAL : '#8b877d', 0); write(chip, 990 - w / 2, 1544, 28, { color: '#fff', align: 'center' });
  if (shot.p95 === null) { write(TEXT.none, 370, 1700, 104, { weight: 800, color: RED }); write(TEXT.noneWhy, 370, 1762, 34, { weight: 600, color: MUTED, max: 610 }); } else {
    write(TEXT.error, 370, 1606, 32, { weight: 600, color: MUTED, max: 610 }); write(`${shot.p95.toFixed(1)}°`, 370, 1734, 124, { weight: 800, color: shot.p95 < 1 ? TEAL : INK }); write(TEXT.off(metres(shot.p95)), 664, 1728, 40, { weight: 700, color: MUTED, max: 330 }); }
  ctx.restore(); write(TEXT.aim, 370, 1800, 26, { weight: 500, color: MUTED, max: 620 });
}
function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 250 + 128 * i, 112, { weight: 800 })); panel(50, 450, W - 100, 900, 44, '#fffefa');
  write(TEXT.error, 100, 526, 34, { weight: 600, color: MUTED }); const order = [3, 0, 2, 1, 4];
  order.forEach((i, n) => {
    const shot = D.shots[i], y = 634 + 156 * n, u = ease((s - 0.1 - 0.13 * n) / 0.35); ctx.save(); ctx.globalAlpha = u; diagram(i, 158, y, 50); write(TEXT.names[i], 250, y - 16, 40, { weight: 700, max: 500 }); if (n) { ctx.fillStyle = '#e5e0d5'; ctx.fillRect(100, y - 78, W - 200, 2); }
    if (shot.p95 === null) write(TEXT.none, 980, y + 18, 50, { weight: 800, align: 'right', color: RED }); else { ctx.fillStyle = '#ece7dc'; ctx.beginPath(); ctx.roundRect(250, y + 12, 500, 22, 11); ctx.fill(); ctx.fillStyle = shot.p95 < 1 ? TEAL : '#0b5bd3'; ctx.beginPath(); ctx.roundRect(250, y + 12, (500 * shot.p95 * u) / 4, 22, 11); ctx.fill(); write(`${shot.p95.toFixed(1)}°`, 980, y + 22, 66, { weight: 800, align: 'right', color: shot.p95 < 1 ? TEAL : INK }); } ctx.restore();
  });
  panel(50, 1396, W - 100, 122, 30, INK, 0.2); ctx.save(); ctx.font = '600 38px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.fillText(TEXT.cmd, 96, 1470); ctx.restore(); TEXT.sub.forEach((words, i) => write(words, 70, 1590 + 56 * i, 38, { weight: 500, color: MUTED, max: W - 140 }));
  panel(50, 1702, W - 100, 100, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1765, 38, { color: '#fff', align: 'center', max: W - 180 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END + FADE / 2) / FADE);
  if (u <= 0) drawTake(s); else if (u >= 1) drawEnd(s - END);
  else { const both = [() => drawTake(s), () => drawEnd(Math.max(0, s - END))].map((f) => { f(); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; }); ctx.drawImage(both[0], -u * W, 0); ctx.drawImage(both[1], (1 - u) * W, 0); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = HITS.map((h, i) => ({ name: D.shots[i].name, imu: D.shots[i].imu, hits: h.length, off: h.length && +h.map(([, p]) => Math.hypot(...p)).sort((a, b) => a - b)[Math.floor(0.95 * h.length)].toFixed(2), outside: h.filter(([, p]) => Math.hypot(...p) > BOARD).length }));
window.ready = true;
