// Vertical film: an IMU that gives moments takes the shaking of the rotors for a slow turn, and what helps.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Flight, vibration and attitudes come from make_data.py.
// Only the shaking of the first part is drawn larger and slower; the computed attitude is drawn as it is.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { makeCityscape } from '../../../web/js/cityscape.js';
import { makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['ロータの速い揺れが', '「回転」に見える'], ['それを信じると', '姿勢がずれていく'], ['IMUを疑うと', 'ずれても、戻ってくる'], ['IMUが平均を出せば', '機体に重なる']],
    tag: 'シミュレーション', slow: '1/40のスロー・揺れは200倍', same: ['実際の速さ', '同じ飛行をもう一度', '同じ飛行をもう一度'],
    rate: '揺れによる回転の速さ', truth: '本当の揺れ', read: 'IMUの読み取り（毎秒200回）', seen: 'IMUに見える回転', real: '平均すると', unit: '°/秒',
    off: '計算した姿勢のずれ', names: ['IMUが瞬間の値を出す', '瞬間の値＋IMUを疑う', 'IMUが平均の値を出す'], legend: '線の枠＝計算した姿勢（アンテナ4本＋IMU）　機体＝本当の姿勢',
    foot: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像',
    end: ['IMUの設定で', 'ここまで変わる'], bars: '姿勢のずれ（12機の模擬飛行、95%がこれ以内）', rows: ['アンテナだけ', '＋ IMU（瞬間の値）', '＋ IMU（瞬間の値）・疑う', '＋ IMU（平均の値）'],
    note: ['振動 30 m/s²。羽根の揺れが毎秒約200回になる機体での例', '弱い振動では「疑う」はアンテナだけより悪い。実機では未確認'], cmd: 'gnss multi-antenna … --imu imu.csv --imu-check on', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['Rotors shake fast:', 'it looks like a turn'], ['Believe it, and the', 'attitude drifts off'], ['Doubt the IMU:', 'off, then back'], ['An IMU that averages:', 'right on the drone']],
    tag: 'Simulated', slow: '1/40 speed, shaking 200x', same: ['Real speed', 'The same flight again', 'The same flight again'],
    rate: 'Turning from the vibration', truth: 'what it does', read: 'what the IMU reads, 200 a second', seen: 'The IMU sees', real: 'On average', unit: '°/s',
    off: 'Computed attitude off by', names: ['IMU gives moments', 'The same, IMU doubted', 'IMU gives means'], legend: 'Line frame: computed (4 antennas + IMU). Drone: true attitude',
    foot: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up',
    end: ['The IMU setting', 'decides'], bars: 'Attitude error (12 simulated flights, 95 % within)', rows: ['Antennas alone', '+ IMU, moments', '+ IMU, moments, doubted', '+ IMU, means'],
    note: ['Vibration 30 m/s², blades passing some 200 times a second', 'In weak vibration doubting is worse than no IMU. No real drone yet'], cmd: 'gnss multi-antenna … --imu imu.csv --imu-check on', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor; // the vendored three.js does not name these two
const D = await (await fetch('/data/shake.json')).json(), PLACES = D.places;
const M = D.moment, LARGER = 200, CUTS = [0, 4.6, 10.0, 15.4], END = 19.4, LENGTH = 23.4, FROM = 7.0, TO = 12.4, RUNS = [null, 'moments', 'checked', 'means'], COLORS = [RED, RED, '#0b5bd3', TEAL];

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }

// ---------------------------------------------------------------- scene: x east, y up, z south
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false);
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(38, W / H, 0.2, 3000), HOME = new THREE.Vector3(49, 225, 327);
const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json();
const town = makeCityscape(renderer, scene, buildings, [[HOME.x, -HOME.z, HOME.y]]), fill = new THREE.DirectionalLight(0xffffff, 0.55); scene.add(fill, fill.target); // from the viewer, for the side in the shade
const drone = makeDetailedDrone(PLACES, ANTENNA_COLORS), discs = whirl(drone); drone.group.traverse((o) => { o.receiveShadow = false; }); scene.add(drone.group);

const matrix = (R) => new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1), spin = (R) => new Quaternion().setFromRotationMatrix(matrix(R));
const rows = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };
function around(times, t) { let [a, b] = [0, times.length - 1]; while (b - a > 1) { const m = (a + b) >> 1; if (times[m] <= t) a = m; else b = m; } return [a, b, clamp((t - times[a]) / (times[b] - times[a]))]; }
const at = (series, t) => { const [a, b, u] = around(series.t, t); return spin(series.R[a]).slerp(spin(series.R[b]), u); };
const turned = (v) => { const a = v.length(); return a < 1e-9 ? new Quaternion() : new Quaternion().setFromAxisAngle(v.clone().normalize(), a); };
const place = (p, q) => { const v = new THREE.Vector3(...p).applyQuaternion(q); return new THREE.Vector3(v.x, v.z, -v.y).add(HOME); };
const screen = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
const path = (points) => { ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); };
const heading = (t) => { let [x, y] = [0, 0]; for (let k = -10; k <= 10; k += 1) { const R = rows(at(D.flight, clamp(t + 0.1 * k, 0, 39))); x += R[0]; y += R[3]; } return Math.atan2(x, y); }; // from north to east
const offAt = (run, t) => { const r = D.runs[run], [a, b, u] = around(r.t, t); return mix(r.off[a], r.off[b], u); };
function look(way, el, far, down = 0.05) { camera.position.copy(HOME).add(new THREE.Vector3(Math.sin(way) * Math.cos(el), Math.sin(el), -Math.cos(way) * Math.cos(el)).multiplyScalar(far)); camera.lookAt(HOME.x, HOME.y - down, HOME.z); camera.updateMatrixWorld(); fill.position.copy(camera.position); fill.target.position.copy(HOME); fill.target.updateMatrixWorld(); }
function header(part, since, extra) {
  const paper = '241,237,229', g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, `rgba(${paper},1)`); g.addColorStop(0.68, `rgba(${paper},0.92)`); g.addColorStop(1, `rgba(${paper},0)`); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const h = part ? ease(since / 0.3) : 1; TEXT.heads[part].forEach((words, n) => write(words, 70, 206 + 114 * n + 24 * (1 - h), 92, { weight: 800, alpha: h, color: n ? COLORS[part] : INK, max: W - 120 })); tag(extra, tag(TEXT.tag, 70, 364, RED), 364, '#5b5f63');
  ctx.fillStyle = `rgba(${paper},0.9)`; ctx.fillRect(0, 1850, W, 70); write(TEXT.foot, 60, 1893, 24, { weight: 500, color: MUTED, max: W - 120 });
}

// ---------------------------------------------------------------- 1: a tenth of a second, slowly
function drawShake(s) {
  const u = clamp(s / (CUTS[1] - 0.5)), last = M.rate.length - 1, x = u * last, i = Math.min(Math.floor(x), last - 1), between = (a) => a[i].map((v, k) => mix(v, a[i + 1][k], x - i)), real = at(D.flight, M.t), turn = new THREE.Vector3(...between(M.turn)).multiplyScalar(LARGER), shift = between(M.shift).map((v) => v * LARGER);
  const q = real.clone().multiply(turned(turn)), base = place(shift, real); placeDrone(drone.group, rows(q), base); discs.forEach((m, k) => { m.visible = false; const blades = drone.rotors[k].userData.blades; blades.visible = true; blades.rotation.y = 0.7 * k + (k % 2 ? -1 : 1) * 2 * Math.PI * 100 * M.seconds * u; });
  look(heading(M.t) + 0.62 + 0.12 * u, 0.3, mix(1.95, 1.8, ease(u)), 0.16); town.render(camera, M.t); ctx.drawImage(canvas, 0, 0); header(0, s, TEXT.slow);
  panel(50, 1310, W - 100, 518, 44, 'rgba(255,254,250,0.97)'); write(TEXT.rate, 100, 1384, 36, { weight: 600, color: MUTED, max: 420 });
  const [left, right, middle] = [100, 980, 1560], high = 92 / Math.max(...M.rate.map(Math.abs)), X = (n) => left + ((right - left) * n) / last, Y = (v) => middle - v * high; ctx.lineCap = ctx.lineJoin = 'round';
  ctx.strokeStyle = '#d9d4c8'; ctx.lineWidth = 2; path([[left, middle], [right, middle]]); ctx.strokeStyle = '#8d9297'; ctx.lineWidth = 4; path([...Array(i + 1).keys()].map((n) => [X(n), Y(M.rate[n])]).concat([[X(x), Y(mix(M.rate[i], M.rate[i + 1], x - i))]]));
  const read = [...Array(Math.floor(x / M.every) + 1).keys()].map((n) => n * M.every); ctx.strokeStyle = RED; ctx.lineWidth = 6; path(read.map((n) => [X(n), Y(M.rate[n])])); read.forEach((n) => { ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(X(n), Y(M.rate[n]), 13, 0, 7); ctx.fill(); ctx.fillStyle = RED; ctx.beginPath(); ctx.arc(X(n), Y(M.rate[n]), 9, 0, 7); ctx.fill(); });
  [[TEXT.truth, '#8d9297', 100], [TEXT.read, RED, 400]].forEach(([words, c, at0]) => { ctx.fillStyle = c; ctx.beginPath(); ctx.roundRect(at0, 1686, 44, 10, 5); ctx.fill(); write(words, at0 + 58, 1702, 30, { weight: 600, max: at0 > 200 ? 520 : 230 }); });
  const seen = read.reduce((sum, n) => sum + M.rate[n], 0) / read.length, mean = M.rate.reduce((a, b) => a + b, 0) / M.rate.length; write(TEXT.real, 100, 1786, 34, { weight: 600, color: MUTED }); write(`${Math.abs(mean).toFixed(0)}${TEXT.unit}`, 300, 1790, 58, { weight: 800, max: 200 }); write(TEXT.seen, 500, 1786, 34, { weight: 600, color: MUTED, max: 265 }); write(`${Math.abs(seen).toFixed(0)}${TEXT.unit}`, 980, 1790, 72, { weight: 800, color: RED, align: 'right', max: 200 });
}

// ---------------------------------------------------------------- 2 to 4: the same flight three times
function drawFlight(part, s) {
  const since = Math.max(0, s - CUTS[part]), t = Math.min(FROM + since + (part === 3 ? 1.4 : 0), TO + 0.3), run = RUNS[part], real = at(D.flight, t), color = COLORS[part];
  placeDrone(drone.group, rows(real), HOME); discs.forEach((m, i) => { m.visible = true; drone.rotors[i].userData.blades.visible = false; m.rotation.z = (i % 2 ? -1 : 1) * 34 * t; });
  look(heading(t) + 0.95 + 0.2 * Math.sin(0.5 * t), 0.3, 1.86); town.render(camera, t); ctx.drawImage(canvas, 0, 0); ctx.lineCap = ctx.lineJoin = 'round';
  const solved = at(D.runs[run], t), line = (...points) => path(points.map((p) => screen(place(p, solved)))); for (const [c, w] of [['rgba(255,255,255,0.92)', 15], [color, 9]]) { ctx.strokeStyle = c; ctx.lineWidth = w; line(...PLACES, PLACES[0]); line([0, 0, 0], [0.38, 0, 0]); line([0.335, 0.03, 0], [0.38, 0, 0], [0.335, -0.03, 0]); line([0, 0, 0], [0, 0, 0.22]); }
  header(part, since, TEXT.same[part - 1]); panel(50, 1380, W - 100, 448, 44, 'rgba(255,254,250,0.97)');
  write(TEXT.off, 100, 1450, 34, { weight: 600, color: MUTED, max: 400 }); write(`${offAt(run, t).toFixed(1)}°`, 94, 1596, 150, { weight: 800, color, max: 380 }); write(TEXT.names[part - 1], 100, 1664, 32, { weight: 700, max: 380 });
  const [left, right, top, bottom] = [580, 980, 1430, 1716], X = (v) => left + ((right - left) * (v - FROM)) / (TO - FROM), Y = (v) => bottom - ((bottom - top) * v) / 7; [0, 2, 4, 6].forEach((v) => { ctx.strokeStyle = '#e5e0d5'; ctx.lineWidth = 2; path([[left, Y(v)], [right, Y(v)]]); write(`${v}°`, left - 16, Y(v) + 10, 28, { align: 'right', weight: 600, color: MUTED }); });
  for (let k = 1; k <= part; k += 1) { const r = D.runs[RUNS[k]], from = k === 3 ? FROM + 1.4 : FROM, till = k === part ? t : TO, points = r.t.map((v, n) => [v, r.off[n]]).filter(([v]) => v >= from && v <= Math.min(till, TO)); ctx.globalAlpha = k === part ? 1 : 0.4; ctx.strokeStyle = COLORS[k]; ctx.lineWidth = 6; if (points.length) { path(points.map(([v, y]) => [X(v), Y(y)])); if (k === part) { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(X(points.at(-1)[0]), Y(points.at(-1)[1]), 11, 0, 7); ctx.fill(); } } ctx.globalAlpha = 1; }
  write(TEXT.legend, 100, 1786, 28, { weight: 500, color: MUTED, max: 880 });
}

function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 246 + 124 * i, 106, { weight: 800, color: i ? TEAL : INK, max: W - 130 })); panel(50, 450, W - 100, 820, 44, '#fffefa'); write(TEXT.bars, 100, 528, 36, { weight: 600, color: MUTED, max: 880 });
  ['antennas', 'moments', 'checked', 'means'].forEach((run, n) => { const y = 630 + 164 * n, u = ease((s - 0.1 - 0.14 * n) / 0.4), v = D.p95[run], color = ['#77746b', RED, '#0b5bd3', TEAL][n]; write(TEXT.rows[n], 100, y, 42, { weight: 700, max: 640 }); ctx.fillStyle = '#ece7dc'; ctx.beginPath(); ctx.roundRect(100, y + 24, 640, 28, 14); ctx.fill(); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(100, y + 24, Math.max(28, (640 * v * u) / 9), 28, 14); ctx.fill(); write(`${v.toFixed(1)}°`, 980, y + 48, 88, { weight: 800, align: 'right', color }); });
  TEXT.note.forEach((words, i) => write(words, 70, 1360 + 56 * i, 34, { weight: 500, color: MUTED })); panel(50, 1480, W - 100, 130, 30, INK, 0.2); ctx.save(); ctx.font = '600 32px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.textAlign = 'center'; ctx.fillText(TEXT.cmd, W / 2, 1556, W - 160); ctx.restore();
  panel(50, 1660, W - 100, 104, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1726, 38, { color: '#fff', align: 'center', max: W - 180 });
}

const draw = (s) => { const part = CUTS.findLastIndex((c) => s >= c); if (part) drawFlight(part, s); else drawShake(s); };
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END) / 0.35 + 0.5); if (u < 1) draw(Math.min(s, END + 0.2)); if (u > 0) { if (u < 1) { const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); drawEnd(0); const next = document.createElement('canvas'); next.width = W; next.height = H; next.getContext('2d').drawImage(out, 0, 0); ctx.drawImage(copy, 0, 0); ctx.globalAlpha = u; ctx.drawImage(next, 0, 0); ctx.globalAlpha = 1; } else drawEnd(s - END - 0.175); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { vehicle: D.vehicle, p95: D.p95, own: D.own };
window.ready = true;
