// Vertical film: what an arm that bends and phase centres that wander do to the attitude from four antennas, and what a map takes away.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Flight, bends and attitudes come from make_data.py; bends,
// wandering centres and the lean of the computed frame are drawn MORE times as large, all alike.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { makeCityscape } from '../../../web/js/cityscape.js';
import { makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['アーム1本がしなると', '姿勢の計算がずれる'], ['4本そろってしなれば', 'ずれない'], ['電波を受ける中心が動くと', 'もっと大きくずれる'], ['動き方を覚えて直すと', '機体に重なる']],
    tag: 'シミュレーション', more: 'しなりとずれは4倍に描画', off: '計算した姿勢のずれ', bends: ['アーム1のしなり', '4本のしなり', '受ける中心のずれ', '補正の地図あり'], centre: '8 mm（実効値）', map: '別の飛行で作成',
    legend: '線の枠＝計算した姿勢　機体＝本当の姿勢', spots: '色の点＝電波ごとの受ける中心', foot: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像',
    end: ['しなりより、', 'アンテナ中心'], bars: '姿勢のずれ（12機の模擬飛行、95%がこれ以内）', rows: ['設計どおり', '1本だけ20 mmしなる', '4本とも20 mmしなる', '中心が8 mmずれる', '中心ずれ ＋ 補正の地図'],
    note: ['アンテナ4本だけで計算（IMUなし）。機体での反射は除いた', 'しなりはホバリング時の値。量は仮定で、実機ではまだ試していない'], cmd: 'gnss multi-antenna … --antenna-map map.csv', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['One arm bends:', 'the attitude is off'], ['All four bend alike:', 'no harm done'], ['Antenna centres wander:', 'further off'], ['Learn it, take it out:', 'back on the drone']],
    tag: 'Simulated', more: 'Bends and errors drawn 4x', off: 'Computed attitude off by', bends: ['Arm 1 bends by', 'All arms bend by', 'Centres wander by', 'With the antenna map'], centre: '8 mm RMS', map: 'from another flight',
    legend: 'Line frame: computed. Drone: true attitude', spots: 'Dots: where each signal is received', foot: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up',
    end: ['Bends matter less', 'than the centres'], bars: 'Attitude error (12 simulated flights, 95 % within)', rows: ['As designed', 'One arm bends 20 mm', 'All arms bend 20 mm', 'Centres wander 8 mm', 'The same with the map'],
    note: ['Four antennas, no IMU. Reflections off the vehicle left out', 'Bends in the hover; amounts assumed, no real drone tried yet'], cmd: 'gnss multi-antenna … --antenna-map map.csv', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor; // the vendored three.js does not name these two
const D = await (await fetch('/data/frame.json')).json(), PLACES = D.places;
const MORE = 4, CUTS = [0, 5.4, 9.6, 14.0], END = 18.4, LENGTH = 22.6, FROM = 8, RUNS = ['one', 'all', 'centres', 'mapped'], BLEND = 0.7; // s for one case to turn into the next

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

// Every point of the arms rises with the bend of its arm: a beam held at the body and loaded at its end.
const LONG = Math.hypot(0.2, 0.2), ROOT = 0.075, curve = (r) => { const u = (r - ROOT) / (LONG - ROOT); return u <= 0 ? 0 : u <= 1 ? (u * u * (3 - u)) / 2 : 1 + 1.5 * (u - 1); };
const armOf = (x, z) => PLACES.findIndex((p) => p[0] * x > 0 && -p[1] * z > 0);
const soft = []; for (const part of drone.group.children) if (part.isMesh && !discs.includes(part)) {
  const at = part.geometry.attributes.position, rest = Float32Array.from({ length: at.count }, (_, i) => at.getY(i)), share = new Float32Array(at.count), arm = new Int8Array(at.count);
  for (let i = 0; i < at.count; i += 1) { const [x, z] = [at.getX(i), at.getZ(i)], k = armOf(x, z), p = PLACES[Math.max(k, 0)]; arm[i] = Math.max(k, 0); share[i] = k < 0 ? 0 : curve((x * p[0] - z * p[1]) / LONG); } // along the arm
  soft.push({ at, rest, share, arm }); part.frustumCulled = false;
}
const heads = drone.rotors.map((rotor, i) => ({ rotor, disc: discs[i], y: rotor.position.y, high: discs[i].position.y }));
function bend(up) { // m at the end of every arm
  for (const { at, rest, share, arm } of soft) { for (let i = 0; i < at.count; i += 1) at.setY(i, rest[i] + share[i] * up[arm[i]]); at.needsUpdate = true; }
  heads.forEach(({ rotor, disc, y, high }, i) => { rotor.position.y = y + up[i]; disc.position.y = high + up[i]; });
}

const matrix = (R) => new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1), spin = (R) => new Quaternion().setFromRotationMatrix(matrix(R));
const rows = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };
function around(times, t) { let [a, b] = [0, times.length - 1]; while (b - a > 1) { const m = (a + b) >> 1; if (times[m] <= t) a = m; else b = m; } return [a, b, clamp((t - times[a]) / (times[b] - times[a]))]; }
const at = (series, t) => { const [a, b, u] = around(series.t, t); return spin(series.R[a]).slerp(spin(series.R[b]), u); };
const loadAt = (t) => { const [a, b, u] = around(D.flight.t, t); return D.flight.load[a].map((x, k) => mix(x, D.flight.load[b][k], u)); };
/** The turn from the true to the computed attitude in the vehicle, as a vector of its angle (rad). */
function error(run, t) { const q = at(D.flight, t).invert().multiply(at(D.runs[run], t)); if (q.w < 0) q.set(-q.x, -q.y, -q.z, -q.w); const s = Math.hypot(q.x, q.y, q.z), a = 2 * Math.atan2(s, q.w); return new THREE.Vector3(q.x, q.y, q.z).multiplyScalar(s > 1e-9 ? a / s : 2); }
const turned = (v) => { const a = v.length(); return a < 1e-9 ? new Quaternion() : new Quaternion().setFromAxisAngle(v.clone().normalize(), a); };
const cubic = (x, y, z) => [x, y, z, x * x - y * y, x * y, x * z, y * z, z * z, x * (x * x - 3 * y * y), y * (3 * x * x - y * y), z * (x * x - y * y), x * y * z, x * z * z, y * z * z, z ** 3]; // as in study_flexible_frame.py
// Without the part all directions share, which is the receiver's clock.
const MEAN = D.wander.map((c) => { let [sum, n] = [0, 0]; for (let i = 0; i < 25; i += 1) for (let j = 0; j < 48; j += 1) { const z = 0.02 + 0.04 * i, r = Math.sqrt(1 - z * z), a = (j * Math.PI) / 24; sum += cubic(r * Math.cos(a), r * Math.sin(a), z).reduce((s, f, m) => s + f * c[m], 0); n += 1; } return sum / n; });
const wander = (k, d) => 1e-3 * D.mm.centres * (cubic(d.x, d.y, d.z).reduce((s, f, m) => s + f * D.wander[k][m], 0) - MEAN[k]);
const SHOWN = D.sats.map((s) => new THREE.Vector3(...s)).filter((s) => s.z > 0.4);

const place = (p, q) => { const v = new THREE.Vector3(...p).applyQuaternion(q); return new THREE.Vector3(v.x, v.z, -v.y).add(HOME); };
const screen = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
const path = (points) => { ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); };
const heading = (t) => { let [x, y] = [0, 0]; for (let k = -10; k <= 10; k += 1) { const R = rows(at(D.flight, clamp(t + 0.1 * k, 0, 39))); x += R[0]; y += R[3]; } return Math.atan2(x, y); }; // from north to east

function drawFlight(s) {
  const part = CUTS.findLastIndex((c) => s >= c), since = s - CUTS[part], t = FROM + s, real = at(D.flight, t), load = loadAt(t), u = part ? ease(since / BLEND) : 1;
  const arms = (i) => ({ one: [1, 0, 0, 0], all: [1, 1, 1, 1] })[RUNS[i]] || [0, 0, 0, 0], up = arms(part).map((x, k) => 1e-3 * D.mm.one * load[k] * mix(part ? arms(part - 1)[k] : 0, x, u)); bend(up.map((x) => MORE * x));
  placeDrone(drone.group, rows(real), HOME); discs.forEach((m, i) => { m.rotation.z = (i % 2 ? -1 : 1) * 34 * t; });
  // From the side of arm 1, which bends, a little above.
  const way = heading(t) + Math.PI / 4 + 0.35 * Math.sin(0.5 * s), el = 0.24 + 0.08 * Math.sin(0.4 * s + 1), far = s < 1.6 ? mix(2.15, 1.72, ease(s / 1.6)) : 1.72 + (part >= 2 ? 0.12 * ease((s - CUTS[2]) / 1.5) : 0);
  camera.position.copy(HOME).add(new THREE.Vector3(Math.sin(way) * Math.cos(el), Math.sin(el), -Math.cos(way) * Math.cos(el)).multiplyScalar(far)); camera.lookAt(HOME.x, HOME.y - 0.05, HOME.z); camera.updateMatrixWorld(); fill.position.copy(camera.position); fill.target.position.copy(HOME); fill.target.updateMatrixWorld();
  town.render(camera, t); ctx.drawImage(canvas, 0, 0); ctx.lineCap = ctx.lineJoin = 'round';

  // where each signal is received: its path ends there
  const wide = part === 2 ? u : part === 3 ? 1 - u : 0; if (wide > 0) { ctx.save(); ctx.globalAlpha = wide; const inBody = real.clone().invert();
    PLACES.forEach((p, k) => SHOWN.forEach((sat) => { const d = sat.clone().applyQuaternion(inBody); if (d.z < 0.1) return; const off = MORE * wander(k, d), end = place([p[0] - off * d.x, p[1] - off * d.y, p[2] - off * d.z], real), from = end.clone().add(new THREE.Vector3(sat.x, sat.z, -sat.y).multiplyScalar(0.55)), [a, b] = [screen(from), screen(end)];
      ctx.strokeStyle = 'rgba(255,255,255,0.75)'; ctx.lineWidth = 3; path([a, b]); ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(...b, 13, 0, 7); ctx.fill(); ctx.fillStyle = ANTENNA_COLORS[k]; ctx.beginPath(); ctx.arc(...b, 9, 0, 7); ctx.fill(); })); ctx.restore(); }

  // the computed attitude
  const lean = error(RUNS[part], t); if (part && u < 1) lean.lerp(error(RUNS[part - 1], t), 1 - u); const solved = real.clone().multiply(turned(lean.clone().multiplyScalar(MORE))), color = [RED, TEAL, RED, TEAL][u < 0.5 ? part - 1 : part];
  const line = (...points) => path(points.map((p) => screen(place(p, solved)))); for (const [c, w] of [['rgba(255,255,255,0.92)', 15], [color, 9]]) { ctx.strokeStyle = c; ctx.lineWidth = w; line(...PLACES, PLACES[0]); line([0, 0, 0], [0.38, 0, 0]); line([0.335, 0.03, 0], [0.38, 0, 0], [0.335, -0.03, 0]); line([0, 0, 0], [0, 0, 0.22]); }

  // how far the arm is from where it was built
  PLACES.forEach((p, k) => { const mm = 1000 * up[k]; const [x, y] = screen(place([p[0], p[1], p[2] + MORE * up[k]], real)); ctx.fillStyle = ANTENNA_COLORS[k]; ctx.beginPath(); ctx.arc(x, y - 58, 27, 0, 7); ctx.fill(); write(String(k + 1), x, y - 46, 34, { color: '#fff', align: 'center', weight: 800 });
    if (part < 2 && mm > 2 && (part === 0 || k === 0)) { const foot = screen(place(p, real)); ctx.save(); ctx.setLineDash([4, 12]); ctx.strokeStyle = '#fff'; ctx.lineWidth = 5; path([foot, [x, y]]); ctx.restore(); } });

  const paper = '241,237,229', g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, `rgba(${paper},1)`); g.addColorStop(0.68, `rgba(${paper},0.92)`); g.addColorStop(1, `rgba(${paper},0)`); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const h = part ? ease(since / 0.3) : 1; TEXT.heads[part].forEach((words, n) => write(words, 70, 206 + 114 * n + 24 * (1 - h), 92, { weight: 800, alpha: h, color: n ? [RED, TEAL, RED, TEAL][part] : INK, max: W - 120 })); tag(TEXT.more, tag(TEXT.tag, 70, 364, RED), 364, '#5b5f63');

  ctx.fillStyle = `rgba(${paper},0.9)`; ctx.fillRect(0, 1850, W, 70); write(TEXT.foot, 60, 1893, 24, { weight: 500, color: MUTED, max: W - 120 });
  panel(50, 1450, W - 100, 378, 44, 'rgba(255,254,250,0.97)'); const deg = (error(RUNS[u < 0.5 ? part - 1 : part], t).length() * 180) / Math.PI; /* only the picture glides from one case to the next, the figure does not */ write(TEXT.off, 100, 1524, 34, { weight: 600, color: MUTED, max: 480 }); write(`${deg.toFixed(1)}°`, 92, 1690, 170, { weight: 800, color, max: 480 });
  ctx.fillStyle = '#e5e0d5'; ctx.fillRect(590, 1496, 3, 210); write(TEXT.bends[part], 630, 1524, 34, { weight: 600, color: MUTED, max: 370 });
  if (part < 2) { const mm = D.mm.one * load[0]; write(`${mm.toFixed(0)} mm`, 626, 1624, 84, { weight: 800, max: 370 }); ctx.fillStyle = '#e5e0d5'; ctx.beginPath(); ctx.roundRect(630, 1664, 340, 22, 11); ctx.fill(); ctx.fillStyle = INK; ctx.beginPath(); ctx.roundRect(630, 1664, Math.max(22, (340 * clamp(mm / 40))), 22, 11); ctx.fill(); } else write(part === 2 ? TEXT.centre : TEXT.map, 628, 1616, 56, { weight: 800, max: 360 });
  write(part === 2 ? `${TEXT.legend}${lang === 'ja' ? '　' : '. '}${TEXT.spots}` : TEXT.legend, 100, 1782, 30, { weight: 500, color: MUTED, max: 880 });
}

function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 236 + 122 * i, 106, { weight: 800, color: i ? RED : INK })); panel(50, 430, W - 100, 910, 44, '#fffefa'); write(TEXT.bars, 100, 506, 36, { weight: 600, color: MUTED, max: 880 });
  ['straight', 'one', 'all', 'centres', 'mapped'].forEach((run, n) => { const y = 590 + 152 * n, u = ease((s - 0.1 - 0.12 * n) / 0.4), v = D.p95[run], color = v > 1 ? RED : TEAL; write(TEXT.rows[n], 100, y, 42, { weight: 700, max: 640 }); ctx.fillStyle = '#ece7dc'; ctx.beginPath(); ctx.roundRect(100, y + 24, 640, 28, 14); ctx.fill(); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(100, y + 24, Math.max(28, (640 * v * u) / 6), 28, 14); ctx.fill(); write(`${v.toFixed(1)}°`, 980, y + 48, 88, { weight: 800, align: 'right', color }); });
  TEXT.note.forEach((words, i) => write(words, 70, 1420 + 54 * i, 34, { weight: 500, color: MUTED })); panel(50, 1520, W - 100, 130, 30, INK, 0.2); ctx.save(); ctx.font = '600 34px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.textAlign = 'center'; ctx.fillText(TEXT.cmd, W / 2, 1597, W - 160); ctx.restore();
  panel(50, 1692, W - 100, 104, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1758, 38, { color: '#fff', align: 'center', max: W - 180 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END) / 0.35 + 0.5); if (u < 1) drawFlight(Math.min(s, END + 0.2)); if (u > 0) { if (u < 1) { const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); drawEnd(0); const next = document.createElement('canvas'); next.width = W; next.height = H; next.getContext('2d').drawImage(out, 0, 0); ctx.drawImage(copy, 0, 0); ctx.globalAlpha = u; ctx.drawImage(next, 0, 0); ctx.globalAlpha = 1; } else drawEnd(s - END - 0.175); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { vehicle: D.vehicle, p95: D.p95, shown: SHOWN.length, points: soft.reduce((n, x) => n + x.at.count, 0) };
window.ready = true;
