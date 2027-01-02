// Vertical film: rotors shake the IMU and the computed attitude goes off; the program warns, time stands still; then the same seconds with the IMU doubted.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Flight, attitudes and warning come from make_data.mjs.
// The vibration itself is not drawn. Both computed attitudes are drawn as they are.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { makeCityscape } from '../../../web/js/cityscape.js';
import { makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['プロペラの揺れで', '姿勢がずれていく'], ['プログラムが気づいて', '警告を出す'], ['同じ飛行を', '巻き戻して…'], ['IMUを疑って計算すると', '機体に重なる']],
    tag: 'シミュレーション', extra: ['実際の速さ', '時間を止めています', '巻き戻し', '実際の速さ・もう一度計算'],
    off: '計算した姿勢のずれ', names: ['IMUを疑わない', 'IMUを疑う'], legend: '線の枠＝計算した姿勢（アンテナ4本＋IMU）　機体＝本当の姿勢', warn: 'IMUがアンテナと合いません', at: (s) => `記録開始から ${s} 秒`, mark: '警告',
    foot: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像',
    end: ['気づければ、', '計算し直せる'], bars: '姿勢のずれ（この飛行の95%がこれ以内）', rows: ['IMUを疑わない', 'アンテナだけ', 'IMUを疑う'],
    note: ['模擬飛行1機、IMUに伝わる揺れ 30 m/s²。実物のドローンでは未確認', '弱い揺れでは、警告が出ないことがあります'], free: 'ブラウザで同じ計算を試せます', url: 'rsasaki0109.github.io/gnssplusplus-library/app/drone.html',
  },
  en: {
    heads: [['Shaking propellers', 'throw the attitude off'], ['The program notices', 'and warns'], ['Rewind', 'the same flight…'], ['With the IMU doubted:', 'right on the drone']],
    tag: 'Simulated', extra: ['Real speed', 'Time stands still', 'Rewinding', 'Real speed, computed again'],
    off: 'Computed attitude off by', names: ['IMU believed', 'IMU doubted'], legend: 'Line frame: computed (4 antennas + IMU). Drone: true attitude', warn: 'The IMU does not fit the antennas', at: (s) => `${s} s into the recording`, mark: 'warning',
    foot: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up',
    end: ['Once it is noticed,', 'compute again'], bars: 'Attitude error (95 % of this flight within)', rows: ['IMU believed', 'Antennas alone', 'IMU doubted'],
    note: ['One simulated flight, vibration at the IMU 30 m/s². No real drone yet', 'In weaker vibration there may be no warning'], free: 'Try the same computation in your browser', url: 'rsasaki0109.github.io/gnssplusplus-library/app/drone.html',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, BLUE, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#0b5bd3', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor; // the vendored three.js does not name these two
const D = await (await fetch('/data/warning.json')).json(), PLACES = D.places;
const FROM = 5.9, STOP = D.warned, TO = 12.9, CUTS = [0, STOP - FROM, STOP - FROM + 2.8, STOP - FROM + 3.8], END = CUTS[3] + TO - FROM, LENGTH = END + 4.2, COLORS = [RED, RED, INK, BLUE]; // s of the flight; s of the film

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
const place = (p, q) => { const v = new THREE.Vector3(...p).applyQuaternion(q); return new THREE.Vector3(v.x, v.z, -v.y).add(HOME); };
const screen = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
const path = (points) => { ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); };
const heading = (t) => { let [x, y] = [0, 0]; for (let k = -10; k <= 10; k += 1) { const R = rows(at(D.truth, clamp(t + 0.1 * k, 0, 39))); x += R[0]; y += R[3]; } return Math.atan2(x, y); }; // from north to east
const offAt = (run, t) => { const r = D.runs[run].off, [a, b, u] = around(r.t, t); return mix(r.value[a], r.value[b], u); };
function look(way, el, far, down = 0.05) { camera.position.copy(HOME).add(new THREE.Vector3(Math.sin(way) * Math.cos(el), Math.sin(el), -Math.cos(way) * Math.cos(el)).multiplyScalar(far)); camera.lookAt(HOME.x, HOME.y - down, HOME.z); camera.updateMatrixWorld(); fill.position.copy(camera.position); fill.target.position.copy(HOME); fill.target.updateMatrixWorld(); }
function header(part, since) {
  const paper = '241,237,229', g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, `rgba(${paper},1)`); g.addColorStop(0.68, `rgba(${paper},0.92)`); g.addColorStop(1, `rgba(${paper},0)`); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const h = part ? ease(since / 0.3) : 1; TEXT.heads[part].forEach((words, n) => write(words, 70, 206 + 114 * n + 24 * (1 - h), 92, { weight: 800, alpha: h, color: n ? COLORS[part] : INK, max: W - 120 })); tag(TEXT.extra[part], tag(TEXT.tag, 70, 364, '#5b5f63'), 364, '#5b5f63');
  ctx.fillStyle = `rgba(${paper},0.9)`; ctx.fillRect(0, 1850, W, 70); write(TEXT.foot, 60, 1893, 24, { weight: 500, color: MUTED, max: W - 120 });
}
/** The computed attitude as a frame of lines over the drone. */
function wire(run, t, color, strong) {
  const q = at(D.runs[run], t), line = (...points) => path(points.map((p) => screen(place(p, q)))); ctx.save(); ctx.globalAlpha = strong ? 1 : 0.5;
  for (const [c, w] of strong ? [['rgba(255,255,255,0.92)', 15], [color, 9]] : [[color, 6]]) { ctx.strokeStyle = c; ctx.lineWidth = w; line(...PLACES, PLACES[0]); line([0, 0, 0], [0.38, 0, 0]); line([0.335, 0.03, 0], [0.38, 0, 0], [0.335, -0.03, 0]); line([0, 0, 0], [0, 0, 0.22]); } ctx.restore();
}
/** The card of the warning, with the words of the program itself; `u` from 0 (away) to 1. */
function card(u) {
  if (u <= 0) return; ctx.save(); ctx.globalAlpha = clamp(u * 1.5); ctx.translate(0, 70 * (1 - u)); panel(50, 1016, W - 100, 330, 44, '#fffefa', 0.35); ctx.fillStyle = RED; ctx.beginPath(); ctx.roundRect(50, 1016, 22, 330, [44, 0, 0, 44]); ctx.fill();
  ctx.fillStyle = RED; ctx.lineJoin = 'round'; ctx.beginPath(); ctx.moveTo(160, 1062); ctx.lineTo(214, 1156); ctx.lineTo(106, 1156); ctx.closePath(); ctx.fill(); write('!', 160, 1146, 72, { weight: 800, color: '#fff', align: 'center' });
  write(TEXT.warn, 244, 1112, 54, { weight: 800, max: 740 }); write(TEXT.at(STOP.toFixed(1)), 244, 1166, 36, { weight: 600, color: MUTED });
  panel(100, 1200, 888, 112, 20, INK, 0); ctx.font = '600 27px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; const [a, b] = D.warning.split(': vibration')[0].split(', '); ctx.fillText(`${a},`, 126, 1246, 836); ctx.fillText(b, 126, 1288, 836); ctx.restore();
}

/** The seconds FROM to TO of the flight: believed, stopped at the warning, rewound, doubted. */
function drawFlight(s) {
  const part = CUTS.findLastIndex((c) => s >= c), since = s - CUTS[part], t = [FROM + since, STOP, mix(STOP, FROM, ease(since / (CUTS[3] - CUTS[2]))), Math.min(FROM + since, TO)][part], color = part === 3 ? BLUE : RED;
  const turn = part === 1 ? ease(since / 2.8) : part === 2 ? 1 - ease(since / (CUTS[3] - CUTS[2])) : 0;
  placeDrone(drone.group, rows(at(D.truth, t)), HOME); discs.forEach((m, i) => { m.visible = true; drone.rotors[i].userData.blades.visible = false; m.rotation.z = (i % 2 ? -1 : 1) * 34 * t; });
  look(heading(t) + 0.95 + 0.2 * Math.sin(0.5 * t) + 1.5 * turn, 0.3 + 0.08 * turn, mix(1.86, 2.05, turn), mix(0.05, 0.17, turn)); town.render(camera, t); ctx.drawImage(canvas, 0, 0); ctx.lineCap = ctx.lineJoin = 'round';
  if (part === 3) { wire('believed', t, RED, false); wire('doubted', t, BLUE, true); } else wire('believed', t, RED, true);
  header(part, since); card(part === 1 ? ease(since / 0.35) : part === 2 ? 1 - ease(since / 0.25) : 0); panel(50, 1380, W - 100, 448, 44, 'rgba(255,254,250,0.97)');
  const run = part === 3 ? 'doubted' : 'believed'; write(TEXT.off, 100, 1450, 34, { weight: 600, color: MUTED, max: 400 }); write(`${offAt(run, t).toFixed(1)}°`, 94, 1596, 150, { weight: 800, color, max: 380 }); write(TEXT.names[part === 3 ? 1 : 0], 100, 1664, 36, { weight: 700, max: 380 });
  const [left, right, top, bottom] = [580, 980, 1440, 1716], X = (v) => left + ((right - left) * (v - FROM)) / (TO - FROM), Y = (v) => bottom - ((bottom - top) * v) / 10; [0, 5, 10].forEach((v) => { ctx.strokeStyle = '#e5e0d5'; ctx.lineWidth = 2; path([[left, Y(v)], [right, Y(v)]]); write(`${v}°`, left - 16, Y(v) + 10, 28, { align: 'right', weight: 600, color: MUTED }); });
  const curve = (name, till, c, alpha, dot) => { const r = D.runs[name].off, points = r.t.map((v, n) => [v, r.value[n]]).filter(([v]) => v >= FROM && v < till).concat([[till, offAt(name, till)]]); ctx.globalAlpha = alpha; ctx.strokeStyle = c; ctx.lineWidth = 6; path(points.map(([v, y]) => [X(v), Y(y)])); ctx.globalAlpha = 1; if (dot) { ctx.fillStyle = c; ctx.beginPath(); ctx.arc(X(till), Y(offAt(name, till)), 11, 0, 7); ctx.fill(); } };
  if (part === 3) curve('believed', TO, RED, 0.4); curve(run, t, color, 1, true);
  if (part) { ctx.save(); ctx.strokeStyle = INK; ctx.lineWidth = 3; ctx.setLineDash([9, 7]); path([[X(STOP), top - 8], [X(STOP), bottom]]); ctx.restore(); write(TEXT.mark, X(STOP) - 14, Y(4.1), 30, { align: 'right', weight: 700 }); }
  write(TEXT.legend, 100, 1786, 28, { weight: 500, color: MUTED, max: 880 });
}

function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 260 + 124 * i, 106, { weight: 800, color: i ? BLUE : INK, max: W - 130 })); panel(50, 480, W - 100, 720, 44, '#fffefa'); write(TEXT.bars, 100, 566, 36, { weight: 600, color: MUTED, max: 880 });
  ['believed', 'antennas', 'doubted'].forEach((run, n) => { const y = 690 + 176 * n, u = ease((s - 0.1 - 0.18 * n) / 0.45), v = D.runs[run].p95, color = [RED, '#77746b', BLUE][n]; write(TEXT.rows[n], 100, y, 46, { weight: 700, max: 620 }); ctx.fillStyle = '#ece7dc'; ctx.beginPath(); ctx.roundRect(100, y + 26, 620, 30, 15); ctx.fill(); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(100, y + 26, Math.max(30, (620 * v * u) / 10), 30, 15); ctx.fill(); write(`${v.toFixed(1)}°`, 980, y + 52, 104, { weight: 800, align: 'right', color }); });
  TEXT.note.forEach((words, i) => write(words, 70, 1300 + 58 * i, 34, { weight: 500, color: MUTED }));
  panel(50, 1470, W - 100, 220, 44, INK, 0.2); write(TEXT.free, W / 2, 1552, 38, { color: '#d8dcdf', weight: 600, align: 'center', max: W - 180 }); write(TEXT.url, W / 2, 1632, 40, { color: '#fff', align: 'center', max: W - 170 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END) / 0.35 + 0.5); if (u < 1) drawFlight(Math.min(s, END + 0.2)); if (u > 0) { if (u < 1) { const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); drawEnd(0); const next = document.createElement('canvas'); next.width = W; next.height = H; next.getContext('2d').drawImage(out, 0, 0); ctx.drawImage(copy, 0, 0); ctx.globalAlpha = u; ctx.drawImage(next, 0, 0); ctx.globalAlpha = 1; } else drawEnd(s - END - 0.175); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { warned: D.warned, p95: Object.fromEntries(Object.entries(D.runs).map(([k, r]) => [k, r.p95])) };
window.ready = true;
