// Vertical film: the same flight computed before and after the way back from a gap in the IMU was changed, side by side.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. The flight comes from make_data.sh; the figures
// of the end card are those of docs/multi_antenna_attitude.md (one antenna, IMU silent for 3 s, 400 gaps).
import * as THREE from '../../../web/vendor/three/three.min.js';
import { angleBetween, apply } from '../../../web/js/attitude_search.js';
import { makeCityscape } from '../../../web/js/cityscape.js';
import { makeArmAntenna, makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { attitudeAt, DRONE_SAMPLE, parseFlight } from '../../../web/js/flight_data.js';
import { whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['同じ飛行、同じ電波。', '片方だけ、向きが違う'], ['3秒の途切れで、', '差がついた'], ['センサーが止まる。', 'どちらも見失う'], ['センサーが戻った。', '向きを探し直す'], ['修正後が、先に', '正しく見つけた'], ['修正前は、', '間違った向きを出した'], ['修正前は、直るまでに', 'さらに数秒かかった']],
    slow: '1/4倍のスロー', real: '実際の速さ', tag: 'シミュレーションの飛行', names: ['修正前', '修正後'], none: ['姿勢なし', '見失っている'], off: 'ずれ', imu: 'IMU停止', chart: '本当の姿勢とのずれ',
    legend: '機体＝本当の姿勢　線の枠＝計算した姿勢（アンテナ1本＋IMU）', secs: '秒', town: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像',
    end: ['同じ途切れを', '400回くらべた'], rows: ['いちばん大きなずれ', '5°を超えてずれた回数', '姿勢が戻るまで（95%がこの秒数以内）'], units: ['°', '回', '秒'],
    sub: ['アンテナ1本・IMUを3秒停止。調整に使っていない模擬飛行80本', '前半の飛行は、修正前がいちばん大きくずれた1回'],
  },
  en: {
    heads: [['Same flight, same signals.', 'Only one is right'], ['Three seconds', 'made the difference'], ['The motion sensor stops.', 'Both are lost'], ['The sensor is back.', 'Finding the way again'], ['After the fix:', 'found first, and right'], ['Before the fix:', 'a wrong attitude'], ['Before the fix:', 'seconds more to recover']],
    slow: '1/4 speed', real: 'Real speed', tag: 'Simulated flight', names: ['Before', 'After'], none: ['No attitude', 'Lost'], off: 'Off by', imu: 'IMU silent', chart: 'Difference from the true attitude',
    legend: 'Drone: true attitude. Line frame: computed (1 antenna + IMU)', secs: 's', town: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up',
    end: ['The same gap,', '400 times'], rows: ['Largest error', 'Times off by more than 5°', 'Attitude back within (95 %)'], units: ['°', '', ' s'],
    sub: ['One antenna, IMU silent for 3 s, 80 simulated flights not used for tuning', 'The flight shown is the one that was worst before the fix'],
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30]; const [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5']; const COLORS = [RED, TEAL];
const FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)); const ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }; const mix = (a, b, u) => a + (b - a) * u;
const GAP = [60, 63]; // s of the flight, as in make_data.sh
const [REPLAY, BACK] = [65.3, 58.6]; // where the film starts, slowly, and where it goes back to
const [TURN, END, LENGTH] = [3.0, 13.4, 18.6]; // s of the film
const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');

const load = async (url) => parseFlight(url, await (await fetch(url)).text());
const [truth, ...runs] = [await load('/data/truth.csv'), await load('/data/before.csv'), await load('/data/after.csv')];
const zero = 187199.5; // GPS time of week at the start of the flight
const errors = runs.map((run) => Array.from(run.t, (t) => [t - zero, angleBetween(attitudeAt(truth, t).R, attitudeAt(run, t).R)]));
const found = errors.map((e) => e.find(([f]) => f >= GAP[1] + 0.01 && f > GAP[1])[0]);
const calm = errors[0].findLast(([f, e]) => f < 69 && e > 6)[0];
const lost = (k, f) => f >= GAP[0] && f < found[k];

function write(text, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) {
  ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.textBaseline = 'alphabetic'; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(text).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(text, x, y); ctx.restore();
}
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function pill(text, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(text).width + 48; panel(x, y, w, 56, 28, color, 0); write(text, x + 24, y + 39, 32, { color: '#fff' }); return x + w + 14; }

// One picture for both halves, as the flight is the same: x east, y up, z south. The drone moves as it flew, above every roof.
const [TOP, TALL] = [440, 900], [WIDE, PLACES] = [540, DRONE_SAMPLE.antennas.map((a) => a.place)];
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(WIDE, TALL, false);
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(42, WIDE / TALL, 0.2, 3000), { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json();
const flown = (await (await fetch('/data/truth.csv')).text()).trim().split('\n').map((l) => l.split(',')), column = ['tow', 'east', 'north', 'up'].map((name) => flown[0].findIndex((c) => c.startsWith(name))), track = flown.slice(1).map((l) => column.map((c) => Number(l[c])));
const step = track[1][0] - track[0][0], where = (t) => { const x = clamp((t - track[0][0]) / step, 0, track.length - 1.001), i = Math.floor(x); return track[i].map((v, c) => mix(v, track[i + 1][c], x - i)); };
const start = where(zero + BACK), HIGH_UP = [49, 232, 327], placeAt = (t) => { const [, e, n, u] = where(t); return new THREE.Vector3(HIGH_UP[0] + e - start[1], HIGH_UP[1] + u - start[3], HIGH_UP[2] - n + start[2]); };
const town = makeCityscape(renderer, scene, buildings, Array.from({ length: 121 }, (_, i) => placeAt(zero + BACK + i / 11)).map((p) => [p.x, -p.z, p.y]));
const fill = new THREE.DirectionalLight(0xffffff, 0.55); scene.add(fill, fill.target); // from the viewer, for the side in the shade
const drone = makeDetailedDrone(PLACES, ANTENNA_COLORS, { bare: true }); drone.group.add(makeArmAntenna(PLACES[0], ANTENNA_COLORS[0])); const discs = whirl(drone); drone.group.traverse((o) => { o.receiveShadow = false; }); scene.add(drone.group);
const spot = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * WIDE, ((1 - q.y) / 2) * TALL]; };

function drawFlight(s) {
  const slow = s < TURN, f = slow ? REPLAY + s / 4 : BACK + (s - TURN), t = zero + f, real = attitudeAt(truth, t);
  const steps = [BACK, GAP[0], GAP[1], found[1], found[0], calm]; const step = slow ? 0 : 1 + steps.findLastIndex((from) => f >= from);
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H);
  const stop = f >= GAP[0] && f < GAP[1];
  const place = placeAt(t), [az, el, far] = [((197 + 6 * Math.sin(s / 3)) * Math.PI) / 180, 0.56, mix(1.62, 1.82, slow ? ease(s / 3) : 1)]; placeDrone(drone.group, real.R, place); discs.forEach((m, i) => { m.rotation.z = (i % 2 ? -1 : 1) * 34 * f; });
  camera.position.copy(place).add(new THREE.Vector3(Math.sin(az) * Math.cos(el), Math.sin(el), -Math.cos(az) * Math.cos(el)).multiplyScalar(far)); camera.lookAt(place.x, place.y - 0.04, place.z); camera.updateMatrixWorld(); fill.position.copy(camera.position); fill.target.position.copy(place); fill.target.updateMatrixWorld(); town.render(camera, f);
  COLORS.forEach((color, k) => {
    const solved = lost(k, f) ? null : attitudeAt(runs[k], t);
    ctx.save(); ctx.beginPath(); ctx.rect(WIDE * k, TOP, WIDE, TALL); ctx.clip(); ctx.translate(WIDE * k, TOP); ctx.drawImage(canvas, 0, 0);
    if (solved) {
      const line = (...points) => { ctx.beginPath(); points.forEach((p, i) => { const [e, n, u] = apply(solved.R, p), [x, y] = spot(new THREE.Vector3(e, u, -n).add(place)); if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y); }); ctx.stroke(); };
      ctx.lineCap = ctx.lineJoin = 'round'; for (const [c, wide] of [['rgba(255,255,255,0.9)', 9], [color, 5]]) { ctx.strokeStyle = c; ctx.lineWidth = wide; line(...PLACES, PLACES[0]); line([0, 0, 0], [0.36, 0, 0]); line([0.32, 0.025, 0], [0.36, 0, 0], [0.32, -0.025, 0]); line([0, 0, 0], [0, 0, 0.2]); }
    }
    ctx.restore();
    if (stop) { ctx.fillStyle = 'rgba(241,237,229,0.3)'; ctx.fillRect(540 * k, TOP, 540, TALL); }
    panel(540 * k + 30, TOP + 30, 220, 84, 42, COLORS[k], 0.2); write(TEXT.names[k], 540 * k + 140, TOP + 88, 46, { color: '#fff', align: 'center', weight: 800, max: 180 });
    // how far off
    const [x, y] = [540 * k + 30, TOP + TALL - 190]; const now = errors[k].findLast(([at]) => at <= f + 1e-6);
    panel(x, y, 480, 160, 34, 'rgba(255,254,250,0.95)');
    if (solved && now) { write(TEXT.off, x + 34, y + 102, 40, { weight: 600, color: MUTED }); write(`${now[1].toFixed(1)}°`, x + 446, y + 118, 112, { align: 'right', weight: 800, color: now[1] > 3 ? RED : TEAL, max: 320 }); } else { write(TEXT.none[0], x + 240, y + 100, 58, { align: 'center', weight: 800, color: MUTED }); }
  });
  ctx.fillStyle = PAPER; ctx.fillRect(536, TOP, 8, TALL);
  const u = s < 0.3 || slow ? 1 : ease((f - steps[step - 1]) / 0.2);
  TEXT.heads[step].forEach((line, i) => write(line, 60, 170 + 104 * i + 22 * (1 - u), 88, { weight: 800, alpha: u, color: step === 5 && i ? RED : INK, max: W - 120 }));
  pill(TEXT.tag, pill(slow ? TEXT.slow : TEXT.real, 60, 338, slow ? RED : INK), 338, MUTED);
  if (stop) { panel(300, TOP + 136, 480, 120, 60, RED, 0.3); write(`${TEXT.imu} ${(f - GAP[0]).toFixed(1)}${lang === 'ja' ? '' : ' '}${TEXT.secs}`, W / 2, TOP + 215, 54, { color: '#fff', align: 'center', weight: 800, max: 430 }); }
  chart(f, slow); write(TEXT.town, 60, 1876, 24, { weight: 500, color: MUTED, max: W - 120 });
}

function chart(f, whole) {
  panel(40, 1376, W - 80, 440, 40, '#fffefa'); write(TEXT.chart, 84, 1440, 34, { weight: 600, color: MUTED });
  const [left, right, top, bottom] = [150, W - 90, 1476, 1740], [a, b] = [BACK, BACK + END - TURN], x = (at) => left + ((at - a) / (b - a)) * (right - left), y = (e) => bottom - (e / 15) * (bottom - top);
  ctx.fillStyle = '#f3d9cf'; ctx.fillRect(x(GAP[0]), top, x(GAP[1]) - x(GAP[0]), bottom - top); write(TEXT.imu, x(61.5), top + 44, 32, { align: 'center', color: RED });
  for (const e of [0, 5, 10, 15]) { ctx.fillStyle = 'rgba(40,36,28,0.14)'; ctx.fillRect(left, y(e) - 1, right - left, 2); write(`${e}°`, left - 16, y(e) + 11, 30, { align: 'right', weight: 600, color: MUTED }); }
  errors.forEach((points, k) => { ctx.strokeStyle = COLORS[k]; ctx.lineWidth = 8; ctx.lineJoin = 'round'; ctx.beginPath(); let last = -99; for (const [at, e] of points) if (at >= a && at <= (whole ? b : f)) { if (at - last > 0.15) ctx.moveTo(x(at), y(e)); else ctx.lineTo(x(at), y(e)); last = at; } ctx.stroke();
    const now = points.findLast(([at]) => at <= f + 1e-6); if (now && f - now[0] < 0.1 && !lost(k, f)) { ctx.fillStyle = COLORS[k]; ctx.beginPath(); ctx.arc(x(f), y(now[1]), 15, 0, 7); ctx.fill(); } });
  write(TEXT.legend, 84, 1790, 28, { weight: 500, color: MUTED, max: W - 168 });
}

const RESULTS = [[14.1, 5.1], [33, 2], [4.5, 2.5]];
function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((line, i) => write(line, 70, 270 + 124 * i, 108, { weight: 800 }));
  RESULTS.forEach((pair, i) => {
    const y = 500 + 350 * i; panel(70, y, W - 140, 310, 40, '#fffefa'); write(TEXT.rows[i], 112, y + 66, 38, { weight: 600, color: MUTED, max: W - 224 });
    pair.forEach((v, k) => { const u = ease((s - 0.15 - 0.15 * i - 0.25 * k) / 0.7), wide = 470 * (v / Math.max(...pair)), at = y + 100 + 98 * k; write(TEXT.names[k], 112, at + 56, 38, { color: COLORS[k], max: 130 }); ctx.fillStyle = COLORS[k]; ctx.beginPath(); ctx.roundRect(260, at, Math.max(10, wide * u), 76, [0, 10, 10, 0]); ctx.fill(); write(`${(v * u).toFixed(i === 1 ? 0 : 1)}${TEXT.units[i]}`, 280 + wide * u, at + 62, 68, { weight: 800, max: 240 }); });
  });
  TEXT.sub.forEach((line, i) => write(line, 70, 1602 + 50 * i, 34, { weight: 500, color: MUTED })); panel(70, 1710, W - 140, 104, 40, TEAL, 0.2); write('github.com/rsasaki0109/gnssplusplus-library', W / 2, 1776, 38, { color: '#fff', align: 'center', max: W - 200 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS; if (s < END) drawFlight(s); else drawEnd(s - END);
  const flash = Math.max(0, 1 - Math.abs(s - TURN) / 0.12, s >= END ? 1 - (s - END) / 0.2 : 0); if (flash > 0) { ctx.fillStyle = `rgba(255,254,250,${0.9 * flash})`; ctx.fillRect(0, 0, W, H); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { found, calm, worst: errors.map((e) => Math.max(...e.filter(([f]) => f >= GAP[1] && f < 80).map(([, v]) => v))) };
window.ready = true;
