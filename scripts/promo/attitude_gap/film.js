// Vertical film: the same flight computed before and after the way back from a gap in the IMU was changed, side by side.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. The flight comes from make_data.sh; the figures
// of the end card are those of docs/multi_antenna_attitude.md (one antenna, IMU silent for 3 s, 400 gaps).
import { angleBetween } from '../../../web/js/attitude_search.js';
import { makeDroneView } from '../../../web/js/droneview.js';
import { attitudeAt, DRONE_SAMPLE, parseFlight } from '../../../web/js/flight_data.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['同じ飛行、同じ電波。', '片方だけ、向きが違う'], ['3秒の途切れで、', '差がついた'], ['センサーが止まる。', 'どちらも見失う'], ['センサーが戻った。', '向きを探し直す'], ['修正後が、先に', '正しく見つけた'], ['修正前は、', '間違った向きを出した'], ['修正前は、直るまでに', 'さらに数秒かかった']],
    slow: '1/4倍のスロー', real: '実際の速さ', tag: 'シミュレーションの飛行', names: ['修正前', '修正後'], none: ['姿勢なし', '見失っている'], off: 'ずれ', imu: 'IMU停止', chart: '本当の姿勢とのずれ',
    legend: '機体＝本当の姿勢　線の枠＝計算した姿勢（アンテナ1本＋IMU）', secs: '秒',
    end: ['同じ途切れを', '400回くらべた'], rows: ['いちばん大きなずれ', '5°を超えてずれた回数', '姿勢が戻るまで（95%がこの秒数以内）'], units: ['°', '回', '秒'],
    sub: ['アンテナ1本・IMUを3秒停止。調整に使っていない模擬飛行80本', '前半の飛行は、修正前がいちばん大きくずれた1回'],
  },
  en: {
    heads: [['Same flight, same signals.', 'Only one is right'], ['Three seconds', 'made the difference'], ['The motion sensor stops.', 'Both are lost'], ['The sensor is back.', 'Finding the way again'], ['After the fix:', 'found first, and right'], ['Before the fix:', 'a wrong attitude'], ['Before the fix:', 'seconds more to recover']],
    slow: '1/4 speed', real: 'Real speed', tag: 'Simulated flight', names: ['Before', 'After'], none: ['No attitude', 'Lost'], off: 'Off by', imu: 'IMU silent', chart: 'Difference from the true attitude',
    legend: 'Drone: true attitude. Line frame: computed (1 antenna + IMU)', secs: 's',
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

const scenes = ['before', 'after'].map((id, k) => { const canvas = document.querySelector(`#${id}`); const view = makeDroneView(canvas, { label: 1.5, frame: COLORS[k], village: { houses: 330, trees: 950, ball: [14, 10] } }); view.setPlaces(DRONE_SAMPLE.antennas.map((a) => a.place)); return { canvas, view }; });

const [TOP, TALL] = [440, 900];
function drawFlight(s) {
  const slow = s < TURN, f = slow ? REPLAY + s / 4 : BACK + (s - TURN), t = zero + f, real = attitudeAt(truth, t);
  const steps = [BACK, GAP[0], GAP[1], found[1], found[0], calm]; const step = slow ? 0 : 1 + steps.findLastIndex((at) => f >= at);
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H);
  const stop = f >= GAP[0] && f < GAP[1];
  scenes.forEach(({ canvas, view }, k) => {
    const solved = lost(k, f) ? null : attitudeAt(runs[k], t);
    Object.assign(view.view, { az: 200 + 5 * Math.sin(s / 3), el: 44, dist: mix(1.5, 1.7, slow ? ease(s / 3) : 1) }); view.setFits(solved ? [{ R: solved.R }] : [], Boolean(solved));
    view.draw({ R: real.R, used: [], wave: null, shift: 0, spin: 34 * (slow ? s / 4 : s), off: [1, 2, 3] });
    ctx.drawImage(canvas, 0, 0, canvas.width, canvas.height, 540 * k, TOP, 540, TALL);
    if (stop) { ctx.fillStyle = 'rgba(241,237,229,0.45)'; ctx.fillRect(540 * k, TOP, 540, TALL); }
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
  if (stop) { panel(300, TOP + 330, 480, 130, 65, RED, 0.3); write(`${TEXT.imu} ${(f - GAP[0]).toFixed(1)}${lang === 'ja' ? '' : ' '}${TEXT.secs}`, W / 2, TOP + 414, 54, { color: '#fff', align: 'center', weight: 800, max: 430 }); }
  chart(f, slow);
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
