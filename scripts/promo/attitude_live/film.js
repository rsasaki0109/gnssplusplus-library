// Vertical film about gnss multi-antenna-live: one flight in one take, its antennas and then its IMU switched off.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every number comes from the run of make_data.sh.
import { angleBetween, received, SATELLITES } from '../../../web/js/attitude_search.js';
import { ANTENNA_COLORS, makeDroneView } from '../../../web/js/droneview.js';
import { attitudeAt, DRONE_SAMPLE, parseFlight } from '../../../web/js/flight_data.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    start: ['飛行中に、アンテナを', '1本ずつ止めてみる'], left: (n) => ['まだ姿勢は出ている', `残り${n}本`], imu: ['アンテナなし。', 'IMUだけで続ける'], lost: ['IMUも止めると、', 'さすがに見失う'], back: ['電波が戻れば', 'すぐ見つけ直す'],
    tag: 'シミュレーションの飛行・実際の速さ', legend: ['機体は本当の姿勢。緑の枠が、その場で計算した姿勢'], antennas: 'アンテナ', imuName: 'IMU', roll: '左右の傾き', pitch: '前後の傾き', heading: '向き',
    error: 'いまの誤差', none: '姿勢が出ていない', since: (a) => `アンテナが止まって ${a} 秒`, worst: (e) => `IMUだけの5秒間も、誤差は最大 ${e}°`, waves: '緑の帯は衛星の方向。動きは大幅に遅くしています',
    end: ['自分のPCで、', '止めて試せる'], endSub: ['アンテナもIMUも、画面のボタンで止められる', '飛行・電波・IMUは模擬、計算はその場で'], repo: 'github.com/rsasaki0109/gnssplusplus-library', phases: ['4本', '3', '2', '1', 'IMUだけ', 'なし', '復帰'], town: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像', resultTitle: 'この飛行での、本当の姿勢との差', seconds: '秒',
  },
  en: {
    start: ['Switching off antennas', 'in flight, one by one'], left: (n) => ['Still an attitude.', `${n} antenna${n > 1 ? 's' : ''} left`], imu: ['No antennas.', 'On with the IMU alone'], lost: ['Without the IMU, too,', 'it is lost'], back: ['Signals back:', 'found again at once'],
    tag: 'Simulated flight · real speed', legend: ['Drone: true attitude. Green frame: computed on the spot'], antennas: 'Antennas', imuName: 'IMU', roll: 'Roll', pitch: 'Pitch', heading: 'Heading',
    error: 'Error now', none: 'No attitude', since: (a) => `${a} s without antennas`, worst: (e) => `At most ${e}° off in 5 s on the IMU alone`, waves: 'Green bands: directions of the satellites, moving far slower than real ones',
    end: ['Try it', 'on your own PC'], endSub: ['Switch off antennas and IMU on the page', 'Flight, signals and IMU are simulated, the computing is live'], repo: 'github.com/rsasaki0109/gnssplusplus-library', phases: ['4 antennas', '3', '2', '1', 'IMU alone', 'none', 'back'], town: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up', resultTitle: 'Difference from the truth in this flight', seconds: 's',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30]; const [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'];
const FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)); const ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }; const mix = (a, b, u) => a + (b - a) * u;
const FROM = 12.4; // seconds of the flight at the start of the film
const OFF = [[15.0, 27.6], [18.6, 27.6], [16.8, 27.6], [20.4, 27.6], [25.4, 28.8]].map((span) => span.map((x) => x - FROM)); // as in make_data.sh, the last is the IMU
const STEPS = [0, OFF[0][0], OFF[2][0], OFF[1][0], OFF[3][0], OFF[4][0], OFF[0][1]]; // when the headline changes
const [END, LENGTH, FADE] = [18.0, 21.4, 0.5];
const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');

const load = async (url) => parseFlight(url, await (await fetch(url)).text());
const [live, truth] = [await load('/data/live.csv'), await load('/tests/fixtures/multi_antenna_flight/truth.csv')];
const zero = truth.t[0]; // the first epoch
// Errors at the moments of the truth, ten a second; between them it would be a guess.
const errors = Array.from(live.t, (t, i) => [t, i]).filter(([t]) => Math.abs(t * 10 - Math.round(t * 10)) < 2e-3 && t <= truth.t[truth.n - 1])
  .map(([t]) => [t - zero - FROM, angleBetween(attitudeAt(truth, t).R, attitudeAt(live, t).R)]);
const spans = [[5 - FROM, STEPS[1]], ...STEPS.slice(1).map((from, i) => [from, STEPS[i + 2] ?? 40 - FROM])];
const worst = spans.map(([a, b]) => Math.max(...errors.filter(([s]) => s >= a && s < b - 0.05).map(([, e]) => e)));

function write(text, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 2 * 70 } = {}) {
  ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.textBaseline = 'alphabetic'; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(text).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(text, x, y); ctx.restore();
}
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
const signed = (v) => `${v < -0.5 ? '−' : v >= 0.5 ? '+' : ''}${Math.abs(v).toFixed(0)}°`;

const scene = document.querySelector('#scene'); const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json(), drone = makeDroneView(scene, { label: 2, town: { buildings } }); drone.setPlaces(DRONE_SAMPLE.antennas.map((a) => a.place));
const isOff = (i, s) => s >= OFF[i][0] && s < OFF[i][1];
/** 1 at the moment of a switch, 0 half a second later. */
const flash = (i, s) => Math.max(...OFF[i].map((at) => (s >= at ? 1 - ease((s - at) / 0.5) : 0)));

function drawChip(i, s, x, y, w, h) {
  const off = isOff(i, s), f = flash(i, s); const grow = 10 * f; ctx.save();
  panel(x - grow, y - grow, w + 2 * grow, h + 2 * grow, h / 2, off ? '#dcd8ce' : i < 4 ? ANTENNA_COLORS[i] : INK, 0.12 + 0.2 * f);
  write(i < 4 ? String(i + 1) : TEXT.imuName, x + w / 2, y + h * 0.68, i < 4 ? 46 : 40, { color: off ? '#8b8a86' : '#fff', align: 'center', weight: 800 });
  if (off) { ctx.strokeStyle = RED; ctx.lineWidth = 9; ctx.lineCap = 'round'; const u = ease((s - OFF[i][0]) / 0.18), c = [x + w / 2, y + h / 2], r = 27; ctx.beginPath(); ctx.moveTo(c[0] - r, c[1] + r); ctx.lineTo(c[0] - r + 2 * r * u, c[1] + r - 2 * r * u); ctx.stroke(); }
  ctx.restore();
}

function drawFlight(s) {
  const t = zero + FROM + s, real = attitudeAt(truth, t), solved = attitudeAt(live, t); const dark = [0, 1, 2, 3].every((i) => isOff(i, s)), step = STEPS.findLastIndex((at) => s >= at);
  drone.view.az = 214 - 4.2 * s; drone.view.el = 18 + 4 * Math.sin(s / 2.6); drone.view.dist = mix(1.75, 2.2, ease(s / 2.2));
  drone.setFits(solved ? [{ R: solved.R }] : [], Boolean(solved));
  drone.draw({ R: real.R, used: dark ? [] : SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)), wave: null, shift: 0.07 * s, spin: 34 * s, off: [0, 1, 2, 3].filter((i) => isOff(i, s)), seconds: s }); ctx.drawImage(scene, -0.06 * W, -0.12 * H, 1.12 * W, 1.12 * H);
  const g = ctx.createLinearGradient(0, 0, 0, 640); g.addColorStop(0, 'rgba(241,237,229,0.97)'); g.addColorStop(0.7, 'rgba(241,237,229,0.95)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 640);
  const lines = [TEXT.start, TEXT.left(3), TEXT.left(2), TEXT.left(1), TEXT.imu, TEXT.lost, TEXT.back][step], u = step ? ease((s - STEPS[step]) / 0.22) : 1;
  lines.forEach((line, i) => write(line, 70, 250 + 104 * i + 26 * (1 - u), step && step < 4 && !i ? 62 : 84, { weight: 800, alpha: u, color: step === 5 && i ? RED : INK }));
  ctx.font = `700 34px ${FONT}`; const wide = ctx.measureText(TEXT.tag).width + 56; panel(70, 400, wide, 62, 31, RED, 0); write(TEXT.tag, 98, 443, 34, { color: '#fff' });

  panel(50, 1240, W - 100, 560, 44, 'rgba(255,254,250,0.96)');
  write(TEXT.antennas, 100, 1330, 32, { weight: 600, color: MUTED }); [0, 1, 2, 3].forEach((i) => drawChip(i, s, 290 + 118 * i, 1280, 98, 80)); drawChip(4, s, 800, 1280, 180, 80);
  ['roll', 'pitch', 'heading'].forEach((key, i) => { const x = 100 + 310 * i; write(TEXT[key], x, 1430, 32, { weight: 600, color: MUTED }); write(solved ? (key === 'heading' ? `${Math.round(solved.heading) % 360}°` : signed(solved[key])) : '–', x, 1520, 92, { weight: 800, color: solved ? TEAL : '#9c998f' }); });
  const now = errors.findLast(([at]) => at <= s + 1e-6);
  if (solved && now && s - now[0] < 0.25) { write(TEXT.error, 100, 1610, 36, { weight: 600, color: MUTED }); write(`${now[1].toFixed(1)}°`, 330, 1616, 62, { weight: 800 }); } else if (!solved) write(TEXT.none, 100, 1614, 52, { weight: 800, color: RED });
  if (dark) write(TEXT.since((s - STEPS[4]).toFixed(1)), W - 100, 1610, 36, { align: 'right', color: RED, max: 520 }); else if (step === 6) write(TEXT.worst(worst[4].toFixed(1)), W - 100, 1610, 34, { align: 'right', color: TEAL, max: 470 });
  ctx.fillStyle = 'rgba(241,237,229,0.9)'; ctx.fillRect(0, 1842, W, 78); write(TEXT.town, 60, 1890, 24, { weight: 500, color: MUTED, max: W - 120 });
  write(TEXT.legend[0], 100, 1692, 31, { weight: 500, color: MUTED, max: W - 200 }); write(TEXT.waves, 100, 1742, 25, { weight: 500, color: MUTED, max: W - 200 });
}

function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((line, i) => write(line, 70, 330 + 124 * i, 104, { weight: 800 }));
  panel(70, 560, W - 140, 680, 44, '#fffefa'); write(TEXT.resultTitle, 120, 646, 38, { weight: 600, color: MUTED });
  const [left, right, top, bottom] = [190, W - 110, 740, 1130], [a, b] = [5 - FROM, 40 - FROM - 0.5], x = (at) => left + ((at - a) / (b - a)) * (right - left), y = (e) => bottom - (e / 3) * (bottom - top);
  STEPS.forEach((step, i) => { const from = x(i ? step : a), to = x(STEPS[i + 1] ?? b); ctx.fillStyle = ['#eef3ef', '#e6e2d6', '#dcd6c6', '#cfc7b3', '#c3b99f', '#f3d9cf', '#eef3ef'][i]; ctx.fillRect(from, top, to - from, bottom - top); write(TEXT.phases[i], (from + to) / 2, top - 16, 27, { align: 'center', weight: 700, color: i === 5 ? RED : INK, max: to - from - 6 }); });
  for (let e = 0; e <= 3; e += 1) { ctx.fillStyle = 'rgba(40,36,28,0.14)'; ctx.fillRect(left, y(e) - 1, right - left, 2); write(`${e}°`, left - 16, y(e) + 11, 32, { align: 'right', weight: 600, color: MUTED }); }
  for (let since = 10; since < 40; since += 10) write(`${since}${lang === 'ja' ? '' : ' '}${TEXT.seconds}`, x(since - FROM), bottom + 44, 28, { align: 'center', weight: 500, color: MUTED });
  const drawn = a + (b - a) * ease((s - 0.2) / 1.3); ctx.strokeStyle = TEAL; ctx.lineWidth = 7; ctx.lineJoin = 'round'; ctx.beginPath(); let last = -99;
  for (const [at, e] of errors) if (at >= a && at <= drawn) { if (at - last > 0.35) ctx.moveTo(x(at), y(e)); else ctx.lineTo(x(at), y(e)); last = at; } ctx.stroke();
  panel(70, 1320, W - 140, 130, 30, INK, 0.2); ctx.save(); ctx.font = '600 40px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.fillText('$ gnss attitude-view --demo', 120, 1399); ctx.restore();
  TEXT.endSub.forEach((line, i) => write(line, 70, 1530 + 54 * i, 38, { weight: 500, color: MUTED })); panel(70, 1650, W - 140, 104, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1716, 38, { color: '#fff', align: 'center', max: W - 200 });
}

window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, u = ease((s - END + FADE / 2) / FADE);
  if (u <= 0) drawFlight(s); else if (u >= 1) drawEnd(s - END);
  else { const both = [() => drawFlight(s), () => drawEnd(Math.max(0, s - END))].map((draw) => { draw(); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; }); ctx.drawImage(both[0], -u * W, 0); ctx.drawImage(both[1], (1 - u) * W, 0); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { worst, found: errors.find(([s]) => s > OFF[0][1])[0] - OFF[0][1] };
window.ready = true;
