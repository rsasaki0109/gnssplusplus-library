// Vertical film about the connection check of gnss attitude-view: two antenna cables are swapped, the check says so, they are put right.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every number comes from the run of make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { angleBetween } from '../../../web/js/attitude_search.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { attitudeAt, parseFlight } from '../../../web/js/flight_data.js';
import { judge } from '../../../web/js/live_check.js';
import { ROW, SLOTS } from './bench.js';
import { makeStage, plugAt } from './stage.js';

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

const canvas = document.querySelector('#scene'), stage = makeStage(canvas, W, H, PLACES), { lamps, world } = stage;
function drawBench(R, solved, s, plugged) {
  const [shot, wide] = [ease((s - 0.3) / 2.4), ease((s - CUTS[4] + 0.6) / 1.6)], near = ease((s - CUTS[2] + 0.4) / 0.9) * (1 - wide), k = Math.max(1 - shot, near);
  const turn = 0.14 * Math.sin(s / 3.3) - 0.1, dist = mix(mix(2.52, 2.42, wide), 1.3, k), look = new THREE.Vector3(mix(0, 0.2, k), mix(mix(0.182, 0.285, wide), 0.07, k), mix(-0.1, -0.24, k)), el = mix(mix(0.52, 0.44, wide), 0.6, k);
  stage.draw(R, plugged, { turn, el, dist, look, shift: mix(100, 90, k) }); ctx.drawImage(canvas, 0, 0); if (solved) stage.drawFrame(ctx, solved);
  const { spot } = stage;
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
