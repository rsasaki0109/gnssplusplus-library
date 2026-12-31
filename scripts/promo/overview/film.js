// Vertical film of 32 s: what attitude from several antennas can do, one scene each. A flight above the town, the attitudes that fit
// the phases, antennas switched off, swapped cables found, a real recording, and where to try it.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every number comes from the runs of make_data.sh, the
// attitudes that fit from the search of antennas.html on the same moment of the flight.
import { angleBetween, errorDraw, measure, received, rotation, SATELLITES, search, tolerance } from '../../../web/js/attitude_search.js';
import { ANTENNA_COLORS, makeDroneView } from '../../../web/js/droneview.js';
import { attitudeAt, DRONE_SAMPLE, parseFlight, TURN_SAMPLE } from '../../../web/js/flight_data.js';
import { judge } from '../../../web/js/live_check.js';
import { ROW, SLOTS } from '../attitude_check/bench.js';
import { makeStage, plugAt } from '../attitude_check/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    fly: ['アンテナを4本載せると、', '機体の姿勢がわかる'], fit: ['衛星を増やすほど、', '答えは1つにしぼられる'], off: ['アンテナを止めても、', '姿勢は消えない'], alone: ['全部止めても、', 'しばらくIMUだけで続く'],
    wired: ['配線の間違いも、', '自動で見つける'], right: ['差し直すと、', '姿勢が出た'], real: ['本物の電波でも、', '向きが出た'], end: ['ブラウザで、', 'いま試せる'],
    receiver: (n) => `受信機${n}`, simulated: 'シミュレーション', recorded: '本物の録音', stop: '時間を止めています', quick: '待ち時間は早送り', five: '5倍速',
    roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', error: '本当の姿勢との差', frame: '緑の枠＝計算した姿勢　機体＝本当の姿勢', fits: '電波の届き方に合う姿勢の数', endless: '無数', sats: (n) => `衛星${n}機`, since: (s) => `アンテナなしで ${s} 秒`,
    swapped: (a, b) => `アンテナ${a}と${b}が逆です`, tried: '24通りの並びを計算して、合う1つを見つける', out: '差し直し中', wait: '姿勢を計算中', good: 'すべて正常です', turned: (v) => `90°回した台を、計算すると ${v}°`, board: '地上の台での録音で、飛行ではない。台の形は想像で描いた',
    lines: ['アンテナの数や位置を変えて試す', '自分の観測データで姿勢を出す', '反射で姿勢が狂う様子を見る'], url: 'rsasaki0109.github.io/gnssplusplus-library', free: '無料・オープンソース　gnssplusplus-library', note: '飛行と配線の場面はシミュレーション。実機のドローンではまだ試していない',
    town: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像', source: '記録：F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761（CC BY 4.0、間引いて使用）。街：PLATEAU（新宿区）を加工、CC BY 4.0', bench: '机、受信機、電波は模擬。判定と姿勢は実際に計算した結果',
  },
  en: {
    fly: ['Four antennas tell', 'how a drone is tilted'], fit: ['Each added satellite', 'narrows it to one'], off: ['Switch antennas off:', 'the attitude stays'], alone: ['All of them off:', 'the IMU carries on'],
    wired: ['Cables swapped?', 'It finds out'], right: ['Plugged in right:', 'here is the attitude'], real: ['Real signals:', 'the heading comes out'], end: ['Try it', 'in your browser'],
    receiver: (n) => `Receiver ${n}`, simulated: 'Simulated', recorded: 'Real recording', stop: 'Time stopped', quick: 'waiting shortened', five: '5x speed',
    roll: 'Roll', pitch: 'Pitch', heading: 'Heading', error: 'Off the truth by', frame: 'Green frame: computed. Drone: true attitude', fits: 'Attitudes that fit the signals', endless: '∞', sats: (n) => `${n} satellites`, since: (s) => `${s} s without antennas`,
    swapped: (a, b) => `Antennas ${a} and ${b} are swapped`, tried: 'It computes all 24 orders and finds the one that fits', out: 'Cables out', wait: 'Computing', good: 'All good', turned: (v) => `A turn of 90° came out as ${v}°`, board: 'Recorded on the ground, not in flight. The stand drawn here is made up',
    lines: ['Change the number and places of antennas', 'Get the attitude from your own data', 'See how reflections spoil the attitude'], url: 'rsasaki0109.github.io/gnssplusplus-library', free: 'Free and open source: gnssplusplus-library', note: 'Flight and cable scenes are simulated; not yet tried on a real drone',
    town: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up', source: 'Recording: F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0, thinned out). Town: PLATEAU (Shinjuku), modified, CC BY 4.0', bench: 'Bench, receivers and signals are simulated; the check and the attitude are computed',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const [FIT, OFF, WIRED, REAL, END, LENGTH, FADE] = [5.0, 11.2, 18.4, 24.0, 28.2, 32.0, 0.3]; // s of the film at which its scenes begin
const HOLD = 14.2, OFFS = [15.2, 17.2, 16.2, 18.2]; // s of the flight: where time stops, and when antennas 1 to 4 go, as in make_data.sh
/** Second of the flight: at real speed, coming to a stand at HOLD and leaving it again. */
const flightAt = (s) => { const run = (x) => (x < 0 ? 0 : x < 1 ? (x * x) / 2 : x - 0.5); return s < OFF ? HOLD - run(FIT - s) : HOLD + run(s - OFF); };

const load = async (url) => parseFlight(url, await (await fetch(url)).text());
const [live, truth, turn, benchLive, benchTruth] = await Promise.all(['/data/live.csv', '/tests/fixtures/multi_antenna_flight/truth.csv', '/data/turn.csv', '/data/bench/live.csv', '/data/bench/truth.csv'].map(load));
const zero = truth.t[0], benchZero = benchTruth.t[0], PLACES = DRONE_SAMPLE.antennas.map((a) => a.place), status = (await (await fetch('/data/bench/status.jsonl')).text()).trim().split('\n').map((l) => JSON.parse(l)).filter((l) => l.tow !== null), clean = status.find((l) => judge(l).ready).tow - benchZero;
/** Errors at the epochs of the truth, ten a second: [seconds, degrees]. */
const errorsOf = (run, real, from) => Array.from(run.t).filter((t) => Math.abs(t * 10 - Math.round(t * 10)) < 2e-3 && t <= real.t[real.n - 1]).map((t) => [t - from, angleBetween(attitudeAt(real, t).R, attitudeAt(run, t).R)]);
const errors = errorsOf(live, truth, zero), errorAt = (f) => errors.findLast(([at]) => at <= f + 1e-6)[1];

// The attitudes that fit at HOLD with 2, 3, 4 and 5 satellites, phases with errors of 2.5 mm.
const still = attitudeAt(truth, zero + HOLD).R, seen = SATELLITES.map((_, n) => n).filter((n) => received(still, SATELLITES[n].dir));
const STAGES = [2, 3, 4, 5].map((n, i) => { const sats = seen.slice(0, n), sigma = 0.0025; return { from: [0.35, 2.0, 3.2, 4.3][i], sats, fits: search(measure(still, PLACES, sats, errorDraw(3), sigma), sats, PLACES, tolerance(sigma)).fits }; });

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }
/** Headline over a light veil, `since` it changed; its second line may be coloured. */
function head(lines, since, tags, color = INK) {
  const g = ctx.createLinearGradient(0, 0, 0, 620); g.addColorStop(0, 'rgba(241,237,229,0.97)'); g.addColorStop(0.68, 'rgba(241,237,229,0.86)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 620);
  lines.forEach((line, i) => { const u = ease((since - 0.08 * i) / 0.28); write(line, 70, 226 + 112 * i + 30 * (1 - u), 90, { weight: 800, alpha: u, color: i ? color : INK }); }); let x = 70; for (const [words, c] of tags) x = tag(words, x, 388, c);
}
const [PX, PY, PW, PH] = [50, 1430, W - 100, 392], card = () => panel(PX, PY, PW, PH, 44, 'rgba(255,254,250,0.96)', 0.2), foot = (words) => { ctx.fillStyle = 'rgba(241,237,229,0.9)'; ctx.fillRect(0, 1848, W, 72); write(words, 60, 1892, 24, { weight: 500, color: MUTED, max: W - 120 }); };
const signed = (v) => `${v <= -0.5 ? '−' : v >= 0.5 ? '+' : ''}${Math.abs(v).toFixed(0)}°`;
function angles(solved, y, size) { ['roll', 'pitch', 'heading'].forEach((key, i) => { const x = PX + 50 + 310 * i; write(TEXT[key], x, y, 32, { weight: 600, color: MUTED }); write(key === 'heading' ? `${Math.round(solved.heading + 360) % 360}°` : signed(solved[key]), x, y + size, size, { weight: 800, color: TEAL }); }); }

// ---------------------------------------------------------------- the town: the flight and the real recording
const canvas = document.querySelector('#town'), { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json(), town = makeDroneView(canvas, { label: 1.7, frame: '#00c7a3', town: { buildings } });
const middle = [0, 1, 2].map((i) => { const v = TURN_SAMPLE.antennas.map((a) => a.place[i]); return (Math.min(...v) + Math.max(...v)) / 2; }), BOARD = TURN_SAMPLE.antennas.map((a) => a.place.map((v, i) => v - middle[i]));
let subject = null; const show = (what) => { if (subject === what) return; subject = what; town.setPlaces(what === 'drone' ? PLACES : BOARD, what === 'drone' ? 1 : 1.3); town.stand(what !== 'drone'); };
const shoot = (state, look) => { Object.assign(town.view, look); town.draw({ wave: null, shift: 0, spin: 0, ...state }); ctx.drawImage(canvas, 0, -190, W, 2100); };
const LOOK = [[0, 236, 34, 9.0], [1.5, 214, 20, 2.25], [5.0, 196, 19, 1.95], [11.2, 160, 24, 1.85], [18.4, 120, 27, 2.1]]; // film second, azimuth, elevation, distance
const lookAt = (s) => { const i = clamp(LOOK.findIndex(([at]) => at > s), 1, LOOK.length - 1), [a, b] = [LOOK[i - 1], LOOK[i]], u = (s - a[0]) / (b[0] - a[0]), v = i === 1 ? 1 - (1 - clamp(u)) ** 3 : u; return { az: mix(a[1], b[1], v), el: mix(a[2], b[2], v), dist: i === 1 ? a[3] * (b[3] / a[3]) ** v : mix(a[3], b[3], v) }; };
const waveShift = (s) => (s < FIT ? 0.35 * s : 0.35 * FIT + 0.05 * Math.min(s - FIT, OFF - FIT) + 0.35 * Math.max(0, s - OFF)); // far slower than real

function drawFlight(s) {
  show('drone'); const f = flightAt(s), t = zero + f, real = attitudeAt(truth, t), solved = attitudeAt(live, t), stage = s >= FIT && s < OFF - 0.35 ? STAGES.findLast(({ from }) => s - FIT >= from) : null, held = s >= FIT && s < OFF - 0.35, last = stage === STAGES.at(-1);
  const off = [0, 1, 2, 3].filter((i) => f >= OFFS[i]), dark = off.length === 4; if (held) town.setFits(stage ? (last ? [stage.fits[0]] : stage.fits) : [], Boolean(last)); else town.setFits([{ R: solved.R }], true);
  const all = SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)); shoot({ R: real.R, used: held ? (stage ? stage.sats : []) : dark ? [] : all, shift: waveShift(s), spin: 34 * f, off, seconds: f }, lookAt(s));
  if (s < FIT) { head(TEXT.fly, s + 0.25, [[TEXT.simulated, RED]]); card(); angles(solved, PY + 70, 104); write(TEXT.error, PX + 50, PY + 262, 38, { weight: 600, color: MUTED }); write(`${errorAt(f).toFixed(1)}°`, PX + 420, PY + 272, 72, { weight: 800 }); write(TEXT.frame, PX + 50, PY + 346, 30, { weight: 500, color: MUTED, max: PW - 100 }); }
  else if (s < OFF) {
    head(TEXT.fit, s - FIT, [[TEXT.simulated, RED], [TEXT.stop, INK]]); card(); write(TEXT.fits, PX + 50, PY + 72, 36, { weight: 600, color: MUTED });
    STAGES.forEach((q, i) => { const u = ease((s - FIT - q.from) / 0.3); if (!u) return; const now = q === (stage || STAGES.at(-1)), x = PX + 145 + 230 * i, big = i ? 150 : lang === 'ja' ? 84 : 150; ctx.save(); ctx.globalAlpha = u; write(i ? String(q.fits.length) : TEXT.endless, x, PY + (big > 100 ? 246 : 228), big, { weight: 800, align: 'center', color: now ? TEAL : '#b0ada4' }); write(TEXT.sats(q.sats.length), x, PY + 326, 32, { align: 'center', weight: 600, color: now ? INK : '#9c998f' }); if (i) write('→', x - 115, PY + 212, 44, { align: 'center', color: '#b0ada4' }); ctx.restore(); });
  } else {
    const gone = OFFS.findIndex((at) => at === Math.max(...OFFS)), alone = f - OFFS[gone], [lines, since] = alone > 0.15 ? [TEXT.alone, alone - 0.15] : [TEXT.off, s - OFF]; head(lines, since, [[TEXT.simulated, RED]]); card();
    [0, 1, 2, 3, 4].forEach((i) => { const gone = i < 4 && f >= OFFS[i], pop = gone ? 1 + 0.16 * (1 - ease((f - OFFS[i]) / 0.4)) : 1, w = i < 4 ? 136 : 220, x = PX + 50 + 164 * i, y = PY + 44, h = 108; ctx.save(); ctx.translate(x + w / 2, y + h / 2); ctx.scale(pop, pop); panel(-w / 2, -h / 2, w, h, 54, gone ? '#dcd8ce' : i < 4 ? ANTENNA_COLORS[i] : INK, 0.1); write(i < 4 ? String(i + 1) : 'IMU', 0, 20, 56, { align: 'center', weight: 800, color: gone ? '#9a978e' : '#fff' }); if (gone) { const u = ease((f - OFFS[i]) / 0.18); ctx.strokeStyle = RED; ctx.lineWidth = 10; ctx.lineCap = 'round'; ctx.beginPath(); ctx.moveTo(-34, 34); ctx.lineTo(-34 + 68 * u, 34 - 68 * u); ctx.stroke(); } ctx.restore(); });
    write(TEXT.error, PX + 50, PY + 262, 38, { weight: 600, color: MUTED }); write(`${errorAt(f).toFixed(1)}°`, PX + 420, PY + 280, 108, { weight: 800, color: TEAL }); if (dark) write(TEXT.since(alone.toFixed(1)), PX + PW - 50, PY + 262, 34, { align: 'right', color: RED, max: 270 }); write(TEXT.frame, PX + 50, PY + 346, 30, { weight: 500, color: MUTED, max: PW - 100 });
  }
  foot(TEXT.town);
}

const START = 331588, headingAt = (x) => { const near = Array.from(turn.t, (t, i) => [Math.abs(t - START - x), turn.heading[i], turn.roll[i], turn.pitch[i]]).filter(([d]) => d <= 0.76); const mid = (k) => { const v = near.map((n) => n[k]).sort((a, b) => a - b); return v[v.length >> 1]; }; return { heading: mid(1), roll: mid(2), pitch: mid(3) }; };
/** Between the medians of the first and of the last 8 s, as in the README of the recording. */
const TURNED = ((mid) => mid(32, 40) - mid(0, 8))((a, b) => { const v = Array.from(turn.heading).filter((_, i) => turn.t[i] - START >= a && turn.t[i] - START <= b).sort((x, y) => x - y); return v[v.length >> 1]; });
/** The board between the solutions, which come twice a second: a smooth way through their medians. */
const poseAt = (x) => { const w = [-1.5, -1, -0.5, 0, 0.5, 1, 1.5].map((d) => [Math.exp(-(d * d) / 0.8), headingAt(clamp(x + d, 0, 40))]), sum = w.reduce((a, [k]) => a + k, 0); return Object.fromEntries(['heading', 'roll', 'pitch'].map((key) => [key, w.reduce((a, [k, p]) => a + k * p[key], 0) / sum])); };
function drawReal(s) {
  show('board'); const u = s - REAL, x = clamp(9 + 5 * u, 0, 39), p = poseAt(x), R = rotation(p.roll, p.pitch, p.heading);
  town.setFits([], false); shoot({ R, used: [], seconds: s }, { az: 222 - 5 * u, el: 21, dist: mix(2.35, 2.05, ease(u / 4)) });
  head(TEXT.real, u, [[TEXT.recorded, TEAL], [TEXT.five, INK]]); card(); write(TEXT.heading, PX + 50, PY + 150, 44, { weight: 600, color: MUTED }); write(`${p.heading.toFixed(0)}°`, PX + PW - 50, PY + 190, 172, { weight: 800, align: 'right', color: TEAL }); write(TEXT.turned(TURNED.toFixed(1)), PX + 50, PY + 286, 46, { weight: 700, max: PW - 100 }); write(TEXT.board, PX + 50, PY + 346, 30, { weight: 500, color: MUTED, max: PW - 100 }); foot(TEXT.source);
}

// ---------------------------------------------------------------- the bench: cables 1 and 2 swapped, then put right
const stage = makeStage(document.querySelector('#bench'), W, H, [[0.2, 0.15, 0], [0.2, -0.15, 0], [-0.2, -0.24, 0], [-0.2, 0.24, 0]]);
const CLOCK = [[0, 11.5], [1.9, 14], [3.3, 16.5], [3.6, clean], [3.7, 24.0], [6.7, 27.0]]; // s of the scene and of the run, evenly between; the tilting at real speed
const benchAt = (u) => { const i = clamp(CLOCK.findIndex(([at]) => at > u), 1, CLOCK.length - 1), [[a, p], [b, q]] = [CLOCK[i - 1], CLOCK[i]]; return mix(p, q, clamp((u - a) / (b - a))); };
function drawWired(s) {
  const u = s - WIRED, run = benchAt(u), t = benchZero + run, real = attitudeAt(benchTruth, u < 3.7 ? benchZero + 10 : t), solved = u >= 3.6 ? attitudeAt(benchLive, u < 3.7 ? benchZero + clean : t) : null, plugged = clamp((u - 1.95) / 1.2), line = status.findLast((l) => l.tow - benchZero <= run + 0.02);
  // the drone is brought from level to where the run is at that moment
  const wide = ease((u - 3.1) / 0.9), k = 1 - wide, turned = 0.12 * Math.sin(s / 2) - 0.08; stage.lamps.forEach((lamp, i) => lamp.material.color.set(line.antennas[i].satellites.length ? '#35d06a' : '#7a2a1a'));
  stage.draw(real.R, plugged, { turn: turned, el: mix(0.46, 0.56, k), dist: mix(2.05, 1.42, k), look: stage.at(mix(0, 0.2, k), mix(0.27, 0.085, k), mix(-0.04, -0.21, k)), shift: mix(40, 60, k) }); ctx.drawImage(document.querySelector('#bench'), 0, 0); if (solved) stage.drawFrame(ctx, solved.R);
  const label = (words, [x, y], color, size) => { ctx.font = `800 ${size}px ${FONT}`; const w = Math.max(size * 1.6, ctx.measureText(words).width + size * 0.9), h = size * 1.6; panel(x - w / 2, y - h / 2, w, h, h / 2, color, 0.25); write(words, x, y + size * 0.36, size, { color: '#fff', align: 'center', weight: 800 }); };
  ctx.save(); ctx.globalAlpha = k; if (k > 0.02) { [0, 1].forEach((i) => { const [x, y] = stage.spot(plugAt(i, plugged).add(stage.at(0, 0.012, 0.07))); label(String(i + 1), [x + 62, y], ANTENNA_COLORS[i], 40); }); SLOTS.slice(0, 2).forEach((x, i) => label(TEXT.receiver(i + 1), stage.spot(stage.at(x, 0.02, ROW - 0.085)), INK, 34)); } ctx.restore();
  const swapped = judge(line).findings.find((q) => q.key === 'swapped'), out1 = line.antennas.some((a) => !a.satellites.length), done = u >= 3.6; head(done ? TEXT.right : TEXT.wired, done ? u - 3.6 : u, [[TEXT.simulated, RED], ...(u < 3.7 ? [[TEXT.quick, INK]] : [])], done ? TEAL : INK); card();
  if (solved && u >= 3.7) { angles(solved, PY + 74, 112); panel(PX + 40, PY + 268, PW - 80, 84, 42, TEAL, 0); write(`✓ ${TEXT.good}`, W / 2, PY + 326, 46, { color: '#fff', align: 'center', weight: 800 }); }
  else { write(out1 ? TEXT.out : u > 3.2 ? TEXT.wait : swapped ? TEXT.swapped(...swapped.pairs[0]) : TEXT.wait, PX + 50, PY + 160, 84, { weight: 800, color: u > 3.2 ? INK : RED, max: PW - 100 }); write(TEXT.tried, PX + 50, PY + 262, 40, { weight: 600, max: PW - 100 }); }
  foot(TEXT.bench);
}

function drawEnd(s) {
  const u = s - END, f = 26 + u, real = attitudeAt(truth, zero + f), solved = attitudeAt(live, zero + f); show('drone'); town.setFits([{ R: solved.R }], true); shoot({ R: real.R, used: [], spin: 34 * f, seconds: f }, { az: 200 + 6 * u, el: 14, dist: mix(2.5, 3.0, ease(u / 4)) });
  head(TEXT.end, u, []); const at = (i) => ease((u - 0.35 - 0.16 * i) / 0.3);
  panel(PX, 1170, PW, 500, 44, 'rgba(255,254,250,0.97)', 0.2); TEXT.lines.forEach((words, i) => { const y = 1262 + 92 * i; ctx.save(); ctx.globalAlpha = at(i); ctx.fillStyle = TEAL; ctx.beginPath(); ctx.arc(PX + 72, y - 16, 14, 0, 7); ctx.fill(); write(words, PX + 112, y, 46, { max: PW - 160 }); ctx.restore(); });
  panel(PX + 40, 1530, PW - 80, 104, 40, TEAL, 0); write(TEXT.url, W / 2, 1596, 40, { color: '#fff', align: 'center', max: PW - 140 }); panel(PX, 1694, PW, 136, 36, 'rgba(255,254,250,0.94)', 0.1); write(TEXT.free, PX + 50, 1752, 36, { weight: 700, max: PW - 100 }); write(TEXT.note, PX + 50, 1800, 28, { weight: 500, color: MUTED, max: PW - 100 }); foot(TEXT.town);
}

const SCENES = [[0, drawFlight], [WIRED, drawWired], [REAL, drawReal], [END, drawEnd]];
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, k = SCENES.findLastIndex(([from]) => s >= from), [from, draw] = SCENES[k], u = k ? ease((s - from) / FADE) : 1;
  if (u < 1) { SCENES[k - 1][1](s); const before = document.createElement('canvas'); before.width = W; before.height = H; before.getContext('2d').drawImage(out, 0, 0); draw(s); ctx.save(); ctx.globalAlpha = 1 - u; ctx.drawImage(before, 0, 0); ctx.restore(); } else draw(s);
  return out.toDataURL('image/jpeg', 0.95);
};
const most = (a, b) => Math.max(...errors.filter(([f]) => f >= a && f < b).map(([, e]) => e));
window.info = { counts: STAGES.map((q) => q.fits.length), one: angleBetween(STAGES.at(-1).fits[0].R, still), before: most(flightAt(0), HOLD), off: most(HOLD, 18.2), alone: most(18.2, flightAt(WIRED)), clean, turned: TURNED };
window.ready = true;
