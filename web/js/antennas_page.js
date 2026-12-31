// antennas.html: a drone with four antennas, the waves of its satellites and the attitudes that fit them.
// Everything is computed here (attitude_search.js); no solver of the repository runs on this page.
import { angleBetween, apply, dot, errorDraw, LAMBDA, measure, received, rotation, SATELLITES, square, tolerance } from './attitude_search.js';
import { ANTENNA_COLORS, makeDroneView, phaseTurn } from './droneview.js';
import { $, $$, copyLink, currentLang, downloadCanvas, readHash, setLanguage, setupLanguage, t, writeHash } from './showcase.js';

const NAV_JA = { navSky: '衛星見え方マップ', navProp: '電波伝搬シミュレーター', navSpoof: 'GPSスプーフィング実験', navLog: 'ログの妨害チェック', navSim: '信号シミュレータ', navAttitude: '車の姿勢3Dビューア', navDrone: 'ドローンの姿勢計算', navEcho: 'はね返った電波を見破る', navGui: 'フル機能GUI', navDocs: '使い方' };
const NAV_EN = { navSky: 'GNSS visibility map', navProp: 'Radio propagation', navSpoof: 'GPS spoofing demo', navLog: 'Check your log', navSim: 'Signal simulator', navAttitude: 'Car attitude in 3D', navDrone: 'Drone attitude solver', navEcho: 'Signals off buildings', navGui: 'Full GUI', navDocs: 'How it works' };
const I18N = {
  ja: {
    ...NAV_JA, pageTitle: '衛星の電波でドローンの傾きを当てる | libgnss++', title: '衛星の電波でドローンの傾きを当てる',
    lead: '4つのアンテナに届く波のずれだけで、傾きと向きが分かります。傾けたり、衛星を増減したりして試せます。',
    sway: '▶ 機体をゆらす', still: '❚❚ ゆれを止める', run: '波を動かす', hold: '波を止める', big: '波を大きく描く衛星', none: 'なし', hint: 'ドラッグで回す・ホイールか2本指で拡大',
    dials: '{sat} の波が、いま各アンテナのどこまで来たか', dialsNone: '各アンテナに届いた波の位置', dialsNote: '1周が波1つ（19 cm）。分かるのは波1つの中の位置だけで、何個ぶん遅れているかは分かりません。',
    antenna: 'アンテナ{n}', first: '最初に届く', late: '{cm} cm 遅れ',
    fitsTitle: '波のずれに合う姿勢', computing: '計算中…', few: '衛星が2機以上いります', endless: '無数にある', none0: '合う姿勢がない', many: '{n}通り', one: '1つに決まった', wrong: '1つに決まったが、間違い',
    detailFew: '衛星を選ぶか、傾きを戻してください。', detailEndless: '衛星2機では、回しても波のずれが変わらない向きが残ります。', detailNone: '位相の誤差が大きいと、正しい姿勢も合わなくなることがあります。',
    detailMany: 'どれも同じくらい合うので、まだ決められません。衛星を増やすか、間隔を狭くしてみてください。', detailOne: '正解とのずれ {e}°', satsN: '衛星{n}機', satellites: '使う衛星（点線は、傾きで隠れて受信できない）', fewer: '− 減らす', more: '＋ 増やす',
    attitude: '機体の本当の姿勢', roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', antennas: 'アンテナ', side: '間隔', sigma: '位相の誤差', redraw: '誤差を引き直す', reset: '最初に戻す', savePng: '画像を保存', copyLink: 'リンクをコピー', copied: 'コピーしました',
    noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。計算と数字だけを表示します。',
    method: '計算: アンテナ1と一番高い衛星を基準にした位相の差を、3万通りの姿勢から始めて最小二乗で合わせます。残差が {mm} mm（RMS）以内に収まった姿勢を数え、裏返しは除きます。4°以内の答えは1つと数えます。',
    caveat: '説明のための簡単なシミュレーションです。反射や受信機の動きは入れていません。機体の面から10°未満の衛星は受信できないとしています。本物の計算 gnss multi-antenna は、1つに決まりきらないときは答えを出しません。',
    credits: '波の間隔と機体の大きさは実寸の比率、波の速さは大幅に遅く描いています。村は模型。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    ...NAV_EN, pageTitle: 'How a drone finds its tilt from satellite waves | libgnss++', title: 'How a drone finds its tilt from satellite waves',
    lead: 'The delays of a wave between four antennas are enough for tilt and heading. Tilt the drone, add or drop satellites, and see.',
    sway: '▶ Sway the drone', still: '❚❚ Hold it still', run: 'Move the waves', hold: 'Stop the waves', big: 'Large waves of', none: 'none', hint: 'drag to turn · wheel or two fingers to zoom',
    dials: 'How far the wave of {sat} is at each antenna', dialsNone: 'The wave at each antenna', dialsNote: 'One turn is one wave (19 cm). Only the position within a wave is known, not how many waves lie between two antennas.',
    antenna: 'Antenna {n}', first: 'first', late: '{cm} cm later',
    fitsTitle: 'Attitudes that fit the waves', computing: 'Computing…', few: 'Two satellites are needed', endless: 'Endlessly many', none0: 'No attitude fits', many: '{n} attitudes', one: 'One is left', wrong: 'One is left, and it is wrong',
    detailFew: 'Choose satellites or tilt the drone back.', detailEndless: 'With two satellites the drone can still turn without changing the delays.', detailNone: 'With large phase errors even the true attitude may not fit.',
    detailMany: 'They fit about equally well, so none can be chosen yet. Add satellites or bring the antennas closer.', detailOne: '{e}° from the truth', satsN: '{n} satellites', satellites: 'Satellites used (dashed: hidden by the tilt)', fewer: '− Fewer', more: '+ More',
    attitude: 'True attitude of the drone', roll: 'Roll', pitch: 'Pitch', heading: 'Heading', antennas: 'Antennas', side: 'Spacing', sigma: 'Phase error', redraw: 'Draw new errors', reset: 'Start again', savePng: 'Save image', copyLink: 'Copy link', copied: 'Copied',
    noWebgl: 'This browser cannot draw in 3D (WebGL). Only the computation and the numbers are shown.',
    method: 'Computation: phase differences against antenna 1 and the highest satellite, fitted by least squares from 30,000 attitudes. Counted are attitudes with residuals within {mm} mm RMS, not upside down; answers within 4° are one.',
    caveat: 'A simple simulation to explain the idea: no reflections, no receiver. A satellite less than 10° above the plane of the drone is taken as lost. The real solver, gnss multi-antenna, gives no answer when it cannot decide.',
    credits: 'Wave spacing and drone are to the same scale, the waves are far slower than real. The village is a model. 3D drawing: three.js (MIT licence).',
  },
};
const START = { roll: -35, pitch: 15, heading: 300, side: 40, sigma: 2.5, draw: 1, sats: [0, 1, 2], wave: 1 };
const SLIDERS = { roll: '°', pitch: '°', heading: '°', side: ' cm', sigma: ' mm' };

const state = { ...START };
let view = null;
let worker = null;
let question = 0;
let result = null; // { sats, fits, counts, R } of the last answer
let asked = null;
let swaying = false;
let moving = !window.matchMedia('(prefers-reduced-motion: reduce)').matches;
let [clock, shift, swayTime, last, queued] = [0, 0, 0, 0, false];

const attitude = () => {
  const s = swaying ? swayTime : 0; const ramp = Math.min(1, s / 2);
  return rotation(state.roll + ramp * 22 * Math.sin(0.9 * s), state.pitch + ramp * 16 * Math.sin(0.63 * s), state.heading + ramp * 25 * Math.sin(0.37 * s));
};
const seen = (R) => SATELLITES.map((s) => received(R, s.dir));
const usable = (R) => { const up = seen(R); return state.sats.filter((n) => up[n]).sort((a, b) => a - b); };

// ---------------------------------------------------------------- computation
let waiting = false;
function ask() {
  if (waiting) { asked = null; return; } // one after the other: the next question is asked when the answer is in
  const R = attitude(), sats = usable(R), places = square(state.side / 100), sigma = state.sigma / 1000;
  question += 1; asked = JSON.stringify([R, sats, state.side, state.sigma, state.draw]);
  if (sats.length < 2) { result = { id: question, R, sats, fits: [], counts: {} }; show(); return; }
  waiting = true;
  worker.postMessage({ id: question, measured: measure(R, places, sats, errorDraw(state.draw), sigma), sats, places, limit: tolerance(sigma) });
  pending = { id: question, R, sats, counts: {} };
}
let pending = null;
function answered({ data }) {
  if (data.id !== question) return;
  if (data.all) { result = { ...pending, fits: data.fits }; waiting = false; }
  result.counts[data.n] = data.count; show();
  if (data.all && asked !== JSON.stringify([attitude(), usable(attitude()), state.side, state.sigma, state.draw])) ask();
}

// ---------------------------------------------------------------- page
function show() {
  const { sats, fits, counts, R } = result; const n = sats.length;
  const [key, detail] = n < 2 ? ['few', 'detailFew'] : n === 2 ? ['endless', 'detailEndless'] : !fits.length ? ['none0', 'detailNone'] : fits.length > 1 ? ['many', 'detailMany'] : [angleBetween(fits[0].R, R) > 10 ? 'wrong' : 'one', 'detailOne'];
  $('#verdict').textContent = t(key, { n: fits.length }); $('#verdict').dataset.state = key;
  $('#detail').textContent = t(detail, { e: fits.length ? angleBetween(fits[0].R, R).toFixed(1) : '' });
  $('#narrow').replaceChildren(...Array.from({ length: Math.max(0, n - 1) }, (_, i) => i + 2).map((k) => {
    const li = document.createElement('li'), b = document.createElement('b'); b.textContent = k === 2 ? '∞' : counts[k] ?? '…'; li.classList.toggle('one', k > 2 && counts[k] === 1); li.append(b, t('satsN', { n: k })); return li;
  }));
  if (view) view.setFits(fits, n > 2 && fits.length === 1);
  redraw();
}

function controls() {
  for (const [key, unit] of Object.entries(SLIDERS)) { $(`#${key}`).value = String(state[key]); $(`#${key}-now`).textContent = `${key === 'roll' || key === 'pitch' ? (state[key] > 0 ? '+' : state[key] < 0 ? '−' : '') + Math.abs(state[key]) : state[key]}${unit}`; }
  $('#sway').textContent = t(swaying ? 'still' : 'sway'); $('#sway').setAttribute('aria-pressed', String(swaying)); $('#waves').textContent = t(moving ? 'hold' : 'run');
  $('[data-i18n="method"]').textContent = t('method', { mm: (tolerance(state.sigma / 1000) * 1000).toFixed(1) });
  chips();
}
let shown = '';
function chips() {
  const up = seen(attitude()); const now = JSON.stringify([up, state.sats, state.wave, currentLang()]); if (now === shown) return; shown = now;
  $('#chips').replaceChildren(...SATELLITES.map((s, n) => {
    const b = document.createElement('button'); b.type = 'button'; b.textContent = `${s.name} ${s.el}°`; b.disabled = !up[n]; b.setAttribute('aria-pressed', String(up[n] && state.sats.includes(n)));
    b.addEventListener('click', () => { state.sats = state.sats.includes(n) ? state.sats.filter((k) => k !== n) : [...state.sats, n]; changed(); }); return b;
  }));
  $('#more').disabled = !up.some((v, n) => v && !state.sats.includes(n)); $('#fewer').disabled = !state.sats.some((n) => up[n]);
  $('#wave').replaceChildren(new Option(t('none'), '-1'), ...state.sats.filter((n) => up[n]).sort((a, b) => a - b).map((n) => new Option(SATELLITES[n].name, String(n))));
  $('#wave').value = String(state.sats.includes(state.wave) && up[state.wave] ? state.wave : -1);
}

function dials(R, wave) {
  const canvas = $('#dials'), k = Math.min(2, window.devicePixelRatio || 1), W = Math.round(canvas.clientWidth * k), H = Math.round(canvas.clientHeight * k); if (!W) return;
  if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
  const ctx = canvas.getContext('2d'); ctx.clearRect(0, 0, W, H); $('#dials-title').textContent = wave === null ? t('dialsNone') : t('dials', { sat: SATELLITES[wave].name });
  const places = square(state.side / 100), path = wave === null ? null : places.map((p) => dot(apply(R, p), SATELLITES[wave].dir)), first = path && Math.max(...path); const cols = W / k < 520 ? 2 : 4, cell = W / cols, line = (H * cols) / 4, r = Math.min(line * 0.4, cell * 0.2), q = W / (190 * cols);
  places.forEach((p, i) => {
    const [x, y] = [cell * (i % cols) + r + 6 * q, line * (Math.floor(i / cols) + 0.5)]; ctx.lineWidth = r * 0.14; ctx.strokeStyle = '#e8e4da'; ctx.beginPath(); ctx.arc(x, y, r, 0, 7); ctx.stroke();
    ctx.fillStyle = '#26282b'; ctx.textBaseline = 'middle'; const small = Math.max(10 * k, 13.5 * q); ctx.font = `700 ${small}px system-ui, sans-serif`; ctx.fillText(t('antenna', { n: i + 1 }), x + r * 1.3, y - small * 0.75, cell - 2.4 * r - 6 * q); if (!path) return;
    const a = 2 * Math.PI * phaseTurn(R, p, wave, shift) - Math.PI / 2; ctx.strokeStyle = ANTENNA_COLORS[i]; ctx.lineCap = 'round'; ctx.beginPath(); ctx.arc(x, y, r, -Math.PI / 2, a); ctx.stroke(); ctx.lineWidth = r * 0.09; ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + r * 0.76 * Math.cos(a), y + r * 0.76 * Math.sin(a)); ctx.stroke();
    const cm = 100 * (first - path[i]); ctx.fillStyle = '#5d5f60'; ctx.font = `${small}px system-ui, sans-serif`; ctx.fillText(cm < 0.5 ? t('first') : t('late', { cm: cm.toFixed(0) }), x + r * 1.3, y + small * 0.75, cell - 2.4 * r - 6 * q);
  });
}

function redraw() { if (!queued) { queued = true; requestAnimationFrame(frame); } }
function frame(now) {
  queued = false; const dt = Math.min(0.1, Math.max(0, (now - last) / 1000)); last = now;
  if (moving) { clock += dt; shift += 0.07 * dt; }
  if (swaying) { swayTime += dt; ask(); chips(); }
  const R = attitude(), used = usable(R), wave = used.includes(state.wave) ? state.wave : null;
  if (view) view.draw({ R, used, wave, shift, spin: 40 * clock }); dials(R, wave);
  if (moving || swaying) redraw();
}

function changed() { controls(); ask(); save(); redraw(); }
function save() { writeHash({ roll: state.roll, pitch: state.pitch, heading: state.heading, side: state.side, sigma: state.sigma, draw: state.draw, sats: state.sats.map((n) => SATELLITES[n].name).join(','), wave: state.wave < 0 ? 'none' : SATELLITES[state.wave].name, lang: currentLang() }); }
function load(hash) {
  for (const key of Object.keys(SLIDERS)) { const v = Number(hash[key]), el = $(`#${key}`); if (hash[key] !== undefined && Number.isFinite(v)) state[key] = Math.min(Number(el.max), Math.max(Number(el.min), v)); }
  if (Number.isInteger(Number(hash.draw)) && hash.draw) state.draw = Number(hash.draw);
  const index = (name) => SATELLITES.findIndex((s) => s.name === name);
  if (hash.sats !== undefined) state.sats = [...new Set(hash.sats.split(',').map(index).filter((n) => n >= 0))]; if (hash.wave !== undefined) state.wave = index(hash.wave);
}

function wireScene(canvas) {
  const fingers = new Map(); const spread = () => { const [a, b] = [...fingers.values()]; return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); fingers.set(e.pointerId, [e.clientX, e.clientY]); });
  canvas.addEventListener('pointermove', (e) => {
    const from = fingers.get(e.pointerId); if (!from) return; const before = fingers.size === 2 ? spread() : 0; fingers.set(e.pointerId, [e.clientX, e.clientY]);
    if (fingers.size === 1) view.turn(e.clientX - from[0], e.clientY - from[1]); else if (fingers.size === 2) view.zoom(before / Math.max(1, spread())); redraw();
  });
  for (const type of ['pointerup', 'pointercancel']) canvas.addEventListener(type, (e) => fingers.delete(e.pointerId));
  canvas.addEventListener('wheel', (e) => { e.preventDefault(); view.zoom(Math.exp(Math.sign(e.deltaY) * 0.12)); redraw(); }, { passive: false });
}

function main() {
  const hash = readHash(); setupLanguage(I18N, hash.lang); load(hash);
  worker = new Worker(new URL('./attitude_search_worker.js', import.meta.url), { type: 'module' }); worker.addEventListener('message', answered);
  try { view = makeDroneView($('#scene')); view.setPlaces(square(state.side / 100)); wireScene($('#scene')); } catch (error) { console.warn(error); view = null; $('#scene').hidden = true; $('#no-webgl').hidden = false; }
  for (const key of Object.keys(SLIDERS)) $(`#${key}`).addEventListener('input', (e) => { state[key] = Number(e.target.value); if (key === 'side' && view) { view.setPlaces(square(state.side / 100)); view.setFits([], false); } changed(); });
  $('#sway').addEventListener('click', () => { swaying = !swaying; swayTime = 0; changed(); });
  $('#waves').addEventListener('click', () => { moving = !moving; controls(); redraw(); });
  $('#wave').addEventListener('change', (e) => { state.wave = Number(e.target.value); shown = ''; controls(); save(); redraw(); });
  $('#more').addEventListener('click', () => { const up = seen(attitude()); const n = up.findIndex((v, k) => v && !state.sats.includes(k)); if (n >= 0) state.sats = [...state.sats, n]; changed(); });
  $('#fewer').addEventListener('click', () => { const n = Math.max(...usable(attitude())); state.sats = state.sats.filter((k) => k !== n); changed(); });
  $('#redraw').addEventListener('click', () => { state.draw += 1; changed(); });
  $('#reset').addEventListener('click', () => { swaying = false; Object.assign(state, START); if (view) view.setPlaces(square(state.side / 100)); changed(); });
  $('#save-png').addEventListener('click', () => downloadCanvas($('#scene'), 'drone_waves.png'));
  $('#copy-link').addEventListener('click', async (e) => { save(); if (await copyLink()) { e.target.textContent = t('copied'); setTimeout(() => { e.target.textContent = t('copyLink'); }, 1500); } });
  for (const b of $$('[data-lang]')) b.addEventListener('click', () => { setLanguage(b.dataset.lang); controls(); if (result) show(); save(); redraw(); });
  window.addEventListener('resize', redraw);
  $('#verdict').textContent = t('computing'); controls(); ask(); redraw();
}

main();
