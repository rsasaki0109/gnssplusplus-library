// live.html: the attitude of `gnss multi-antenna-live` in 3D while it is computed. Served by `gnss attitude-view`, not part of the published site.
import { angleBetween, received, SATELLITES } from './attitude_search.js';
import { drawChart } from './attitudeview.js';
import { ANTENNA_COLORS, makeDroneView, wireView } from './droneview.js';
import { attitudeAt, GAP_S, parseFlight, START_S } from './flight_data.js';
import { LiveFlight, quantile } from './live_data.js';
import { $, $$, readHash, setLanguage, setupLanguage, t } from './showcase.js';

const I18N = {
  ja: {
    pageTitle: '姿勢のライブ表示 | libgnss++', roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', sigma: '推定誤差 ±{s}°', hint: 'ドラッグで回す・ホイールか2本指で拡大',
    legendTruth: '機体：本当の姿勢　緑の枠：計算した姿勢。', legendOwn: '機体：計算した姿勢。', antenna: 'アンテナ{n}', imu: 'IMU', on: '受信中', off: '停止中',
    source: 'いまの計算', connected: '● 受信中', waiting: 'データ待ち', lost: 'サーバーにつながりません', ended: '終了しました',
    withAntennas: 'アンテナ{n}本で計算中', imuOnly: 'IMUだけで継続中', none: '姿勢が出ていません', waitingBig: '最初の姿勢を待っています',
    detail: '衛星{s}機・計算の遅れ {l} ms', since: '・最後のアンテナのデータから {a} 秒', errorNow: '本当の姿勢との差 {e}°', errorRun: '（開始{f}秒以降の95%で {p}° 以内）', noneDetail: '材料が足りないか、確かめ直しているところです。',
    errorTitle: '本当の姿勢との差（直近30秒）', solved: '計算', truth: '本当の姿勢', now: 'いま', ago: '30秒前',
    noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。', caveatDemo: '実際の飛行ではありません。飛行、GPSの電波、受信機、IMUはシミュレーションで、姿勢の計算だけを gnss multi-antenna-live がその場で行っています。電波の帯は衛星の方向を表し、動きは大幅に遅くしています。',
    credits: '村は模型。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    pageTitle: 'Attitude, live | libgnss++', roll: 'Roll', pitch: 'Pitch', heading: 'Heading', sigma: 'estimated error ±{s}°', hint: 'Drag to turn, wheel or two fingers to zoom.',
    legendTruth: 'Drone: true attitude. Green frame: computed.', legendOwn: 'Vehicle: computed attitude.', antenna: 'Antenna {n}', imu: 'IMU', on: 'on', off: 'off',
    source: 'Right now', connected: '● receiving', waiting: 'waiting for data', lost: 'no connection to the server', ended: 'ended',
    withAntennas: 'From {n} antennas', imuOnly: 'On the IMU alone', none: 'No attitude', waitingBig: 'Waiting for the first attitude',
    detail: '{s} satellites, computed {l} ms after the data', since: ', {a} s since the last antenna data', errorNow: '{e}° from the truth', errorRun: ' (95% within {p}° from {f} s on)', noneDetail: 'Too little to go on, or it is being found again.',
    errorTitle: 'Difference from the truth (last 30 s)', solved: 'computed', truth: 'truth', now: 'now', ago: '30 s ago',
    noWebgl: 'This browser cannot draw in 3D (WebGL).', caveatDemo: 'No real flight: the flight, the GPS signals, the receivers and the IMU are simulated; only the attitude is computed on the spot, by gnss multi-antenna-live. The bands show the directions of the satellites, moving far slower than real ones.',
    credits: 'The village is a model. 3D drawing: three.js (MIT licence).',
  },
};
const ANGLES = ['roll', 'pitch', 'heading'];
const SPAN_S = 30;
const [TEAL, GREY, RED] = ['#00897b', '#8b8a86', '#c2491d'];
let [setup, view, truth, flight, off, link, stamp, shift, spin, held, charted] = [null, null, null, null, [], 'waiting', 0, 0, 0, null, 0];
let errors = { t: [], value: [] };

function take(events) {
  const now = performance.now() / 1000;
  for (const [kind, value] of events) {
    if (kind === 'columns') { flight.begin(value); errors = { t: [], value: [] }; held = null; link = 'connected'; }
    else if (kind === 'off') { off = value; labels(); }
    else if (kind === 'end') link = 'ended';
    else if (flight.add(value, now)) { link = 'connected'; if (truth) score(); }
  }
  $('#link').textContent = t(link);
}
/** The truth has ten attitudes a second: only rows at those moments are compared. */
function score() {
  const at = flight.t[flight.n - 1], real = attitudeAt(truth, at); if (!real || Math.min(...[-1, 0, 1].map((k) => Math.abs(truth.t[Math.round((at - truth.t[0]) / truth.step) + k] - at)).filter(Number.isFinite)) > 0.0011) return;
  errors.t.push(at); errors.value.push(angleBetween(real.R, attitudeAt(flight, at).R));
}

function labels() {
  $('#link').textContent = t(link); if (!setup) return;
  $('#legend').textContent = t(truth ? 'legendTruth' : 'legendOwn'); $('#caveat').textContent = setup.demo ? t('caveatDemo') : '';
  $('#names').replaceChildren(...[['solved', TEAL], ...(truth ? [['truth', GREY]] : [])].map(([key, color]) => { const s = document.createElement('span'), i = document.createElement('i'); i.style.background = color; s.append(i, t(key)); return s; }));
  $$('#switches button').forEach((b, i) => { b.setAttribute('aria-pressed', String(!off[i])); b.textContent = `${i < setup.antennas.length ? t('antenna', { n: i + 1 }) : t('imu')} ${t(off[i] ? 'off' : 'on')}`; });
}
function makeSwitches() {
  if (!setup.demo) return; $('#switches').hidden = false;
  $('#switches').replaceChildren(...[...setup.antennas, null].map((_, index) => {
    const b = document.createElement('button'); b.type = 'button';
    b.addEventListener('click', () => { fetch('switch', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ index, off: !off[index] }) }).catch(() => {}); }); return b;
  }));
}

function frame(ms) {
  requestAnimationFrame(frame); const now = ms / 1000, dt = Math.min(0.1, Math.max(0, now - stamp)); stamp = now; shift += 0.07 * dt; spin += 40 * dt;
  const at = link === 'ended' && flight.n ? flight.t[flight.n - 1] : flight.time(now, dt);
  const solved = at === null ? null : attitudeAt(flight, at); if (solved) held = solved;
  const real = truth ? attitudeAt(truth, at === null ? truth.t[0] : Math.min(truth.t[truth.n - 1], Math.max(truth.t[0], at))) : null; const body = real || solved || held; const quiet = setup.demo && off.slice(0, setup.antennas.length).every(Boolean);
  if (view) {
    view.setFits(real && solved ? [{ R: solved.R }] : [], Boolean(real && solved));
    view.draw({ R: body && body.R, used: setup.demo && real && !quiet ? SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)) : [], wave: null, shift, spin, off: setup.antennas.map((_, i) => i).filter((i) => off[i]) });
  }
  if (now - charted < 0.1) return; charted = now; // the numbers would flicker, the charts cost time
  for (const key of ANGLES) {
    $(`#${key}`).textContent = !solved ? '–' : key === 'heading' ? `${(solved.heading >= 359.95 ? 0 : solved.heading).toFixed(1)}°` : `${solved[key] < 0 ? '−' : '+'}${Math.abs(solved[key]).toFixed(1)}°`;
    const s = solved && solved[`${key}Sigma`]; $(`#${key}-sigma`).textContent = solved && Number.isFinite(s) ? t('sigma', { s: s.toFixed(1) }) : '\u00a0';
  }
  const row = at === null ? null : flight.rowAt(at), alone = row && row.age > GAP_S;
  $('#verdict').textContent = at === null ? t('waitingBig') : !solved ? t('none') : alone ? t('imuOnly') : t('withAntennas', { n: row && Number.isFinite(row.antennas) ? row.antennas : setup.antennas.length });
  $('#verdict').classList.toggle('none', !solved);
  const near = errors.t.findLastIndex((x) => x <= at + 0.001); const [scored, run] = [near >= 0 && at - errors.t[near] < GAP_S ? errors.value[near] : null, flight.first === null ? [] : errors.value.filter((_, i) => errors.t[i] >= truth.t[0] + START_S)];
  $('#detail').textContent = at === null ? '\u00a0' : !solved ? t('noneDetail') : [row ? t('detail', { s: row.satellites, l: row.latency.toFixed(1) }) + (alone ? t('since', { a: row.age.toFixed(1) }) : '') : '', scored === null ? '' : t('errorNow', { e: scored.toFixed(1) }) + (run.length > 20 ? t('errorRun', { f: START_S, p: quantile(run, 0.95).toFixed(1) }) : '')].filter(Boolean).join(' — ');
  if (at !== null) charts(at, solved, real);
}

function charts(at, solved, real) {
  const common = { start: at - SPAN_S, end: at + 0.001, time: at, clock: (s) => t(s ? 'now' : 'ago') };
  const gap = (s) => (every) => Math.max(GAP_S, 1.5 * s) + s * (every - 1);
  const cut = (f, key) => { const from = Math.max(0, f.t.findIndex((x) => x >= at - SPAN_S)), last = f.t.findLastIndex((x) => x <= at); return [Array.from(f.t.slice(from, last + 1)), Array.from(f[key].slice(from, last + 1))]; };
  for (const key of ANGLES) {
    const series = [[truth, GREY, real], [flight, TEAL, solved]].flatMap(([f, color, state]) => {
      if (!f) return []; const [times, values] = cut(f, key); if (!times.length) return []; const now = state ? state[key] : null;
      return key === 'heading' ? pieces(times, values).map((p, i) => ({ ...p, sigma: null, color, now: i ? null : now })) : [{ t: times, value: values, sigma: null, color, now }];
    });
    if (series.length) drawChart($(`#${key}-chart`), { ...common, series, gap: gap(flight.step) });
  }
  const [times, values] = cut({ t: errors.t, value: errors.value }, 'value'); if (times.length) drawChart($('#error-chart'), { ...common, floor: 0, series: [{ t: times, value: values, sigma: null, color: RED, now: null }], gap: gap(truth.step) });
}
/** The heading as pieces between 0 and 360 degrees. */
function pieces(times, values) {
  const out = []; let from = 0;
  for (let i = 0; i < times.length; i += 1) if (i === times.length - 1 || Math.floor(values[i] / 360) !== Math.floor(values[i + 1] / 360)) { const lap = 360 * Math.floor(values[i] / 360); out.push({ t: times.slice(from, i + 1), value: values.slice(from, i + 1).map((h) => h - lap) }); from = i + 1; }
  return out;
}

async function main() {
  setupLanguage(I18N, readHash().lang); for (const b of $$('[data-lang]')) b.addEventListener('click', () => { setLanguage(b.dataset.lang); labels(); }); labels();
  setup = await (await fetch('setup')).json(); off = setup.off; flight = new LiveFlight({ speed: setup.speed });
  if (setup.truth) { truth = parseFlight('truth.csv', await (await fetch('truth.csv')).text()); $('#error-box').hidden = false; }
  try {
    view = makeDroneView($('#scene')); const n = setup.antennas.length, mid = [0, 1, 2].map((k) => setup.antennas.reduce((sum, p) => sum + p[k] / n, 0)), around = setup.antennas.map((p) => p.map((v, k) => v - mid[k]));
    view.setPlaces(around, Math.max(1, ...around.map((p) => Math.hypot(...p) / 0.35))); view.view.dist = 1.85; wireView($('#scene'), view, () => {});
  } catch (error) { console.warn(error); view = null; $('#scene').hidden = true; $('#no-webgl').hidden = false; }
  makeSwitches(); labels(); requestAnimationFrame(frame);
  const source = new EventSource('events'); source.onmessage = (e) => take(JSON.parse(e.data)); source.onerror = () => { link = 'lost'; $('#link').textContent = t(link); };
}

main();
