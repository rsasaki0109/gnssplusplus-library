// live.html: the attitude of `gnss multi-antenna-live` in 3D while it is computed. Served by `gnss attitude-view`, not part of the published site.
import { angleBetween, received, SATELLITES } from './attitude_search.js';
import { drawChart } from './attitudeview.js';
import { townDetail } from './cityscape.js';
import { ANTENNA_COLORS, makeDroneView, wireView } from './droneview.js';
import { attitudeAt, GAP_S, parseFlight, START_S } from './flight_data.js';
import { cellOutlines, coverage, judge } from './live_check.js';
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
    credits: '背景の街は計算と無関係です。ビルの形と高さ：国土交通省 Project PLATEAU（東京都新宿区）を加工して作成、CC BY 4.0。窓・道路・車・木と、そのまわりの街並みは想像です。3D表示: three.js（MIT ライセンス）。',
    check: '接続チェック', ready: 'すべて正常です。姿勢が出ています。', notReady: '確認してください', getting: '準備中です', partly: '姿勢は出ていますが、確認してください',
    seen: '衛星{used}/{seen}機を使用', strength: '強さ {c} dB-Hz', noSignal: 'データなし', stateGood: '正常', stateBad: '要確認', stateWait: '準備中',
    keyUsed: '計算に使用', keyOrbit: '軌道待ち', keyOther: '未使用（弱い・低いなど）', barsHint: '棒は衛星1機ずつの電波の強さ。長いほど強い。',
    nothing: 'アンテナ{n}：何も届いていません。ケーブル、ポート名、通信速度を確かめてください。', silent: 'アンテナ{n}：{s}秒前からデータが止まっています。USBケーブルと電源を確かめてください。',
    noMeasurements: 'アンテナ{n}：届いていますが、測定データがありません。受信機で RXM-RAWX（RTCMなら1077と1097）を有効にしてください。', fewSatellites: 'アンテナ{n}：衛星が{seen}機しか見えません。アンテナの線の接続と、空が開けているかを確かめてください。',
    apart: 'アンテナ{n}：ほかと測る時刻がずれています。全部の受信機で測定間隔をそろえ、時刻の基準をGPSにしてください。', weak: 'アンテナ{n}：電波がほかより{db} dB弱いです。アンテナの線、置き場所、近くの電子機器を確かめてください。',
    orbits: '衛星の軌道を集めています（{have}/{all}機）。普通は30秒ほどかかります。1分たっても増えなければ、RXM-SFRBX を有効にするか --nav を指定してください。',
    swapped: '{pairs}が入れ替わっているようです。ケーブルか、入力した位置を確かめてください。', pair: 'アンテナ{a}と{b}', or: '、または',
    order: 'アンテナの順番が違うようです。合う並び：{moved}。', move: 'アンテナ{a}は位置{b}', comma: '、', oddOne: 'アンテナ{n}だけが合いません。入力した位置、固定のゆるみ、近くの反射を確かめてください。',
    mapTitle: '反射の補正を作る準備', mapGood: '{p} %：足りています', mapSome: '{p} %：あと少し', mapWait: '{p} %：まだ足りません', turn: '空の開けた場所で、機首をゆっくり1周まわしてください。', tilt: '前後左右に20〜30°傾けながら、向きも変えてください。',
    mapSaved: '終了すると、補正ファイルが保存されます。', mapUnsaved: '補正を保存するには --antenna-map-out map.csv を付けて起動してください。', keySeen: '電波を受けた方向', keyUnseen: 'まだの方向', mapHint: '機体を上から見た空（上が前、外側ほど低い方向）。85 %は模擬飛行で決めた目安。補正は、機体で跳ねた電波の影響を減らす任意の機能です。',
    imuMisfit: 'IMUがアンテナと合いません。揺れを回転と間違えていないか（平均を出す設定か、フィルタ）、ジャイロのずれ、IMUを付けた向きを確かめてください。gnss imu-check で調べられます。',
    noFit: '衛星は足りていますが、姿勢が決まりません。10秒ほど原因を調べます。続くなら、測った位置と周囲の壁を確かめてください。', rarely: '姿勢がときどきしか出ません。いま出ている値は間違っているかもしれません。10秒ほど原因を調べます。',
  },
  en: {
    pageTitle: 'Attitude, live | libgnss++', roll: 'Roll', pitch: 'Pitch', heading: 'Heading', sigma: 'estimated error ±{s}°', hint: 'Drag to turn, wheel or two fingers to zoom.',
    legendTruth: 'Drone: true attitude. Green frame: computed.', legendOwn: 'Vehicle: computed attitude.', antenna: 'Antenna {n}', imu: 'IMU', on: 'on', off: 'off',
    source: 'Right now', connected: '● receiving', waiting: 'waiting for data', lost: 'no connection to the server', ended: 'ended',
    withAntennas: 'From {n} antennas', imuOnly: 'On the IMU alone', none: 'No attitude', waitingBig: 'Waiting for the first attitude',
    detail: '{s} satellites, computed {l} ms after the data', since: ', {a} s since the last antenna data', errorNow: '{e}° from the truth', errorRun: ' (95% within {p}° from {f} s on)', noneDetail: 'Too little to go on, or it is being found again.',
    errorTitle: 'Difference from the truth (last 30 s)', solved: 'computed', truth: 'truth', now: 'now', ago: '30 s ago',
    noWebgl: 'This browser cannot draw in 3D (WebGL).', caveatDemo: 'No real flight: the flight, the GPS signals, the receivers and the IMU are simulated; only the attitude is computed on the spot, by gnss multi-antenna-live. The bands show the directions of the satellites, moving far slower than real ones.',
    credits: 'The town has no part in the computation. Building outlines and heights: Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0; windows, streets, cars, trees and the town around them are made up. 3D drawing: three.js (MIT licence).',
    check: 'Connections', ready: 'All good, there is an attitude.', notReady: 'Please check', getting: 'Getting ready', partly: 'There is an attitude, but please check',
    seen: '{used} of {seen} satellites used', strength: '{c} dB-Hz', noSignal: 'no data', stateGood: 'good', stateBad: 'check', stateWait: 'getting ready',
    keyUsed: 'used', keyOrbit: 'waiting for its orbit', keyOther: 'not used (weak, low, …)', barsHint: 'One bar per satellite: the longer, the stronger.',
    nothing: 'Antenna {n}: nothing arrives. Check cable, port name and baud rate.', silent: 'Antenna {n}: no data for {s} s. Check USB cable and power.',
    noMeasurements: 'Antenna {n}: data arrive, but no measurements. Switch RXM-RAWX on (for RTCM 1077 and 1097).', fewSatellites: 'Antenna {n}: only {seen} satellites. Check the antenna cable and the view of the sky.',
    apart: 'Antenna {n} measures at other times than the rest. Give all receivers the same rate and GPS as time reference.', weak: 'Antenna {n}: signals {db} dB weaker than those of the others. Check its cable, its place and electronics nearby.',
    orbits: 'Collecting the orbits of the satellites ({have} of {all}), 30 s as a rule. If this does not grow for a minute, switch RXM-SFRBX on or give --nav.',
    swapped: '{pairs} seem to be swapped. Check the cables or the places given.', pair: 'Antennas {a} and {b}', or: ', or ',
    order: 'The antennas seem to be in another order. This fits: {moved}.', move: 'antenna {a} at place {b}', comma: ', ', oddOne: 'Only antenna {n} does not fit. Check the place given, whether it is loose, and reflections nearby.',
    mapTitle: 'Ready for an antenna map?', mapGood: '{p}%: enough', mapSome: '{p}%: not much missing', mapWait: '{p}%: not enough yet', turn: 'Under open sky, turn the vehicle slowly once all the way round.', tilt: 'Tilt it by 20 to 30° to every side while turning it.',
    mapSaved: 'The map is written when the program ends.', mapUnsaved: 'To keep the map, start with --antenna-map-out map.csv.', keySeen: 'signals received from there', keyUnseen: 'not yet', mapHint: 'The sky from above the vehicle: front up, low directions outside. 85% is a rule from simulated flights. The map is optional: it takes out reflections off the vehicle.',
    imuMisfit: 'The IMU does not fit the antennas. Does it take vibration for turns (set it to give means, or to filter), is its gyro off, are its axes those of the vehicle? gnss imu-check tells more.',
    noFit: 'Enough satellites, but no attitude fits. Looking for the reason, 10 s or so. If it stays, check the places and walls nearby.', rarely: 'An attitude only now and then, and it may be wrong. Looking for the reason, 10 s or so.',
  },
};
const ANGLES = ['roll', 'pitch', 'heading'];
const SPAN_S = 30;
const [TEAL, GREY, RED] = ['#00897b', '#8b8a86', '#c2491d'];
let status = null;
let [setup, view, truth, flight, off, link, stamp, shift, spin, held, charted] = [null, null, null, null, [], 'waiting', 0, 0, 0, null, 0];
let errors = { t: [], value: [] };

function take(events) {
  const now = performance.now() / 1000;
  for (const [kind, value] of events) {
    if (kind === 'columns') { flight.begin(value); errors = { t: [], value: [] }; held = null; link = 'connected'; }
    else if (kind === 'status') { status = value; showCheck(); }
    else if (kind === 'off') { off = value; labels(); }
    else if (kind === 'end') link = 'ended';
    else if (flight.add(value, now)) { link = 'connected'; if (truth) score(); }
  }
  $('#link').textContent = t(link);
}
function element(name, className, text = '') { const e = document.createElement(name); e.className = className; e.textContent = text; return e; }
function finding(f) {
  if (f.key === 'swapped') return t('swapped', { pairs: f.pairs.map(([a, b]) => t('pair', { a, b })).join(t('or')) });
  if (f.key === 'order') return t('order', { moved: f.moved.map(([a, b]) => t('move', { a, b })).join(t('comma')) });
  return t(f.key, { ...f, s: f.s === undefined || f.s === null ? '' : f.s.toFixed(0), db: f.db === undefined ? '' : f.db.toFixed(0) });
}
const OUTLINES = cellOutlines();
/** How much of its sky every antenna has seen, for --antenna-map-out. */
function showMap() {
  const seen = coverage(status), box = $('#map'); if (!seen) { box.hidden = true; return; }
  if (box.hidden) { box.hidden = false; box.open = Boolean(status.mapping || setup.demo); }
  const big = $('#map-verdict'); big.textContent = t({ good: 'mapGood', some: 'mapSome', wait: 'mapWait' }[seen.state], { p: Math.floor(100 * seen.share + 1e-9) }); big.className = `big ${seen.state === 'good' ? 'good' : 'wait'}`;
  $('#map-advice').textContent = [seen.advice && t(seen.advice), t(status.mapping ? 'mapSaved' : 'mapUnsaved')].filter(Boolean).join(' ');
  $('#map-skies').replaceChildren(...seen.antennas.map((a, i) => {
    const port = element('div', 'port'), head = element('div', 'port-head'), name = element('b', '', t('antenna', { n: i + 1 })), dot = element('i', ''), svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); dot.style.background = ANTENNA_COLORS[i % ANTENNA_COLORS.length]; name.prepend(dot); head.append(name, element('span', 'state', `${Math.floor(100 * a.share + 1e-9)} %`));
    svg.setAttribute('viewBox', '-1.03 -1.03 2.06 2.06'); svg.setAttribute('class', 'sky-cells'); svg.setAttribute('aria-hidden', 'true');
    svg.append(...OUTLINES.map((d, k) => { const cell = document.createElementNS('http://www.w3.org/2000/svg', 'path'); cell.setAttribute('d', d); if (a.cells[k]) cell.setAttribute('class', 'seen'); return cell; })); port.append(head, svg); return port;
  }));
}
function showCheck() {
  if (!status || !setup) return; showMap(); const { antennas, findings, ready, solving } = judge(status); $('#check').hidden = false;
  const bad = findings.some((f) => f.level === 'bad'), big = $('#check-verdict'); big.textContent = t(ready ? 'ready' : bad ? (solving ? 'partly' : 'notReady') : 'getting'); big.className = `big ${ready ? 'good' : bad ? 'bad' : 'wait'}`;
  const texts = findings.map(finding), list = $('#findings'); if (texts.join('\n') !== [...list.children].map((li) => li.textContent).join('\n')) list.replaceChildren(...texts.map((text) => element('li', '', text)));
  $('#ports').replaceChildren(...antennas.map((a, i) => {
    const box = element('div', `port ${a.state}`), head = element('div', 'port-head'), name = element('b', '', t('antenna', { n: i + 1 })), dot = element('i', ''); dot.style.background = ANTENNA_COLORS[i % ANTENNA_COLORS.length]; name.prepend(dot);
    head.append(name, element('span', 'state', t(`state${a.state[0].toUpperCase()}${a.state.slice(1)}`)));
    const bars = element('div', 'bars'); for (const [satellite, cn0, , state] of [...status.antennas[i].satellites].sort((x, y) => x[0].localeCompare(y[0]))) { const bar = element('i', state === 'used' || state === 'no_orbit' ? state : 'other'); bar.style.height = `${Math.max(6, Math.min(100, (cn0 - 15) / 0.35))}%`; bar.title = `${satellite} ${cn0.toFixed(0)} dB-Hz`; bars.append(bar); }
    box.append(head, bars, element('small', '', a.seen ? `${t('seen', a)} · ${t('strength', { c: a.cn0.toFixed(0) })}` : t('noSignal'))); return box;
  }));
}
/** The truth has ten attitudes a second: only rows at those moments are compared. */
function score() {
  const at = flight.t[flight.n - 1], real = attitudeAt(truth, at); if (!real || Math.min(...[-1, 0, 1].map((k) => Math.abs(truth.t[Math.round((at - truth.t[0]) / truth.step) + k] - at)).filter(Number.isFinite)) > 0.0011) return;
  errors.t.push(at); errors.value.push(angleBetween(real.R, attitudeAt(flight, at).R));
}

function labels() {
  showCheck();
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
  requestAnimationFrame(frame); if (view) view.pace(ms - 1000 * stamp); const now = ms / 1000, dt = Math.min(0.1, Math.max(0, now - stamp)); stamp = now; shift += 0.07 * dt; spin += 40 * dt;
  const at = link === 'ended' && flight.n ? flight.t[flight.n - 1] : flight.time(now, dt);
  const solved = at === null ? null : attitudeAt(flight, at); if (solved) held = solved;
  const real = truth ? attitudeAt(truth, at === null ? truth.t[0] : Math.min(truth.t[truth.n - 1], Math.max(truth.t[0], at))) : null; const body = real || solved || held; const quiet = setup.demo && off.slice(0, setup.antennas.length).every(Boolean);
  if (view) {
    view.setFits(real && solved ? [{ R: solved.R }] : [], Boolean(real && solved));
    view.draw({ R: body && body.R, used: setup.demo && real && !quiet ? SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)) : [], wave: null, shift, spin, off: setup.antennas.map((_, i) => i).filter((i) => off[i]), seconds: now });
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
    const town = await fetch('town.json').then((x) => (x.ok ? x.json() : null)).catch(() => null); // without it: a made-up village
    view = makeDroneView($('#scene'), { town: town && { buildings: town.buildings, slim: townDetail() } }); const n = setup.antennas.length, mid = [0, 1, 2].map((k) => setup.antennas.reduce((sum, p) => sum + p[k] / n, 0)), around = setup.antennas.map((p) => p.map((v, k) => v - mid[k]));
    view.setPlaces(around, Math.max(1, ...around.map((p) => Math.hypot(...p) / 0.42)), true); view.view.dist = 1.85; wireView($('#scene'), view, () => {});
    view.draw({ R: null, used: [], wave: null, shift, spin }); // the first picture takes long: before the data, not between them
  } catch (error) { console.warn(error); view = null; $('#scene').hidden = true; $('#no-webgl').hidden = false; }
  makeSwitches(); labels(); requestAnimationFrame(frame);
  const source = new EventSource('events'); source.onmessage = (e) => take(JSON.parse(e.data)); source.onerror = () => { link = 'lost'; $('#link').textContent = t(link); };
}

main();
