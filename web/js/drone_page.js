// drone.html: `gnss multi-antenna` in the browser, on a simulated flight, a real recording or the visitor's own files, replayed in 3D.
// Files are read in this browser and never sent.
import { received, SATELLITES } from './attitude_search.js';
import { drawChart } from './attitudeview.js';
import { townDetail } from './cityscape.js';
import { buildMultiAntennaCommand } from './commands.js';
import { ANTENNA_COLORS, makeDroneView, wireView } from './droneview.js';
import { attitudeAt, DRONE_SAMPLE, errorSummary, GAP_S, headingChange, imuWarning, kindOf, median, parseFlight, START_S, STILL_S, TURN_SAMPLE } from './flight_data.js';
import { rotorShake } from './rotor_shake.js';
import { $, $$, currentLang, download, downloadCanvas, readHash, run, sample, setLanguage, setupLanguage, t, text, writeHash } from './showcase.js';

const I18N = {
  ja: {
    navSky: '衛星見え方マップ', navProp: '電波伝搬シミュレーター', navSpoof: 'GPSスプーフィング実験', navLog: 'ログの妨害チェック', navSim: '信号シミュレータ', navAttitude: '車の姿勢3Dビューア', navAntennas: 'ドローンの傾き当て', navEcho: '反射した電波を見破る', navImu: 'IMU の記録チェック', navGui: 'フル機能GUI', navDocs: '使い方',
    pageTitle: 'アンテナのデータからドローンの姿勢を計算する | libgnss++', title: 'アンテナのデータからドローンの姿勢を計算する',
    lead: '機体に載せた複数のGNSSアンテナの観測データから、傾きと向きを計算して3Dで再生します。見本は、シミュレーションの飛行と、実際に記録したデータの2つです。',
    dataFlight: '飛行（シミュレーション）', dataTurn: '回転台（実際の記録）',
    play: '▶ 再生', pause: '❚❚ 停止', speed: '速さ', hint: 'ドラッグで回す・ホイールか2本指で拡大', legendSample: '機体：本当の姿勢　緑の枠：計算した姿勢', legendOwn: '機体：計算した姿勢', legendTurn: '台：計算した姿勢',
    roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', rollNote: '＋は右下がり', pitchNote: '＋は前上がり', headingNote: '北が0°、東が90°', sigma: '推定誤差 ±{s}°',
    now: 'この時刻：衛星{n}機', nowError: '・本当の姿勢との差 {e}°', nowNone: 'この時刻の姿勢は決まっていません。', nowHeld: '3Dは直前の姿勢のままです。',
    resultTitle: '計算の結果', computing: '計算中…', verdictError: '95%の時間で誤差 {e}° 以内', verdictShare: '{p}%の時刻で姿勢が決まった', verdictTurn: '約90°の回転を {a}° と計算', none: '姿勢が決まった時刻がない',
    detail: '{all}時刻のうち{n}時刻で姿勢が決まり、計算は{s}秒でした。', detailScore: '誤差は離陸後（開始{f}秒以降）の値です。', detailTurn: '回転の前と後、止まっている{s}秒ずつの向きを比べました。', detailOwn: '推定誤差の中央値は左右 {r}°・前後 {p}°・向き {h}°です。', detailNone: 'アンテナの位置と順番、観測データの時刻、L1の搬送波位相が入っているかを確かめてください。',
    shakeTitle: 'ロータの揺れを加える', moments: 'IMUが瞬間の値を出す', means: 'IMUが平均の値を出す', doubt: 'アンテナと合わないときIMUを疑う', shakeNone: 'なし', shakeLevel: '{v} m/s²', shakeNote: 'IMUに伝わる揺れです。羽根の揺れが毎秒200回近くになり、IMUの読み取り回数と重なると、瞬間の値ではゆっくりした回転に見えます。30 m/s²未満が普通、60を超えるとほぼ必ず問題になる、という目安があります（ArduPilot）。', doubted: 'IMUを疑ったのは{n}時刻です。', saveImu: '揺れを加えたIMUデータを保存',
    warned: '⚠ {s}秒に、IMUがアンテナと合わないとプログラムが警告しました。', warnedBetter: '⚠ {s}秒に、IMUがアンテナと合わないとプログラムが警告しました。IMUを疑って計算すると、誤差は {a}° から {b}° になりました。', warnedDoubting: '⚠ {s}秒に、IMUがアンテナと合わないとプログラムが警告しました。IMUを疑って計算した結果です。', missed: '警告は出ませんでしたが、アンテナだけのとき（{a}°）より誤差が大きくなっています。弱い揺れは見逃すことがあります。',
    warnedShow: 'その時刻を見る', warnedDoubt: 'IMUを疑って計算し直す', warnedTrust: '疑うのをやめる', warnedMark: '警告',
    without: 'アンテナだけ', with: 'IMUも使う', doubting: 'IMUを疑う', believing: 'IMUを疑わない', errorTitle: '本当の姿勢との差', solved: '計算', truth: '本当の姿勢', saveCsv: '結果をCSVで保存', savePng: '画像を保存', command: '同じ計算をするコマンド',
    ownTitle: '自分のデータで計算する', dropTitle: 'ファイルをまとめてここに置く／タップして選ぶ', dropKinds: '各アンテナの観測データと航法データ（RINEX）。IMUのCSVはなくても可', dropPrivate: 'ファイルはこのブラウザの中だけで読みます。外には送りません。',
    ownFiles: '観測データ {n}個、航法データ {nav}、IMU {imu}', absent: 'なし', placeNote: '機体の上での各アンテナの位置を、同じ1点から測ってメートルで入れてください。IMUを使うときは、IMUの位置が基準です。', forward: '前', left: '左', up: '上', rest: 'はじめに止まっている時間', compute: 'この位置で計算する', backToSample: '見本に戻す',
    needNav: '航法データ（RINEX NAV）も選んでください。', needObs: '観測データが足りません。IMUなしなら3つ以上、IMUありなら2つ以上いります。', tooMany: 'アンテナは8つまでです。', unknown: '読めない種類のファイルがあります: {f}', twoNav: '航法データは1つだけ選んでください。', sameName: '同じ名前のファイルがあります: {f}', places: 'すべての位置を数字で入れてください。', failed: '計算できませんでした: {msg}',
    noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。数字とグラフだけを表示します。',
    caveat: '見本は実際の飛行ではありません。飛行、GPS L1の電波、機体での反射、受信機、IMUまで、すべてシミュレーションです。電波の帯は衛星の方向を表し、間隔は実寸の比率、動きは大幅に遅く描いています。機体は実際には飛び回りますが、ここでは同じ場所で傾きと向きだけを再生します。',
    caveatTurn: 'データは実際の記録です。木の台にアンテナ5つを載せ、約90°回しています（モスクワ、2023年8月2日の40秒）。本当の姿勢の記録はないので、誤差は分かりません。台がどれだけ正確に90°回ったかも分かりません。台の形は想像で描いたもので、背景の街も記録した場所ではありません。',
    source: 'データ：', changed: '（40秒・0.5秒間隔・GPSとGalileoのL1/E1だけに短縮）。衛星の軌道情報は IGS。',
    need: '計算は gnss multi-antenna をそのままブラウザで動かしたものです。アンテナどうしの間隔は数十cmから1mほどを想定し、受信機の時刻は1ミリ秒以内にそろっている必要があります。似た答えがほかにもあるときは、姿勢を出しません。',
    credits: '背景の街は計算と無関係です。ビルの形と高さ：国土交通省 Project PLATEAU（東京都新宿区）を加工して作成、CC BY 4.0。窓・道路・車・木と、そのまわりの街並みは想像です。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    navSky: 'GNSS visibility map', navProp: 'Radio propagation', navSpoof: 'GPS spoofing demo', navLog: 'Check your log', navSim: 'Signal simulator', navAttitude: 'Car attitude in 3D', navAntennas: 'Drone attitude from waves', navEcho: 'Signals off buildings', navImu: 'Check your IMU', navGui: 'Full GUI', navDocs: 'How it works',
    pageTitle: 'Attitude of a drone from its antennas | libgnss++', title: 'Attitude of a drone from its antennas',
    lead: 'Computes tilt and heading from the observations of several GNSS antennas on one vehicle and replays them in 3D. Two samples: a simulated flight and a real recording.',
    dataFlight: 'Flight (simulated)', dataTurn: 'Turning platform (real)',
    play: '▶ Play', pause: '❚❚ Pause', speed: 'Speed', hint: 'drag to turn · wheel or two fingers to zoom', legendSample: 'Drone: true attitude. Green frame: computed', legendOwn: 'Vehicle: computed attitude', legendTurn: 'Platform: computed attitude',
    roll: 'Roll', pitch: 'Pitch', heading: 'Heading', rollNote: '+ is right side down', pitchNote: '+ is nose up', headingNote: 'north 0°, east 90°', sigma: 'estimated error ±{s}°',
    now: 'At this moment: {n} satellites', nowError: ', {e}° from the truth', nowNone: 'No attitude at this moment.', nowHeld: ' The 3D view keeps the last one.',
    resultTitle: 'Result', computing: 'Computing…', verdictError: 'Within {e}° for 95% of the time', verdictShare: 'Attitude at {p}% of the epochs', verdictTurn: 'A turn of about 90° comes out as {a}°', none: 'No attitude at any epoch',
    detail: 'Attitude at {n} of {all} epochs, computed in {s} s.', detailScore: 'The error counts from {f} s on, after take-off.', detailTurn: 'Heading while standing still, {s} s before and after the turn.', detailOwn: 'Median estimated error: roll {r}°, pitch {p}°, heading {h}°.', detailNone: 'Check the places and the order of the antennas, the times of the observations, and that they hold L1 carrier phase.',
    shakeTitle: 'Let the rotors shake', moments: 'IMU gives moments', means: 'IMU gives means', doubt: 'Doubt the IMU where it contradicts the antennas', shakeNone: 'none', shakeLevel: '{v} m/s²', shakeNote: 'The vibration that reaches the IMU. The blades pass nearly 200 times a second, as often as the IMU is read: values of single moments then look like a slow turn. As a rule of thumb, less than 30 m/s² is normal and more than 60 nearly always a problem (ArduPilot).', doubted: 'The IMU was doubted at {n} of them.', saveImu: 'Save the shaken IMU data',
    warned: '⚠ At {s} s the program warned that the IMU does not fit the antennas.', warnedBetter: '⚠ At {s} s the program warned that the IMU does not fit the antennas. Doubting the IMU brought the error from {a}° to {b}°.', warnedDoubting: '⚠ At {s} s the program warned that the IMU does not fit the antennas. This is the result with the IMU doubted.', missed: 'There was no warning, yet the error is larger than with the antennas only ({a}°). Weaker vibration can be missed.',
    warnedShow: 'Show that moment', warnedDoubt: 'Compute again, doubting the IMU', warnedTrust: 'Stop doubting it', warnedMark: 'warning',
    without: 'Antennas only', with: 'With IMU', doubting: 'IMU doubted', believing: 'IMU believed', errorTitle: 'Difference from the truth', solved: 'computed', truth: 'truth', saveCsv: 'Save result as CSV', savePng: 'Save image', command: 'The command for the same computation',
    ownTitle: 'Use your own data', dropTitle: 'Drop all files here, or tap to choose', dropKinds: 'observations of every antenna and a navigation file (RINEX); an IMU CSV if you have one', dropPrivate: 'The files are read in this browser only. Nothing is sent.',
    ownFiles: '{n} observation files, navigation {nav}, IMU {imu}', absent: 'none', placeNote: 'Enter where each antenna is on the vehicle, in metres from one common point. With an IMU, that point is the IMU.', forward: 'Forward', left: 'Left', up: 'Up', rest: 'Standing still at the start for', compute: 'Compute', backToSample: 'Back to the sample',
    needNav: 'Choose a navigation file (RINEX NAV) as well.', needObs: 'Too few observation files: three without an IMU, two with one.', tooMany: 'At most eight antennas.', unknown: 'Files of an unknown kind: {f}', twoNav: 'Choose one navigation file only.', sameName: 'Two files have the same name: {f}', places: 'Enter every place as a number.', failed: 'Could not compute: {msg}',
    noWebgl: 'This browser cannot draw in 3D (WebGL). Only the numbers and charts are shown.',
    caveat: 'The sample is no real flight: the flight, the GPS L1 signals, the reflections off the drone, the receivers and the IMU are all simulated. The bands show the directions of the satellites; their spacing is to scale, their motion far slower than real. The simulated drone flies around; here it stays in place and shows only tilt and heading.',
    caveatTurn: 'The data are a real recording: a wooden platform with five antennas, turned through about 90° (40 s, Moscow, 2 August 2023). There is no record of the true attitude, so the error is not known, nor is how exactly the platform turned by 90°. The shape of the frame is made up, and the town is not where it was recorded.',
    source: 'Data: ', changed: ' (cut to 40 s, every 0.5 s, GPS and Galileo L1/E1 only). Ephemerides: IGS.',
    need: 'This is gnss multi-antenna itself, running in the browser. It is made for antennas some decimetres to about a metre apart, and the clocks of the receivers must agree within 1 ms. Where another attitude fits nearly as well, it gives none.',
    credits: 'The town has no part in the computation. Building outlines and heights: Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0; windows, streets, cars, trees and the town around them are made up. 3D drawing: three.js (MIT licence).',
  },
};
const [FLIGHT_IMU, SHAKEN_IMU] = ['drone_imu.csv', 'drone_imu_shaken.csv'];
const ANGLES = ['roll', 'pitch', 'heading'];
const [TEAL, GREY, RED, PALE] = ['#00897b', '#8b8a86', '#c2491d', '#e3a48d'];
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const signed = (v) => `${v < -0.05 ? '−' : v > 0.05 ? '+' : ''}${Math.abs(v).toFixed(1)}°`;

let view = null;
let truth = null; // of the simulated flight
let job = null; // what is computed: { files, nav, antennas, imuFile, imu (used), rest, own (no truth), data ('flight', 'turn' or null for own files) }
let result = null; // { flight, all, seconds, errors, csv, start, end } of the job
let problem = null; // [key, vars]
let alone = null; // errors of the simulated flight without IMU, to compare
let believed = null; // { imu, errors, warned } of the simulated flight with this IMU when it was not doubted
let shaker = null;
const shake = { level: 0, means: false, doubt: false }; // of the simulated flight
let choice = null; // own files waiting for the places: { files, obs, nav, imu }
let [question, time, playing, stamp, queued, moved, spin] = [0, 0, false, 0, false, 0, 0];

// ---------------------------------------------------------------- computation
async function compute(next) {
  job = next; result = null; problem = null; question += 1; const mine = question; labels(); redraw();
  try {
    const cmd = buildMultiAntennaCommand({ nav: job.nav, antennas: job.antennas, imu: job.imu ? job.imuFile : null, rest: job.data ? null : job.rest, imuCheck: job.imuCheck, out: 'attitude.csv' });
    $('#cmdline').textContent = cmd.commandLine; const files = await job.files(cmd.inputs); if (mine !== question) return;
    const ran = await run(cmd, files); if (mine !== question) return; // another computation was asked for meanwhile
    const csv = ran.outputs.get('attitude.csv'), flight = parseFlight('attitude.csv', text(csv));
    const all = Number((/^(\d+) epochs/m.exec(ran.log.join('\n')) || [])[1]) || flight.n; const score = !job.own && truth;
    result = { flight, csv, all, seconds: ran.elapsedMs / 1000, errors: score ? errorSummary(flight, truth) : null, start: score ? truth.t[0] : flight.t[0], end: score ? truth.t[truth.n - 1] : flight.t[flight.n - 1] };
    const warned = imuWarning(ran.log.join('\n')); result.warned = warned === null ? null : warned - result.start; if (job.data === 'flight' && job.imu && !job.imuCheck) believed = { imu: shakenAs(), errors: result.errors, warned: result.warned };
    if (job.data === 'flight' && job.imuCheck && believed && believed.imu === shakenAs()) result.warned = believed.warned; // the warning that led here; once doubted it comes later
    if (job.data === 'flight' && !job.imu) alone = result.errors; result.doubted = Number((/IMU doubted at (\d+)/.exec(ran.log.join('\n')) || [])[1]) || 0;
    time = Math.min(time, length()); $('#seek').max = String(length());
  } catch (error) { if (mine !== question) return; console.warn(error); problem = ['failed', { msg: error.message }]; }
  labels(); redraw();
}
/** The errors with the same IMU believed, while it is doubted. */
const before = () => (comparing() && job.imuCheck && believed && believed.imu === shakenAs() ? believed.errors : null);
const shakenAs = () => `${shake.level} ${shake.means}`;
const length = () => (result && result.flight.n ? Math.max(0, result.end - result.start) : 0);

/** The mean of the places in the middle of the view, drawn smaller where the antennas are far apart. */
function showPlaces(places) { if (!view) return; const mid = [0, 1, 2].map((k) => places.reduce((sum, p) => sum + p[k] / places.length, 0)), around = places.map((p) => p.map((v, k) => v - mid[k])); view.setPlaces(around, Math.max(1, ...around.map((p) => Math.hypot(...p) / 0.35))); }
const fetchSamples = async (list) => new Map(await Promise.all(list.map(async (n) => [n, await sample(n)])));
async function openTurn() {
  choice = null; $('#own').hidden = true; showPlaces(TURN_SAMPLE.antennas.map((a) => a.place)); view?.stand(true);
  await compute({ ...TURN_SAMPLE, own: true, data: 'turn', imuFile: null, imu: false, files: fetchSamples });
}
/** The files of the flight, the IMU with the vibration that is set. */
async function flightFiles(list) {
  const { level, means } = shake, files = await fetchSamples(list.map((name) => (name === SHAKEN_IMU ? FLIGHT_IMU : name))); if (!list.includes(SHAKEN_IMU)) return files;
  shaker ||= rotorShake(await files.get(FLIGHT_IMU).text()); return files.set(SHAKEN_IMU, new Blob([shaker.shaken(level, means)], { type: 'text/csv' }));
}
/** The errors without IMU, if they were not computed yet. The page does without them if this fails. */
async function compareAlone() {
  if (alone || !truth) return;
  try { const cmd = buildMultiAntennaCommand({ ...DRONE_SAMPLE, out: 'attitude.csv' }), ran = await run(cmd, await fetchSamples(cmd.inputs)); alone = errorSummary(parseFlight('attitude.csv', text(ran.outputs.get('attitude.csv'))), truth); labels(); redraw(); } catch (error) { console.warn(error); }
}
async function openSample(imu) {
  choice = null; const names = ['drone_truth.csv'];
  try { if (!truth) truth = parseFlight(names[0], await (await sample(names[0])).text()); } catch (error) { problem = ['failed', { msg: error.message }]; labels(); return; }
  if (view) { view.setPlaces(DRONE_SAMPLE.antennas.map((a) => a.place)); view.stand(false); } $('#own').hidden = true;
  await compute({ ...DRONE_SAMPLE, own: false, data: 'flight', imuFile: shake.level ? SHAKEN_IMU : FLIGHT_IMU, imu, imuCheck: imu && shake.doubt, files: flightFiles });
  if (imu && job.data === 'flight' && result) compareAlone();
}

// ---------------------------------------------------------------- own files
async function take(list) {
  if (!list.length) return; const found = { files: new Map(), obs: [], nav: [], imu: [] }; const odd = []; problem = null;
  const files = [...list].sort((a, b) => a.name.localeCompare(b.name, 'en', { numeric: true }));
  for (const file of files) {
    const name = file.name.replace(/[^\w.+-]/g, '_'); if (found.files.has(name)) { problem = ['sameName', { f: file.name }]; labels(); return; }
    const kind = kindOf(await file.slice(0, 2000).text()); if (!kind) { odd.push(file.name); continue; } found[kind].push(name); found.files.set(name, file);
  }
  if (odd.length || found.imu.length > 1) problem = ['unknown', { f: [...odd, ...found.imu.slice(1)].join(', ') }];
  else if (!found.nav.length) problem = ['needNav']; else if (found.nav.length > 1) problem = ['twoNav'];
  else if (found.obs.length < (found.imu.length ? 2 : 3)) problem = ['needObs']; else if (found.obs.length > ANTENNA_COLORS.length) problem = ['tooMany'];
  if (problem) { labels(); return; }
  choice = { files: found.files, obs: found.obs, nav: found.nav[0], imu: found.imu[0] || null };
  $('#places tbody').replaceChildren(...choice.obs.map((name, i) => {
    const row = document.createElement('tr'), title = document.createElement('td'), dot = document.createElement('i'); dot.style.color = ANTENNA_COLORS[i]; dot.textContent = `${i + 1} `; title.append(dot, name); row.append(title);
    for (const axis of ['forward', 'left', 'up']) { const cell = document.createElement('td'), input = document.createElement('input'); Object.assign(input, { type: 'number', step: 'any', required: true, value: axis === 'up' ? '0' : '' }); input.setAttribute('aria-label', `${name} ${axis}`); cell.append(input); row.append(cell); } return row;
  }));
  $('#own').hidden = false; $('#rest-box').hidden = !choice.imu; labels(); $('#places input').focus();
}

function computeOwn(imu) {
  const places = $$('#places tbody tr').map((row) => $$('input', row).map((input) => (input.value.trim() === '' ? NaN : Number(input.value))));
  if (places.flat().some((v) => !Number.isFinite(v))) { problem = ['places']; labels(); return; }
  const { files, obs, nav, imu: imuFile } = choice; showPlaces(places); view?.stand(false);
  time = 0; const rest = Number($('#rest').value); compute({ nav, antennas: obs.map((name, i) => ({ obs: name, place: places[i] })), own: true, data: null, imuFile, imu, rest: Number.isFinite(rest) ? rest : null, files: async () => files });
}

// ---------------------------------------------------------------- page
function labels() {
  $('#play').textContent = t(playing ? 'pause' : 'play'); $('#legend').textContent = t(!job || !job.own ? 'legendSample' : job.data === 'turn' ? 'legendTurn' : 'legendOwn');
  const data = job ? job.data : 'flight'; for (const b of $$('#samples button')) b.setAttribute('aria-pressed', String(b.dataset.sample === data));
  $('#caveat').textContent = data ? t(data === 'turn' ? 'caveatTurn' : 'caveat') : ''; $('#source').hidden = data !== 'turn'; $('#methods').hidden = data === 'turn';
  for (const b of $$('#methods button')) { const imu = b.dataset.imu === '1'; b.setAttribute('aria-pressed', String(Boolean(job) && Boolean(job.imu) === imu)); b.disabled = !job || (imu ? !job.imuFile : job.antennas.length < 3); }
  $('#shake-box').hidden = data !== 'flight'; $('#shake').value = String(shake.level); $('#shake-value').textContent = shake.level ? t('shakeLevel', { v: shake.level }) : t('shakeNone'); $('#doubt').checked = shake.doubt; $('#save-imu').hidden = !shake.level;
  for (const b of $$('#gives button')) b.setAttribute('aria-pressed', String((b.dataset.means === '1') === shake.means));
  if (choice) $('#own-files').textContent = t('ownFiles', { n: choice.obs.length, nav: choice.nav, imu: choice.imu || t('absent') });
  $('#warned').hidden = true;
  $('#status').textContent = problem ? t(...problem) : ''; $('#status').classList.toggle('error', Boolean(problem)); $('#save-csv').disabled = !result; $('#play').disabled = !length(); $('#error-box').hidden = Boolean(job && job.own);
  const names = [['solved', TEAL], ...(job && job.own ? [] : [['truth', GREY]])]; $('#names').replaceChildren(...names.map(([key, color]) => { const s = document.createElement('span'), i = document.createElement('i'); i.style.background = color; s.append(i, t(key)); return s; }));
  $('#error-names').replaceChildren(...(comparing() ? [[before() ? 'doubting' : 'with', RED], ...(before() ? [['believing', PALE]] : []), ['without', GREY]] : []).map(([key, color]) => { const s = document.createElement('span'), i = document.createElement('i'); i.style.background = color; s.append(i, t(key)); return s; }));
  const [verdict, detail] = [$('#verdict'), $('#detail')]; detail.textContent = '';
  if (!result) { verdict.textContent = problem && job ? '–' : t('computing'); return; }
  const { flight: f, errors, all, seconds } = result; if (!f.n) { verdict.textContent = t('none'); detail.textContent = t('detailNone'); return; }
  verdict.textContent = job.data === 'turn' ? t('verdictTurn', { a: Math.abs(headingChange(f)).toFixed(1) }) : errors ? t('verdictError', { e: errors.p95.toFixed(1) }) : t('verdictShare', { p: Math.floor((100 * f.n) / all) });
  detail.textContent = `${t('detail', { n: f.n, all, s: seconds.toFixed(1) })} ${job.data === 'turn' ? t('detailTurn', { s: STILL_S }) : errors ? t('detailScore', { f: START_S }) : t('detailOwn', { r: median(f.rollSigma).toFixed(1), p: median(f.pitchSigma).toFixed(1), h: median(f.headingSigma).toFixed(1) })}${result.doubted ? ` ${t('doubted', { n: result.doubted })}` : ''}`;
  showWarning(); save();
}
/** That the program found the IMU wrong, and what doubting it changes; or that it did not find it. */
function showWarning() {
  const { warned, errors } = result, score = job.data === 'flight' && errors, missed = warned === null && score && comparing() && shake.level > 0 && errors.p95 > alone.p95; if (warned === null && !missed) return;
  const s = (warned ?? 0).toFixed(1), worse = before() ? before().p95 : null; $('#warned').hidden = false; $('#warned').classList.toggle('missed', missed);
  $('#warned-text').textContent = missed ? t('missed', { a: alone.p95.toFixed(1) }) : !job.imuCheck ? t('warned', { s }) : worse !== null && worse > errors.p95 ? t('warnedBetter', { s, a: worse.toFixed(1), b: errors.p95.toFixed(1) }) : t('warnedDoubting', { s });
  $('#warned-show').hidden = missed; $('#warned-doubt').textContent = t(job.imuCheck ? 'warnedTrust' : 'warnedDoubt'); $('#warned-doubt').hidden = missed && Boolean(job.imuCheck);
}
const comparing = () => Boolean(alone && job && job.data === 'flight' && job.imu);
function save() { const on = job.data === 'flight' && job.imu; writeHash({ data: job.data === 'turn' ? 'turn' : '', imu: !job.own && job.imu ? 1 : '', shake: on && shake.level ? shake.level : '', means: on && shake.means ? 1 : '', doubt: on && shake.doubt ? 1 : '', t: job.data && time && !playing ? time.toFixed(1) : '', lang: currentLang() }); }

function redraw() { if (!queued) { queued = true; requestAnimationFrame(frame); } }
function frame(now) {
  queued = false; const took = now - stamp, dt = Math.min(0.1, Math.max(0, took / 1000)); stamp = now; if (playing && view) view.pace(took); const own = Boolean(job && job.own);
  if (playing) { time += dt * Number($('#rate').value); moved += 0.07 * dt; spin += 40 * dt; if (time >= length()) { time = length(); setPlaying(false); } }
  const at = result && result.flight.n ? result.start + time : null; const solved = at === null ? null : attitudeAt(result.flight, at); const real = own || !truth ? null : attitudeAt(truth, at ?? truth.t[0]); const last = own && at !== null && !solved ? result.flight.t.findLast((x) => x <= at) : undefined; const held = last === undefined ? null : attitudeAt(result.flight, last); const body = own ? solved || held : real;
  if (view) { view.setFits(!own && solved ? [{ R: solved.R }] : [], !own && Boolean(solved)); view.draw({ R: body && body.R, used: real ? SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)) : [], wave: null, shift: moved, spin, seconds: spin / 40 }); }
  $('#seek').value = String(time); $('#clock').textContent = `${clock(time)} / ${clock(length())}`;
  for (const key of ANGLES) { $(`#${key}`).textContent = !solved ? '–' : key === 'heading' ? `${(solved.heading >= 359.95 ? 0 : solved.heading).toFixed(1)}°` : signed(solved[key]); const s = solved && solved[`${key}Sigma`]; $(`#${key}-sigma`).textContent = Number.isFinite(s) && solved ? t('sigma', { s: s.toFixed(1) }) : ''; }
  const e = solved && real && result.errors ? nearest(result.errors, at) : null; $('#now').textContent = at === null ? '' : !solved ? t('nowNone') + (held ? t('nowHeld') : '') : t('now', { n: solved.satellites }) + (e === null ? '' : t('nowError', { e: e.toFixed(1) }));
  charts(at, solved, real, own, e); if (playing) redraw();
}
/** The error at the epoch closest to `at`, null before scoring starts. */
function nearest({ t: times, value }, at) { let best = -1; for (let i = 0; i < times.length; i += 1) if (best < 0 || Math.abs(times[i] - at) < Math.abs(times[best] - at)) best = i; return best >= 0 && Math.abs(times[best] - at) < GAP_S ? value[best] : null; }

function charts(at, solved, real, own, error) {
  if (at === null) { for (const c of $$('.angle-chart')) c.getContext('2d').clearRect(0, 0, c.width, c.height); return; }
  const { flight, errors, start, end } = result; const room = Math.max(GAP_S, 1.5 * flight.step); const common = { start, end: Math.max(end, start + 1), time: at, clock, gap: (every) => room + flight.step * (every - 1) };
  for (const key of ANGLES) {
    const series = [[own ? null : truth, GREY, real], [flight, TEAL, solved]].flatMap(([f, color, state]) => (!f ? [] : key === 'heading' ? turns(f).map((part, i) => ({ ...part, sigma: null, color, now: state && !i ? state.heading : null })) : [{ t: f.t, value: f[key], sigma: null, color, now: state && state[key] }]));
    drawChart($(`#${key}-chart`), { ...common, series });
  }
  if (errors && errors.t.length) drawChart($('#error-chart'), { ...common, floor: 0, mark: result.warned === null ? null : { at: start + result.warned, label: t('warnedMark') }, series: [...(before() ? [{ t: before().t, value: before().value, sigma: null, color: PALE, now: null }] : []), ...(comparing() ? [{ t: alone.t, value: alone.value, sigma: null, color: GREY, now: null }] : []), { t: errors.t, value: errors.value, sigma: null, color: RED, now: error }] });
}
/** The heading as pieces between 0 and 360 degrees, so that no line jumps from one end to the other. */
function turns(f) {
  if (f.turns) return f.turns; f.turns = [];
  for (let i = 0, from = 0; i < f.n; i += 1) if (i === f.n - 1 || Math.floor(f.heading[i] / 360) !== Math.floor(f.heading[i + 1] / 360)) { const lap = 360 * Math.floor(f.heading[i] / 360); f.turns.push({ t: f.t.slice(from, i + 1), value: f.heading.slice(from, i + 1).map((h) => h - lap) }); from = i + 1; }
  return f.turns;
}

function setPlaying(on) { playing = on && length() > 0; if (playing && time >= length()) time = 0; stamp = performance.now(); $('#play').textContent = t(playing ? 'pause' : 'play'); if (!playing && job) save(); redraw(); }
function seek(to) { time = Math.min(length(), Math.max(0, to)); redraw(); }

const backdrop = sample('city_scene.json').then(async (x) => JSON.parse(await x.text())).catch(() => null); // without it: the made-up village
async function main() {
  const hash = readHash(); setupLanguage(I18N, hash.lang);
  try { const town = await backdrop; view = makeDroneView($('#scene'), { town: town && { buildings: town.buildings, slim: townDetail() } }); view.setPlaces(DRONE_SAMPLE.antennas.map((a) => a.place)); wireView($('#scene'), view, redraw); } catch (error) { console.warn(error); view = null; $('#scene').hidden = true; $('#no-webgl').hidden = false; }
  $('#play').addEventListener('click', () => setPlaying(!playing)); $('#seek').addEventListener('input', (e) => { if (playing) setPlaying(false); seek(Number(e.target.value)); }); $('#seek').addEventListener('change', () => job && save());
  for (const b of $$('#methods button')) b.addEventListener('click', () => { const imu = b.dataset.imu === '1'; if (job.own) compute({ ...job, imu }); else openSample(imu); });
  $('#save-imu').addEventListener('click', async () => download(SHAKEN_IMU, (await flightFiles([SHAKEN_IMU])).get(SHAKEN_IMU)));
  $('#shake').addEventListener('input', (e) => { const v = Number(e.target.value); $('#shake-value').textContent = v ? t('shakeLevel', { v }) : t('shakeNone'); }); $('#shake').addEventListener('change', (e) => { shake.level = Number(e.target.value); openSample(true); });
  for (const b of $$('#gives button')) b.addEventListener('click', () => { shake.means = b.dataset.means === '1'; openSample(true); }); $('#doubt').addEventListener('change', (e) => { shake.doubt = e.target.checked; openSample(true); });
  $('#warned-show').addEventListener('click', () => { if (playing) setPlaying(false); seek(result.warned); save(); });
  $('#warned-doubt').addEventListener('click', () => { const on = !job.imuCheck; if (job.own) compute({ ...job, imuCheck: on }); else { shake.doubt = on; openSample(true); } });
  for (const b of $$('#samples button')) b.addEventListener('click', () => { time = 0; if (b.dataset.sample === 'turn') openTurn(); else openSample(false); });
  for (const c of $$('.angle-chart')) c.addEventListener('click', (e) => { const r = c.getBoundingClientRect(); if (length()) seek(((e.clientX - r.left - 48) / (r.width - 56)) * length()); });
  $('#files').addEventListener('change', async (e) => { const list = [...e.target.files]; e.target.value = ''; await take(list); });
  for (const type of ['dragover', 'dragleave', 'drop']) document.addEventListener(type, (e) => { e.preventDefault(); document.body.classList.toggle('dragging', type === 'dragover'); if (type === 'drop') take([...e.dataTransfer.files]); });
  $('#compute').addEventListener('click', () => computeOwn(Boolean(choice.imu))); $('#sample').addEventListener('click', () => { time = 0; openSample(false); });
  $('#save-csv').addEventListener('click', () => download('attitude.csv', new Blob([result.csv], { type: 'text/csv' }))); $('#save-png').addEventListener('click', () => downloadCanvas($('#scene'), 'drone_attitude.png'));
  for (const b of $$('[data-lang]')) b.addEventListener('click', () => { setLanguage(b.dataset.lang); labels(); redraw(); });
  window.addEventListener('resize', redraw); const level = Math.round(Number(hash.shake) / 5) * 5; Object.assign(shake, { level: level > 0 ? Math.min(60, level) : 0, means: hash.means === '1', doubt: hash.doubt === '1' }); labels(); const from = Number(hash.t); const turn = hash.data === 'turn'; await (turn ? openTurn() : openSample(hash.imu === '1'));
  if (hash.t && Number.isFinite(from)) seek(from); else if (!window.matchMedia('(prefers-reduced-motion: reduce)').matches) { seek(turn ? STILL_S : 12); setPlaying(true); }
}

main();
