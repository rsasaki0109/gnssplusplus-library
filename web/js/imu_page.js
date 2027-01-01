// imu.html: check an IMU recording as `gnss imu-check` does (imu_check.js). The file is read in this browser and never sent.

import { niceStep } from './attitudeview.js';
import { CARE_MS2, BAD_MS2, checkImu, ImuFileError, readImu, WINDOW_S } from './imu_check.js';
import { $, $$, currentLang, readHash, sample, setLanguage, setupLanguage, t, writeHash } from './showcase.js';

const SAMPLES = ['moments', 'means'];
const ICONS = { good: '✓', care: '!', bad: '✕', unknown: '?' };

const I18N = {
  ja: {
    pageTitle: 'その IMU、姿勢計算に使える？ | libgnss++',
    navDrone: 'ドローンの姿勢計算', navAntennas: 'ドローンの傾き当て', navEcho: '反射した電波を見破る', navAttitude: '車の姿勢3Dビューア', navLog: 'ログの妨害チェック', navGui: 'フル機能GUI', navDocs: '記録の取り方',
    title: 'その IMU、姿勢計算に使える？',
    lead: 'IMU の CSV を置くと、揺れの強さ、読み取りの抜け、単位の間違い、モーターを回したときのジャイロのずれを調べます。',
    dropTitle: 'IMU の CSV をここに置く／タップして選ぶ',
    dropPrivate: 'ファイルはこのブラウザの中だけで読みます。外には送りません。',
    samples: '見本（固定したドローンのシミュレーション）',
    tryMoments: '瞬間の値を出す IMU', tryMeans: '平均の値を出す IMU',
    reading: '読んでいます… {p}%',
    ready: '{name} · {time} 秒 · 毎秒 {rate} 回',
    sampleName: '見本のシミュレーション',
    e_column: '「{what}」の列が見つかりません。1行目に列の名前が必要です。',
    e_few: '読み取りが 100 回より少ないので、調べられません。',
    e_numbers: '{line} 行目に、数字でない値があります。',
    failed: '調べられませんでした: {msg}', e_motors: 'モーターの時間は、始めと終わりの両方を、始めが先になるように入れてください。',
    v_bad: 'このままでは姿勢計算に向きません', v_care: '気をつける点があります', v_good: '調べた点は、すべて問題なし', v_unknown: '問題は見つかりませんでした',
    left: '分からない点が {n} つあります。',
    good: '良い', care: '注意', bad: '問題', unknown: '分からない',
    'p_times': '時刻', 'p_units and axes': '単位と向き', 'p_vibration': '揺れの強さ', 'p_gyro with motors': 'モーターとジャイロ', 'p_vibration as slow turns': '揺れによる偽の回転',
    rate: '毎秒 {rate_hz} 回。', missing: '{missing} 回分の抜けが {gaps} か所。最長 {longest_gap_ms} ミリ秒。', same: '同じ時刻が {same} 回。',
    jitter: '間隔が最大 {jitter_pc}% ばらつく。測った時刻でなく、届いた時刻かもしれません。', back: '時刻が {back} 回戻っている。', lost: '抜けが長く、姿勢を求め直すことになります。', still: '時刻が進んでいません。',
    inG: '重力が 1 と出ています。単位が g です。m/s² にしてください。',
    gravity: '静止中の加速度が {gravity_ms2} m/s²（正しくは 9.81）。単位が違うか、静止していません。',
    down: 'z が下を向いています。上向きにしてください。', lean: '始めに z が {lean_deg}° 傾いています。軸の入れ違いか、水平に置いていません。',
    gyro: '静止中のジャイロが {gyro_dps}°/秒 を示しています。', fine: '重力は上向きに {gravity_ms2} m/s²。ジャイロの単位（°/秒）は、静止中の値からは確かめられません。',
    level: '{level_ms2} m/s²。最大 {largest_ms2}。', clipped: '{level_ms2} m/s²。同じ最大値が {clipped} 回続き、加速度計の範囲を超えています。',
    sparse: '毎秒 20 回より少ないので、調べられません。', short: '4 秒より短いので、調べられません。',
    noMotors: '2 秒の静止と、その後の揺れが見つかりません。モーターを回したなら、下にその時間を入れてください。',
    flight: '動いている機体では、本当の回転と見分けられません。固定した記録が必要です。',
    brief: 'モーターの回った時間が 5 秒より短い。', loose: '重力の向きが {leaned_deg}° 動いたので、固定されていなかったようです。',
    shift: '回転中は {shift_dps}°/秒ずれる。', after: '止めた後は {after_dps}°/秒。',
    false: '止まっているのに、最大 {turn_dps}°/秒、{push_ms2} m/s² の動きが出ています。平均の値を出す設定か、もっと強いフィルタに。',
    none: '偽の動きは最大 {turn_dps}°/秒、{push_ms2} m/s²。この記録の回転数での話です。',
    calm: '記録に残る揺れが {level_ms2} m/s² しかなく、フィルタが効いたのか、揺れなかったのか分かりません。',
    shakeTitle: '揺れの強さ（m/s²）', motorsOn: 'モーター回転中', motorsGuess: '揺れている間', limit: '目安 {n}',
    turnTied: '止まっているのに、ジャイロが示した回転（°/秒）', turnFlight: 'ジャイロが示した回転（°/秒）',
    readout: '{at} 秒 · 揺れ {shake} m/s²{turn}', readoutTurn: ' · 回転 {turn}°/秒', readoutHint: 'グラフに触れると、その時刻の値を表示します。',
    pointsTitle: '調べたこと', aboutTitle: 'この記録について', tied: '機体を地面に固定していた',
    motorsFrom: 'モーターを回したのは', motorsTo: '〜', secondsUnit: '秒', apply: '反映', motorsNote: '空なら、揺れから自動で見つけます。',
    cmdTitle: 'コマンドラインで同じ判定', howTitle: '記録の取り方',
    how1: '機体を地面に固定する。まずはプロペラを外して。',
    how2: '10 秒静止 → 約 40 秒かけて、飛ぶときの最高回転までゆっくり上げる → 止めて 10 秒。',
    how3: 'CSV をこのページに置き、「固定していた」を選ぶ。',
    columns: '列は、時刻（秒）、加速度 x・y・z（m/s²）、角速度 x・y・z（°/秒）。x は前、y は左、z は上。プロペラを付けて回すのは、確実に固定でき、近くに人がいない場所だけで。',
    caveat: '目安はシミュレーションで決めたもので、実物のドローンでは確かめていません。揺れの目安 30 と 60 m/s² は ArduPilot の資料から。結果が当てはまるのは、記録した回転数までです。',
  },
  en: {
    pageTitle: 'Is your IMU fit for an attitude filter? | libgnss++',
    navDrone: 'Drone attitude solver', navAntennas: 'Drone attitude from waves', navEcho: 'Signals off buildings', navAttitude: 'Car attitude in 3D', navLog: 'Check your log', navGui: 'Full GUI', navDocs: 'How to record',
    title: 'Is your IMU fit for an attitude filter?',
    lead: 'Drop the CSV of an IMU to check the vibration, missing samples, wrong units, and what running motors do to the gyro.',
    dropTitle: 'Drop the CSV of an IMU here, or tap to choose',
    dropPrivate: 'The file is read in this browser only. Nothing is sent.',
    samples: 'Examples (simulated drone, tied down)',
    tryMoments: 'An IMU that gives moments', tryMeans: 'An IMU that gives means',
    reading: 'Reading… {p}%',
    ready: '{name} · {time} s · {rate} samples a second',
    sampleName: 'Simulated example',
    e_column: 'No column for "{what}". The first line has to name the columns.',
    e_few: 'Fewer than 100 samples, too few to check.',
    e_numbers: 'Line {line} has a value that is not a number.',
    failed: 'Could not check it: {msg}', e_motors: 'Give both times of the motors, the earlier one first.',
    v_bad: 'Not fit for an attitude filter as it is', v_care: 'Some points need care', v_good: 'Everything checked is fine', v_unknown: 'No problem found',
    left: '{n} point(s) cannot be told.',
    good: 'good', care: 'care', bad: 'bad', unknown: 'unknown',
    'p_times': 'Times', 'p_units and axes': 'Units and axes', 'p_vibration': 'Vibration', 'p_gyro with motors': 'Gyro with motors', 'p_vibration as slow turns': 'False turns from vibration',
    rate: '{rate_hz} samples a second.', missing: '{missing} missing in {gaps} gaps, the longest {longest_gap_ms} ms.', same: '{same} times twice.',
    jitter: 'The steps differ by up to {jitter_pc} %: times of arrival, not of measuring?', back: '{back} steps back in time.', lost: 'After such a gap the attitude has to be found again.', still: 'The times do not increase.',
    inG: 'Gravity reads 1: this is in g, m/s² are needed.',
    gravity: 'At rest the accelerometer reads {gravity_ms2} m/s², not 9.81: wrong units, or not at rest.',
    down: 'z points down; it has to point up.', lean: 'z leans by {lean_deg}° at the start: axes mixed up, or not level.',
    gyro: 'At rest the gyro reads {gyro_dps} deg/s.', fine: 'Gravity is {gravity_ms2} m/s² upwards. Rest cannot tell whether the gyro is in deg/s.',
    level: '{level_ms2} m/s², {largest_ms2} at most.', clipped: '{level_ms2} m/s²; {clipped} samples at the same largest value: beyond the range of the accelerometer.',
    sparse: 'Fewer than 20 samples a second, too few to check.', short: 'Shorter than 4 s, too short to check.',
    noMotors: 'No rest of 2 s and then shaking found. If motors did run, enter when below.',
    flight: 'A moving vehicle really turns, so this cannot be told. It takes a recording tied down.',
    brief: 'The motors ran less than 5 s.', loose: 'Gravity moved by {leaned_deg}°: it does not seem to have been tied down.',
    shift: '{shift_dps} deg/s off while they run.', after: '{after_dps} deg/s off after they stopped.',
    false: 'Standing still, it shows up to {turn_dps} deg/s and {push_ms2} m/s². Set the IMU to give means, or a stronger filter.',
    none: 'False motion of {turn_dps} deg/s and {push_ms2} m/s² at most, at the rotor speeds of this recording.',
    calm: 'Only {level_ms2} m/s² of vibration in the data: a good filter, or it hardly shook.',
    shakeTitle: 'Strength of the vibration (m/s²)', motorsOn: 'motors on', motorsGuess: 'shaking', limit: 'limit {n}',
    turnTied: 'Turning that the gyro shows, though it stands still (deg/s)', turnFlight: 'Turning that the gyro shows (deg/s)',
    readout: '{at} s · vibration {shake} m/s²{turn}', readoutTurn: ' · turning {turn} deg/s', readoutHint: 'Touch a chart for the values at that time.',
    pointsTitle: 'What was checked', aboutTitle: 'About this recording', tied: 'The vehicle was tied down',
    motorsFrom: 'Motors on from', motorsTo: 'to', secondsUnit: 's', apply: 'Apply', motorsNote: 'Left empty, they are found by the shaking.',
    cmdTitle: 'Same check on the command line', howTitle: 'How to record',
    how1: 'Fix the vehicle to the ground, propellers off first.',
    how2: '10 s at rest, then slowly up to the highest speed you will fly with in some 40 s, then 10 s without motors.',
    how3: 'Drop the CSV here and tick "tied down".',
    columns: 'Columns: time (s), acceleration x, y, z (m/s²), angular rate x, y, z (deg/s); x forward, y left, z up. Run it with propellers only where it surely holds and nobody is near.',
    caveat: 'The limits were set on simulated drones and not tried on a real one; 30 and 60 m/s² of vibration are from the ArduPilot documentation. The result holds up to the rotor speeds in the recording.',
  },
};

const hash = readHash();
let shown = null; // { recording, result, name, sampleName }
let at = null; // seconds since the first sample
let job = 0;
let message = null;

function status(key, vars = {}, error = false) {
  message = { key, vars, error };
  $('#status').textContent = t(key, key === 'ready' && !vars.name ? { ...vars, name: t('sampleName') } : vars);
  $('#status').classList.toggle('error', error);
}

// ---------------------------------------------------------------- reading
async function open(blob, { name = '', sampleName = null, tied = false } = {}) {
  const mine = (job += 1);
  const keep = shown && shown.sampleName && sampleName; // comparing the two examples: stay at the moment pointed at
  status('reading', { p: 0 });
  try {
    const recording = await readImu(blob, (p) => { if (mine === job) status('reading', { p: Math.round(p * 100) }); });
    if (mine !== job) return;
    shown = { recording, name, sampleName };
    if (!keep) at = null;
    $('#tied').checked = tied;
    $('#from').value = '';
    $('#to').value = '';
    judge();
  } catch (error) {
    if (mine !== job) return;
    shown = null;
    show();
    if (error instanceof ImuFileError) status(`e_${error.key}`, error.vars, true);
    else status('failed', { msg: error.message }, true);
  }
}

async function openSample(sampleName) {
  const mine = (job += 1);
  try {
    const blob = await sample(`imu_${sampleName}.csv`);
    if (mine === job) await open(blob, { sampleName, tied: true });
  } catch (error) {
    if (mine === job) status('failed', { msg: error.message }, true);
  }
}

function motors() {
  const given = [$('#from').value, $('#to').value];
  const [a, b] = given.map(Number);
  return given.every((x) => x !== '') && a >= 0 && a < b ? [a, b] : null;
}

function judge() {
  shown.result = checkImu(shown.recording, { tied: $('#tied').checked, motors: motors() });
  writeHash({ sample: shown.sampleName, lang: currentLang() });
  show();
}

// ---------------------------------------------------------------- showing
function wording(point) {
  const v = { ...point.values };
  for (const key of ['rate_hz', 'lean_deg', 'leaned_deg']) if (key in v) v[key] = v[key].toFixed(0);
  for (const key of ['level_ms2', 'largest_ms2']) if (key in v) v[key] = v[key].toFixed(1);
  for (const key of ['gravity_ms2', 'gyro_dps', 'shift_dps', 'after_dps', 'turn_dps', 'push_ms2']) if (key in v) v[key] = v[key].toFixed(2);
  if ('jitter' in v) Object.assign(v, { jitter_pc: (v.jitter * 100).toFixed(0), longest_gap_ms: (v.longest_gap_s * 1e3).toFixed(0) });
  const why = [point.why].flat();
  if (why[0] === 'shift' && 'after_dps' in v) why.push('after');
  return why.map((key) => t(key, v)).join(currentLang() === 'ja' ? '' : ' ');
}

function show() {
  for (const b of $$('[data-sample]')) b.setAttribute('aria-pressed', String(Boolean(shown) && b.dataset.sample === shown.sampleName));
  $('#details').hidden = !shown;
  $('#charts').hidden = !shown;
  if (!shown) return;
  const { items, seconds } = shown.result;
  const has = (verdict) => items.filter((x) => x.verdict === verdict);
  const unknown = has('unknown').length;
  const worst = ['bad', 'care'].find((v) => has(v).length) || (unknown ? 'unknown' : 'good');
  const box = $('#verdict');
  box.className = `verdict ${{ bad: 'alarm', care: 'warn', good: 'ok', unknown: '' }[worst]}`;
  box.textContent = `${worst === 'unknown' ? '' : `${ICONS[worst]} `}${t(`v_${worst}`)}`;
  const small = document.createElement('small');
  small.textContent = [...(worst === 'unknown' ? [] : has(worst).filter(() => worst !== 'good').map((x) => t(`p_${x.name}`))), unknown ? t('left', { n: unknown }) : ''].filter(Boolean).join(' · ');
  if (small.textContent) box.append(small);

  const table = $('#points');
  table.replaceChildren();
  for (const point of items) {
    const row = table.insertRow();
    const mark = row.insertCell();
    mark.className = `mark ${point.verdict}`;
    mark.textContent = `${ICONS[point.verdict]} ${t(point.verdict)}`;
    const cell = row.insertCell();
    const name = document.createElement('b');
    name.textContent = t(`p_${point.name}`);
    const text = document.createElement('div');
    text.textContent = wording(point);
    cell.append(name, text);
  }
  const given = motors();
  $('#cmdline').textContent = `gnss imu-check --imu imu.csv${$('#tied').checked ? ' --tied' : ''}${given ? ` --motors ${given.join(',')}` : ''}`;
  status('ready', { name: shown.name, time: seconds.toFixed(0), rate: (items[0].values.rate_hz || 0).toFixed(0) });
  draw();
}

/** One line over time, its limits dashed, the time with motors shaded, the moment pointed at. */
function chart(canvas, value, { least, limits = [], label }) {
  const ratio = Math.min(2, window.devicePixelRatio || 1);
  const [w, h] = [canvas.clientWidth, canvas.clientHeight];
  canvas.width = Math.round(w * ratio);
  canvas.height = Math.round(h * ratio);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  const { series, seconds } = shown.result;
  const box = { left: 44, right: w - 12, top: 10, bottom: h - 22 };
  const high = Math.max(least, value.reduce((a, b) => Math.max(a, b), 0) * 1.1);
  const x = (s) => box.left + (s / seconds) * (box.right - box.left);
  const y = (v) => box.bottom - (v / high) * (box.bottom - box.top);
  ctx.font = '12px system-ui, sans-serif';
  ctx.lineWidth = 1;
  if (series.motors) {
    const [a, b] = series.motors;
    ctx.fillStyle = 'rgba(148, 163, 184, 0.09)';
    ctx.fillRect(x(a), box.top, x(b) - x(a), box.bottom - box.top);
  }
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'right';
  const step = niceStep(high);
  for (let v = 0; v <= high; v += step) {
    ctx.strokeStyle = '#1e293b';
    ctx.beginPath(); ctx.moveTo(box.left, y(v)); ctx.lineTo(box.right, y(v)); ctx.stroke();
    ctx.fillStyle = '#94a3b8';
    ctx.fillText(String(Number(v.toFixed(3))), box.left - 7, y(v));
  }
  ctx.textBaseline = 'alphabetic';
  const every = [1, 2, 5, 10, 20, 30, 60, 120, 300, 600, 1200, 1800, 3600].find((s) => seconds / s <= Math.max(3, w / 110)) || 7200;
  for (let s = 0; s <= seconds; s += every) {
    ctx.textAlign = s === 0 ? 'left' : x(s) > box.right - 20 ? 'right' : 'center';
    ctx.fillText(`${s}${s === 0 ? ` ${t('secondsUnit')}` : ''}`, x(s), h - 6);
  }
  // a pixel can hold many windows of a long recording: draw the range of each
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  ctx.beginPath();
  const bin = Math.max(1, Math.floor(value.length / (box.right - box.left)));
  for (let i = 0; i < value.length; i += bin) {
    const part = value.subarray(i, i + bin);
    const here = x(series.start[i] + (WINDOW_S * part.length) / 2);
    ctx.lineTo(here, y(part.reduce((a, b) => Math.max(a, b))));
    if (bin > 1) ctx.lineTo(here, y(part.reduce((a, b) => Math.min(a, b))));
  }
  ctx.stroke();
  ctx.textAlign = 'left';
  for (const [limit, color] of limits) {
    if (limit > high) continue;
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.2;
    ctx.setLineDash([6, 5]);
    ctx.beginPath(); ctx.moveTo(box.left, y(limit)); ctx.lineTo(box.right, y(limit)); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#cbd5e1';
    ctx.fillText(t('limit', { n: limit }), box.left + 6, y(limit) - 5);
  }
  if (label && series.motors) {
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'right';
    ctx.fillText(label, x(series.motors[1]) - 6, box.top + 14);
  }
  if (at !== null) {
    const i = nearest();
    const here = x(series.start[i] + WINDOW_S / 2);
    ctx.strokeStyle = '#94a3b8';
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(here, box.top); ctx.lineTo(here, box.bottom); ctx.stroke();
    ctx.fillStyle = '#38bdf8';
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(here, y(value[i]), 5, 0, 7); ctx.fill(); ctx.stroke();
  }
}

/** Window at the moment pointed at. */
function nearest() {
  const { start } = shown.result.series;
  let [low, high] = [0, start.length - 1];
  while (low < high) {
    const middle = Math.ceil((low + high) / 2);
    if (start[middle] <= at) low = middle; else high = middle - 1;
  }
  return low;
}

function draw() {
  const series = shown && shown.result.series;
  for (const id of ['#shake', '#readout']) $(id).hidden = !series;
  $('#turn-box').hidden = !series || !series.turn;
  if (!series) return;
  const tied = $('#tied').checked;
  const label = t(tied ? 'motorsOn' : 'motorsGuess');
  chart($('#shake'), series.shake, { least: 35, limits: [[CARE_MS2, '#f59e0b'], [BAD_MS2, '#f43f5e']], label });
  $('#turn-title').textContent = t(tied ? 'turnTied' : 'turnFlight');
  $('#shake').setAttribute('aria-label', t('shakeTitle'));
  $('#turn').setAttribute('aria-label', $('#turn-title').textContent);
  if (series.turn) chart($('#turn'), series.turn, { least: 8, label });
  const i = at === null ? null : nearest();
  $('#readout').textContent = i === null ? t('readoutHint') : t('readout', {
    at: series.start[i].toFixed(1), shake: series.shake[i].toFixed(1), turn: series.turn ? t('readoutTurn', { turn: series.turn[i].toFixed(2) }) : '',
  });
}

// ---------------------------------------------------------------- events
setupLanguage(I18N, hash.lang);
for (const b of $$('[data-lang]')) {
  b.onclick = () => {
    setLanguage(b.dataset.lang);
    writeHash({ sample: shown && shown.sampleName, lang: currentLang() });
    if (shown) show();
    else if (message) status(message.key, message.vars, message.error);
  };
}
for (const b of $$('[data-sample]')) b.onclick = () => openSample(b.dataset.sample);
$('#file').onchange = () => {
  const [file] = $('#file').files;
  $('#file').value = '';
  if (file) open(file, { name: file.name });
};
document.addEventListener('dragover', (event) => { event.preventDefault(); document.body.classList.add('dragging'); });
document.addEventListener('dragleave', (event) => { if (!event.relatedTarget) document.body.classList.remove('dragging'); });
document.addEventListener('drop', (event) => {
  event.preventDefault();
  document.body.classList.remove('dragging');
  const [file] = event.dataTransfer.files;
  if (file) open(file, { name: file.name });
});
$('#tied').onchange = () => shown && judge();
$('#motors').onsubmit = (event) => { event.preventDefault(); if (shown) judge(); if (shown && !motors() && ($('#from').value || $('#to').value)) status('e_motors', {}, true); };
for (const canvas of [$('#shake'), $('#turn')]) {
  for (const type of ['pointermove', 'pointerdown']) {
    canvas.addEventListener(type, (event) => {
      if (!shown || !shown.result.series) return;
      const { seconds } = shown.result;
      at = Math.min(seconds, Math.max(0, ((event.offsetX - 44) / (canvas.clientWidth - 56)) * seconds));
      draw();
    });
  }
}
window.addEventListener('resize', draw);
openSample(SAMPLES.includes(hash.sample) ? hash.sample : 'moments');
