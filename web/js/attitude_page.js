// Attitude viewer page (attitude.html): the files of `gnss fuse` as a car
// driving along. Files are read in this browser and never sent.

import { buildDrive, difference, isAttitudeCsv, pairFiles, parseAttitudeCsv } from './attitude_data.js';
import { COLORS, drawChart, makeScene } from './attitudeview.js';
import { parseSolution } from './formats.js';
import { formatGpst } from './geo.js';
import { askApp } from './handoff.js';
import { findEncoder, FPS, makeFilm, SHAPES, writeOnFilm, writtenOver } from './movie.js';
import { $, $$, currentLang, download, downloadCanvas, readHash, sample, setLanguage, setupLanguage, t, writeHash } from './showcase.js';

const SAMPLES = {
  drive: [['tokyo_run1', 'sampleName']],
  outage: [['outage_reference', 'sampleWhole'], ['outage_plain', 'samplePlain'], ['outage_preset', 'samplePreset']],
};
const ANGLES = ['roll', 'pitch', 'yaw'];
const CHARTS = [...ANGLES, 'distance'];
const MOST_OTHERS = COLORS.length - 1;

const I18N = {
  ja: {
    pageTitle: '車の姿勢を3Dで見る | libgnss++',
    navSky: '衛星見え方マップ', navProp: '電波伝搬シミュレーター', navSpoof: 'GPSスプーフィング実験', navLog: 'ログの妨害チェック',
    navSim: '信号シミュレータ', navAntennas: 'ドローンの傾き当て', navDrone: 'ドローンの姿勢計算', navGui: 'フル機能GUI', navDocs: '使い方',
    title: '車の姿勢を3Dで見る',
    lead: 'GNSS と慣性センサーから求めた車の傾きと向きを、走りながら確かめられます。',
    play: '▶ 再生', pause: '❚❚ 停止', speed: '速さ', view: '視点', behind: '後ろ', side: '横', front: '前', above: '上',
    tilt: '路面に対する傾きを5倍に強調', hint: 'ドラッグで回す・ホイールか2本指で拡大',
    roll: '左右の傾き', pitch: '前後の傾き', yaw: '向き',
    rollNote: '＋は右下がり', pitchNote: '＋は前上がり', yawNote: '北が0°、東が90°',
    sigma: '推定誤差 ±{s}°', noSigma: '推定誤差の記録なし', yawUnknown: 'まだ分かっていません',
    carPitch: '車体の傾き', carPitchFrom: 'センサーの取り付け角 {m} ±{s}° を引いた値', carPitchUnknown: '走った時間が短く、取り付け角はまだ分かっていません',
    charts: '時間ごとの変化', chartHint: '帯は計算が見積もった誤差（1σ）で、小さいと線に隠れます。グラフに触れるとその時刻へ移ります。',
    openTitle: '自分の結果を開く', dropTitle: '2つのファイルをここに置く／タップして選ぶ',
    dropKinds: '姿勢の .csv と位置の .pos（位置はなくても可）', dropPrivate: 'ファイルはこのブラウザの中だけで読みます。外には送りません。',
    makeTitle: 'ファイルの作り方', makeHere: '観測データと IMU のファイルから、ブラウザだけで計算もできます。Post-process で「Kinematic RTK + IMU」とプリセット vehicle-attitude を選び、終わったら「View in 3D」を押します。', makeOpen: 'アプリで計算する', trySample: '見本：普通の走行', tryOutage: '見本：GNSS が60秒切れたとき',
    addOther: '＋ 別の結果を重ねる（2つまで）', removeOthers: '重ねた結果を外す', fit: '重ねた車も入るように引く', full: '重ねられるのは2つまでです。',
    result: '結果', distance: '位置のずれ', apartTitle: '白い車とのずれ', outside: '範囲外',
    sampleWhole: 'GNSS あり', samplePlain: '途絶、vehicle-attitude', samplePreset: '途絶、vehicle-attitude-outage',
    outageNote: 'この見本では、始まる15秒前から0:45まで、重ねた2台の計算に GNSS の観測を渡していません。', savePng: '画像を保存',
    filmFrom: '今の位置から', filmSeconds: '{n}秒の動画', filmShape: '形', wide: '横長 16:9', tall: '縦長 9:16', filmSave: '動画を保存', filmStop: '中止',
    filmAt: '作成中 {p}%', filmDone: '{name}（{s}秒、{mb} MB）を保存しました。', filmVp9: 'このブラウザでは H.264 を使えないため VP9 で作りました。再生できないアプリやSNSがあります。', filmFailed: '動画を作れませんでした: {msg}',
    filmTilt: '傾きを5倍に強調', filmTime: '{r}倍速', filmSample: '計算結果: PPC-Dataset 東京 run1（© 2025 Taro Suzuki、MIT）を libgnss++ で解いたもの', filmOwn: 'libgnss++',
    filmOutage: '重ねた2台は、0:45 まで GNSS の観測なしで計算',
    showing: '{name}・{time}', sampleName: '見本：東京の走行', onSpot: '位置のファイルがないので、車はその場で動きます。',
    speedNow: '時速 {v} km', noApp: '{file} を計算したタブから受け取れませんでした。アプリのタブを開いたまま、もう一度「View in 3D」を押すか、ファイルをここに置いてください。',
    noAttitude: '姿勢の CSV が必要です。gnss fuse に --attitude-csv を付けて作ってください。',
    noOverlap: '姿勢と位置の時刻が重なっていません。同じ走行のファイルを選んでください。', failed: '読めませんでした: {msg}',
    noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。数字とグラフだけを表示します。', gap: '記録の抜け',
    caveat: '推定誤差は計算による見積もりです。見本では、測っていない取り付け角の分として左右・前後 0.5°、向き 1° を加えています。基準の測定と比べた差は、普通の走行の見本で左右 0.3°・前後 0.4°・向き 1.5° と、ほぼ一定でした。GNSS が切れた vehicle-attitude の車は、前後の傾きが最大 6° ずれ、推定誤差はそれより小さすぎます。大きな数字はセンサーの傾きです。車体の前後の傾きは、進む向きから求めた取り付け角がファイルにあるときに、それを引いて示します。3Dの車も同じ角度を引いて描き、左右と、取り付け角のないファイルの前後は、路面に対して一定に残る分を取り付けの傾きとみなして引いています。道は車が通った跡をなめらかにして描いたもので、道幅、車線、車の形は実物と違います。',
    credits: '見本: PPC-Dataset 東京 run1（MIT ライセンス、© 2025 Taro Suzuki）の一部を gnss fuse で解いた結果。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    pageTitle: 'See how the car tilts and turns in 3D | libgnss++',
    navSky: 'GNSS visibility map', navProp: 'Radio propagation', navSpoof: 'GPS spoofing demo', navLog: 'Check your log',
    navSim: 'Signal simulator', navAntennas: 'Drone attitude from waves', navDrone: 'Drone attitude solver', navGui: 'Full GUI', navDocs: 'How to use it',
    title: 'See how the car tilts and turns in 3D',
    lead: 'Replay a drive with the tilt and heading worked out from GNSS and an inertial sensor.',
    play: '▶ Play', pause: '❚❚ Pause', speed: 'Speed', view: 'View', behind: 'Behind', side: 'Side', front: 'Front', above: 'Above',
    tilt: 'Show tilt against the road 5 times larger', hint: 'drag to turn · wheel or two fingers to zoom',
    roll: 'Roll', pitch: 'Pitch', yaw: 'Heading',
    rollNote: '+ is right side down', pitchNote: '+ is nose up', yawNote: 'north 0°, east 90°',
    sigma: 'estimated error ±{s}°', noSigma: 'no estimated error in the file', yawUnknown: 'not known yet',
    carPitch: 'The car itself:', carPitchFrom: 'without the mounting angle of the sensor, {m} ±{s}°', carPitchUnknown: 'mounting angle not known yet: too little driving',
    charts: 'Over time', chartHint: 'The band is the error estimated by the solver (1σ); a small one hides behind the line. Touch a chart to go to that moment.',
    openTitle: 'Open your own result', dropTitle: 'Drop both files here, or tap to choose',
    dropKinds: 'the attitude .csv and the position .pos (works without the positions)', dropPrivate: 'The files are read in this browser only. Nothing is sent.',
    makeTitle: 'Making the files', makeHere: 'The app computes them from observation and IMU files in the browser: in Post-process choose "Kinematic RTK + IMU" and the preset vehicle-attitude, then press "View in 3D".', makeOpen: 'Compute in the app', trySample: 'Sample: an ordinary drive', tryOutage: 'Sample: 60 s without GNSS',
    addOther: '+ Lay another result over it (up to 2)', removeOthers: 'Remove the other results', fit: 'Step back to show the other cars', full: 'At most two results can be laid over it.',
    result: 'Result', distance: 'Position', apartTitle: 'Difference from the white car', outside: 'no data',
    sampleWhole: 'with GNSS', samplePlain: 'outage, vehicle-attitude', samplePreset: 'outage, vehicle-attitude-outage',
    outageNote: 'Here the two cars laid over got no GNSS observations from 15 s before the start until 0:45.', savePng: 'Save image',
    filmFrom: 'From here,', filmSeconds: '{n} s of video', filmShape: 'Shape', wide: 'wide 16:9', tall: 'tall 9:16', filmSave: 'Save video', filmStop: 'Stop',
    filmAt: 'Making it, {p}%', filmDone: 'Saved {name} ({s} s, {mb} MB).', filmVp9: 'This browser has no H.264 encoder, so the video is VP9: some apps and social networks cannot play it.', filmFailed: 'Could not make the video: {msg}',
    filmTilt: 'tilt drawn 5 times larger', filmTime: '{r}× speed', filmSample: 'Data: PPC-Dataset Tokyo run1 (© 2025 Taro Suzuki, MIT), solved with libgnss++', filmOwn: 'libgnss++',
    filmOutage: 'The two cars laid over had no GNSS observations until 0:45',
    showing: '{name} · {time}', sampleName: 'Sample: a drive in Tokyo', onSpot: 'No position file, so the car moves on the spot.',
    speedNow: '{v} km/h', noApp: '{file} did not arrive from the tab that made it. Keep the tab of the app open and press "View in 3D" again, or drop the files here.',
    noAttitude: 'An attitude CSV is needed. Run gnss fuse with --attitude-csv to make one.',
    noOverlap: 'The attitude and the positions do not overlap in time. Choose files of the same drive.', failed: 'Could not read the files: {msg}',
    noWebgl: 'This browser cannot draw in 3D (WebGL). Only the numbers and charts are shown.', gap: 'gap in the record',
    caveat: 'The estimated error comes from the solver. In the samples it includes 0.5° in roll and pitch and 1° in heading for a mounting angle nobody measured. Against the reference of the dataset the ordinary drive is off by 0.3° in roll, 0.4° in pitch and 1.5° in heading, nearly constant. Without GNSS the pitch of vehicle-attitude is off by up to 6°, more than its estimated error allows for. The large numbers are the tilt of the sensor. The pitch of the car itself is given where the file holds the mounting angle found from the direction of travel. The 3D car is drawn without that angle; for roll, and for the pitch of files without it, what stays constant against the road is taken for the mounting. The road is the smoothed path of the car; its width, its lanes and the shape of the car are not the real ones.',
    credits: 'Sample: part of PPC-Dataset Tokyo run1 (MIT licence, © 2025 Taro Suzuki), solved with gnss fuse. 3D drawing: three.js (MIT licence).',
  },
};

const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const signed = (v) => `${v < -0.05 ? '−' : v > 0.05 ? '+' : ''}${Math.abs(v).toFixed(1)}°`;

let scene = null;
let drive = null;
let label = ''; // file name, or the key of a sample
let others = []; // [{ drive, label, apart }] laid over it
let note = '';
let time = 0; // seconds after drive.start
let playing = false;
let stamp = 0;
let queued = false;
let filming = null; // AbortController while a film is made
let boxes = {};
let problem = null; // [key, vars] of the message now shown

// ---------------------------------------------------------------- drawing
function redraw() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(frame);
}

/** What the results laid over say at the moment `s`, null where they say nothing. */
const statesOver = (s) => others.map((o) => (s.time >= o.drive.start && s.time <= o.drive.end ? o.drive.at(s.time) : null)).map((o) => (o && !o.gap ? o : null));

/** An angle as written on the page and in films. */
function angleText(s, key) {
  if (s.gap || (key === 'yaw' && s.yawSigma > 45)) return '–';
  if (key !== 'yaw') return signed(s[key]);
  const heading = ((s.yaw % 360) + 360) % 360;
  return `${(heading >= 359.95 ? 0 : heading).toFixed(1)}°`;
}

/** The difference of a result laid over: [distance, roll, pitch, yaw] as text. */
function apartText(d) {
  if (!d) return Array(4).fill(t('outside'));
  return [d.distance, d.roll, d.pitch, d.yaw].map((v, k) => (v === null ? '–' : k ? signed(v) : `${v.toFixed(v < 10 ? 1 : 0)} m`));
}

/** The pitch of the car: that of the sensor without its mounting angle, where the file has one. */
function showCarPitch(s) {
  const mount = drive.attitude.mountPitch;
  const line = $('#car-pitch');
  line.hidden = !mount;
  if (!mount) return;
  if (!mount.known) { line.textContent = t('carPitchUnknown'); return; }
  const value = document.createElement('strong');
  value.textContent = s.gap ? '–' : signed(s.pitch - mount.value);
  line.replaceChildren(`${t('carPitch')} `, value, document.createElement('br'), t('carPitchFrom', { m: signed(mount.value), s: mount.sigma.toFixed(1) }));
}

function frame(now) {
  queued = false;
  if (!drive || filming) return;
  const length = drive.end - drive.start;
  if (playing) {
    // a tab in the background gets no frames: do not jump ahead afterwards
    time += Math.min(0.25, (now - stamp) / 1000) * Number($('#rate').value);
    if (time >= length) { time = length; setPlaying(false); }
  }
  stamp = now;
  const s = drive.at(drive.start + time);
  const over = statesOver(s);
  if (scene) scene.draw(s, drive.calmYaw(drive.start + time), over);
  $('#seek').value = String(time);
  $('#clock').textContent = `${clock(time)} / ${clock(length)}`;
  $('#speed-now').textContent = s.gap ? t('gap') : s.speed === null ? '' : t('speedNow', { v: s.speed.toFixed(0) });
  for (const key of ANGLES) {
    $(`#${key}`).textContent = angleText(s, key);
    const sigma = s[`${key}Sigma`];
    $(`#${key}-sigma`).textContent = key === 'yaw' && sigma > 45 ? t('yawUnknown') : Number.isFinite(sigma) ? t('sigma', { s: sigma.toFixed(sigma < 1 ? 2 : 1) }) : t('noSigma');
    if (key === 'pitch') showCarPitch(s);
    const series = [drive, ...others.map((o) => o.drive)].map((d, i) => {
      const state = i ? over[i - 1] : s;
      return { t: d.attitude.t, value: d.attitude[key], sigma: d.attitude[`${key}Sigma`], color: COLORS[i], now: state && !state.gap ? state[key] : null };
    });
    boxes[key] = drawChart($(`#${key}-chart`), { series, start: drive.start, end: drive.end, time: s.time, clock });
  }
  others.forEach((o, i) => {
    const cells = apartText(difference(drive, o.drive, s.time));
    $$(`#apart tr[data-other="${i}"] td`).forEach((cell, k) => { cell.textContent = cells[k]; });
  });
  if (others.some((o) => o.apart)) {
    const series = others.flatMap((o, i) => {
      if (!o.apart) return [];
      const d = difference(drive, o.drive, s.time);
      return [{ ...o.apart, sigma: null, color: COLORS[i + 1], now: d && d.distance }];
    });
    boxes.distance = drawChart($('#distance-chart'), { series, start: drive.start, end: drive.end, time: s.time, clock, unit: ' m', floor: 0 });
  }
  if (playing) redraw();
}

function setPlaying(on) {
  playing = on && Boolean(drive);
  if (playing && time >= drive.end - drive.start) time = 0;
  stamp = performance.now();
  $('#play').textContent = t(playing ? 'pause' : 'play');
  redraw();
}

function seek(to) {
  time = Math.min(drive.end - drive.start, Math.max(0, to));
  redraw();
}

// ---------------------------------------------------------------- films
/** Save a film from the moment now shown, at the speed, view and language now chosen. */
async function saveFilm() {
  const config = await findEncoder(SHAPES[$('#film-shape').value]);
  if (!config || !drive || filming) return;
  setPlaying(false);
  const rate = Number($('#rate').value);
  const length = drive.end - drive.start;
  const span = Math.min(length, Number($('#film-length').value) * rate);
  const from = Math.min(time, length - span); // near the end: the last part of the drive
  const frames = Math.max(1, Math.round((span / rate) * FPS));
  const size = [config.width, config.height];
  const told = $('#film-note');
  const facts = [...(rate === 1 ? [] : [t('filmTime', { r: rate })]), ...($('#tilt').checked ? [t('filmTilt')] : [])];
  const credit = t(label.sample ? 'filmSample' : 'filmOwn');
  const busy = (on) => {
    document.body.classList.toggle('filming', on);
    $('#film-stop').hidden = !on;
    for (const el of $$('main button, main input, main select, .lang button')) if (el.id !== 'film-stop') el.disabled = on;
  };
  const drawFrame = (ctx, i) => {
    const s = drive.at(Math.min(drive.end, drive.start + from + (i / FPS) * rate));
    const apart = others.length ? {
      title: t('apartTitle'), heads: ['distance', ...ANGLES].map((key) => t(key)), note: note === 'outageNote' ? t('filmOutage') : '',
      rows: others.map((o, k) => ({ color: COLORS[k + 1], name: nameOf(o.label), cells: apartText(difference(drive, o.drive, s.time)) })),
    } : null;
    scene.draw(s, drive.calmYaw(s.time), statesOver(s), { size, ...writtenOver(size, apart) });
    ctx.drawImage($('#scene'), 0, 0);
    writeOnFilm(ctx, {
      angles: ANGLES.map((key) => ({ name: t(key), value: angleText(s, key) })),
      facts: [clock(s.time - drive.start), ...(s.gap ? [t('gap')] : s.speed === null ? [] : [t('speedNow', { v: s.speed.toFixed(0) })]), ...facts],
      apart,
      credit,
    });
  };
  filming = new AbortController();
  busy(true);
  try {
    const film = await makeFilm({ config, frames, drawFrame, signal: filming.signal, onProgress: (p) => { told.textContent = t('filmAt', { p: Math.floor(p * 100) }); } });
    const name = `attitude_${clock(from).replace(':', 'm')}s.mp4`;
    download(name, film);
    told.textContent = t('filmDone', { name, s: Math.round(frames / FPS), mb: (film.size / 1e6).toFixed(1) }) + (config.codec.startsWith('avc1') ? '' : ` ${t('filmVp9')}`);
  } catch (error) {
    told.textContent = filming.signal.aborted ? '' : t('filmFailed', { msg: error.message });
  } finally {
    filming = null;
    busy(false);
    redraw();
  }
}

function nameFilmLengths() {
  for (const o of $('#film-length').options) o.textContent = t('filmSeconds', { n: o.value });
}

// ---------------------------------------------------------------- files
function say(key, vars = {}) {
  problem = key ? [key, vars] : null;
  const status = $('#status');
  status.classList.toggle('error', Boolean(key));
  if (key) status.textContent = t(key, vars);
  else if (drive) {
    const when = formatGpst(drive.start, 0);
    status.textContent = t('showing', { name: nameOf(label), time: `${when} GPST` }) + (drive.solution ? '' : `  ${t('onSpot')}`) + (note ? `  ${t(note)}` : '');
  }
}

const nameOf = (l) => (l.sample ? t(l.sample) : l.file);

function build({ attitude, positions }, frame = null) {
  const solution = positions && parseSolution(positions.name, positions.text);
  return buildDrive(parseAttitudeCsv(attitude.name, attitude.text), solution, frame);
}

/** A result to lay over `base`; its distance from the base goes with it for the chart. */
function buildOther(base, result, name) {
  const other = build(result, base.frame);
  if (other.end <= base.start || other.start >= base.end) throw new Error('times do not overlap');
  // the headings of both on the same turn
  const from = Math.max(base.start, other.start);
  const turns = 360 * Math.round((base.at(from).yaw - other.at(from).yaw) / 360);
  for (let i = 0; i < other.attitude.n; i += 1) other.attitude.yaw[i] += turns;
  let apart = null;
  if (base.solution && other.solution) {
    const [t0, t1, n] = [from, Math.min(base.end, other.end), 1500];
    const rows = Array.from({ length: n + 1 }, (_, i) => t0 + ((t1 - t0) * i) / n)
      .map((at) => [at, difference(base, other, at)]).filter(([, d]) => d);
    if (rows.length) apart = { t: Float64Array.from(rows, (r) => r[0]), value: Float64Array.from(rows, (r) => r[1].distance) };
  }
  return { drive: other, label: name, apart };
}

function report(error) {
  if (/overlap/.test(error.message)) say('noOverlap'); else say('failed', { msg: error.message });
}

/** The table, legend and chart of the results laid over. */
function showOthers() {
  $('#compare').hidden = !others.length;
  $('#distance-box').hidden = !others.some((o) => o.apart);
  $('#fit-box').hidden = !others.length;
  $('#remove-others').hidden = !others.length;
  $('#names').replaceChildren(...(others.length ? [{ label }, ...others] : []).map((o, i) => {
    const item = document.createElement('span');
    const line = document.createElement('i');
    line.style.background = COLORS[i];
    item.append(line, nameOf(o.label));
    return item;
  }));
  $('#apart tbody').replaceChildren(...others.map((o, i) => {
    const row = document.createElement('tr');
    row.dataset.other = String(i);
    const head = document.createElement('th');
    const dot = document.createElement('i');
    dot.style.background = COLORS[i + 1];
    head.append(dot, nameOf(o.label));
    row.append(head, ...Array.from({ length: 4 }, () => document.createElement('td')));
    return row;
  }));
  redraw();
}

/** Show results ([{ attitude, positions, name }]), the first as the white car; keeps the old ones if they cannot be read. */
function open(results, about = '') {
  if (!results.length) { say('noAttitude'); return false; }
  let next;
  let over;
  try {
    next = build(results[0]);
    over = results.slice(1, 1 + MOST_OTHERS).map((r) => buildOther(next, r, r.name));
  } catch (error) {
    report(error);
    return false;
  }
  drive = next;
  others = over;
  label = results[0].name;
  note = about;
  time = 0;
  if (scene) scene.setDrive(drive);
  $('#seek').max = String(drive.end - drive.start);
  if (results.length > 1 + MOST_OTHERS) say('full'); else say(null);
  showOthers();
  return true;
}

async function openSample(which) {
  try {
    const read = async (name) => ({ name, text: await (await sample(name)).text() });
    return open(await Promise.all(SAMPLES[which].map(async ([file, key]) => {
      const [attitude, positions] = await Promise.all([read(`${file}.att.csv`), read(`${file}.pos`)]);
      return { attitude, positions, name: { sample: key } };
    })), which === 'outage' ? 'outageNote' : '');
  } catch (error) {
    say('failed', { msg: error.message });
    return false;
  }
}

/** Files of the user: a drive often begins parked, with the heading not known yet. */
async function openOwn(list) {
  if (!open(await readResults(list))) return false;
  seek(drive.underway() - drive.start);
  return true;
}

/** The result that the app's tab was asked to show. */
async function openFromApp(name) {
  const files = await askApp(name);
  return Boolean(files) && openOwn(files.map((f) => new File([f.blob], f.name)));
}

async function readResults(list) {
  const files = await Promise.all([...list].map(async (f) => ({ name: f.name, text: await f.text() })));
  return pairFiles(files).map((r) => ({ ...r, name: { file: r.attitude.name } }));
}

async function openFiles(list) {
  if (!list.length || filming) return;
  setPlaying(false);
  if (await openOwn(list)) setPlaying(true);
}

async function addFiles(list) {
  if (!list.length || !drive) return;
  const results = await readResults(list);
  if (!results.length) { say('noAttitude'); return; }
  if (others.length + results.length > MOST_OTHERS) { say('full'); return; }
  try {
    others = [...others, ...results.map((r) => buildOther(drive, r, r.name))];
  } catch (error) {
    report(error);
    return;
  }
  say(null);
  showOthers();
}

// ---------------------------------------------------------------- controls
function setView(name) {
  if (scene) scene.setView(name);
  for (const b of $$('[data-view]')) b.setAttribute('aria-pressed', String(b.dataset.view === name));
  redraw();
}

function saveHash() {
  writeHash({ ...readHash(), lang: currentLang() });
}

function wireScene(canvas) {
  const fingers = new Map();
  const free = () => { for (const b of $$('[data-view]')) b.setAttribute('aria-pressed', 'false'); };
  const spread = () => { const [a, b] = [...fingers.values()]; return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); fingers.set(e.pointerId, [e.clientX, e.clientY]); });
  canvas.addEventListener('pointermove', (e) => {
    const last = fingers.get(e.pointerId);
    if (!last) return;
    const before = fingers.size === 2 ? spread() : 0;
    fingers.set(e.pointerId, [e.clientX, e.clientY]);
    if (fingers.size === 1) scene.turn(e.clientX - last[0], e.clientY - last[1]);
    else if (fingers.size === 2) scene.zoom(before / Math.max(1, spread()));
    free();
    redraw();
  });
  for (const type of ['pointerup', 'pointercancel']) canvas.addEventListener(type, (e) => fingers.delete(e.pointerId));
  canvas.addEventListener('wheel', (e) => { e.preventDefault(); scene.zoom(Math.exp(Math.sign(e.deltaY) * 0.12)); redraw(); }, { passive: false });
}

function wireCharts() {
  for (const key of CHARTS) {
    const chart = $(`#${key}-chart`);
    const go = (e) => {
      const box = boxes[key];
      if (!drive || !box) return;
      seek(((e.clientX - chart.getBoundingClientRect().left - box.left) / (box.right - box.left)) * (drive.end - drive.start));
    };
    chart.addEventListener('pointerdown', (e) => { chart.setPointerCapture(e.pointerId); go(e); });
    chart.addEventListener('pointermove', (e) => { if (e.buttons) go(e); });
  }
}

async function main() {
  const hash = readHash();
  setupLanguage(I18N, hash.lang);
  try {
    scene = makeScene($('#scene'));
    wireScene($('#scene'));
  } catch {
    $('#scene').hidden = true;
    $('#no-webgl').hidden = false;
  }
  wireCharts();
  nameFilmLengths();
  $('#film-save').addEventListener('click', saveFilm);
  $('#film-stop').addEventListener('click', () => filming?.abort());
  if (scene) findEncoder().then((config) => { $('#film').hidden = !config; });
  $('#play').addEventListener('click', () => setPlaying(!playing));
  $('#seek').addEventListener('input', (e) => seek(Number(e.target.value)));
  $('#tilt').addEventListener('change', (e) => { if (scene) scene.setExaggeration(e.target.checked ? 5 : 1); redraw(); });
  for (const b of $$('[data-view]')) b.addEventListener('click', () => setView(b.dataset.view));
  for (const b of $$('[data-lang]')) {
    b.addEventListener('click', () => { setLanguage(b.dataset.lang); nameFilmLengths(); $('#film-note').textContent = ''; setPlaying(playing); say(...(problem || [null])); showOthers(); saveHash(); });
  }
  for (const b of $$('[data-sample]')) b.addEventListener('click', async () => { if (await openSample(b.dataset.sample)) setPlaying(true); });
  $('#others').addEventListener('change', (e) => { addFiles(e.target.files); e.target.value = ''; });
  $('#remove-others').addEventListener('click', () => { others = []; note = ''; say(null); showOthers(); });
  $('#fit').addEventListener('change', (e) => { if (scene) scene.setFit(e.target.checked); redraw(); });
  $('#files').addEventListener('change', (e) => { openFiles(e.target.files); e.target.value = ''; });
  $('#save-png').addEventListener('click', () => downloadCanvas($('#scene'), 'attitude.png'));
  window.addEventListener('dragover', (e) => { e.preventDefault(); document.body.classList.add('dragging'); });
  window.addEventListener('dragleave', (e) => { if (!e.relatedTarget) document.body.classList.remove('dragging'); });
  window.addEventListener('drop', (e) => { e.preventDefault(); document.body.classList.remove('dragging'); openFiles(e.dataTransfer.files); });
  window.addEventListener('resize', redraw);
  setView('behind');
  if (hash.from === 'app' && hash.file) {
    if (await openFromApp(hash.file)) setPlaying(true);
    else if (!problem) say('noApp', { file: hash.file });
    return;
  }
  if (await openSample(hash.sample === 'outage' ? 'outage' : 'drive')) {
    if (hash.t) seek(Number(hash.t) || 0);
    else if (!window.matchMedia('(prefers-reduced-motion: reduce)').matches) setPlaying(true);
  }
}

main();
