// Attitude viewer page (attitude.html): the files of `gnss fuse` as a car
// driving along. Files are read in this browser and never sent.

import { buildDrive, isAttitudeCsv, parseAttitudeCsv } from './attitude_data.js';
import { drawAngle, makeScene } from './attitudeview.js';
import { parseSolution } from './formats.js';
import { formatGpst } from './geo.js';
import { $, $$, currentLang, downloadCanvas, readHash, sample, setLanguage, setupLanguage, t, writeHash } from './showcase.js';

const SAMPLE = ['tokyo_run1.att.csv', 'tokyo_run1.pos'];
const ANGLES = ['roll', 'pitch', 'yaw'];

const I18N = {
  ja: {
    pageTitle: '車の姿勢を3Dで見る | libgnss++',
    navSky: '衛星見え方マップ', navProp: '電波伝搬シミュレーター', navSpoof: 'GPSスプーフィング実験', navLog: 'ログの妨害チェック',
    navSim: '信号シミュレータ', navGui: 'フル機能GUI', navDocs: '使い方',
    title: '車の姿勢を3Dで見る',
    lead: 'GNSS と慣性センサーから求めた車の傾きと向きを、走りながら確かめられます。',
    play: '▶ 再生', pause: '❚❚ 停止', speed: '速さ', view: '視点', behind: '後ろ', side: '横', front: '前', above: '上',
    tilt: '路面に対する傾きを5倍に強調', hint: 'ドラッグで回す・ホイールか2本指で拡大',
    roll: '左右の傾き', pitch: '前後の傾き', yaw: '向き',
    rollNote: '＋は右下がり', pitchNote: '＋は前上がり', yawNote: '北が0°、東が90°',
    sigma: '推定誤差 ±{s}°', noSigma: '推定誤差の記録なし',
    charts: '時間ごとの変化', chartHint: '帯は計算が見積もった誤差（1σ）で、小さいと線に隠れます。グラフに触れるとその時刻へ移ります。',
    openTitle: '自分の結果を開く', dropTitle: '2つのファイルをここに置く／タップして選ぶ',
    dropKinds: '姿勢の .csv と位置の .pos（位置はなくても可）', dropPrivate: 'ファイルはこのブラウザの中だけで読みます。外には送りません。',
    makeTitle: 'ファイルの作り方', trySample: '見本を開く', savePng: '画像を保存',
    showing: '{name}・{time}', sampleName: '見本：東京の走行', onSpot: '位置のファイルがないので、車はその場で動きます。',
    speedNow: '時速 {v} km', noAttitude: '姿勢の CSV が必要です。gnss fuse に --attitude-csv を付けて作ってください。',
    noOverlap: '姿勢と位置の時刻が重なっていません。同じ走行のファイルを選んでください。', failed: '読めませんでした: {msg}',
    noWebgl: 'このブラウザでは3D表示（WebGL）を使えません。数字とグラフだけを表示します。', gap: '記録の抜け',
    caveat: '推定誤差は計算による見積もりで、ずっと同じだけずれる分は含みません。見本を基準の測定と比べた差は、左右 0.3°・前後 0.4°・向き 1.5° でほぼ一定でした。数字はセンサーの傾きで、3Dの車は取り付けの傾きとみられる一定の分を引いて描いています。道は車が通った跡をなめらかにして描いたもので、道幅、車線、車の形は実物と違います。',
    credits: '見本: PPC-Dataset 東京 run1（MIT ライセンス、© 2025 Taro Suzuki）の一部を gnss fuse で解いた結果。3D表示: three.js（MIT ライセンス）。',
  },
  en: {
    pageTitle: 'See how the car tilts and turns in 3D | libgnss++',
    navSky: 'GNSS visibility map', navProp: 'Radio propagation', navSpoof: 'GPS spoofing demo', navLog: 'Check your log',
    navSim: 'Signal simulator', navGui: 'Full GUI', navDocs: 'How to use it',
    title: 'See how the car tilts and turns in 3D',
    lead: 'Replay a drive with the tilt and heading worked out from GNSS and an inertial sensor.',
    play: '▶ Play', pause: '❚❚ Pause', speed: 'Speed', view: 'View', behind: 'Behind', side: 'Side', front: 'Front', above: 'Above',
    tilt: 'Show tilt against the road 5 times larger', hint: 'drag to turn · wheel or two fingers to zoom',
    roll: 'Roll', pitch: 'Pitch', yaw: 'Heading',
    rollNote: '+ is right side down', pitchNote: '+ is nose up', yawNote: 'north 0°, east 90°',
    sigma: 'estimated error ±{s}°', noSigma: 'no estimated error in the file',
    charts: 'Over time', chartHint: 'The band is the error estimated by the solver (1σ); a small one hides behind the line. Touch a chart to go to that moment.',
    openTitle: 'Open your own result', dropTitle: 'Drop both files here, or tap to choose',
    dropKinds: 'the attitude .csv and the position .pos (works without the positions)', dropPrivate: 'The files are read in this browser only. Nothing is sent.',
    makeTitle: 'Making the files', trySample: 'Open the sample', savePng: 'Save image',
    showing: '{name} · {time}', sampleName: 'Sample: a drive in Tokyo', onSpot: 'No position file, so the car moves on the spot.',
    speedNow: '{v} km/h', noAttitude: 'An attitude CSV is needed. Run gnss fuse with --attitude-csv to make one.',
    noOverlap: 'The attitude and the positions do not overlap in time. Choose files of the same drive.', failed: 'Could not read the files: {msg}',
    noWebgl: 'This browser cannot draw in 3D (WebGL). Only the numbers and charts are shown.', gap: 'gap in the record',
    caveat: 'The estimated error comes from the solver and leaves out constant offsets. Against the reference of the dataset the sample is off by 0.3° in roll, 0.4° in pitch and 1.5° in heading, nearly constant. The numbers are the tilt of the sensor; the 3D car is drawn without the constant part that looks like its mounting. The road is the smoothed path of the car; its width, its lanes and the shape of the car are not the real ones.',
    credits: 'Sample: part of PPC-Dataset Tokyo run1 (MIT licence, © 2025 Taro Suzuki), solved with gnss fuse. 3D drawing: three.js (MIT licence).',
  },
};

const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const signed = (v) => `${v < -0.05 ? '−' : v > 0.05 ? '+' : ''}${Math.abs(v).toFixed(1)}°`;

let scene = null;
let drive = null;
let label = '';
let time = 0; // seconds after drive.start
let playing = false;
let stamp = 0;
let queued = false;
let boxes = {};
let problem = null; // [key, vars] of the message now shown

// ---------------------------------------------------------------- drawing
function redraw() {
  if (queued) return;
  queued = true;
  requestAnimationFrame(frame);
}

function frame(now) {
  queued = false;
  if (!drive) return;
  const length = drive.end - drive.start;
  if (playing) {
    // a tab in the background gets no frames: do not jump ahead afterwards
    time += Math.min(0.25, (now - stamp) / 1000) * Number($('#rate').value);
    if (time >= length) { time = length; setPlaying(false); }
  }
  stamp = now;
  const s = drive.at(drive.start + time);
  if (scene) scene.draw(s, drive.calmYaw(drive.start + time));
  $('#seek').value = String(time);
  $('#clock').textContent = `${clock(time)} / ${clock(length)}`;
  $('#speed-now').textContent = s.gap ? t('gap') : s.speed === null ? '' : t('speedNow', { v: s.speed.toFixed(0) });
  const heading = ((s.yaw % 360) + 360) % 360;
  for (const key of ANGLES) {
    $(`#${key}`).textContent = s.gap ? '–' : key === 'yaw' ? `${(heading >= 359.95 ? 0 : heading).toFixed(1)}°` : signed(s[key]);
    const sigma = s[`${key}Sigma`];
    $(`#${key}-sigma`).textContent = Number.isFinite(sigma) ? t('sigma', { s: sigma.toFixed(sigma < 1 ? 2 : 1) }) : t('noSigma');
    boxes[key] = drawAngle($(`#${key}-chart`), {
      t: drive.attitude.t, value: drive.attitude[key], sigma: drive.attitude[`${key}Sigma`], start: drive.start, end: drive.end,
      now: { time: s.time, value: s[key], gap: s.gap }, clock,
    });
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

// ---------------------------------------------------------------- files
function say(key, vars = {}) {
  problem = key ? [key, vars] : null;
  const status = $('#status');
  status.classList.toggle('error', Boolean(key));
  if (key) status.textContent = t(key, vars);
  else if (drive) {
    const when = formatGpst(drive.start, 0);
    status.textContent = t('showing', { name: label || t('sampleName'), time: `${when} GPST` }) + (drive.solution ? '' : `  ${t('onSpot')}`);
  }
}

/** Show the attitude (and positions) among `files` ([{ name, text }]); keeps the old drive if they cannot be read. */
function open(files, name) {
  const attitudes = files.filter((f) => isAttitudeCsv(f.text));
  if (!attitudes.length) { say('noAttitude'); return false; }
  let next;
  try {
    const other = files.find((f) => !isAttitudeCsv(f.text));
    const solution = other ? parseSolution(other.name, other.text) : null;
    next = buildDrive(parseAttitudeCsv(attitudes[0].name, attitudes[0].text), solution);
  } catch (error) {
    if (/overlap/.test(error.message)) say('noOverlap'); else say('failed', { msg: error.message });
    return false;
  }
  drive = next;
  label = name;
  time = 0;
  if (scene) scene.setDrive(drive);
  $('#seek').max = String(drive.end - drive.start);
  say(null);
  redraw();
  return true;
}

async function openSample() {
  try {
    const files = await Promise.all(SAMPLE.map(async (name) => ({ name, text: await (await sample(name)).text() })));
    return open(files, '');
  } catch (error) {
    say('failed', { msg: error.message });
    return false;
  }
}

async function openFiles(list) {
  if (!list.length) return;
  setPlaying(false);
  const files = await Promise.all([...list].map(async (f) => ({ name: f.name, text: await f.text() })));
  if (open(files, files.find((f) => isAttitudeCsv(f.text))?.name)) setPlaying(true);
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
  for (const key of ANGLES) {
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
  $('#play').addEventListener('click', () => setPlaying(!playing));
  $('#seek').addEventListener('input', (e) => seek(Number(e.target.value)));
  $('#tilt').addEventListener('change', (e) => { if (scene) scene.setExaggeration(e.target.checked ? 5 : 1); redraw(); });
  for (const b of $$('[data-view]')) b.addEventListener('click', () => setView(b.dataset.view));
  for (const b of $$('[data-lang]')) {
    b.addEventListener('click', () => { setLanguage(b.dataset.lang); setPlaying(playing); say(...(problem || [null])); saveHash(); });
  }
  $('#try').addEventListener('click', async () => { if (await openSample()) setPlaying(true); });
  $('#files').addEventListener('change', (e) => { openFiles(e.target.files); e.target.value = ''; });
  $('#save-png').addEventListener('click', () => downloadCanvas($('#scene'), 'attitude.png'));
  window.addEventListener('dragover', (e) => { e.preventDefault(); document.body.classList.add('dragging'); });
  window.addEventListener('dragleave', (e) => { if (!e.relatedTarget) document.body.classList.remove('dragging'); });
  window.addEventListener('drop', (e) => { e.preventDefault(); document.body.classList.remove('dragging'); openFiles(e.dataTransfer.files); });
  window.addEventListener('resize', redraw);
  setView('behind');
  if (await openSample()) {
    if (hash.t) seek(Number(hash.t) || 0);
    else if (!window.matchMedia('(prefers-reduced-motion: reduce)').matches) setPlaying(true);
  }
}

main();
