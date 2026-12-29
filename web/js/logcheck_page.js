// Jamming / spoofing check of the visitor's own log (logcheck.html,
// docs/spoofing.md). The file is read in this browser and never sent; the
// share card and the link carry no position and no file name.

import { buildConvertCommand, buildPostCommand } from './commands.js';
import { parseSolution, sniffKind } from './formats.js';
import { calendarToGpsSeconds } from './geo.js';
import { clock, drawTimeline, drawTrack, episodeAt, secondAt, SPAN_COLORS } from './logcheckview.js';
import {
  $, $$, currentLang, downloadCanvas, engineAvailable, newTileLayer, postIntent, readHash, run, sample, setLanguage,
  setupLanguage, shareCard, t, text, tileAttribution, tilePainter, writeHash,
} from './showcase.js';
import { enuPlane } from './tiles.js';

const SAMPLES = { spoofed: 'phone_spoofed.txt', bus: 'phone_bus.txt' };

const I18N = {
  ja: {
    pageTitle: 'その GPS ログ、妨害されていない？ | libgnss++',
    navSky: '衛星見え方マップ',
    navProp: '電波伝搬シミュレーター',
    navSpoof: 'GPSスプーフィング実験',
    navSim: '信号シミュレータ', navAttitude: '車の姿勢3Dビューア', navAntennas: 'ドローンの傾き当て', navDrone: 'ドローンの姿勢計算', navGui: 'フル機能GUI',
    navDocs: '仕組み',
    title: 'その GPS ログ、妨害されていない？',
    lead: 'ログを置くと、電波妨害（ジャミング）や偽信号（スプーフィング）の疑いがある時間と場所を探します。',
    dropTitle: 'ログをここに置く／タップして選ぶ',
    dropKinds: 'Android の GnssLogger（.txt）・RINEX 3/4・u-blox（.ubx）・RTCM3',
    dropPrivate: 'ファイルはこのブラウザの中だけで読みます。外には送りません。',
    noLog: 'ログがなければ',
    trySpoofed: '乗っ取られたスマホの実データ',
    tryBus: '普通のバス移動の実データ',
    reading: '読んでいます… {p}%',
    converting: 'RINEX に変換しています…',
    positioning: '判定は終わりました。地図用に位置を計算しています…',
    positionFailed: '位置は計算できませんでした: {msg}',
    ready: '{kind} · {time} を調べました',
    kindPhone: 'スマホのログ',
    kindReceiver: '受信機のログ',
    noEngine: 'この形式の変換には WebAssembly 版のツールが必要ですが、読み込めませんでした。',
    unreadable: '読めない形式です。GnssLogger の .txt、RINEX 3/4 の観測ファイル、.ubx、RTCM3 を置いてください。',
    empty: '衛星の測定が見つかりません。GnssLogger では「Measurements」を記録したログが必要です。',
    navOnly: '軌道（航法）ファイルだけでは調べられません。観測ファイルも一緒に置いてください。',
    oldRinex: 'RINEX 2 には対応していません。RINEX 3 以降に変換してください。',
    failed: '調べられませんでした: {msg}',
    v_false_signals: '偽の信号を受信した疑い',
    v_interference: '電波妨害の疑い',
    v_weak_signals: '電波が一斉に弱くなった区間あり',
    v_none: '妨害の兆候は見つかりませんでした',
    v_unknown: 'このログでは判定できません',
    s_false_signals: '{n} か所・合計 {time}。最初は {at} から。',
    s_interference: '{n} か所・合計 {time}。最初は {at} から。',
    s_weak_signals: '{n} か所・合計 {time}。トンネルや屋内でも同じことが起きるので、妨害とは限りません。',
    s_none: '弱い妨害や、最初から続いている偽信号は見逃すことがあります。',
    s_unknown: '衛星の距離とドップラー、または信号の強さが足りません。',
    s_partial: '距離とドップラーがそろわないため、信号の強さだけで調べました。',
    false_signals: '偽信号の疑い',
    interference: '妨害の疑い',
    weak_signals: '電波が弱い',
    chartTitle: '信号の強さの移り変わり',
    yLabel: '信号の強さ（全衛星の中央値, dB-Hz）',
    readout: '{at} · 信号の強さ {cn0} dB-Hz{what}',
    readoutHint: 'グラフや表に触れると、その時刻の場所を地図に表示します。',
    bgLabel: '地図',
    bgNone: 'なし',
    bgStd: '地理院地図',
    bgPhoto: '地理院 航空写真',
    keyFine: '異常なし',
    start: '開始',
    mapTooWide: '範囲が広すぎて地図を出せません。',
    noMap: '地図も見るには、観測ファイルと一緒に軌道（航法）ファイルも置いてください。',
    spansTitle: '見つかったもの',
    nothing: '疑わしい区間はありません。',
    r_takeover: '{n} 機の衛星の距離が急に飛び、その後の信号が {db} dB 強い',
    r_clock: '受信機の時計が {ms} ミリ秒飛んだ',
    r_copies: '{n} 機の衛星の距離が 3 km 以上飛んだ',
    r_ranges: '衛星の距離がドップラーと合わない（{s} 秒）',
    r_noise: '全衛星の信号が一斉に最大 {db} dB 弱くなった',
    savePng: '画像を保存',
    post: 'X に投稿',
    shareNote: '画像とリンクには、位置もファイル名も入りません。',
    cmdTitle: 'コマンドラインで同じ判定',
    howTitle: 'スマホでログを取るには',
    how1: 'Android に Google の「GnssLogger」アプリを入れる。',
    how2: '「Measurements」を有効にして、屋外で数分以上記録する。',
    how3: 'できた .txt ファイルを、このページに置く。',
    howIphone: 'iPhone は衛星の生の測定値をアプリに渡さないので、記録できません。',
    meanTitle: '何を見ているか',
    meanFalse: '衛星の距離や時計が、あり得ない飛び方をした。スマホでは、直後に信号が一斉に強くなることも条件。',
    meanInterference: '多くの衛星で、距離の変化がドップラーと食い違った（受信機のログだけ）。',
    meanWeak: '全衛星が同じだけ弱くなった。妨害のほか、トンネルや屋内でも起きる。',
    caveat: '結果は「疑い」であり、証明ではありません。スマホの基準は公開データ（Android 8 機種の実験室での偽信号と、普段の移動 6 本）で決めたもので、別の攻撃データでの確認はまだです。偽信号に乗っ取られなかった機種では「電波が弱い」とだけ出ます。',
    credits: 'サンプル: Argo & Closas（doi:10.5281/zenodo.22289148）、Medina & Lohan（doi:10.5281/zenodo.14712684）。どちらも CC BY 4.0、短く切り出しています。',
    cardSub: '{time} のログを調べた結果',
    cardCredits: 'libgnss++ — ログはブラウザの中だけで処理',
    postText: 'GPS ログの妨害チェック：{verdict}',
  },
  en: {
    pageTitle: 'Was your GPS jammed or spoofed? | libgnss++',
    navSky: 'GNSS visibility map',
    navProp: 'Radio propagation',
    navSpoof: 'GPS spoofing demo',
    navSim: 'Signal simulator', navAttitude: 'Car attitude in 3D', navAntennas: 'Drone attitude from waves', navDrone: 'Drone attitude solver', navGui: 'Full GUI',
    navDocs: 'How it works',
    title: 'Was your GPS jammed or spoofed?',
    lead: 'Drop a log to find when and where the signals look jammed (drowned in noise) or spoofed (replaced by false ones).',
    dropTitle: 'Drop a log here, or tap to choose',
    dropKinds: 'Android GnssLogger (.txt), RINEX 3/4, u-blox (.ubx), RTCM3',
    dropPrivate: 'The file is read in this browser only. Nothing is sent.',
    noLog: 'No log at hand?',
    trySpoofed: 'Real log: a phone being spoofed',
    tryBus: 'Real log: an ordinary bus ride',
    reading: 'Reading… {p}%',
    converting: 'Converting to RINEX…',
    positioning: 'The check is done. Working out positions for the map…',
    positionFailed: 'Could not work out positions: {msg}',
    ready: '{kind} · {time} checked',
    kindPhone: 'Phone log',
    kindReceiver: 'Receiver log',
    noEngine: 'This format needs the WebAssembly tools, which could not be loaded.',
    unreadable: 'Unknown format. Drop a GnssLogger .txt, a RINEX 3/4 observation file, a .ubx or RTCM3 file.',
    empty: 'No satellite measurements found. In GnssLogger, "Measurements" must be on while recording.',
    navOnly: 'An orbit (navigation) file alone cannot be checked. Add the observation file too.',
    oldRinex: 'RINEX 2 is not supported. Convert the file to RINEX 3 or later.',
    failed: 'Could not check the log: {msg}',
    v_false_signals: 'Suspected false signals',
    v_interference: 'Suspected interference',
    v_weak_signals: 'All signals weakened together at times',
    v_none: 'No sign of jamming or spoofing found',
    v_unknown: 'This log cannot be judged',
    s_false_signals: '{n} span(s), {time} in total. The first starts at {at}.',
    s_interference: '{n} span(s), {time} in total. The first starts at {at}.',
    s_weak_signals: '{n} span(s), {time} in total. Tunnels and buildings do this too, so it need not be jamming.',
    s_none: 'Weak interference, or false signals present from the start, can be missed.',
    s_unknown: 'It has too few ranges with Doppler, and no signal strengths.',
    s_partial: 'Ranges and Doppler are missing, so only the signal strengths were checked.',
    false_signals: 'False signals',
    interference: 'Interference',
    weak_signals: 'Weak signals',
    chartTitle: 'Signal strength over time',
    yLabel: 'Signal strength (median of all satellites, dB-Hz)',
    readout: '{at} · signal strength {cn0} dB-Hz{what}',
    readoutHint: 'Touch the chart or a row of the table to see where that was on the map.',
    bgLabel: 'Map',
    bgNone: 'None',
    bgStd: 'GSI map (Japan)',
    bgPhoto: 'GSI aerial photo (Japan)',
    keyFine: 'nothing suspicious',
    start: 'start',
    mapTooWide: 'The area is too wide for a map background.',
    noMap: 'To see a map too, drop the orbit (navigation) file together with the observation file.',
    spansTitle: 'What was found',
    nothing: 'No suspicious spans.',
    r_takeover: 'ranges of {n} satellites jumped, and the signals are {db} dB stronger afterwards',
    r_clock: "the receiver's clock jumped by {ms} ms",
    r_copies: 'ranges of {n} satellites jumped by over 3 km',
    r_ranges: 'ranges disagree with Doppler ({s} s)',
    r_noise: 'all signals weakened together, by up to {db} dB',
    savePng: 'Save image',
    post: 'Post on X',
    shareNote: 'The image and the link contain neither positions nor the file name.',
    cmdTitle: 'Same check on the command line',
    howTitle: 'Recording a log with your phone',
    how1: "Install Google's GnssLogger app on an Android phone.",
    how2: 'Turn on "Measurements" and record outdoors for a few minutes or more.',
    how3: 'Drop the .txt file it makes on this page.',
    howIphone: 'iPhones do not give apps the raw satellite measurements, so they cannot record one.',
    meanTitle: 'What the check looks for',
    meanFalse: 'Ranges or the clock jumped in a way real satellites cannot cause. On phones, the signals must also become stronger right after.',
    meanInterference: 'The ranges of many satellites changed differently from their Doppler (receiver logs only).',
    meanWeak: 'Every satellite weakened by the same amount. Jamming does this, but so do tunnels and buildings.',
    caveat: 'The result is a suspicion, not proof. The phone thresholds were set on public data (false signals fed to 8 Android models in a laboratory, and 6 everyday trips) and have not yet been tested on other attacks. A phone that resists the false signals only shows "Weak signals".',
    credits: 'Samples: Argo & Closas (doi:10.5281/zenodo.22289148) and Medina & Lohan (doi:10.5281/zenodo.14712684), both CC BY 4.0, shortened.',
    cardSub: 'Result for a log of {time}',
    cardCredits: 'libgnss++ — the log never leaves the browser',
    postText: 'Checked my GPS log for jamming and spoofing: {verdict}',
  },
};

const hash = readHash();
let bg = ['gsi-std', 'gsi-photo', 'osm'].includes(hash.bg) ? hash.bg : 'none';
let shown = null; // { report, points, origin, sampleName, canMap }
let at = null;
let job = 0; // a newer file makes an older check stop reporting
const tiles = newTileLayer(() => drawMap());

let message = null;
function status(key, vars = {}, error = false) {
  message = { key, vars, error };
  $('#status').textContent = key ? t(key, vars) : '';
  $('#status').classList.toggle('error', error);
}

function saveState() {
  writeHash({ sample: shown && shown.sampleName, bg: bg === 'none' ? '' : bg, lang: currentLang() });
}

// ---------------------------------------------------------------- reading
class Problem extends Error {
  constructor(key, vars) { super(key); this.key = key; this.vars = vars; }
}

async function kindOf(file) {
  const head = new Uint8Array(await file.slice(0, 32768).arrayBuffer());
  if (new TextDecoder('latin1').decode(head).replaceAll(' ', '').includes('Raw,utcTimeMillis')) return 'android';
  const kind = sniffKind(file.name || '', head);
  if (kind === 'obs' && parseFloat(new TextDecoder('latin1').decode(head)) < 3) throw new Problem('oldRinex');
  return kind;
}

/** GPS week of the first ephemeris in a RINEX 3/4 navigation file, or null. */
function ephemerisWeek(rinex) {
  const m = /^[GEJC]\d\d (\d{4}) +(\d+) +(\d+) /m.exec(rinex.slice(rinex.indexOf('END OF HEADER')));
  return m ? Math.floor(calendarToGpsSeconds(Number(m[1]), Number(m[2]), Number(m[3]), 0, 0, 0) / 604800) : null;
}

async function unzipped(file) {
  if (!/\.gz$/i.test(file.name || '') || typeof DecompressionStream === 'undefined') return file;
  const blob = await new Response(file.stream().pipeThrough(new DecompressionStream('gzip'))).blob();
  return new File([blob], file.name.replace(/\.gz$/i, ''));
}

function checkInWorker(blob, onProgress) {
  return new Promise((resolve, reject) => {
    const worker = new Worker(new URL('./interference_worker.js', import.meta.url), { type: 'module' });
    const finish = (settle, value) => { worker.terminate(); settle(value); };
    worker.onmessage = ({ data }) => {
      if (data.progress !== undefined) onProgress(data.progress);
      else if (data.error) finish(reject, data.error === 'empty' ? new Problem('empty') : new Error(data.error));
      else finish(resolve, data);
    };
    worker.onerror = (e) => finish(reject, new Error(e.message || 'worker'));
    worker.postMessage(blob);
  });
}

/** Look at the files, show the verdict, then work out the track where possible. */
async function check(files, sampleName = null) {
  const mine = (job += 1);
  const current = () => mine === job;
  $('#result').hidden = true;
  $('#details').hidden = true;
  shown = null;
  at = null;
  saveState();
  status('reading', { p: 0 });
  try {
    let log = null;
    let nav = null;
    let raw = null;
    for (const original of files) {
      const file = await unzipped(original);
      const kind = await kindOf(file);
      if (kind === 'android' || kind === 'obs') log = { kind, blob: file };
      else if (kind === 'nav') nav = file;
      else if (kind === 'ubx' || kind === 'rtcm') raw = { kind, blob: file };
    }
    if (!current()) return;
    if (!log && raw) {
      if (!(await engineAvailable())) throw new Problem('noEngine');
      status('converting');
      const convert = (gpsWeek) => run(
        buildConvertCommand({ input: 'log.bin', format: raw.kind, gpsWeek, obsOut: 'log.obs', navOut: 'log.nav', quiet: true }),
        new Map([['log.bin', raw.blob]]),
      );
      let { outputs } = await convert();
      // RTCM3 observations carry no week, so an old log is taken for this week's: use the week of its orbits.
      const week = raw.kind === 'rtcm' && ephemerisWeek(nav ? await nav.text() : text(outputs.get('log.nav') || new Uint8Array()));
      if (week) ({ outputs } = await convert(week));
      if (!outputs.has('log.obs')) throw new Problem('empty');
      log = { kind: 'obs', blob: new Blob([outputs.get('log.obs')]) };
      if (!nav && outputs.has('log.nav')) nav = new Blob([outputs.get('log.nav')]);
    }
    if (!log) throw new Problem(nav ? 'navOnly' : 'unreadable');
    const result = await checkInWorker(log.blob, (p) => { if (current()) status('reading', { p: Math.round(p * 100) }); });
    if (!current()) return;
    shown = { report: result.report, points: [], origin: null, sampleName, canMap: log.kind === 'android' || Boolean(nav) };
    setTrack(result.track);
    saveState();
    $('#result').hidden = false;
    $('#details').hidden = false;
    show();
    if (log.kind === 'obs' && nav && await engineAvailable()) {
      if (!current()) return;
      status('positioning');
      try {
        const cmd = buildPostCommand({ mode: 'single', rover: 'log.obs', nav: 'log.nav', out: 'log.pos' });
        const { outputs } = await run(cmd, new Map([['log.obs', log.blob], ['log.nav', nav]]));
        const sol = parseSolution('log.pos', text(outputs.get('log.pos')));
        if (!current()) return;
        setTrack(Array.from({ length: sol.n }, (_, i) => ({ tow: sol.t[i] % 604800, lat: sol.lat[i], lon: sol.lon[i] })));
      } catch (error) {
        if (current()) { show(); status('positionFailed', { msg: error.message }, true); }
        return;
      }
      show();
    }
  } catch (error) {
    if (!current()) return;
    if (error instanceof Problem) status(error.key, error.vars, true);
    else status('failed', { msg: error.message }, true);
  }
}

function setTrack(track) {
  const good = track.filter((p) => Number.isFinite(p.lat) && Number.isFinite(p.lon));
  if (!good.length) return;
  shown.origin = [good[0].lat, good[0].lon, 0];
  const plane = enuPlane(shown.origin);
  shown.points = good.map((p) => {
    const [e, n] = plane.toEnu(p.lat, p.lon);
    return { s: p.tow - shown.report.start_tow, e, n };
  });
}

// ---------------------------------------------------------------- showing
/** The worst suspicion found; 'none' or 'unknown' without one. */
function verdictOf(report) {
  for (const kind of ['false_signals', 'interference', 'weak_signals']) if (report.episodes.some((e) => e.suspicion === kind)) return kind;
  return report.tested.ranges || report.tested.cn0 ? 'none' : 'unknown';
}

function reasons(signs) {
  return [
    signs.takeover_satellites.length && t('r_takeover', { n: signs.takeover_satellites.length, db: Math.round(signs.takeover_rise_db) }),
    signs.clock_step_ms && t('r_clock', { ms: signs.clock_step_ms }),
    signs.copies_satellites.length && t('r_copies', { n: signs.copies_satellites.length }),
    signs.ranges_s && t('r_ranges', { s: signs.ranges_s }),
    signs.noise_s && t('r_noise', { db: Math.round(signs.largest_common_drop_db) }),
  ].filter(Boolean);
}

function show() {
  if (!shown) return;
  const { report } = shown;
  const verdict = verdictOf(report);
  const spans = report.episodes.filter((e) => e.suspicion === verdict);
  const box = $('#verdict');
  box.className = `verdict ${{ false_signals: 'alarm', none: 'ok' }[verdict] || 'warn'}`;
  box.textContent = t(`v_${verdict}`);
  const small = document.createElement('small');
  small.textContent = t(`s_${verdict}`, {
    n: spans.length, time: clock(spans.reduce((sum, e) => sum + e.duration_s, 0)), at: spans.length ? clock(spans[0].start_s) : '',
  }) + (verdict !== 'unknown' && !report.tested.ranges ? ` ${t('s_partial')}` : '');
  box.append(small);

  const table = $('#spans');
  table.replaceChildren();
  for (const e of report.episodes) {
    const row = table.insertRow();
    row.dataset.at = e.start_s;
    row.insertCell().textContent = `${clock(e.start_s)} – ${clock(e.end_s)}`;
    const cell = row.insertCell();
    const name = document.createElement('b');
    name.textContent = t(e.suspicion);
    name.style.color = SPAN_COLORS[e.suspicion];
    const why = document.createElement('div');
    why.textContent = reasons(e.signs).join(currentLang() === 'ja' ? '、' : '; ');
    cell.append(name, why);
    row.onclick = () => point(Math.min(e.start_s + 1, e.end_s));
  }
  if (!report.episodes.length) table.insertRow().insertCell().textContent = t('nothing');

  $('#cmdline').textContent = `python3 scripts/report/interference_check.py --rover-obs ${report.phone ? 'gnss_log.txt' : 'rover.obs'}`;
  $('#post').href = postIntent(t('postText', { verdict: t(`v_${verdict}`) }));
  $('#map-box').hidden = !shown.points.length;
  $('#no-map').hidden = shown.canMap;
  status('ready', { kind: t(report.phone ? 'kindPhone' : 'kindReceiver'), time: clock(report.duration_s) });
  draw();
}

function spanLabels() {
  return Object.fromEntries(Object.keys(SPAN_COLORS).map((k) => [k, t(k)]));
}

function draw() {
  if (!shown) return;
  const { report } = shown;
  drawTimeline($('#timeline'), { report, at, labels: spanLabels(), yLabel: t('yLabel') });
  const near = at === null ? null : report.seconds.reduce((a, b) => (Math.abs(b.s - at) < Math.abs(a.s - at) ? b : a));
  const e = near && episodeAt(report.episodes, near.s);
  $('#readout').textContent = near
    ? t('readout', { at: clock(near.s), cn0: near.cn0 === null ? '–' : near.cn0.toFixed(0), what: e ? ` · ${t(e.suspicion)}` : '' })
    : shown.points.length ? t('readoutHint') : '';
  drawMap();
}

function drawMap() {
  if (!shown || !shown.points.length) return;
  const { tiles: painted } = drawTrack($('#map'), {
    points: shown.points, episodes: shown.report.episodes, at, startLabel: t('start'), tiles: tilePainter(tiles, bg, shown.origin),
  });
  $('#tile-credit').textContent = bg === 'none' ? '' : painted && painted.tooWide ? t('mapTooWide') : tileAttribution(bg);
}

function point(second) {
  at = second;
  draw();
}

function card() {
  const verdict = verdictOf(shown.report);
  const main = document.createElement('canvas');
  drawTimeline(main, { report: shown.report, labels: spanLabels(), yLabel: t('yLabel') }, { width: 700, height: 458, scale: 2 });
  const counts = Object.keys(SPAN_COLORS).map((k) => [k, shown.report.episodes.filter((e) => e.suspicion === k).length]);
  return shareCard({
    title: t(`v_${verdict}`),
    subtitle: t('cardSub', { time: clock(shown.report.duration_s) }),
    main,
    lines: [t('spansTitle'), ...counts.map(([k, n]) => `${t(k)}: ${n}`)],
    credits: t('cardCredits'),
    accent: SPAN_COLORS[verdict] || '#22c55e',
  });
}

// ---------------------------------------------------------------- events
async function openSample(name) {
  try {
    const blob = await sample(SAMPLES[name]);
    await check([new File([blob], SAMPLES[name])], name);
  } catch (error) {
    status('failed', { msg: error.message }, true);
  }
}

setupLanguage(I18N, hash.lang);
$('#bg').value = bg;
for (const b of $$('[data-lang]')) {
  b.onclick = () => {
    setLanguage(b.dataset.lang);
    saveState();
    if (shown) show();
    else if (message) status(message.key, message.vars, message.error);
  };
}
for (const b of $$('[data-sample]')) b.onclick = () => openSample(b.dataset.sample);
$('#files').onchange = () => {
  const files = [...$('#files').files];
  $('#files').value = '';
  if (files.length) check(files);
};
document.addEventListener('dragover', (event) => { event.preventDefault(); document.body.classList.add('dragging'); });
document.addEventListener('dragleave', (event) => { if (!event.relatedTarget) document.body.classList.remove('dragging'); });
document.addEventListener('drop', (event) => {
  event.preventDefault();
  document.body.classList.remove('dragging');
  if (event.dataTransfer.files.length) check([...event.dataTransfer.files]);
});
for (const type of ['pointermove', 'pointerdown']) {
  $('#timeline').addEventListener(type, (event) => {
    if (shown) point(secondAt(event.offsetX, $('#timeline').clientWidth, shown.report.duration_s));
  });
}
$('#bg').onchange = () => { bg = $('#bg').value; saveState(); drawMap(); };
$('#save-png').onclick = () => shown && downloadCanvas(card(), 'gps-log-check.png');
window.addEventListener('resize', () => draw());
if (SAMPLES[hash.sample]) openSample(hash.sample);
