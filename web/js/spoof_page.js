// GPS spoofing demo page (spoof.html, docs/spoofing.md).

import {
  buildSpoofCityCommands, buildSpoofCommands, SKY_NAV, SKY_SPOTS, spoofSceneAt, spoofSceneInCity, SPOOF_OFFSETS, SPOOF_SCENE,
  SPOOF_TARGETS,
} from './commands.js';
import { drawScene, localScene, satellitesFor, stateCounts } from './propview.js';
import { parseCityGrid, parseCityPoint, timeIndexForHour } from './skymap.js';
import { parseSolution } from './formats.js';
import { enuFrame } from './geo.js';
import {
  $, $$, copyLink, currentLang, downloadCanvas, engineAvailable, newTileLayer, postIntent, readHash, run, sample, setLanguage,
  setupLanguage, shareCard, t, text, tileAttribution, tilePainter, writeHash,
} from './showcase.js';
import {
  drawCn0Bars, drawCorrelation, drawSpoofMap, featuredChannel, offsetBetween, spoofVerdict,
} from './spoofview.js';

const NAV = 'signal_sim.nav';
const COMPASS = {
  ja: ['北', '北東', '東', '南東', '南', '南西', '西', '北西'],
  en: ['north', 'north-east', 'east', 'south-east', 'south', 'south-west', 'west', 'north-west'],
};

const I18N = {
  ja: {
    pageTitle: 'GPSスプーフィング：攻撃と検知をブラウザで | libgnss++',
    navSky: 'ビル街の衛星見え方マップ',
    navProp: '電波伝搬シミュレーター',
    navGui: 'フル機能GUI',
    navDocs: '仕組み',
    title: 'GPSスプーフィング：攻撃と検知をブラウザで',
    lead: '受信機は東京駅にいます。そこへ偽のGPS信号（スプーフィング）を送ると、受信機は自分が東京タワーや富士山頂にいると思い込みます。GPS信号の生成、ソフトウェア受信機、偽信号の検知まで、すべてこのブラウザの中（WebAssembly）で動かします。「自分の現在地で試す」を押せば、あなたのいる場所で同じ実験ができます。東京・大阪・ニューヨーク・ロンドン・香港・シンガポールのビル街も選べます：ビルで本物の電波が弱い路上では、偽物のほうが「よく見える」ことがあります。',
    attack: '偽信号を送る',
    target: '偽の場所',
    power: '偽信号の強さ',
    spoofOnly: '本物の信号も妨害する',
    run: '実行（10秒ほど）',
    running: '実行中…',
    stepSim: '① GPS L1 信号を 3 秒分シミュレート（I/Q サンプル）',
    stepRx: '② ソフトウェア受信機：捕捉・追尾・航法メッセージ解読・スプーフィング検知',
    stepSpp: '③ 測位（単独測位 SPP）',
    background: '背景',
    bgNone: '地図なし（通信なし）',
    showMap: '🗺 地図を表示（OpenStreetMap）',
    mapTooWide: '範囲が 300 km を超えるため地図は表示しません（偽の場所を近くにすると表示されます）。',
    bgStd: '地理院 地図',
    bgPhoto: '地理院 航空写真',
    keyTruth: '受信機の本当の位置（東京駅）',
    keyHere: '受信機の本当の位置（あなたの現在地）',
    keyFix: 'GPS が示した位置',
    keyFake: '攻撃者が狙った場所',
    truthLabel: '東京駅（本当の位置）',
    hereLabel: 'あなたの現在地（本当の位置）',
    cityLabel: '{place}（本当の位置）',
    placeLabel: '場所',
    placeTokyo: '東京駅（開けた空）',
    placeHere: '📍 あなたの現在地（開けた空）',
    placeCity: 'ビル街：{place}',
    cityLoading: '{place} の路上を準備中（建物と衛星の電波をレイトレース）…',
    cityReady: '{place} の路上、{clock}（{tz}）。本物の GPS 信号は 直接 {los}・反射だけ {nlos}・遮断 {blocked}。偽信号は路上の送信機から、全衛星ぶん同じ強さで届きます。',
    cityTitle: 'ビル街の電波（GPS）',
    cityHint: '緑：直接届く本物の信号　橙：壁で反射してだけ届く本物の信号　赤の点線：ビルに遮られた衛星　ピンク：偽信号の送信機（全衛星ぶん）。ドラッグで回せます。',
    spooferLabel: '偽信号の送信機',
    gpsFix: 'GPS の位置 {dist}',
    postCity: '{here}のビル街で、偽のGPS信号を受けたら位置が{place}（{dist}先）に。ビルで本物の電波が弱い街なかでは偽物のほうが「よく見える」。検知は「{verdict}」。全部ブラウザで動くスプーフィング実験 #GNSS #GPS #OpenStreetMap',
    tokyo: '東京駅',
    here: 'あなたの現在地',
    useHere: '📍 自分の現在地で試す',
    useTokyo: '東京駅に戻す',
    locating: '現在地を取得中…',
    noGeo: 'このブラウザでは現在地を取得できません。',
    geoDenied: '現在地を取得できませんでした：{msg}',
    hereReady: '受信機をあなたの現在地に置きました（精度 ±{acc} m）。位置はこの端末の中だけで使い、どこにも送りません。共有リンクにも入りません。',
    hereTime: '衛星配置：2024-07-23 {hour}:00 UTC（今の時刻にそろえた、同梱の放送暦の日）。地図背景を選ぶと、地図タイルの取得でおおよその場所がタイル配信元に伝わります。',
    checksTitle: '受信機のスプーフィング検知',
    corrTitle: '捕捉の相関（コード位相ごとの信号の強さ）',
    corrHint: '赤：受信機が追尾した信号　緑：もう一つのピーク',
    cn0Title: '各衛星の受信強度（C/N0）',
    cn0Hint: '棒：受信機が測った C/N0（赤は二重ピークの衛星）　黄色の線：本物の信号の強さ。本物は衛星の高さで強さが違いますが、1台の送信機から来る偽信号はどれも同じ強さです。',
    savePng: '画像を保存',
    copyLink: 'リンクをコピー',
    copied: 'コピーしました',
    post: 'Xでポスト',
    cmdTitle: '同じ計算をコマンドラインで',
    noEngine: 'WebAssembly のツールが見つかりません（wasm/README.md を参照してビルドしてください）。',
    failed: '失敗しました：{msg}',
    verdictAlarm: '⚠ スプーフィングを検知',
    verdictOk: '✓ 異常なし',
    verdictMissed: '✗ 検知できず（位置は乗っ取られています）',
    headSpoofed: 'あなたは{here}にいますが、GPS は「{place}」（{dir}へ {dist}）だと言っています。',
    headTrue: 'GPS は正しく{here}を示しています（誤差 {err} m）。',
    headSpoofedHere: 'あなたは一歩も動いていないのに、GPS は{dir}へ {dist} 離れた場所にいると言っています。',
    headSpoofedCity: '受信機は{here}の路上から動いていないのに、GPS は{dir}へ {dist} 離れた場所にいると言っています。',
    headNoFix: '測位できませんでした（信号が混ざって追尾できない衛星があります）。',
    checkDup: '二重ピーク',
    checkDupValue: '{n} / {m} 衛星で同じ信号が2つ',
    checkPower: '強さが不自然に均一',
    checkPowerValue: '平均 {mean} dB-Hz、ばらつき ±{std} dB',
    checkPos: '位置',
    checkPosValue: '{here}から {dist}',
    alarm: '警報',
    ok: '正常',
    km: '{v} km',
    m: '{v} m',
    xLabel: 'コード位相（チップ）',
    yLabel: '強さ / 雑音',
    mainLabel: '追尾',
    secondLabel: '2つ目',
    method: '計算の中身：C++ の gnss signal-sim が東京駅（2024-07-23 の GPS 放送暦）での GPS L1 C/A の I/Q サンプルを作り、偽信号は「偽の場所にいる受信機が見るはずの信号」を全衛星ぶん、同じ強さで重ねます。gnss signal-rx（ソフトウェア受信機）は FFT で捕捉し、DLL/PLL で追尾し、航法メッセージから時刻を解読して観測値を作ります。検知は2つ：捕捉の相関に同じ衛星の信号が2つ見えるか（本物と偽物）、全衛星の C/N0 が不自然にそろって強いか。最後に gnss spp が位置を出します。',
    caveat: 'これはシミュレーションです。実際の電波は一切出しません（GPS 信号の送信は電波法などで禁じられています）。検知器は教育用の簡単なもので、本物の信号と同じ位置・同じ強さからゆっくり引き離す巧妙な攻撃は、この2つの検知では見逃すことがあります。',
    postSpoofed: '東京駅にいるのに、偽のGPS信号でスマホの位置が「{place}」（{dist}先）に。受信機の検知は「{verdict}」。GPS信号の生成から受信機・検知まで全部ブラウザで動くスプーフィング実験 #GNSS #GPS',
    postClean: 'GPS信号をブラウザでシミュレートして、ソフトウェア受信機で測位してみた。偽信号を送るとどうなる？ #GNSS #GPS',
    postHere: '自分の現在地で試したら、偽のGPS信号で位置が{place}（{dist}先）に飛ばされた。受信機の検知は「{verdict}」。GPS信号の生成から受信機・検知まで全部ブラウザで動くスプーフィング実験 #GNSS #GPS',
    cardTitle: 'GPSスプーフィング実験',
    cardSub: '本当は{here}。偽信号の行き先：{place}',
    cardLine1: 'GPS の位置：{place}（{dist}）',
    cardLine2: '検知：{verdict}',
    cardLine3: '二重ピーク {n}/{m}・C/N0 ±{std} dB',
    credits: 'libgnss++：GPS 信号シミュレータ → ソフトウェア受信機 → SPP を WebAssembly で。シミュレーションのみ。',
    creditsOsm: '建物：© OpenStreetMap contributors（ODbL）。',
    creditsPlateau: '建物：国土交通省 Project PLATEAU（CC BY 4.0）を加工。',
    buildingCredits: 'ビル街の建物：国土交通省 Project PLATEAU（東京・大阪、CC BY 4.0）を加工して作成、© OpenStreetMap contributors（ニューヨーク・ロンドン・香港・シンガポール、ODbL）。衛星軌道：IGS 放送暦。',
  },
  en: {
    pageTitle: 'GPS spoofing: attack and detection in your browser | libgnss++',
    navSky: 'GNSS visibility map',
    navProp: 'Radio propagation',
    navGui: 'Full GUI',
    navDocs: 'How it works',
    title: 'GPS spoofing: attack and detection in your browser',
    lead: 'A receiver stands at Tokyo Station. Send it fake GPS signals and it believes it is at Tokyo Tower, Haneda Airport or on top of Mt Fuji. Signal generation, the software receiver and its spoofing checks all run here, in your browser (WebAssembly). Press “Try it where you are” to run the same experiment at your own position, or pick a street in Tokyo, Osaka, New York, London, Hong Kong or Singapore: between the buildings the real signals are weak, and the fake ones can look better.',
    attack: 'Spoofer on',
    target: 'Fake place',
    power: 'Spoofer strength',
    spoofOnly: 'Jam the real signals too',
    run: 'Run (about 10 s)',
    running: 'Running…',
    stepSim: '1. Simulate 3 s of GPS L1 signal (I/Q samples)',
    stepRx: '2. Software receiver: acquire, track, decode, spoofing checks',
    stepSpp: '3. Position (SPP)',
    background: 'Map',
    bgNone: 'No map (offline)',
    showMap: '🗺 Show the map (OpenStreetMap)',
    mapTooWide: 'No map over 300 km: pick a nearer fake place to see one.',
    bgStd: 'GSI map',
    bgPhoto: 'GSI aerial photo',
    keyTruth: 'where the receiver is (Tokyo Station)',
    keyHere: 'where the receiver is (where you are)',
    keyFix: 'where GPS says it is',
    keyFake: "the spoofer's target",
    truthLabel: 'Tokyo Station (truth)',
    hereLabel: 'where you are (truth)',
    cityLabel: '{place} (truth)',
    placeLabel: 'Place',
    placeTokyo: 'Tokyo Station (open sky)',
    placeHere: '📍 Where you are (open sky)',
    placeCity: 'Street: {place}',
    cityLoading: 'Setting up the street in {place} (ray tracing the buildings)…',
    cityReady: 'On the street in {place}, {clock} {tz}. Real GPS signals: {los} direct, {nlos} only as reflections, {blocked} blocked. The spoofer sends every satellite from one transmitter on the street, all equally strong.',
    cityTitle: 'Signals in the street (GPS)',
    cityHint: 'green: real signal, direct · amber: real signal, reflections only · red dashes: blocked · pink: the spoofer (every satellite). Drag to turn.',
    spooferLabel: 'spoofer',
    gpsFix: 'GPS fix {dist}',
    postCity: 'In the streets of {here}, fake GPS signals moved the fix {place} ({dist}). Between the buildings the real signals are weak, so the fake ones look better. Spoofing checks: {verdict}. All in the browser #GNSS #GPS #OpenStreetMap',
    tokyo: 'Tokyo Station',
    here: 'your own position',
    useHere: '📍 Try it where you are',
    useTokyo: 'Back to Tokyo Station',
    locating: 'Finding your position…',
    noGeo: 'This browser cannot tell your position.',
    geoDenied: 'Could not get your position: {msg}',
    hereReady: 'The receiver now stands where you are (±{acc} m). Your position stays on this device: it is not sent anywhere and not put in the share link.',
    hereTime: 'Satellites as on 2024-07-23 at {hour}:00 UTC (the time of day now, on the day of the bundled ephemerides). Picking a map background fetches map tiles, which tells the tile server roughly where you are.',
    checksTitle: "The receiver's spoofing checks",
    corrTitle: 'Acquisition correlation (signal power over the code phase)',
    corrHint: 'red: the signal the receiver tracked · green: a second peak',
    cn0Title: 'C/N0 of every channel',
    cn0Hint: 'Bars: C/N0 the receiver measured (red: channels with a second peak). Yellow ticks: the real signal. Real satellites arrive at different strengths with elevation; a single spoofing transmitter sends them all alike.',
    savePng: 'Save image',
    copyLink: 'Copy link',
    copied: 'Copied',
    post: 'Post on X',
    cmdTitle: 'The same run on the command line',
    noEngine: 'The WebAssembly tools were not found next to this page (build them, see wasm/README.md).',
    failed: 'Failed: {msg}',
    verdictAlarm: '⚠ Spoofing detected',
    verdictOk: '✓ No alarm',
    verdictMissed: '✗ Not detected (the position is hijacked)',
    headSpoofed: 'You are at {here}, but GPS says you are at {place}, {dist} to the {dir}.',
    headTrue: 'GPS correctly puts you at {here} ({err} m off).',
    headSpoofedHere: 'You have not moved an inch, but GPS says you are {dist} to the {dir}.',
    headSpoofedCity: 'The receiver stands still in a street of {here}, but GPS says it is {dist} to the {dir}.',
    headNoFix: 'No position (the mixed signals kept some satellites from tracking).',
    checkDup: 'Two peaks',
    checkDupValue: 'the same signal twice on {n} of {m} satellites',
    checkPower: 'Suspiciously even power',
    checkPowerValue: 'mean {mean} dB-Hz, spread ±{std} dB',
    checkPos: 'Position',
    checkPosValue: '{dist} from {here}',
    alarm: 'ALARM',
    ok: 'OK',
    km: '{v} km',
    m: '{v} m',
    xLabel: 'code phase (chips)',
    yLabel: 'power / noise',
    mainLabel: 'tracked',
    secondLabel: 'second peak',
    method: 'Under the hood: the C++ tool gnss signal-sim makes GPS L1 C/A I/Q samples at Tokyo Station (broadcast ephemerides of 2024-07-23), and the spoofer adds, for every satellite, the signal a receiver at the fake place would get, all equally strong. gnss signal-rx, a software receiver, acquires with FFTs, tracks with DLL/PLL loops, decodes the time from the navigation message and writes observations. Two checks: does acquisition see the same satellite twice (the real and the fake signal), and is every C/N0 suspiciously even and strong. gnss spp then computes the position.',
    caveat: 'A simulation: nothing is transmitted (sending GPS signals is illegal almost everywhere). The checks are simple, for teaching: a careful attacker who starts on top of the real signals with the same power and drags the receiver away slowly can get past both.',
    postSpoofed: 'Standing at Tokyo Station, fake GPS signals put me at {place}, {dist} away. Spoofing checks: {verdict}. GPS signal generation, software receiver and detection, all in the browser #GNSS #GPS',
    postClean: 'Simulated GPS signals and a software receiver, all in the browser. What happens when a spoofer turns on? #GNSS #GPS',
    postHere: 'Tried it where I am: fake GPS signals moved me {place} ({dist}). Spoofing checks: {verdict}. GPS signal generation, software receiver and detection, all in the browser #GNSS #GPS',
    cardTitle: 'GPS spoofing experiment',
    cardSub: 'Really at {here}. Spoofer target: {place}',
    cardLine1: 'GPS says: {place} ({dist})',
    cardLine2: 'Checks: {verdict}',
    cardLine3: 'two peaks {n}/{m} · C/N0 ±{std} dB',
    credits: 'libgnss++: GPS signal simulator → software receiver → SPP, in WebAssembly. Simulation only.',
    creditsOsm: 'Buildings: © OpenStreetMap contributors (ODbL).',
    creditsPlateau: 'Buildings: Project PLATEAU, MLIT (CC BY 4.0), modified.',
    buildingCredits: 'Street buildings: Project PLATEAU, MLIT (Tokyo, Osaka; CC BY 4.0), modified; © OpenStreetMap contributors (New York, London, Hong Kong, Singapore; ODbL). Orbits: IGS broadcast ephemerides.',
  },
};

const form = $('#form');
const files = new Map();
const tiles = newTileLayer(() => draw());
let result = null; // { opts, sim, rx, acq, fixes: [[e, n, u]], llh: [[lat, lon, h]] }
let bg = 'none';
let busy = false;
let here = null; // spoofSceneAt(...) once the visitor shared their position; never stored
let city = null; // { key, grid, point, k, scene, sats } in a street of SKY_SPOTS
const cities = new Map();
const view = { yaw: 30, pitch: 50, zoom: 0.85 }; // from above: the towers stay out of the way

/** The receiver's scene: the visitor's position, a city street, or Tokyo Station. */
function scene() {
  return here || (city && city.scene) || SPOOF_SCENE;
}

/** Targets are offsets from the receiver anywhere but at Tokyo Station. */
function relative() {
  return Boolean(here || city);
}

function spotName(key) {
  return SKY_SPOTS[key][currentLang()];
}

function sceneLlh() {
  const s = scene();
  return [s.lat, s.lon, s.height];
}

function placeName(r = { here: Boolean(here), city: city && city.key }) {
  if (r.city) return spotName(r.city);
  return t(r.here ? 'here' : 'tokyo');
}

function truthLabel(r = { here: Boolean(here), city: city && city.key }) {
  if (r.city) return t('cityLabel', { place: spotName(r.city) });
  return t(r.here ? 'hereLabel' : 'truthLabel');
}

/** { name, enu: [e, n] from the receiver } of a target key (fixed place or offset). */
function targetInfo(key) {
  const offset = SPOOF_OFFSETS[key];
  if (offset) return { name: offset[currentLang()], enu: offset.offset.slice(0, 2), horizontal: Math.hypot(...offset.offset.slice(0, 2)) };
  const target = SPOOF_TARGETS[key];
  if (!target) return null;
  const off = offsetBetween(sceneLlh(), [target.lat, target.lon, target.height]);
  return { name: target[currentLang()], enu: [off.east, off.north], horizontal: off.horizontal };
}

function status(message, error = false) {
  const el = $('#status');
  el.textContent = message;
  el.classList.toggle('error', error);
}

function options() {
  const el = form.elements;
  return {
    nav: relative() ? SKY_NAV : NAV,
    attack: el.attack.checked,
    target: el.target.value,
    spoofCn0: el.spoofCn0.value,
    spoofOnly: el.spoofOnly.checked,
  };
}

function distanceText(m) {
  return m >= 1000 ? t('km', { v: (m / 1000).toFixed(m >= 10000 ? 0 : 1) }) : t('m', { v: Math.round(m) });
}

function compass(bearing) {
  return COMPASS[currentLang()][Math.round(bearing / 45) % 8];
}

function saveState() {
  const o = options();
  writeHash({
    place: city ? city.key : '', attack: o.attack ? '' : '0', target: relative() || o.target === 'tower' ? '' : o.target, p: o.spoofCn0 === '50' ? '' : o.spoofCn0, jam: o.spoofOnly ? '1' : '',
    bg: bg === 'none' ? '' : bg, lang: currentLang(),
  });
  $('#post').href = postIntent(postText());
}

function updatePreview() {
  form.elements.powerOut.value = form.elements.spoofCn0.value;
  try {
    const cmds = buildSpoofCommands(options(), scene());
    $('#cmdline').textContent = [cmds.sim, cmds.rx, cmds.spp].map((c) => c.commandLine).join('\n');
  } catch (error) {
    $('#cmdline').textContent = `# ${error.message}`;
  }
  saveState();
}

/** Summary of the run: where the fix ended up and what the checks said. */
function outcome() {
  if (!result) return null;
  const truth = result.truth;
  const verdict = spoofVerdict(result.rx);
  const last = result.llh[result.llh.length - 1];
  const off = last ? offsetBetween(truth, last) : null;
  const target = result.opts.attack ? result.target : null;
  const hijacked = Boolean(off && off.horizontal > 200);
  let verdictKey = 'verdictOk';
  if (verdict.alarm) verdictKey = 'verdictAlarm';
  else if (hijacked) verdictKey = 'verdictMissed';
  return { verdict, off, target, hijacked, verdictKey, truth };
}

function postText() {
  const o = outcome();
  if (!o || !o.hijacked || !o.target) return t('postClean');
  return t(result.city ? 'postCity' : result.here ? 'postHere' : 'postSpoofed', { here: placeName(result), place: o.target.name, dist: distanceText(o.off.horizontal), verdict: t(o.verdictKey).replace(/^\W+/, '') });
}

function colors() {
  return {};
}

function draw() {
  const o = outcome();
  const truth = result ? result.truth : sceneLlh();
  const painter = tilePainter(tiles, bg, truth);
  const target = result && result.opts.attack ? result.target : null;
  const drawn = drawSpoofMap($('#map'), {
    fixes: result ? result.fixes.map(([e, n]) => [e, n]) : [],
    fake: target ? target.enu : null,
    tiles: painter,
    colors: colors(),
    labels: { truth: truthLabel(result || undefined), fake: target ? target.name : '' },
  });
  $('#show-map').hidden = bg !== 'none';
  const tooWide = Boolean(drawn && drawn.tiles && drawn.tiles.tooWide);
  $('#tile-credit').textContent = bg === 'none' ? '' : tooWide ? t('mapTooWide') : tileAttribution(bg);
  drawCity();
  if (!o) return;

  const v = o.verdict;
  const box = $('#verdict');
  box.hidden = false;
  box.className = `verdict ${v.alarm || o.hijacked ? 'alarm' : 'ok'}`;
  const where = placeName(result);
  let head;
  if (!o.off) head = t('headNoFix');
  else if (o.hijacked) head = t(result.city ? 'headSpoofedCity' : result.here ? 'headSpoofedHere' : 'headSpoofed', { here: where, place: o.target ? o.target.name : '?', dir: compass(o.off.bearing), dist: distanceText(o.off.horizontal) });
  else head = t('headTrue', { here: where, err: o.off.horizontal.toFixed(1) });
  box.innerHTML = '';
  box.append(t(o.verdictKey));
  const small = document.createElement('small');
  small.textContent = head;
  box.append(small);

  const cell = (alarm) => `<td class="${alarm ? 'alarm' : 'ok'}">${t(alarm ? 'alarm' : 'ok')}</td>`;
  $('#checks').innerHTML = `
    <tr><th>${t('checkDup')}</th><td>${t('checkDupValue', { n: v.duplicatePrns.length, m: v.channels })}</td>${cell(v.duplicate)}</tr>
    <tr><th>${t('checkPower')}</th><td>${t('checkPowerValue', { mean: (v.cn0Mean ?? 0).toFixed(1), std: (v.cn0Std ?? 0).toFixed(1) })}</td>${cell(v.power)}</tr>
    <tr><th>${t('checkPos')}</th><td>${o.off ? t('checkPosValue', { here: where, dist: distanceText(o.off.horizontal) }) : '–'}</td><td></td></tr>`;

  drawCn0Bars($('#cn0'), result.rx, result.sim, { colors: colors() });
  drawProfile();
}

function drawProfile() {
  if (!result) return;
  const prn = Number($('#prn').value);
  const channel = (result.rx.channels || []).find((c) => c.prn === prn);
  const profile = (result.acq.channels || []).find((c) => c.prn === prn);
  drawCorrelation($('#corr'), profile, channel, {
    samplesPerChip: result.acq.samples_per_chip,
    xLabel: t('xLabel'), yLabel: t('yLabel'), mainLabel: t('mainLabel'), secondLabel: t('secondLabel'),
  });
}

function setStep(name, stateName) {
  for (const li of $$('#steps li')) {
    if (li.dataset.step === name) li.className = stateName;
  }
}

async function runDemo() {
  if (busy) return;
  busy = true;
  const button = $('#run');
  button.disabled = true;
  button.textContent = t('running');
  for (const li of $$('#steps li')) li.className = '';
  status('');
  try {
    const opts = options();
    const sc = scene();
    const cmds = buildSpoofCommands(opts, sc);
    if (!files.has(opts.nav)) files.set(opts.nav, await sample(opts.nav));
    setStep('sim', 'running');
    const sim = await run(cmds.sim, files);
    files.set('spoof.bin', new Blob([sim.outputs.get('spoof.bin')]));
    setStep('sim', 'done');
    setStep('rx', 'running');
    const rx = await run(cmds.rx, files);
    files.delete('spoof.bin');
    files.set('spoof.obs', new Blob([rx.outputs.get('spoof.obs')]));
    setStep('rx', 'done');
    setStep('spp', 'running');
    let fixes = [];
    let llh = [];
    try {
      const spp = await run(cmds.spp, files);
      const sol = parseSolution('spoof_spp.pos', text(spp.outputs.get('spoof_spp.pos')));
      const toEnu = enuFrame(sc.lat, sc.lon, sc.height);
      for (let i = 0; i < sol.n; i += 1) {
        fixes.push(toEnu(sol.x[i], sol.y[i], sol.z[i]));
        llh.push([sol.lat[i], sol.lon[i], sol.h ? sol.h[i] : 0]);
      }
    } catch {
      fixes = [];
      llh = [];
    }
    setStep('spp', 'done');
    result = {
      opts,
      here: Boolean(here),
      city: city ? city.key : null,
      truth: [sc.lat, sc.lon, sc.height],
      target: opts.attack ? targetInfo(opts.target) : null,
      sim: JSON.parse(text(sim.outputs.get('spoof_sim.json'))),
      rx: JSON.parse(text(rx.outputs.get('spoof_rx.json'))),
      acq: JSON.parse(text(rx.outputs.get('spoof_acq.json'))),
      fixes,
      llh,
    };
    const prnSelect = $('#prn');
    prnSelect.replaceChildren(...(result.rx.channels || []).map((c) => {
      const option = document.createElement('option');
      option.value = c.prn;
      option.textContent = `G${String(c.prn).padStart(2, '0')}${c.second_peak ? ' ★' : ''}`;
      return option;
    }));
    const featured = featuredChannel(result.rx);
    if (featured !== null) prnSelect.value = featured;
    draw();
    saveState();
    if (city) status(cityStatus());
  } catch (error) {
    status(t('failed', { msg: error.message }), true);
  } finally {
    busy = false;
    button.disabled = false;
    button.textContent = t('run');
  }
}

function card() {
  const o = outcome();
  const lines = [];
  if (o && o.off) {
    const place = o.hijacked && o.target ? o.target.name : truthLabel(result);
    lines.push(t('cardLine1', { place, dist: distanceText(o.off.horizontal) }));
  }
  if (o) {
    lines.push(t('cardLine2', { verdict: t(o.verdictKey) }));
    lines.push(t('cardLine3', { n: o.verdict.duplicatePrns.length, m: o.verdict.channels, std: (o.verdict.cn0Std ?? 0).toFixed(1) }));
  }
  const target = result && result.target ? result.target.name : '—';
  return shareCard({
    title: t('cardTitle'),
    subtitle: t('cardSub', { here: result ? placeName(result) : t('tokyo'), place: target }),
    main: result && result.city ? $('#scene') : $('#map'),
    side: $('#corr'),
    lines,
    credits: `${t('credits')}${result && result.city ? ` ${t(SKY_SPOTS[result.city].source === 'osm' ? 'creditsOsm' : 'creditsPlateau')}` : ''}`
      + `${bg !== 'none' ? ` ${tileAttribution(bg)}` : ''}`,
    accent: o && (o.verdict.alarm || o.hijacked) ? '#f43f5e' : '#22c55e',
  });
}

// ---------------------------------------------------------------- boot
const hash = readHash();
setupLanguage(I18N, hash.lang);
function fillTargets() {
  const select = form.elements.target;
  const value = select.value;
  const keys = Object.keys(relative() ? SPOOF_OFFSETS : SPOOF_TARGETS);
  select.replaceChildren(...keys.map((key) => {
    const option = document.createElement('option');
    option.value = key;
    const info = targetInfo(key);
    option.textContent = SPOOF_OFFSETS[key] ? info.name : `${info.name} (${distanceText(info.horizontal)})`;
    return option;
  }));
  if (keys.includes(value)) select.value = value;
}
fillTargets();
fillPlaces();
if (hash.attack === '0') form.elements.attack.checked = false;
if (SPOOF_TARGETS[hash.target]) form.elements.target.value = hash.target;
if (/^\d+$/.test(hash.p || '') && Number(hash.p) >= 46 && Number(hash.p) <= 60) form.elements.spoofCn0.value = hash.p;
if (hash.jam === '1') form.elements.spoofOnly.checked = true;
if (['gsi-photo', 'gsi-std', 'osm'].includes(hash.bg)) bg = hash.bg;
$('#bg').value = bg;
showHere();
updatePreview();
draw();

for (const button of $$('[data-lang]')) {
  button.onclick = () => {
    setLanguage(button.dataset.lang);
    fillTargets();
    showHere();
    if (!busy) $('#run').textContent = t('run');
    updatePreview();
    draw();
  };
}
form.addEventListener('input', updatePreview);
form.addEventListener('submit', (event) => {
  event.preventDefault();
  runDemo();
});
$('#prn').onchange = drawProfile;

function showHere() {
  $('#use-here').textContent = t(here ? 'useTokyo' : 'useHere');
  $('#here-note').hidden = !here;
  $('#key-truth').textContent = city ? t('cityLabel', { place: spotName(city.key) }) : t(here ? 'keyHere' : 'keyTruth');
  if (here) $('#here-note').textContent = t('hereTime', { hour: String(here.hour).padStart(2, '0') });
  fillPlaces();
  $('#city-box').hidden = !city;
}

function fillPlaces() {
  const select = $('#place');
  const option = (value, label) => {
    const o = document.createElement('option');
    o.value = value;
    o.textContent = label;
    return o;
  };
  select.replaceChildren(option('tokyo', t('placeTokyo')), option('here', t('placeHere')),
    ...Object.keys(SKY_SPOTS).map((key) => option(key, t('placeCity', { place: spotName(key) }))));
  select.value = here ? 'here' : city ? city.key : 'tokyo';
}

/** Back to a fresh page state for a new place. */
function placeChanged() {
  result = null;
  $('#verdict').hidden = true;
  fillTargets();
  showHere();
  updatePreview();
  draw();
}

/** A street of a bundled city: ray-trace it once (buildings, every satellite's path at 13:00 local). */
async function useCity(key) {
  if (busy) return;
  here = null;
  if (cities.has(key)) {
    city = cities.get(key);
    placeChanged();
    status(cityStatus());
    return;
  }
  busy = true;
  $('#run').disabled = true;
  status(t('cityLoading', { place: spotName(key) }));
  try {
    const spot = SKY_SPOTS[key];
    for (const name of [SKY_NAV, spot.file]) if (!files.has(name)) files.set(name, await sample(name));
    const cmds = buildSpoofCityCommands(key);
    const grid = parseCityGrid(text((await run(cmds.grid, files)).outputs.get('spoof_city.json')));
    const point = parseCityPoint(text((await run(cmds.point, files)).outputs.get('spoof_point.json')));
    const k = timeIndexForHour(point, 13, spot.tz);
    const sats = satellitesFor(point, k, 'G');
    city = { key, grid, point, k, scene: spoofSceneInCity(key, point, k), sats, counts: stateCounts(sats), local: localScene(grid, point) };
    cities.set(key, city);
    placeChanged();
    status(cityStatus());
  } catch (error) {
    city = null;
    placeChanged();
    status(t('failed', { msg: error.message }), true);
  } finally {
    busy = false;
    $('#run').disabled = false;
  }
}

function cityStatus() {
  const spot = SKY_SPOTS[city.key];
  const clock = new Date(Date.parse(city.point.times[city.k].utc) + spot.tz * 3600e3).toISOString().slice(11, 16);
  return t('cityReady', { place: spotName(city.key), clock, tz: spot.tzName, ...city.counts });
}

/** Where the spoofer stands: 35 m down the most open direction (the street), 2.5 m up. */
function spooferSpot(point) {
  const sky = point.skyline_deg || [];
  let best = 0;
  sky.forEach((v, az) => { if (v < sky[best]) best = az; });
  const a = (best * Math.PI) / 180;
  return [35 * Math.sin(a), 35 * Math.cos(a), 1];
}

function drawCity() {
  if (!city) return;
  const show = result && result.city === city.key ? result : null;
  const last = show && show.fixes.length ? show.fixes[show.fixes.length - 1] : null;
  drawScene($('#scene'), city.local, city.sats, {
    view,
    spoofer: !show || show.opts.attack ? { at: spooferSpot(city.point), label: t('spooferLabel') } : null,
    fixes: last ? [{ east: last[0], north: last[1], color: '#facc15', label: t('gpsFix', { dist: distanceText(Math.hypot(last[0], last[1])) }) }] : [],
  });
}

/** Ask the browser for the visitor's position; it stays in this page. */
function useTokyo() {
  here = null;
  city = null;
  placeChanged();
  status('');
}

$('#use-here').onclick = () => {
  if (busy) return;
  if (here) {
    useTokyo();
    return;
  }
  locate();
};

$('#place').onchange = () => {
  const value = $('#place').value;
  if (value === 'tokyo') useTokyo();
  else if (value === 'here') locate();
  else useCity(value);
};

function locate() {
  if (!navigator.geolocation) {
    status(t('noGeo'), true);
    return;
  }
  status(t('locating'));
  navigator.geolocation.getCurrentPosition((pos) => {
    here = spoofSceneAt(pos.coords.latitude, pos.coords.longitude, pos.coords.altitude ?? 0);
    city = null;
    placeChanged();
    status(t('hereReady', { acc: Math.round(pos.coords.accuracy || 0) }));
  }, (error) => {
    fillPlaces();
    status(t('geoDenied', { msg: error.message || error.code }), true);
  }, { enableHighAccuracy: true, timeout: 20000, maximumAge: 60000 });
}

// Turn the 3D street by dragging.
{
  const c = $('#scene');
  let drag = null;
  c.addEventListener('pointerdown', (event) => { drag = { x: event.clientX, y: event.clientY }; c.setPointerCapture(event.pointerId); });
  c.addEventListener('pointermove', (event) => {
    if (!drag) return;
    view.yaw = (view.yaw - (event.clientX - drag.x) * 0.4 + 360) % 360;
    view.pitch = Math.max(8, Math.min(80, view.pitch + (event.clientY - drag.y) * 0.3));
    drag = { x: event.clientX, y: event.clientY };
    drawCity();
  });
  c.addEventListener('pointerup', () => { drag = null; });
}
$('#bg').onchange = () => { bg = $('#bg').value; saveState(); draw(); };
$('#show-map').onclick = () => { bg = 'osm'; $('#bg').value = bg; saveState(); draw(); };
$('#save-png').onclick = () => result && downloadCanvas(card(), `gps-spoofing-${result.opts.attack ? result.opts.target : 'clean'}.png`);
$('#copy-link').onclick = async () => {
  if (await copyLink()) {
    $('#copy-link').textContent = t('copied');
    setTimeout(() => { $('#copy-link').textContent = t('copyLink'); }, 1500);
  }
};
window.addEventListener('resize', () => draw());

(async () => {
  if (!(await engineAvailable())) {
    status(t('noEngine'), true);
    $('#run').disabled = true;
    return;
  }
  if (SKY_SPOTS[hash.place]) await useCity(hash.place);
})();
