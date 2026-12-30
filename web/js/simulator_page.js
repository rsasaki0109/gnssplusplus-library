// GPS signal simulator page (simulator.html, docs/signal_simulation.md#in-the-browser):
// a route through a bundled city -> I/Q samples, RINEX, true track to download.

import {
  buildCityTrackCommand, buildCityVisibilityCommand, buildSimulatorCommands, gnssSdrConfig, sigmfMeta, SIM_INTERFERENCE, SIM_MAX_SECONDS, SIM_ORBIT_SECONDS,
  SIM_INTERVAL_S, SKY_NAV, SKY_SPOTS,
} from './commands.js';
import { parseSolution } from './formats.js';
import {
  $, $$, copyLink, currentLang, downloadCanvas, engineAvailable, postIntent, readHash, run, sample, setLanguage, setupLanguage,
  shareCard, t, text, writeHash,
} from './showcase.js';
import { compareTracks, drawErrorChart, parseTruthCsv, RTK_COLORS, rtkColor, rtkStats } from './simulatorview.js';
import { drawSkyMap, LOS_CLASSES, losRange, parseCityGrid, timeIndexForHour, toLatLon, toLocal } from './skymap.js';

const I18N = {
  ja: {
    pageTitle: 'GPS 信号シミュレータ：道をなぞってデータを作る | libgnss++',
    navSky: '衛星見え方マップ', navProp: '電波伝搬', navSpoof: 'スプーフィング', navLog: 'ログ診断', navAttitude: '車の姿勢3Dビューア', navAntennas: 'ドローンの傾き当て', navDrone: 'ドローンの姿勢計算', navGui: 'フル機能 GUI', navDocs: 'しくみ',
    title: 'GPS 信号シミュレータ：道をなぞってデータを作る',
    lead: '街を選んで地図の道をなぞると、そこを走る受信機に何が起きるかを数秒でシミュレーションします。ビルの遮蔽と反射入り。測位のずれも、RTK がフィックスする場所も、走る前にわかります。妨害電波やスプーフィングも足せて、信号ファイル（I/Q）も作れます。受信機も SDR も要りません。計算はすべてこのブラウザの中です。',
    placeLabel: '場所', hourLabel: '現地時刻', speedLabel: '速さ', secondsLabel: '長さ', interferenceLabel: '妨害',
    speedWalk: '歩き 5 km/h', speedBike: '自転車 15 km/h', speedCar: '車 36 km/h', speedFast: '車 60 km/h',
    intNone: 'なし', intChirp: 'ジャマー：掃引（チャープ）', intNoise: 'ジャマー：雑音', intCw: 'ジャマー：単一の搬送波', intSpoof: 'スプーファー：北へ 300 m ずらす',
    jamLabel: 'ジャマーの強さ',
    mapTitle: '地図をタップして道をなぞる',
    undo: '1点戻す', demoRoute: 'デモの経路',
    routeLength: '経路 {len} m、走行 {s} 秒ぶん',
    routeOne: '次の点をタップしてください',
    routeShort: '経路 {len} m：この速さでは短すぎます。点を足してください',
    keyTruth: '本当の位置', keyFix: '受信機が出した位置', keyMap: '3D 都市モデルで補正した位置', keyRtk: 'RTK のフィックス（明るいほど確実）', keyWrong: '間違ったフィックス', keySky: '地面の色：ビルに遮られず見える衛星の数（GPS 以外も含む）',
    run: 'データを作る', running: '計算中…',
    stepRoute: '経路の高さと、見える衛星を調べる',
    stepSim: 'GPS L1 の信号（I/Q）を作る', stepObs: '受信機に届く信号を計算して、観測データ（RINEX）を作る',
    stepRx: 'ソフトウェア受信機で受信（RINEX）',
    stepSpp: '測位して、正解と比べる',
    stepMap: '3D 都市モデルで反射を補正して、もう一度測位',
    stepRtk: '基地局を置いて、1・2・3 周波の RTK を試す',
    loading: '{place} の建物を読み込み中…', ready: '「データを作る」を押すと、数秒でできます', readyIq: '「データを作る」を押すと、30 秒〜2 分ほどでできます（信号を 1 サンプルずつ作ります）', done: '{s} 秒でできました',
    failed: 'エラー: {msg}', noEngine: 'WebAssembly の計算エンジンが見つかりません',
    indoor: '経路が建物の中を通っています。道の上をなぞり直してください',
    vOk: '水平誤差は平均 {mean} m、最大 {max} m', vOkSub: '{s} 秒の走行で {n} 回測位（衛星 {sats} 機ぶんの信号）',
    vMap: '3D 都市モデルで補正すると、平均 {mean} m、最大 {max} m',
    vRtk: 'RTK のフィックス率：{shares}', vRtkShare: '{band} {rate}%', vRtkWrong: '（ほかに間違ったフィックス：{list}）', rtk1: '1 周波', rtk2: '2 周波', rtk3: '3 周波', rtkShown: '地図の RTK',
    vNone: '測位できませんでした', vNoneSky: '見えている衛星が足りません。時刻か経路を変えてみてください。データはそのまま使えます。',
    vNoneJam: 'ジャマーが衛星の信号をかき消しました。妨害を受けたデータとして使えます。',
    vSpoof: '受信機は本当の位置から平均 {mean} m 離れた場所にいると思い込みました', vSpoofSub: 'スプーファーの偽の位置は、出発点の北 300 m です',
    chartTitle: '水平位置の誤差',
    mapNote: '補正には、信号を作ったのと同じ都市モデルを使っています。実際の街には、モデルにない建物や車もあるため、ここまでよくはなりません。',
    rtkNote: '1 周波は L1、2 周波は L1 と L2 帯、3 周波は L5 帯も使います（L2 帯：L2C、E5b、B3I。L5 帯：L5、E5a、B2a）。1 回だけでは運に左右されるので、雑音を変えて 16 回ずつ試し、フィックス率はその平均です（それでも 10 ポイントくらいは動きます）。帯の色：明るい水色 = 毎回フィックス、暗い青 = たまに、赤 = 間違ったフィックス（30 cm 以上のずれ）のほうが多い、灰色 = フィックスしない。基地局は出発点の北 1 km、空の開けた場所です。ビル街では GPS だけだとあまりフィックスしないので、Galileo などを足すのがおすすめです。フィックス率は雑音や受信機で変わるので、目安です。ジャマーは L1 だけに入れているので、そのときは 1 周波だけ、開始をずらして 8 回試します。',
    filesTitle: 'ダウンロード', filesNote: '観測データは、受信機の追尾ループを計算で動かして作っています。信号そのもの（I/Q）が要るときは、「信号ファイル（I/Q）も作る」を選んでください。SDR のソフトで使えます。',
    fIq: 'I/Q データ（SigMF、8 bit、2.048 MHz）', fMeta: 'I/Q の説明ファイル（SigMF）', fSdr: 'GNSS-SDR の設定ファイル', fObs: '観測データ（RINEX 3）', fObs2: '観測データ、2 周波（RINEX 3）', fObs3: '観測データ、3 周波（RINEX 3）', fNav: '衛星の軌道（RINEX NAV）',
    fBase: '基地局の観測データ（RINEX 3）', fRtk: 'RTK の測位結果（.pos）',
    fTruth: '正解の軌跡（CSV、0.1 秒ごと）', fPos: '測位結果（.pos）', fMap: '3D 都市モデルで補正した測位結果（.pos）', fJson: '衛星ごとの条件（JSON）', fRoute: '経路（CSV、コマンドの入力）',
    filesNoteIq: 'I/Q データは、同じ名前の 2 ファイルを同じフォルダに置くと、inspectrum など SigMF 対応のソフトで開けます。符号付き 8 bit の I/Q がそのまま並んだファイルです。衛星の軌道も信号に入っていて、「ビルなし」で 36 秒以上のデータなら、オープンソースの GNSS-SDR でも I/Q だけで測位できます（設定ファイルも付きます）。ビル街では軌道を受け取る前に信号が途切れ、位置が出ないことがあります。',
    savePng: '画像を保存', copyLink: 'リンクをコピー', copied: 'コピーしました', post: 'X に投稿',
    cmdTitle: '同じ計算をコマンドラインで',
    play: '▶ 再生', pause: '⏸ 停止',
    warning: '電波として送信しないでください。GPS の周波数での送信は、多くの国で違法です。ファイルのまま使うか、ケーブル接続やシールド環境の中だけで使ってください。',
    caveat: '前提：信号ファイルと測位は、GPS の L1 C/A と、選んだときはみちびき（QZSS）の L1 C/A、Galileo の E1、BeiDou の B1C。みちびきはアジアとオセアニアでだけ見えます。BeiDou は B1C を出す新しい衛星（BDS-3）だけで、軌道は信号に入っていません。Galileo と BeiDou は BOC(1,1) だけで、BOC(6,1) の成分（電力の 1/11）は入っていません。衛星は 2024-07-23 の放送暦です。このページの測位は、一緒に配る RINEX NAV の軌道を使います（信号から軌道を読むには 18〜36 秒かかるため）。建物は LOD1（箱型）、反射は 1 回だけです。2・3 周波の観測データは、信号を作らずに計算したものです。付属のソフトウェア受信機と GNSS-SDR で確認していて（計算した L1 の観測データも、信号を受信した結果と比べています）、実機の受信機では試していません。',
    credits: '建物：国土交通省 Project PLATEAU（CC BY 4.0）を加工、海外は © OpenStreetMap contributors（ODbL）。軌道：IGS 放送暦。計算：libgnss++（オープンソース）。',
    codes: 'Galileo の E1 拡散符号：OS SIS ICD（© European Union）。EU の承認や推奨を受けたものではありません。', codesTerms: '利用条件（英語）',
    cardTitle: '{place}を走る GPS をシミュレーション', cardSub: '{speed} km/h・{s} 秒・{int}',
    cardLine: '水平誤差 平均 {mean} m / 最大 {max} m', cardNone: '測位できず', cardMap: '3D 都市モデルで補正 平均 {mean} m / 最大 {max} m',
    cardPlateau: '建物：国土交通省 Project PLATEAU（CC BY 4.0）を加工 ・ 計算：libgnss++', cardOsm: '建物：© OpenStreetMap contributors（ODbL）・ 計算：libgnss++',
    postText: '{place}の道をなぞって、そこを走る GPS をブラウザでシミュレーションした。{result}。ビルの反射も妨害も足せて無料 #GNSS #RTK',
    postMean: '走った結果の測位誤差は平均 {mean} m',
    sigmf: 'Simulated {signals}, not a recording',
    openLabel: 'ビルなし（開けた空）', qzssLabel: 'みちびき（QZSS）も入れる', galileoLabel: 'Galileo も入れる', beidouLabel: 'BeiDou も入れる', rtkLabel: 'RTK も試す（1・2・3 周波、基地局は 1 km 先）', iqLabel: '信号ファイル（I/Q）も作る', cardRtk: 'RTK のフィックス率：{shares}',
  },
  en: {
    pageTitle: 'GPS signal simulator: draw a route, download the data | libgnss++',
    navSky: 'GNSS visibility map', navProp: 'Radio propagation', navSpoof: 'GPS spoofing demo', navLog: 'Check your log', navAttitude: 'Car attitude in 3D', navAntennas: 'Drone attitude from waves', navDrone: 'Drone attitude solver', navGui: 'Full GUI', navDocs: 'How it works',
    title: 'GPS signal simulator: draw a route, download the data',
    lead: 'Pick a city and tap along a street: in seconds, this page simulates what happens to a receiver driving there, its signals blocked and reflected by the buildings. See how far off its position is and where RTK fixes, before you drive. Add a jammer or a spoofer, or make the signal file (I/Q). No receiver or SDR needed. Everything is computed in your browser.',
    placeLabel: 'Place', hourLabel: 'Local time', speedLabel: 'Speed', secondsLabel: 'Length', interferenceLabel: 'Interference',
    speedWalk: 'walking, 5 km/h', speedBike: 'bicycle, 15 km/h', speedCar: 'car, 36 km/h', speedFast: 'car, 60 km/h',
    intNone: 'none', intChirp: 'jammer: sweep (chirp)', intNoise: 'jammer: noise', intCw: 'jammer: single tone', intSpoof: 'spoofer: 300 m north',
    jamLabel: 'Jammer strength',
    mapTitle: 'Tap the map to draw your route',
    undo: 'Undo the last point', demoRoute: 'Demo route',
    routeLength: 'Route: {len} m, {s} s of driving',
    routeOne: 'Tap the next point',
    routeShort: 'Route: {len} m, too short at this speed. Add a point',
    keyTruth: 'true track', keyFix: 'where the receiver says it is', keyMap: 'corrected with the 3D city model', keyRtk: 'RTK fix (the lighter, the surer)', keyWrong: 'wrong RTK fix', keySky: 'Ground colour: satellites in view past the buildings (not only GPS)',
    run: 'Make the data', running: 'Computing…',
    stepRoute: 'Heights along the route, satellites in the sky',
    stepSim: 'Simulate the GPS L1 signal (I/Q)', stepObs: 'Compute what a receiver measures of the signals (RINEX)',
    stepRx: 'Software receiver (RINEX)',
    stepSpp: 'Position, compared with the truth',
    stepMap: 'Position again, corrected with the 3D city model',
    stepRtk: 'A base station, then RTK on one, two and three frequencies',
    loading: 'Loading the buildings of {place}…', ready: 'Press "Make the data": it takes a few seconds', readyIq: 'Press "Make the data": it takes about 30 s to 2 min, sample by sample', done: 'Done in {s} s',
    failed: 'Error: {msg}', noEngine: 'The WebAssembly engine is missing',
    indoor: 'The route goes through a building. Draw it along the street',
    vOk: 'Off by {mean} m on average, {max} m at worst', vOkSub: '{n} fixes in a {s} s drive (signals of {sats} satellites)',
    vMap: 'Corrected with the 3D city model: {mean} m on average, {max} m at worst',
    vRtk: 'RTK fix rate: {shares}', vRtkShare: '{band} {rate}%', vRtkWrong: ' (and wrong fixes: {list})', rtk1: '1 band', rtk2: '2 bands', rtk3: '3 bands', rtkShown: 'RTK on the map',
    vNone: 'No position', vNoneSky: 'Too few satellites in view. Try another time or route. The data are fine to use.',
    vNoneJam: 'The jammer drowned the satellites. Use it as jammed data.',
    vSpoof: 'The receiver believes it is {mean} m away from where it is', vSpoofSub: 'The spoofer\'s fake position is 300 m north of the start',
    chartTitle: 'Position error (horizontal)',
    mapNote: 'The correction uses the very city model that made the signals. In a real street, with buildings and vehicles no model has, it helps less.',
    rtkNote: '1 band is L1, 2 bands add L2 (L2C, E5b, B3I), 3 bands add L5 (L5, E5a, B2a). One run depends on luck, so RTK ran 16 times on each, every time with other noise, and the fix rate is their average (which can still move by some 10 points). The strips: light blue = every run fixed, dark blue = few did, red = mostly wrong fixes (30 cm or more off), grey = no fix. The base station is 1 km north of the start, under an open sky. Between buildings GPS alone seldom fixes, so add Galileo or the others. The rates change with the noise and the receiver: take them as a guide. The jammers are on L1 alone, so with one only 1 band is tried, eight times with later and later starts.',
    filesTitle: 'Download', filesNote: 'The observations come from running the tracking loops of a receiver on computed correlator outputs. For the signal itself, choose "Make the signal file too (I/Q)": SDR software reads it.',
    fIq: 'I/Q samples (SigMF, 8 bit, 2.048 MHz)', fMeta: 'Description of the I/Q (SigMF)', fSdr: 'Configuration for GNSS-SDR', fObs: 'Observations (RINEX 3)', fObs2: 'Observations, 2 bands (RINEX 3)', fObs3: 'Observations, 3 bands (RINEX 3)', fNav: 'Satellite orbits (RINEX NAV)',
    fBase: 'Observations of the base station (RINEX 3)', fRtk: 'RTK positions (.pos)',
    fTruth: 'True track (CSV, every 0.1 s)', fPos: 'Positions (.pos)', fMap: 'Positions corrected with the 3D city model (.pos)', fJson: 'Conditions per satellite (JSON)', fRoute: 'Route (CSV, input of the command)',
    filesNoteIq: 'Keep the two I/Q files, which share a name, in one folder: software that reads SigMF, such as inspectrum, opens them. The samples are plain interleaved signed 8-bit I/Q. They carry the satellite orbits too: with "No buildings" and 36 s or more, the open-source GNSS-SDR can position with the I/Q alone (its configuration is included). Between buildings the signals can break off before the orbits are received.',
    savePng: 'Save image', copyLink: 'Copy link', copied: 'Copied', post: 'Post on X',
    cmdTitle: 'Same run on the command line',
    play: '▶ Play', pause: '⏸ Pause',
    warning: 'Do not transmit these signals. Transmitting on the GPS frequencies is illegal in many countries. Use the files as they are, or over a cable or inside a shielded enclosure only.',
    caveat: 'Assumptions: GPS L1 C/A and, if chosen, QZSS L1 C/A (in view in Asia and Oceania only), Galileo E1 and BeiDou B1C (the newer BDS-3 satellites, which alone send it; without the orbits in the signal). Galileo and BeiDou are BOC(1,1) only, without the BOC(6,1) part, 1/11 of the power. All use the broadcast ephemerides of 2024-07-23. This page positions with the orbits of the RINEX NAV file offered here (reading them from the signals takes 18 to 36 s). Buildings are LOD1 blocks; signals reflect once. The observations on two and three bands are computed without making a signal. Checked with the software receiver of libgnss++ (the computed L1 observations against those received from the signal) and with GNSS-SDR, not with a hardware receiver.',
    credits: 'Buildings: Project PLATEAU, MLIT (CC BY 4.0), modified (Japan); © OpenStreetMap contributors, ODbL (elsewhere). Orbits: IGS broadcast ephemerides. Computation: libgnss++ (open source).',
    codes: 'Galileo E1 spreading codes: OS SIS ICD, © European Union, which has not approved or endorsed this page.', codesTerms: 'Terms of use',
    cardTitle: 'GPS simulated for a drive in {place}', cardSub: '{speed} km/h · {s} s · {int}',
    cardLine: 'Off by {mean} m on average, {max} m at worst', cardNone: 'No position', cardMap: 'With the 3D city model: {mean} m on average, {max} m at worst',
    cardPlateau: 'Buildings: Project PLATEAU, MLIT (CC BY 4.0), modified · Computation: libgnss++', cardOsm: 'Buildings: © OpenStreetMap contributors (ODbL) · Computation: libgnss++',
    postText: 'I drew a route through {place} and simulated GPS on it in the browser. {result}. Building reflections and jamming included, free #GNSS #RTK',
    postMean: 'The fix is off by {mean} m on average',
    sigmf: 'Simulated {signals}, not a recording',
    openLabel: 'No buildings (open sky)', qzssLabel: 'Add QZSS (Michibiki)', galileoLabel: 'Add Galileo', beidouLabel: 'Add BeiDou', rtkLabel: 'Try RTK too (1, 2 and 3 bands, base station 1 km away)', iqLabel: 'Make the signal file too (I/Q)', cardRtk: 'RTK fix rate: {shares}',
  },
};

const SPEEDS = [5, 15, 36, 60];
const SECONDS = [10, 20, 30, 45];
const state = { spot: 'marunouchi', hour: 13, speed: 36, seconds: 20, interference: '', jam: 25, qzss: false, galileo: false, beidou: false, rtk: false, iq: false, open: false, route: null };
const files = new Map(); // inputs of the tools
const grids = new Map();
let grid = null;
let mapTransform = null;
let busy = false;
let result = null; // { duration, start, truth, fixes, stats, map: { fixes, stats } | null, rtk: [{ key, obs, ...rtkStats() }], sats, commands, outputs: [{ label, name, blob }] }
let at = 0; // index into result.truth
let timer = null;
let message = null; // [key, vars, error] shown in #status

/** The fixes corrected with the city model, when there are any and they are shown. */
const shownMap = () => ($('#show-map').checked && result?.map?.stats ? result.map : null);
const withSignal = () => state.iq || state.interference !== '';
const signals = () => `GPS${state.qzss ? ' + QZSS' : ''} L1 C/A${state.galileo ? ' + Galileo E1' : ''}${state.beidou ? ' + BeiDou B1C' : ''}`;
const spotName = () => SKY_SPOTS[state.spot][currentLang()];
const fmt = (v) => (v >= 10 ? v.toFixed(0) : v.toFixed(1));
const routeOf = () => state.route || SKY_SPOTS[state.spot].drive || SKY_SPOTS[state.spot].route;

function status(key, vars = {}, error = false) {
  message = [key, vars, error];
  $('#status').textContent = t(key, vars);
  $('#status').classList.toggle('error', error);
}

function routeLength() {
  const pts = routeOf().map((ll) => toLocal(grid, ...ll));
  return pts.slice(1).reduce((sum, p, i) => sum + Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]), 0);
}

const driveSeconds = () => Math.min(state.seconds, routeLength() / (state.speed / 3.6));
const routeReady = () => routeOf().length >= 2 && driveSeconds() >= 3.2;

function saveState() {
  writeHash({
    spot: state.spot, h: state.hour, v: state.speed, s: state.seconds, x: state.interference,
    js: state.interference && state.interference !== 'spoof' ? state.jam : '',
    q: state.qzss ? 1 : '', e: state.galileo ? 1 : '', c: state.beidou ? 1 : '', k: state.rtk ? 1 : '', i: state.iq ? 1 : '', o: state.open ? 1 : '',
    r: state.route ? state.route.map((p) => p.map((x) => x.toFixed(6)).join(',')).join(';') : '',
    lang: currentLang(),
  });
  $('#post').href = postIntent(postText());
}

function postText() {
  if (!result) return '';
  const { stats } = result;
  const done = stats ? t('postMean', { mean: fmt(stats.mean) }) : t('cardNone');
  return t('postText', { place: spotName(), result: done });
}

const MAP_SHADE = 'rgba(7,11,22,0.6)'; // over the map, so that the tracks stand out
$('#sky-key ol').replaceChildren(...LOS_CLASSES.map((c, i) => {
  const li = document.createElement('li');
  li.style.background = `linear-gradient(${MAP_SHADE}, ${MAP_SHADE}), ${c.color}`;
  li.textContent = losRange(i);
  return li;
}));

function drawMap() {
  if (!grid) return;
  const canvas = $('#map');
  const k = timeIndexForHour(grid, state.hour, SKY_SPOTS[state.spot].tz);
  const tr = drawSkyMap(canvas, grid, k, { metric: 'los' });
  mapTransform = tr;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = MAP_SHADE;
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  const line = (pts, color, width, dash = []) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash);
    ctx.beginPath();
    pts.forEach(([e, n], i) => (i ? ctx.lineTo(tr.px(e), tr.py(n)) : ctx.moveTo(tr.px(e), tr.py(n))));
    ctx.stroke();
    ctx.setLineDash([]);
  };
  const dot = ([e, n], color, r) => {
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.arc(tr.px(e), tr.py(n), r, 0, 2 * Math.PI); ctx.fill();
  };
  const route = routeOf().map((ll) => toLocal(grid, ...ll));
  line(route, 'rgba(248,250,252,0.75)', 2, [6, 4]);
  if (!result) {
    route.forEach((p, i) => dot(p, i ? '#f8fafc' : '#22c55e', i ? 4 : 6));
    return;
  }
  const { truth, fixes } = result;
  const map = shownMap();
  line(truth.map((p) => [p.e, p.n]), '#22c55e', 4);
  for (const f of fixes) dot([f.e, f.n], 'rgba(250,204,21,0.75)', 3);
  for (const f of map?.fixes || []) dot([f.e, f.n], 'rgba(244,114,182,0.85)', 2.5);
  for (const c of result.rtk[Math.min($('#rtk-level').value, result.rtk.length - 1)]?.cells || []) if (c.share || c.wrong) dot([c.e, c.n], rtkColor(c), 4);
  const now = truth[at];
  const near = (f) => Math.abs(f.s - now.s) <= 0.3;
  const fix = fixes.find(near);
  if (fix) {
    line([[now.e, now.n], [fix.e, fix.n]], '#facc15', 1.5, [4, 3]);
    dot([fix.e, fix.n], '#facc15', 7);
  }
  ctx.strokeStyle = '#fff';
  ctx.lineWidth = 2;
  dot([now.e, now.n], '#22c55e', 7);
  ctx.stroke();
  const corrected = map?.fixes.find(near);
  if (corrected) dot([corrected.e, corrected.n], '#f472b6', 4.5);
}

/** "1 band 0%, 2 bands 73%, 3 bands 75%" */
const rtkShares = (levels = result.rtk, what = 'rate') => levels
  .map((level) => t('vRtkShare', { band: t(level.key), rate: Math.round(level[what] * 100) })).join(currentLang() === 'ja' ? '、' : ', ');

/** Run the jobs, at most `count` at a time. */
async function inTurn(jobs, count) {
  const results = [];
  let next = 0;
  await Promise.all(Array.from({ length: count }, async () => {
    while (next < jobs.length) {
      const i = next;
      next += 1;
      results[i] = await jobs[i]();
    }
  }));
  return results;
}

function drawPanel() {
  const len = grid ? Math.round(routeLength()) : 0;
  $('#route-note').textContent = !grid ? '' : routeOf().length < 2 ? t('routeOne')
    : routeReady() ? t('routeLength', { len, s: Math.floor(driveSeconds()) }) : t('routeShort', { len });
  $('#undo').disabled = busy || !state.route;
  $('#demo').disabled = busy;
  $('#run').disabled = busy || !grid || !routeReady();
  $('#run').textContent = t(busy ? 'running' : 'run');
  $('#jam-box').hidden = !state.interference || state.interference === 'spoof';
  $('#jam-out').textContent = state.jam;
  $('#rtk-box').hidden = state.interference === 'spoof';
  $('#steps [data-step="rtk"]').hidden = !state.rtk || state.interference === 'spoof';
  for (const el of $$('[data-rtk]')) el.hidden = !result?.rtk.length;
  for (const option of $$('#rtk-level option')) option.hidden = Number(option.value) >= (result?.rtk.length || 3);
  $('#steps [data-step="rx"]').hidden = !withSignal();
  $('#steps [data-step="sim"]').textContent = t(withSignal() ? 'stepSim' : 'stepObs');
  $('#files-note').textContent = t(result?.iq ? 'filesNoteIq' : 'filesNote');
  $('#iq').disabled = busy || state.interference !== '';
  $('#iq').checked = withSignal();
  $('#result').hidden = !result;
  $('#playbar').hidden = !result;
  if (!result) return;
  $('#play').textContent = t(timer ? 'pause' : 'play');
  $('#pos').max = String(result.truth.length - 1);
  $('#pos').value = String(at);
  $('#pos-out').textContent = `${result.truth[at].s.toFixed(1)} s`;
  const { stats } = result;
  const verdict = $('#verdict');
  const words = stats ? { mean: fmt(stats.mean), max: fmt(stats.max), n: stats.n, s: result.duration, sats: result.sats } : {};
  const jammed = state.interference && state.interference !== 'spoof';
  const [head, sub, look] = !stats ? ['vNone', jammed ? 'vNoneJam' : 'vNoneSky', jammed ? 'alarm' : 'warn']
    : state.interference === 'spoof' && stats.mean > 100 ? ['vSpoof', 'vSpoofSub', 'alarm'] : ['vOk', 'vOkSub', 'ok'];
  verdict.className = `verdict ${look}`;
  verdict.textContent = t(head, words);
  const small = document.createElement('small');
  small.textContent = t(sub, words);
  verdict.append(small);
  const aided = shownMap()?.stats;
  if (aided) {
    const line = document.createElement('small');
    line.style.cssText = 'color:#f9a8d4;font-weight:700';
    line.textContent = t('vMap', { mean: fmt(aided.mean), max: fmt(aided.max) });
    verdict.append(line);
  }
  if (result.rtk.length) {
    const line = document.createElement('small');
    line.style.cssText = `color:${RTK_COLORS.fix};font-weight:700`;
    const wrong = result.rtk.filter((level) => Math.round(level.wrongRate * 100));
    line.textContent = t('vRtk', { shares: rtkShares() })
      + (wrong.length ? t('vRtkWrong', { list: rtkShares(wrong, 'wrongRate') }) : '');
    verdict.append(line);
  }
  for (const el of $$('[data-map]')) el.hidden = !result.map?.stats;
  $('#chart-box').hidden = !stats;
  if (stats) drawErrorChart($('#chart'), result.fixes, { duration: result.duration, at: result.truth[at].s, map: shownMap()?.fixes, rtk: result.rtk.map(({ key, cells }) => ({ label: t(key), cells })) });
}

function drawFiles() {
  const table = $('#files');
  table.replaceChildren();
  if (!result) return;
  for (const [i, f] of result.outputs.entries()) {
    const row = table.insertRow();
    row.insertCell().textContent = t(f.label);
    const mb = f.blob.size / 1e6;
    const button = document.createElement('button');
    button.type = 'button';
    button.className = i ? 'btn' : 'btn primary';
    button.style.whiteSpace = 'nowrap';
    button.dataset.file = f.name;
    button.title = f.name;
    button.textContent = `⬇ ${mb >= 1 ? `${mb.toFixed(0)} MB` : `${Math.max(1, Math.round(f.blob.size / 1e3))} kB`}`;
    button.onclick = () => save(f);
    row.insertCell().append(button);
  }
  $('#cmdline').textContent = result.commands;
}

function save({ name, blob }) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 60000);
}

function draw() {
  drawMap();
  drawPanel();
  saveState();
}

/** The settings changed: what was made no longer belongs to them. */
function changed() {
  setPlaying(false);
  result = null;
  for (const li of $$('#steps li')) li.className = '';
  if (grid) status(withSignal() ? 'readyIq' : 'ready');
  drawFiles();
  draw();
}

function setPlaying(on) {
  clearInterval(timer);
  timer = null;
  if (on && result) {
    if (at >= result.truth.length - 1) at = 0;
    timer = setInterval(() => {
      if (!result || at >= result.truth.length - 1) setPlaying(false);
      else at += 1;
      drawMap();
      drawPanel();
    }, 100); // the truth is every 0.1 s: real time
  }
  $('#play').textContent = t(timer ? 'pause' : 'play');
}

async function ensureFile(name) {
  if (!files.has(name)) files.set(name, await sample(name));
}

function setBusy(on) {
  busy = on;
  for (const el of $$('#form select, #form input')) el.disabled = on;
  drawPanel();
}

async function loadPlace() {
  setBusy(true);
  try {
    grid = grids.get(state.spot) || null;
    if (!grid) {
      status('loading', { place: spotName() });
      await ensureFile(SKY_NAV);
      await ensureFile(SKY_SPOTS[state.spot].file);
      const out = (await run(buildCityVisibilityCommand({ spot: state.spot }), files)).outputs;
      grid = parseCityGrid(text(out.get(`${state.spot}_sky.json`)));
      grids.set(state.spot, grid);
    }
    status(withSignal() ? 'readyIq' : 'ready');
  } catch (error) {
    status('failed', { msg: error.message }, true);
  } finally {
    setBusy(false);
    draw();
  }
}

async function make() {
  if (busy || !grid || !routeReady()) return;
  changed();
  setBusy(true);
  const started = performance.now();
  const step = (name, look) => { $(`#steps [data-step="${name}"]`).className = look; };
  const steps = async (name, cmd, options) => {
    step(name, 'running');
    const r = await run(cmd, files, options);
    step(name, 'done');
    return r;
  };
  try {
    const spot = SKY_SPOTS[state.spot];
    const time = grid.times[timeIndexForHour(grid, state.hour, spot.tz)];
    const job = buildCityTrackCommand({ spot: state.spot, route: routeOf(), start: time.utc.slice(0, 16) });
    files.set(job.csvName, new Blob([job.csv]));
    const track = JSON.parse(text((await steps('route', job.command)).outputs.get(`${state.spot}_track.json`)));
    const prns = [...new Set(track.points.flatMap((p) => p.sky[0].satellites.map((s) => s.id)))]
      .filter((id) => 'GJEC'.includes(id[0]));
    // The capture starts 0.5 s before the 6 s subframe the receiver needs.
    const start = { week: time.week, tow: time.tow - 0.5 };
    const cmds = buildSimulatorCommands({
      spot: state.spot, points: track.points.map((p) => [p.lat, p.lon, p.antenna_up_m]), ...start, prns,
      speed: state.speed / 3.6, seconds: state.seconds, interference: state.interference, jamJs: state.jam, qzss: state.qzss, galileo: state.galileo, beidou: state.beidou, openSky: state.open, rtk: state.rtk, iq: state.iq,
    });
    files.set(cmds.csvName, new Blob([cmds.csv]));
    const sim = await steps('sim', cmds.sim);
    let iq = null;
    let rx = sim;
    if (cmds.rx) {
      iq = new Blob([sim.outputs.get('sim.bin')], { type: 'application/octet-stream' });
      files.set('sim.bin', iq);
      rx = await steps('rx', cmds.rx, { okCodes: [0, 2] }); // 2: no satellite received
    }
    const obs = new Blob([rx.outputs.get('sim.obs')]);
    files.set('sim.obs', obs);
    let pos = null;
    if (rx.exitCode === 0) {
      // Exit code 1 also stands for "no valid solutions", an outcome here.
      const spp = await steps('spp', cmds.spp, { okCodes: [0, 1] });
      pos = spp.exitCode === 0 ? spp.outputs.get('sim.pos') : null;
    }
    step('spp', 'done');
    // Without a fix the filter would start from the place's own coordinates.
    const mapRun = pos && cmds.map ? await steps('map', cmds.map, { okCodes: [0, 1] }) : null;
    const mapPos = mapRun?.exitCode === 0 ? mapRun.outputs.get('sim_map.pos') : null;
    let baseObs = null;
    let rtkRuns = [];
    if (cmds.rtk) {
      step('rtk', 'running');
      const cores = Math.max(2, Math.min(6, navigator.hardwareConcurrency || 4));
      const { base, levels } = cmds.rtk;
      await inTurn([base, ...levels.map((level) => level.rover).filter(Boolean)].map((cmd) => async () => {
        for (const [out, data] of (await run(cmd, files)).outputs) files.set(out, new Blob([data]));
      }), cores);
      baseObs = files.get(base.outputs[0]);
      rtkRuns = await inTurn(rx.exitCode ? [] : levels.flatMap((level) => level.solves).map((solve) => async () => {
        const solved = await run(solve, files, { okCodes: [0, 1] });
        return solved.exitCode === 0 ? solved.outputs.get(solve.outputs[0]) : null;
      }), cores);
      step('rtk', 'done');
    }
    const truth = parseTruthCsv(text(sim.outputs.get('sim_truth.csv')), grid);
    const { fixes, stats } = compareTracks(truth, pos && parseSolution('sim.pos', text(pos)), start, grid);
    const map = mapPos ? compareTracks(truth, parseSolution('sim_map.pos', text(mapPos)), start, grid) : null;
    const rtk = (cmds.rtk?.levels || []).map((level, l) => {
      const runs = level.solves.map((_, i) => rtkRuns[l * level.solves.length + i]);
      const tracks = runs.map((p) => compareTracks(truth, p && parseSolution('sim_rtk.pos', text(p)), start, grid).fixes);
      return { key: `rtk${l + 1}`, pos: runs[0], obs: level.rover && files.get(level.rover.outputs[0]), ...rtkStats(tracks, Math.round(cmds.duration / SIM_INTERVAL_S), SIM_INTERVAL_S, level.rover ? 0 : 1) };
    });
    const name = `gnss-sim-${state.spot}-${String(state.hour).padStart(2, '0')}h${state.qzss ? '-qzss' : ''}${state.galileo ? '-galileo' : ''}${state.beidou ? '-beidou' : ''}${state.open ? '-open' : ''}${state.interference ? `-${state.interference}` : ''}`;
    const utc = new Date(Date.parse(time.utc) - 500).toISOString();
    const meta = sigmfMeta({ description: `${t('sigmf', { signals: signals() })}: ${spot.en}, ${state.speed} km/h, seed 1. ${cmds.sim.commandLine}`, utc });
    result = {
      duration: cmds.duration,
      truth,
      fixes,
      stats,
      map,
      rtk,
      iq: Boolean(iq),
      sats: JSON.parse(text(sim.outputs.get('sim_summary.json'))).satellites.length,
      commands: [cmds.sim, ...(cmds.rx ? [cmds.rx] : []), cmds.spp, ...(mapPos ? [cmds.map] : []), ...(cmds.rtk ? [cmds.rtk.base, ...cmds.rtk.levels.flatMap((level) => [...(level.rover ? [level.rover] : []), ...level.solves])] : [])].map((c) => c.commandLine).join('\n'),
      outputs: [
        ...(iq ? [
          { label: 'fIq', name: `${name}.sigmf-data`, blob: iq },
          { label: 'fMeta', name: `${name}.sigmf-meta`, blob: new Blob([`${JSON.stringify(meta, null, 2)}\n`]) },
        ] : []),
        ...(iq && cmds.duration >= SIM_ORBIT_SECONDS && state.open && !state.interference
          ? [{ label: 'fSdr', name: `${name}-gnss-sdr.conf`, blob: new Blob([gnssSdrConfig({ fileName: `${name}.sigmf-data`, galileo: state.galileo })]) }] : []),
        { label: 'fObs', name: `${name}.obs`, blob: obs },
        ...rtk.flatMap((level, l) => (level.obs && l ? [{ label: `fObs${l + 1}`, name: `${name}-${l + 1}band.obs`, blob: level.obs }] : [])),
        { label: 'fTruth', name: `${name}-truth.csv`, blob: new Blob([sim.outputs.get('sim_truth.csv')]) },
        { label: 'fNav', name: SKY_NAV, blob: files.get(SKY_NAV) },
        ...(pos ? [{ label: 'fPos', name: `${name}.pos`, blob: new Blob([pos]) }] : []),
        ...(mapPos ? [{ label: 'fMap', name: `${name}-map.pos`, blob: new Blob([mapPos]) }] : []),
        ...(baseObs ? [{ label: 'fBase', name: `${name}-base.obs`, blob: baseObs }] : []),
        ...(rtk.at(-1)?.pos ? [{ label: 'fRtk', name: `${name}-rtk.pos`, blob: new Blob([rtk.at(-1).pos]) }] : []),
        { label: 'fJson', name: `${name}.json`, blob: new Blob([sim.outputs.get('sim_summary.json')]) },
        { label: 'fRoute', name: cmds.csvName, blob: new Blob([cmds.csv]) },
      ],
    };
    at = 0;
    drawFiles();
    status('done', { s: Math.round((performance.now() - started) / 1000) });
  } catch (error) {
    for (const li of $$('#steps li.running')) li.className = '';
    if (/enters a building/.test(error.message)) status('indoor', {}, true);
    else status('failed', { msg: error.message }, true);
  } finally {
    files.delete('sim.bin');
    setBusy(false);
    draw();
    if (result) setPlaying(true);
  }
}

function card() {
  const { stats } = result;
  const option = $('#interference').selectedOptions[0];
  return shareCard({
    title: t('cardTitle', { place: spotName() }),
    subtitle: t('cardSub', { speed: state.speed, s: result.duration, int: state.interference ? option.textContent : signals() }),
    main: $('#map'),
    lines: [
      stats ? t('cardLine', { mean: fmt(stats.mean), max: fmt(stats.max) }) : t('cardNone'),
      ...(shownMap() ? [t('cardMap', { mean: fmt(result.map.stats.mean), max: fmt(result.map.stats.max) })] : []),
      ...(result.rtk.length ? [t('cardRtk', { shares: rtkShares() })] : []),
    ],
    credits: t(SKY_SPOTS[state.spot].source === 'osm' ? 'cardOsm' : 'cardPlateau'),
    accent: '#22c55e',
  });
}

// ---------------------------------------------------------------- boot
const hash = readHash();
setupLanguage(I18N, hash.lang);
for (const [key, spot] of Object.entries(SKY_SPOTS)) $('#spot').append(new Option(spot[currentLang()], key));
for (let h = 0; h < 24; h += 1) $('#hour').append(new Option(`${String(h).padStart(2, '0')}:00`, String(h)));
const within = (value, list, fallback) => (list.includes(Number(value)) ? Number(value) : fallback);
if (SKY_SPOTS[hash.spot]) state.spot = hash.spot;
if (/^\d+$/.test(hash.h || '')) state.hour = Math.min(23, Number(hash.h));
state.speed = within(hash.v, SPEEDS, state.speed);
state.seconds = within(hash.s, SECONDS.filter((v) => v <= SIM_MAX_SECONDS), state.seconds);
if (SIM_INTERFERENCE.includes(hash.x)) state.interference = hash.x;
if (/^\d+$/.test(hash.js || '')) state.jam = Math.min(50, Math.max(10, Number(hash.js)));
state.qzss = hash.q === '1';
state.galileo = hash.e === '1';
state.beidou = hash.c === '1';
state.rtk = hash.k === '1';
state.iq = hash.i === '1';
state.open = hash.o === '1';
if (hash.r) {
  const route = hash.r.split(';').map((p) => p.split(',').map(Number));
  if (route.length >= 2 && route.length <= 50 && route.every((p) => p.length === 2 && p.every(Number.isFinite))) state.route = route;
}
const controls = { spot: String, hour: Number, speed: Number, seconds: Number, interference: String, jam: Number };
for (const [key, type] of Object.entries(controls)) {
  const el = $(`#${key}`);
  el.value = String(state[key]);
  el.addEventListener(key === 'jam' ? 'input' : 'change', () => {
    state[key] = type(el.value);
    if (key === 'spot') {
      state.route = null;
      grid = null;
    }
    changed();
    if (key === 'spot') loadPlace();
  });
}
for (const key of ['qzss', 'galileo', 'beidou', 'rtk', 'iq', 'open']) {
  $(`#${key}`).checked = state[key];
  $(`#${key}`).onchange = () => { state[key] = $(`#${key}`).checked; changed(); };
}
$('#form').onsubmit = (event) => event.preventDefault();
for (const button of $$('[data-lang]')) {
  button.onclick = () => {
    setLanguage(button.dataset.lang);
    for (const option of $$('#spot option')) option.textContent = SKY_SPOTS[option.value][currentLang()];
    if (message) status(...message);
    drawFiles();
    draw();
  };
}
$('#map').addEventListener('click', (event) => {
  if (!grid || !mapTransform || busy) return;
  const rect = event.target.getBoundingClientRect();
  const [e, n] = mapTransform.toLocal(event.clientX - rect.left, event.clientY - rect.top);
  if (Math.hypot(e, n) > grid.radius_m) return;
  // A tap after a run, or on the demo route, starts a new route.
  state.route = [...(result ? [] : state.route || []), toLatLon(grid, e, n)].slice(0, 50);
  changed();
});
$('#undo').onclick = () => {
  if (!state.route) return;
  state.route = state.route.length > 1 ? state.route.slice(0, -1) : null;
  changed();
};
$('#demo').onclick = () => { state.route = null; changed(); };
$('#run').onclick = () => make();
$('#rtk-level').value = '2';
$('#rtk-level').onchange = () => drawMap();
$('#show-map').onchange = () => { drawMap(); drawPanel(); };
$('#play').onclick = () => setPlaying(!timer);
$('#pos').oninput = () => { setPlaying(false); at = Number($('#pos').value); drawMap(); drawPanel(); };
$('#save-png').onclick = () => result && downloadCanvas(card(), `gnss-sim-${state.spot}.png`);
$('#copy-link').onclick = async () => {
  if (await copyLink()) {
    $('#copy-link').textContent = t('copied');
    setTimeout(() => { $('#copy-link').textContent = t('copyLink'); }, 1500);
  }
};
window.addEventListener('resize', () => draw());

(async () => {
  if (!(await engineAvailable())) {
    status('noEngine', {}, true);
    return;
  }
  await loadPlace();
})();
