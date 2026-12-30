// Street-level GNSS visibility map page (sky.html, docs/city_visibility.md).

import { buildCityVisibilityCommand, SKY_NAV, SKY_SPOTS } from './commands.js';
import {
  $, $$, copyLink, currentLang, downloadCanvas, engineAvailable, newTileLayer, postIntent, readHash, run, sample, setLanguage,
  setupLanguage, shareCard, t, text, tileAttribution, tilePainter, writeHash,
} from './showcase.js';
import {
  bestAndWorst, cellIndex, drawDayBars, drawPointSky, drawSkyMap, localClock, LOS_CLASSES, losClass, losRange, parseCityGrid, parseCityPoint,
  PDOP_CLASSES, timeIndexForHour, timeStats, toLatLon, toLocal,
} from './skymap.js';

const I18N = {
  ja: {
    pageTitle: 'ビル街の衛星見え方マップ | libgnss++',
    navProp: '電波伝搬シミュレーター',
    navSpoof: 'GPSスプーフィング実験',
    navLog: 'ログの妨害チェック',
    navSim: '信号シミュレータ', navAttitude: '車の姿勢3Dビューア', navAntennas: 'ドローンの傾き当て', navDrone: 'ドローンの姿勢計算', navGui: 'フル機能GUI',
    navDocs: '仕組み',
    title: 'ビル街の衛星見え方マップ',
    lead: '渋谷・西新宿・丸の内・梅田、そしてニューヨーク・ロンドン・香港・シンガポールの路上で、ビルに遮られずに見える測位衛星はいくつ？ 3D都市モデル PLATEAU（日本）と OpenStreetMap（海外）の建物と実際の衛星軌道から、現地時刻で1時間ごとに計算します。計算はすべてこのブラウザの中（WebAssembly）で行います。',
    place: '場所',
    metric: '表示',
    metricLos: '見える衛星の数',
    metricPdop: 'PDOP（精度劣化度）',
    background: '背景',
    bgNone: '建物のみ（通信なし）',
    bgPhoto: '地理院 航空写真',
    bgStd: '地理院 地図',
    play: '▶ 再生',
    pause: '❚❚ 停止',
    pointTitle: '地図をタップ：その地点から見た空',
    pointHint: '地図の道路をタップしてください',
    skyKey: '塗り：見える　×：ビルで遮られる　灰色：ビル',
    dayTitle: 'この場所の1日',
    savePng: '画像を保存',
    copyLink: 'リンクをコピー',
    copied: 'コピーしました',
    post: 'Xでポスト',
    ownNav: '自分のRINEX NAVを使う',
    cmdTitle: '同じ計算をコマンドラインで',
    loading: '{place} の 24 時間を計算中…',
    loadingSamples: 'データを読み込み中…',
    ready: '{place}：上空の衛星 {sats} 機、路上の {cells} 地点',
    noEngine: 'WebAssembly のツールが見つかりません（wasm/README.md を参照してビルドしてください）。',
    failed: '失敗しました：{msg}',
    computingPoint: 'この地点の空を計算中…',
    pointIndoor: 'そこは建物の中です',
    pointLine: '見える衛星 {los} / {sats} 機',
    statPdop: 'PDOP',
    statClass: '見え方',
    statPlace: '地点',
    dayBest: 'いちばん見える時刻',
    dayWorst: 'いちばん見えない時刻',
    dayNoFix: '測位できない路上（4機未満）',
    dayMean: '路上の平均',
    meanLine: '{n} 機（{pct}%）',
    pdopNone: '計算不可',
    method: 'このブラウザで計算しています：C++ のツール gnss city-visibility を WebAssembly にしたもので、建物の輪郭と高さ（PLATEAU LOD1、または OpenStreetMap の輪郭を高さ・階数で立ち上げたもの）から路上 5 m 間隔の各地点でスカイライン（各方位で建物が空を隠す仰角）を求め、GPS・GLONASS・Galileo・BeiDou・みちびきの衛星がそれより上にあるかを判定します。PDOP は見えている衛星だけで、衛星システムごとの受信機時計を推定する前提で計算しています。',
    caveat: '計算の前提：衛星の配置は同梱した 2024-07-23 の放送暦です（GPS は約1恒星日で同じ空に戻り、毎日約4分ずつ早まります。別の日は「自分のRINEX NAVを使う」で読み込めます）。建物は LOD1 の箱形で、看板・樹木・高架は含みません。ビルの反射で届く NLOS 信号は「見えない」として数えています。アンテナは地面から 1.5 m です。',
    credits: '建物：国土交通省 Project PLATEAU（3D都市モデル 千代田区・渋谷区・新宿区・大阪市、CC BY 4.0）を加工して作成（日本）、© OpenStreetMap contributors（ODbL、ニューヨーク・ロンドン・香港・シンガポール）。衛星軌道：IGS 放送暦。計算：libgnss++。',
    creditsPlateau: '出典：国土交通省 Project PLATEAU（3D都市モデル、CC BY 4.0）を加工して作成。衛星軌道：IGS 放送暦。計算：libgnss++。',
    creditsOsm: '建物：© OpenStreetMap contributors（ODbL）の輪郭と高さから作成。衛星軌道：IGS 放送暦。計算：libgnss++。',
    modelPlateau: 'PLATEAU 3D都市モデル',
    modelOsm: 'OpenStreetMap の建物',

    cardSub: '{date} {clock}（{tz}）・{model} × 実際の衛星軌道',
    cardTitle: '{place} の衛星の見え方',
    cardLine1: '路上の平均：見える衛星 {n} 機',
    cardLine2: '測位できない路上：{pct}%',
    cardLine3: 'いちばん見える {best} / 見えない {worst}',
    cardPoint: '●地点：{los}/{sats} 機・PDOP {pdop}',
    postText: '{place} の {clock}、ビルに遮られずに見える測位衛星は路上の平均で {n} 機。{model}で計算する「ビル街の衛星見え方マップ」 #GNSS{tag}',
    navName: '衛星：{name}',
  },
  en: {
    pageTitle: 'GNSS visibility map for the street | libgnss++',
    navProp: 'Radio propagation',
    navSpoof: 'GPS spoofing demo',
    navLog: 'Check your log',
    navSim: 'Signal simulator', navAttitude: 'Car attitude in 3D', navAntennas: 'Drone attitude from waves', navDrone: 'Drone attitude solver', navGui: 'Full GUI',
    navDocs: 'How it works',
    title: 'Street-level GNSS visibility map',
    lead: 'How many navigation satellites can you see from the street in Shibuya, Shinjuku, Marunouchi, Umeda, New York, London, Hong Kong or Singapore, past the buildings, hour by hour in local time? Real satellite orbits against the buildings of the PLATEAU 3D city model (Japan) and OpenStreetMap (elsewhere), computed right here in your browser (WebAssembly).',
    place: 'Place',
    metric: 'Show',
    metricLos: 'Satellites in view',
    metricPdop: 'PDOP',
    background: 'Map',
    bgNone: 'Buildings only (offline)',
    bgPhoto: 'GSI aerial photo',
    bgStd: 'GSI map',
    play: '▶ Play',
    pause: '❚❚ Pause',
    pointTitle: 'Tap the map: the sky from that spot',
    pointHint: 'Tap a street on the map',
    skyKey: 'filled: in view · ×: behind a building · grey: buildings',
    dayTitle: 'The day here',
    savePng: 'Save image',
    copyLink: 'Copy link',
    copied: 'Copied',
    post: 'Post on X',
    ownNav: 'Use my RINEX NAV',
    cmdTitle: 'The same run on the command line',
    loading: 'Computing 24 hours over {place}…',
    loadingSamples: 'Loading data…',
    ready: '{place}: {sats} satellites above, {cells} street points',
    noEngine: 'The WebAssembly tools were not found next to this page (build them, see wasm/README.md).',
    failed: 'Failed: {msg}',
    computingPoint: 'Computing the sky here…',
    pointIndoor: 'That is inside a building',
    pointLine: '{los} of {sats} satellites in view',
    statPdop: 'PDOP',
    statClass: 'Visibility',
    statPlace: 'Spot',
    dayBest: 'Best hour',
    dayWorst: 'Worst hour',
    dayNoFix: 'Street with no fix (< 4)',
    dayMean: 'Street average',
    meanLine: '{n} satellites ({pct}%)',
    pdopNone: 'none',
    method: 'Computed in your browser by the C++ tool gnss city-visibility, compiled to WebAssembly: from the building outlines (PLATEAU LOD1, or OpenStreetMap outlines raised to their height or storeys) it finds, at every street point 5 m apart, the skyline (the elevation the buildings hide in each direction), and counts the GPS, GLONASS, Galileo, BeiDou and QZSS satellites above it. PDOP uses the satellites in view only, with one receiver clock per constellation.',
    caveat: 'Assumptions: the satellites are the bundled broadcast ephemerides of 2024-07-23 (GPS repeats its sky every sidereal day, about 4 minutes earlier each day; load your own RINEX NAV for another day). Buildings are LOD1 blocks without signs, trees or elevated roads. Signals that only arrive reflected (NLOS) count as not in view. The antenna is 1.5 m above the ground.',
    credits: 'Buildings: Project PLATEAU, MLIT (Chiyoda, Shibuya, Shinjuku and Osaka 3D city models, CC BY 4.0), modified (Japan); © OpenStreetMap contributors, ODbL (New York, London, Hong Kong, Singapore). Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    creditsPlateau: 'Buildings: Project PLATEAU, MLIT (3D city models, CC BY 4.0), modified. Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    creditsOsm: 'Buildings: © OpenStreetMap contributors (ODbL), outlines and heights. Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    modelPlateau: 'PLATEAU 3D city model',
    modelOsm: 'OpenStreetMap buildings',

    cardSub: '{date} {clock} {tz} · {model} × real satellite orbits',
    cardTitle: 'Satellites in view at {place}',
    cardLine1: 'Street average: {n} satellites in view',
    cardLine2: 'Street with no fix: {pct}%',
    cardLine3: 'Best {best} / worst {worst}',
    cardPoint: '● spot: {los}/{sats} · PDOP {pdop}',
    postText: 'At {clock} in {place}, a phone on the street sees {n} navigation satellites past the buildings on average. GNSS visibility map from the {model} #GNSS{tag}',
    navName: 'Satellites: {name}',
  },
};

const state = {
  spot: 'shibuya', hour: 12, metric: 'los', bg: 'none', point: null, playing: null,
};
const files = new Map();
/** The place's local time and where its buildings come from. */
const spotTz = () => SKY_SPOTS[state.spot].tz;
const clock = (utc) => localClock(utc, spotTz());
const osmSpot = () => SKY_SPOTS[state.spot].source === 'osm';
const spotWords = () => ({
  tz: SKY_SPOTS[state.spot].tzName, model: t(osmSpot() ? 'modelOsm' : 'modelPlateau'), tag: osmSpot() ? ' #OpenStreetMap' : ' #PLATEAU',
});
const grids = new Map(); // spot -> parsed grid (for the current NAV)
let navName = SKY_NAV;
let grid = null;
let pointData = null;
let transform = null;
let busy = false;

const tiles = newTileLayer(() => draw());

function status(message, error = false) {
  const el = $('#status');
  el.textContent = message;
  el.classList.toggle('error', error);
}

function spotName(key = state.spot) {
  return SKY_SPOTS[key][currentLang()];
}

function k() {
  return grid ? timeIndexForHour(grid, state.hour, spotTz()) : 0;
}

function saveState() {
  writeHash({
    spot: state.spot,
    h: state.hour,
    m: state.metric === 'los' ? '' : state.metric,
    bg: state.bg === 'none' ? '' : state.bg,
    p: state.point ? state.point.map((v) => v.toFixed(6)).join(',') : '',
    lang: currentLang(),
  });
  $('#post').href = postIntent(postText());
}

function postText() {
  if (!grid) return '';
  const s = timeStats(grid)[k()];
  return t('postText', { ...spotWords(), place: spotName(), clock: clock(grid.times[k()].utc), n: s.meanLos.toFixed(1) });
}

function legend() {
  const el = $('#legend');
  const lang = currentLang();
  const classes = state.metric === 'pdop' ? PDOP_CLASSES : LOS_CLASSES;
  el.replaceChildren(...classes.map((c, i) => {
    const span = document.createElement('span');
    const swatch = document.createElement('i');
    swatch.style.background = c.color;
    let label = c[lang];
    if (state.metric === 'los') label += ` (${losRange(i)})`;
    span.append(swatch, label);
    return span;
  }));
}

function draw() {
  if (!grid) return;
  const step = k();
  $('#clock').textContent = `${clock(grid.times[step].utc)} ${SKY_SPOTS[state.spot].tzName}`;
  const painter = tilePainter(tiles, state.bg, [grid.center.lat, grid.center.lon, grid.center.ground_height_m || 0]);
  const point = state.point ? toLocal(grid, ...state.point) : null;
  transform = drawSkyMap($('#map'), grid, step, { metric: state.metric, point, tiles: painter });
  $('#tile-credit').textContent = painter ? tileAttribution(state.bg) : '';

  const stats = timeStats(grid);
  drawDayBars($('#bars'), stats, step, { offsetHours: spotTz() });
  const { best, worst } = bestAndWorst(stats);
  const s = stats[step];
  const row = (label, value) => `<dt>${label}</dt><dd>${value}</dd>`;
  $('#day-stats').innerHTML = row(t('dayMean'), t('meanLine', { n: s.meanLos.toFixed(1), pct: Math.round(100 * s.losFraction) }))
    + row(t('dayNoFix'), `${Math.round(100 * s.noFixShare)}%`)
    + row(t('dayBest'), `${clock(stats[best].utc)} (${Math.round(100 * stats[best].losFraction)}%)`)
    + row(t('dayWorst'), `${clock(stats[worst].utc)} (${Math.round(100 * stats[worst].losFraction)}%)`);

  if (pointData) {
    drawPointSky($('#sky'), pointData, step);
    const e = pointData.sky[step];
    if (pointData.indoor) {
      $('#point-headline').textContent = t('pointIndoor');
      $('#point-stats').innerHTML = '';
    } else {
      $('#point-headline').textContent = t('pointLine', { los: e.los, sats: e.satellites.length });
      const cls = losClass(e.los);
      $('#point-stats').innerHTML = row(t('statClass'), `<span style="color:${cls.color}">■</span> ${cls[currentLang()]}`)
        + row(t('statPdop'), e.pdop > 0 ? e.pdop.toFixed(1) : t('pdopNone'))
        + row(t('statPlace'), `${pointData.lat.toFixed(5)}, ${pointData.lon.toFixed(5)}`);
    }
  } else {
    const c = $('#sky');
    c.getContext('2d').clearRect(0, 0, c.width, c.height);
    $('#point-headline').textContent = t('pointHint');
    $('#point-stats').innerHTML = '';
  }
  saveState();
}

async function loadGrid() {
  const spot = SKY_SPOTS[state.spot];
  if (grids.has(state.spot)) {
    grid = grids.get(state.spot);
    return;
  }
  busy = true;
  try {
    status(t('loadingSamples'));
    if (!files.has(SKY_NAV)) files.set(SKY_NAV, await sample(SKY_NAV));
    if (!files.has(spot.file)) files.set(spot.file, await sample(spot.file));
    status(t('loading', { place: spotName() }));
    const cmd = buildCityVisibilityCommand({ spot: state.spot, nav: navName });
    $('#cmdline').textContent = cmd.commandLine;
    const result = await run(cmd, files);
    const parsed = parseCityGrid(text(result.outputs.get(`${state.spot}_sky.json`)));
    grids.set(state.spot, parsed);
    grid = parsed;
    status(t('ready', { place: spotName(), sats: grid.times[k()].satellites, cells: grid.open_cells })
      + (navName === SKY_NAV ? '' : ` · ${t('navName', { name: navName })}`));
  } finally {
    busy = false;
  }
}

async function loadPoint() {
  pointData = null;
  if (!state.point || !grid) return;
  const [e, n] = toLocal(grid, ...state.point);
  if (cellIndex(grid, e, n) < 0 || Math.hypot(e, n) > grid.radius_m) {
    state.point = null;
    return;
  }
  $('#point-headline').textContent = t('computingPoint');
  const cmd = buildCityVisibilityCommand({ spot: state.spot, nav: navName, point: state.point });
  const result = await run(cmd, files);
  pointData = parseCityPoint(text(result.outputs.get(`${state.spot}_point.json`)));
}

async function refresh({ point = true } = {}) {
  try {
    await loadGrid();
    draw();
    if (point) {
      await loadPoint();
      draw();
    }
  } catch (error) {
    status(t('failed', { msg: error.message }), true);
  }
}

function setPlaying(on) {
  clearInterval(state.playing);
  state.playing = on ? setInterval(() => {
    state.hour = (state.hour + 1) % 24;
    $('#hour').value = state.hour;
    draw();
  }, 800) : null;
  $('#play').textContent = t(on ? 'pause' : 'play');
}

function card() {
  const step = k();
  const stats = timeStats(grid);
  const { best, worst } = bestAndWorst(stats);
  const s = stats[step];
  const date = grid.times[step].utc.slice(0, 10);
  const lines = [
    t('cardLine1', { n: s.meanLos.toFixed(1) }),
    t('cardLine2', { pct: Math.round(100 * s.noFixShare) }),
    t('cardLine3', { best: clock(stats[best].utc), worst: clock(stats[worst].utc) }),
  ];
  if (pointData && !pointData.indoor) {
    const e = pointData.sky[step];
    lines.push(t('cardPoint', { los: e.los, sats: e.satellites.length, pdop: e.pdop > 0 ? e.pdop.toFixed(1) : '-' }));
  }
  return shareCard({
    title: t('cardTitle', { place: spotName() }),
    subtitle: t('cardSub', { ...spotWords(), date, clock: clock(grid.times[step].utc) }),
    main: $('#map'),
    side: pointData ? $('#sky') : null,
    lines,
    credits: `${t(osmSpot() ? 'creditsOsm' : 'creditsPlateau')}${state.bg !== 'none' ? ` ${tileAttribution(state.bg)}` : ''}`,
  });
}

// ---------------------------------------------------------------- boot
const hash = readHash();
setupLanguage(I18N, hash.lang);
for (const [key, spot] of Object.entries(SKY_SPOTS)) {
  const option = document.createElement('option');
  option.value = key;
  option.textContent = spot[currentLang()];
  $('#spot').append(option);
}
function relabelSpots() {
  for (const option of $$('#spot option')) option.textContent = SKY_SPOTS[option.value][currentLang()];
}
if (SKY_SPOTS[hash.spot]) state.spot = hash.spot;
if (/^\d+$/.test(hash.h || '')) state.hour = Math.min(23, Number(hash.h));
if (hash.m === 'pdop') state.metric = 'pdop';
if (['gsi-photo', 'gsi-std', 'osm'].includes(hash.bg)) state.bg = hash.bg;
if (hash.p) {
  const [lat, lon] = hash.p.split(',').map(Number);
  if (Number.isFinite(lat) && Number.isFinite(lon)) state.point = [lat, lon];
}
$('#spot').value = state.spot;
$('#hour').value = state.hour;
$('#metric').value = state.metric;
$('#bg').value = state.bg;
legend();

for (const button of $$('[data-lang]')) {
  button.onclick = () => {
    setLanguage(button.dataset.lang);
    relabelSpots();
    legend();
    setPlaying(Boolean(state.playing));
    draw();
  };
}
$('#spot').onchange = () => {
  state.spot = $('#spot').value;
  state.point = null;
  pointData = null;
  refresh();
};
$('#hour').oninput = () => { state.hour = Number($('#hour').value); draw(); };
$('#metric').onchange = () => { state.metric = $('#metric').value; legend(); draw(); };
$('#bg').onchange = () => { state.bg = $('#bg').value; draw(); };
$('#play').onclick = () => setPlaying(!state.playing);
$('#map').addEventListener('click', (event) => {
  if (!grid || !transform || busy) return;
  const rect = event.target.getBoundingClientRect();
  const [e, n] = transform.toLocal(event.clientX - rect.left, event.clientY - rect.top);
  if (Math.hypot(e, n) > grid.radius_m) return;
  state.point = toLatLon(grid, e, n);
  draw();
  loadPoint().then(draw).catch((error) => status(t('failed', { msg: error.message }), true));
});
$('#save-png').onclick = () => grid && downloadCanvas(card(), `gnss-sky-${state.spot}-${String(state.hour).padStart(2, '0')}.png`);
$('#copy-link').onclick = async () => {
  if (await copyLink()) {
    $('#copy-link').textContent = t('copied');
    setTimeout(() => { $('#copy-link').textContent = t('copyLink'); }, 1500);
  }
};
$('#nav-file').onchange = async (event) => {
  const file = event.target.files[0];
  if (!file) return;
  navName = file.name.replace(/[^\w.-]/g, '_');
  files.set(navName, file);
  grids.clear();
  await refresh();
};
window.addEventListener('resize', () => draw());

(async () => {
  if (!(await engineAvailable())) {
    status(t('noEngine'), true);
    return;
  }
  await refresh();
})();
