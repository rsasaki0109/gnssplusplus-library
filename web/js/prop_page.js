// GNSS radio propagation page (prop.html, docs/city_propagation.md).

import { buildCityVisibilityCommand, buildPropagationCommands, SKY_NAV, SKY_SPOTS } from './commands.js';
import { parseSolution } from './formats.js';
import { enuFrame } from './geo.js';
import {
  $, $$, copyLink, currentLang, downloadCanvas, engineAvailable, postIntent, readHash, run, sample, setLanguage,
  setupLanguage, shareCard, t, text, writeHash,
} from './showcase.js';
import {
  cellIndex, drawSkyMap, localClock, parseCityGrid, parseCityPoint, SYSTEM_COLORS, timeIndexForHour, toLatLon, toLocal,
} from './skymap.js';
import {
  drawErrorBars, drawScene, errorSeries, localScene, nlosError, satellitesFor, STATE_COLORS, stateCounts,
} from './propview.js';

const I18N = {
  ja: {
    pageTitle: 'ビル街の GNSS 電波伝搬シミュレーター | libgnss++',
    navSky: 'GNSS天気予報',
    navSpoof: 'GPSスプーフィング実験',
    navGui: 'フル機能GUI',
    navDocs: '仕組み',
    title: 'ビル街の GNSS 電波伝搬シミュレーター',
    lead: '衛星からの電波は、ビルの谷間でまっすぐ届く・壁で跳ね返って届く・遮られて届かない、のどれ？ 3D都市モデル PLATEAU（日本）や OpenStreetMap（ニューヨーク・ロンドン・香港・シンガポール）の建物で全衛星の電波をレイトレースし、反射波で位置が何メートルずれるかを計算します。GPS 信号の生成から受信機まで、全部このブラウザの中（WebAssembly）で動きます。',
    place: '場所',
    systems: '衛星',
    sysAll: '全部（GPS・GLONASS・Galileo・BeiDou・みちびき）',
    sysGps: 'GPS のみ',
    echoes: '直接波の反射も表示',
    play: '▶ 再生',
    pause: '❚❚ 停止',
    keyLos: '直接届く',
    keyNlos: '反射波だけ届く（NLOS）',
    keyBlocked: '遮られる',
    keyError: '測位結果の位置',
    dragHint: 'ドラッグで回転・ホイールで拡大',
    mapTitle: '地図をタップしてアンテナを移動',
    dayTitle: 'この地点の位置ずれ（1時間ごと）',
    checkTitle: '信号レベルで確かめる',
    checkLead: 'この建物で GPS L1 C/A の電波をレイトレースして I/Q 信号を作り、ソフトウェア受信機で受信して、ふつうの測位と 3D 地図を使う測位を比べます。',
    checkRun: '実行（15秒ほど）',
    running: '実行中…',
    stepSim: '電波を生成（レイトレース）',
    stepRx: '受信（捕捉・追尾）',
    stepSpp: 'ふつうの測位（SPP）',
    stepMap: '3D地図を使う測位',
    satTitle: '衛星ごとの電波（行をタップで強調）',
    savePng: '画像を保存',
    copyLink: 'リンクをコピー',
    copied: 'コピーしました',
    post: 'Xでポスト',
    cmdTitle: '同じ計算をコマンドラインで',
    loadingSamples: 'データを読み込み中…',
    loading: '{place} の建物を読み込み中…',
    tracing: '電波をレイトレース中…',
    ready: '{place}：衛星 {sats} 機',
    noEngine: 'WebAssembly のツールが見つかりません（wasm/README.md を参照してビルドしてください）。',
    failed: '失敗しました：{msg}',
    indoor: 'そこは建物の中です。道路をタップしてください',
    headline: '直接 {los} 機・反射だけ {nlos} 機・遮断 {blocked} 機',
    statError: '反射波をそのまま使うと',
    statErrorValue: '水平 {h} m・高さ {u} m ずれる',
    statNoFix: '衛星が足りず測位できない',
    statWorst: '一日で最悪',
    statSpot: '地点',
    errorLabel: '測位 ≈ {d} m',
    thState: '電波',
    thEl: '仰角',
    thExcess: '余分な経路',
    stLos: '直接',
    stNlos: '反射のみ',
    stBlocked: '遮断',
    chkSpp: 'ふつうの測位（GPS）',
    chkMap: '3D地図を使う測位',
    chkPred: 'レイトレースの予測（GPS・反射波を除かない場合）',
    chkValue: '{d} m ずれ',
    chkNone: '解なし',
    chkSat: 'シミュレーションした GPS 衛星',
    chkSatValue: '直接 {los}・反射のみ {nlos}・遮断 {blocked}',
    fixSpp: 'SPP {d} m',
    fixMap: '3D地図 {d} m',
    method: '計算：C++ のツール gnss city-visibility --paths が、アンテナから各衛星の方向へ 建物（PLATEAU LOD1、または OpenStreetMap の輪郭を高さで立ち上げたもの）の壁でレイトレースし（直接波の遮断判定と、150 m 以内の壁での鏡面反射をイメージ法で探索）、反射波の余分な経路長を求めます。位置ずれは、直接波と反射波だけで届く衛星をそのまま使った最小二乗測位（衛星系ごとに時計を推定）の誤差です。「信号レベルで確かめる」は gnss signal-sim --city-model（GPS L1 C/A の I/Q 信号を同じレイトレースで生成、反射は 6 dB 減衰）→ gnss signal-rx → gnss spp と gnss spp --city-model を実行します。',
    caveat: '前提：衛星は 2024-07-23 の放送暦です。建物は LOD1 の箱で、看板・樹木・高架は含みません。反射は 1 回の鏡面反射のみで、回折・地面反射・アンテナの指向性は扱いません。位置ずれの予測は、受信機が反射波を外れ値として除かない場合の値です。ふつうの測位（gnss spp）は外れ値を除くので、予測より小さくなることがあります。',
    credits: '建物：国土交通省 Project PLATEAU（千代田区・渋谷区・新宿区・大阪市 3D都市モデル、CC BY 4.0）を加工して作成（日本）、© OpenStreetMap contributors（ODbL、ニューヨーク・ロンドン・香港・シンガポール）。軌道：IGS 放送暦。計算：libgnss++。',
    creditsPlateau: '出典：国土交通省 Project PLATEAU（3D都市モデル、CC BY 4.0）を加工して作成。衛星軌道：IGS 放送暦。計算：libgnss++。',
    creditsOsm: '建物：© OpenStreetMap contributors（ODbL）の輪郭と高さから作成。衛星軌道：IGS 放送暦。計算：libgnss++。',
    modelPlateau: 'PLATEAU 3D都市モデル',
    modelOsm: 'OpenStreetMap の建物',

    cardTitle: '{place} の GNSS 電波',
    cardSub: '{date} {clock}（{tz}）・{model} × 実際の衛星軌道',
    cardLine1: '直接 {los}・反射だけ {nlos}・遮断 {blocked}',
    cardLine2: '反射波で位置が {h} m ずれる',
    cardLine3: 'ふつうの測位 {spp} m / 3D地図 {map} m',
    postText: '{place}の路上、{clock}。衛星の電波は直接 {los} 機・ビル反射だけ {nlos} 機・遮断 {blocked} 機で、反射波で位置が約 {h} m ずれる計算。{model}で GNSS の電波をブラウザ内レイトレース #GNSS{tag}',
  },
  en: {
    pageTitle: 'GNSS radio propagation in the city | libgnss++',
    navSky: 'Sky forecast',
    navSpoof: 'GPS spoofing demo',
    navGui: 'Full GUI',
    navDocs: 'How it works',
    title: 'GNSS radio propagation in the city',
    lead: 'Does a satellite signal reach the street directly, only as a reflection off a wall, or not at all? Every satellite is ray-traced through the buildings of the PLATEAU 3D city model (Japan) or OpenStreetMap (New York, London, Hong Kong, Singapore), and the page shows how far the reflections throw your position. GPS signal generation and the receiver run here in your browser (WebAssembly).',
    place: 'Place',
    systems: 'Satellites',
    sysAll: 'All (GPS, GLONASS, Galileo, BeiDou, QZSS)',
    sysGps: 'GPS only',
    echoes: 'Echoes of direct signals',
    play: '▶ Play',
    pause: '❚❚ Pause',
    keyLos: 'direct',
    keyNlos: 'reflection only (NLOS)',
    keyBlocked: 'blocked',
    keyError: 'where the fix lands',
    dragHint: 'drag to turn · wheel to zoom',
    mapTitle: 'Tap a street to move the antenna',
    dayTitle: 'Position error here, hour by hour',
    checkTitle: 'Check it at the signal level',
    checkLead: 'GPS L1 C/A I/Q samples ray-traced through these buildings, a software receiver, then a normal fix and a 3D-map-aided fix.',
    checkRun: 'Run (about 15 s)',
    running: 'Running…',
    stepSim: 'Generate the signals (ray tracing)',
    stepRx: 'Receive (acquire, track)',
    stepSpp: 'Normal fix (SPP)',
    stepMap: '3D-map-aided fix',
    satTitle: 'Every satellite (tap a row to highlight it)',
    savePng: 'Save image',
    copyLink: 'Copy link',
    copied: 'Copied',
    post: 'Post on X',
    cmdTitle: 'The same run on the command line',
    loadingSamples: 'Loading data…',
    loading: 'Loading the buildings of {place}…',
    tracing: 'Ray tracing…',
    ready: '{place}: {sats} satellites',
    noEngine: 'The WebAssembly tools were not found next to this page (build them, see wasm/README.md).',
    failed: 'Failed: {msg}',
    indoor: 'That is inside a building: tap a street',
    headline: '{los} direct · {nlos} reflection only · {blocked} blocked',
    statError: 'Using the reflections as they come',
    statErrorValue: '{h} m off horizontally, {u} m in height',
    statNoFix: 'Not enough satellites for a fix',
    statWorst: 'Worst of the day',
    statSpot: 'Spot',
    errorLabel: 'fix ≈ {d} m',
    thState: 'Signal',
    thEl: 'Elev.',
    thExcess: 'Extra path',
    stLos: 'direct',
    stNlos: 'reflection',
    stBlocked: 'blocked',
    chkSpp: 'Normal fix (GPS)',
    chkMap: '3D-map-aided fix',
    chkPred: 'Ray-traced prediction (GPS, reflections kept)',
    chkValue: '{d} m off',
    chkNone: 'no fix',
    chkSat: 'Simulated GPS satellites',
    chkSatValue: '{los} direct · {nlos} reflection only · {blocked} blocked',
    fixSpp: 'SPP {d} m',
    fixMap: '3D map {d} m',
    method: 'How: the C++ tool gnss city-visibility --paths traces a ray from the antenna towards every satellite through the LOD1 walls (PLATEAU, or OpenStreetMap outlines raised to their height) (blocking, and specular reflections off the walls within 150 m by the image method) and gives each reflection\'s extra path. The position error is that of a least-squares fix from every satellite that arrives, direct or reflected only, with one receiver clock per constellation. "Check it at the signal level" runs gnss signal-sim --city-model (GPS L1 C/A I/Q through the same ray tracer, reflections 6 dB down) → gnss signal-rx → gnss spp and gnss spp --city-model.',
    caveat: 'Assumptions: the satellites are the broadcast ephemerides of 2024-07-23. Buildings are LOD1 blocks without signs, trees or elevated roads. Single specular reflections only: no diffraction, ground reflection or antenna pattern. The predicted error is for a receiver that does not reject the reflected signals as outliers; the normal fix (gnss spp) does reject some, so it can be smaller.',
    credits: 'Buildings: Project PLATEAU, MLIT (Chiyoda, Shibuya, Shinjuku and Osaka 3D city models, CC BY 4.0), modified (Japan); © OpenStreetMap contributors, ODbL (New York, London, Hong Kong, Singapore). Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    creditsPlateau: 'Buildings: Project PLATEAU, MLIT (3D city models, CC BY 4.0), modified. Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    creditsOsm: 'Buildings: © OpenStreetMap contributors (ODbL), outlines and heights. Orbits: IGS broadcast ephemerides. Computation: libgnss++.',
    modelPlateau: 'PLATEAU 3D city model',
    modelOsm: 'OpenStreetMap buildings',

    cardTitle: 'GNSS signals at {place}',
    cardSub: '{date} {clock} {tz} · {model} × real satellite orbits',
    cardLine1: '{los} direct · {nlos} reflection only · {blocked} blocked',
    cardLine2: 'Reflections move the fix by {h} m',
    cardLine3: 'Normal fix {spp} m / 3D map {map} m',
    postText: 'On the street at {place}, {clock}: {los} satellite signals arrive directly, {nlos} only as reflections off buildings, {blocked} are blocked, and the reflections throw the fix by about {h} m. GNSS ray tracing on the {model}, in the browser #GNSS{tag}',
  },
};

const state = {
  spot: 'shibuya', hour: 13, systems: 'GRECJ', echoes: false, point: null, playing: null,
};
const view = { yaw: 35, pitch: 34, zoom: 1, auto: true };
const files = new Map();
/** The place's local time and where its buildings come from. */
const spotTz = () => SKY_SPOTS[state.spot].tz;
const clock = (utc) => localClock(utc, spotTz());
const osmSpot = () => SKY_SPOTS[state.spot].source === 'osm';
const spotWords = () => ({
  tz: SKY_SPOTS[state.spot].tzName, model: t(osmSpot() ? 'modelOsm' : 'modelPlateau'), tag: osmSpot() ? ' #OpenStreetMap' : ' #PLATEAU',
});
const grids = new Map();
let grid = null;
let point = null; // --paths point JSON
let scene = null;
let highlight = null;
let check = null; // { key, spp: {east, north, d} | null, map: ..., pred, sim }
let mapTransform = null;
let busy = false;

function status(message, error = false) {
  const el = $('#status');
  el.textContent = message;
  el.classList.toggle('error', error);
}

const spotName = (key = state.spot) => SKY_SPOTS[key][currentLang()];
const k = () => (grid ? timeIndexForHour(grid, state.hour, spotTz()) : 0);
const fmt = (v) => (v >= 10 ? v.toFixed(0) : v.toFixed(1));

function checkKey() {
  return point ? `${state.spot}|${point.lat}|${point.lon}|${k()}` : '';
}

function current() {
  const sats = satellitesFor(point, k(), state.systems);
  return { sats, counts: stateCounts(sats), error: nlosError(sats) };
}

function saveState() {
  writeHash({
    spot: state.spot,
    h: state.hour,
    sys: state.systems === 'GRECJ' ? '' : state.systems,
    p: state.point ? state.point.map((v) => v.toFixed(6)).join(',') : '',
    lang: currentLang(),
  });
  $('#post').href = postIntent(postText());
}

function postText() {
  if (!point || point.indoor) return '';
  const { counts, error } = current();
  return t('postText', {
    ...spotWords(), place: spotName(), clock: clock(grid.times[k()].utc), ...counts, h: error ? fmt(error.horizontal) : '-',
  });
}

function drawView() {
  if (!scene || !point || point.indoor) {
    const c = $('#scene');
    const ctx = c.getContext('2d');
    ctx.clearRect(0, 0, c.width, c.height);
    return;
  }
  const { sats, error } = current();
  const fixes = [];
  if (check && check.key === checkKey()) {
    if (check.spp) fixes.push({ ...check.spp, color: '#fb923c', label: t('fixSpp', { d: fmt(check.spp.d) }) });
    if (check.map) fixes.push({ ...check.map, color: '#22d3ee', label: t('fixMap', { d: fmt(check.map.d) }) });
  }
  drawScene($('#scene'), scene, sats, {
    view, highlight, echoes: state.echoes, error, fixes,
    errorLabel: error ? t('errorLabel', { d: fmt(error.horizontal) }) : '',
  });
}

function drawMap() {
  if (!grid) return;
  const here = point && !point.indoor ? [point.east_m, point.north_m] : (state.point ? toLocal(grid, ...state.point) : null);
  mapTransform = drawSkyMap($('#map'), grid, k(), { metric: 'los', point: here });
  if (here && point && !point.indoor) {
    const err = current().error;
    if (err && err.horizontal > 0.5) {
      const ctx = $('#map').getContext('2d');
      const [x0, y0] = [mapTransform.px(here[0]), mapTransform.py(here[1])];
      const [x1, y1] = [mapTransform.px(here[0] + err.east), mapTransform.py(here[1] + err.north)];
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(x1, y1, 6, 0, 2 * Math.PI); ctx.stroke();
    }
  }
}

function drawPanel() {
  if (!grid) return;
  const step = k();
  $('#clock').textContent = `${clock(grid.times[step].utc)} ${SKY_SPOTS[state.spot].tzName}`;
  const row = (label, value) => `<dt>${label}</dt><dd>${value}</dd>`;
  if (!point) {
    $('#headline').textContent = '';
    $('#stats').innerHTML = '';
    $('#sats').innerHTML = '';
    return;
  }
  if (point.indoor) {
    $('#headline').textContent = t('indoor');
    $('#stats').innerHTML = '';
    $('#sats').innerHTML = '';
    drawErrorBars($('#bars'), point.sky.map(() => null), step);
    return;
  }
  const { sats, counts, error } = current();
  $('#headline').textContent = t('headline', counts);
  const series = errorSeries(point, state.systems);
  const valid = series.map((v, i) => [v, i]).filter(([v]) => v !== null);
  const worst = valid.length ? valid.reduce((a, b) => (b[0] > a[0] ? b : a)) : null;
  $('#stats').innerHTML = row(t('statError'), error
    ? `<b style="color:#facc15">${t('statErrorValue', { h: fmt(error.horizontal), u: fmt(Math.abs(error.up)) })}</b>` : t('statNoFix'))
    + (worst ? row(t('statWorst'), `${clock(grid.times[worst[1]].utc)} · ${fmt(worst[0])} m`) : '')
    + row(t('statSpot'), `${point.lat.toFixed(5)}, ${point.lon.toFixed(5)}`);
  drawErrorBars($('#bars'), series, step, { labels: grid.times.map((tm) => clock(tm.utc).slice(0, 2)) });

  const order = { nlos: 0, los: 1, blocked: 2 };
  const sorted = [...sats].sort((a, b) => order[a.state] - order[b.state] || b.el - a.el);
  const stateText = { los: t('stLos'), nlos: t('stNlos'), blocked: t('stBlocked') };
  $('#sats').innerHTML = `<tr><th>ID</th><th>${t('thState')}</th><th>${t('thEl')}</th><th>${t('thExcess')}</th></tr>`
    + sorted.map((s) => {
      const excess = s.state === 'nlos' ? `+${s.reflections[0].excess_m.toFixed(1)} m` : '';
      return `<tr data-id="${s.id}" class="${s.id === highlight ? 'on' : ''}"><td><span class="dot" style="background:${SYSTEM_COLORS[s.id[0]]}"></span>${s.id}</td>`
        + `<td style="color:${STATE_COLORS[s.state]}">${stateText[s.state]}</td><td>${s.el.toFixed(0)}°</td><td>${excess}</td></tr>`;
    }).join('');
  for (const tr of $$('#sats tr[data-id]')) {
    tr.onclick = () => {
      highlight = highlight === tr.dataset.id ? null : tr.dataset.id;
      drawPanel();
      drawView();
    };
  }
  drawCheckStats();
}

function drawCheckStats() {
  const el = $('#check-stats');
  if (!check || check.key !== checkKey()) {
    el.innerHTML = '';
    for (const li of $$('#steps li')) li.className = '';
    return;
  }
  const row = (label, value, color) => `<dt>${label}</dt><dd${color ? ` style="color:${color}"` : ''}>${value}</dd>`;
  const v = (f) => (f ? t('chkValue', { d: fmt(f.d) }) : t('chkNone'));
  el.innerHTML = row(t('chkSpp'), v(check.spp), '#fb923c')
    + row(t('chkMap'), v(check.map), '#22d3ee')
    + row(t('chkPred'), check.pred ? t('chkValue', { d: fmt(check.pred.horizontal) }) : t('chkNone'), '#facc15')
    + row(t('chkSat'), t('chkSatValue', check.simCounts));
}

function draw() {
  drawMap();
  drawPanel();
  drawView();
  saveState();
}

async function ensureFile(name) {
  if (!files.has(name)) files.set(name, await sample(name));
}

async function loadGrid() {
  if (grids.has(state.spot)) {
    grid = grids.get(state.spot);
    return;
  }
  status(t('loadingSamples'));
  await ensureFile(SKY_NAV);
  await ensureFile(SKY_SPOTS[state.spot].file);
  status(t('loading', { place: spotName() }));
  const cmd = buildCityVisibilityCommand({ spot: state.spot });
  const result = await run(cmd, files);
  grid = parseCityGrid(text(result.outputs.get(`${state.spot}_sky.json`)));
  grids.set(state.spot, grid);
}

async function loadPoint() {
  point = null;
  scene = null;
  if (!state.point) state.point = SKY_SPOTS[state.spot].demo;
  const [e, n] = toLocal(grid, ...state.point);
  if (cellIndex(grid, e, n) < 0 || Math.hypot(e, n) > grid.radius_m) state.point = SKY_SPOTS[state.spot].demo;
  status(t('tracing'));
  const cmd = buildCityVisibilityCommand({ spot: state.spot, point: state.point, paths: true });
  $('#cmdline').textContent = cmd.commandLine;
  const result = await run(cmd, files);
  point = parseCityPoint(text(result.outputs.get(`${state.spot}_point.json`)));
  scene = localScene(grid, point);
  highlight = null;
  status(t('ready', { place: spotName(), sats: grid.times[k()].satellites }));
}

async function refresh({ newGrid = true } = {}) {
  if (busy) return;
  busy = true;
  try {
    if (newGrid) await loadGrid();
    await loadPoint();
    draw();
  } catch (error) {
    status(t('failed', { msg: error.message }), true);
  } finally {
    busy = false;
  }
}

function setStep(name, stateName) {
  for (const li of $$('#steps li')) if (li.dataset.step === name) li.className = stateName;
}

function fixOffset(name, bytes, toEnu) {
  try {
    const sol = parseSolution(name, text(bytes));
    let se = 0;
    let sn = 0;
    for (let i = 0; i < sol.n; i += 1) {
      const [e, n] = toEnu(sol.x[i], sol.y[i], sol.z[i]);
      se += e;
      sn += n;
    }
    const east = se / sol.n;
    const north = sn / sol.n;
    return { east, north, d: Math.hypot(east, north) };
  } catch {
    return null;
  }
}

async function runCheck() {
  if (busy || !point || point.indoor) return;
  busy = true;
  const button = $('#check');
  button.disabled = true;
  button.textContent = t('running');
  for (const li of $$('#steps li')) li.className = '';
  check = null;
  $('#check-stats').innerHTML = '';
  const key = checkKey();
  try {
    const time = grid.times[k()];
    const cmds = buildPropagationCommands({
      spot: state.spot, lat: point.lat, lon: point.lon, height: point.antenna_up_m, week: time.week, tow: time.tow - 0.5,
    });
    $('#cmdline').textContent = [cmds.sim, cmds.rx, cmds.spp, cmds.map].map((c) => c.commandLine).join('\n');
    setStep('sim', 'running');
    const sim = await run(cmds.sim, files);
    files.set('prop.bin', new Blob([sim.outputs.get('prop.bin')]));
    setStep('sim', 'done');
    setStep('rx', 'running');
    const rx = await run(cmds.rx, files);
    files.delete('prop.bin');
    files.set('prop.obs', new Blob([rx.outputs.get('prop.obs')]));
    setStep('rx', 'done');
    const toEnu = enuFrame(point.lat, point.lon, point.antenna_up_m);
    setStep('spp', 'running');
    let spp = null;
    try {
      spp = fixOffset('prop_spp.pos', (await run(cmds.spp, files)).outputs.get('prop_spp.pos'), toEnu);
    } catch { spp = null; }
    setStep('spp', 'done');
    setStep('map', 'running');
    let map = null;
    try {
      map = fixOffset('prop_map.pos', (await run(cmds.map, files)).outputs.get('prop_map.pos'), toEnu);
    } catch { map = null; }
    setStep('map', 'done');
    const simJson = JSON.parse(text(sim.outputs.get('prop_sim.json')));
    const simCounts = { los: 0, nlos: 0, blocked: 0 };
    for (const s of simJson.satellites) {
      if (s.propagation === 'NLOS') simCounts.nlos += 1;
      else if (s.propagation === 'blocked') simCounts.blocked += 1;
      else simCounts.los += 1;
    }
    check = { key, spp, map, pred: nlosError(satellitesFor(point, k(), 'G')), simCounts };
    draw();
  } catch (error) {
    status(t('failed', { msg: error.message }), true);
  } finally {
    files.delete('prop.bin');
    busy = false;
    button.disabled = false;
    button.textContent = t('checkRun');
  }
}

function setPlaying(on) {
  clearInterval(state.playing);
  state.playing = on ? setInterval(() => {
    state.hour = (state.hour + 1) % 24;
    $('#hour').value = state.hour;
    draw();
  }, 900) : null;
  $('#play').textContent = t(on ? 'pause' : 'play');
}

function card() {
  const { counts, error } = current();
  const time = grid.times[k()];
  const lines = [t('cardLine1', counts)];
  if (error) lines.push(t('cardLine2', { h: fmt(error.horizontal) }));
  if (check && check.key === checkKey()) {
    lines.push(t('cardLine3', { spp: check.spp ? fmt(check.spp.d) : '-', map: check.map ? fmt(check.map.d) : '-' }));
  }
  return shareCard({
    title: t('cardTitle', { place: spotName() }),
    subtitle: t('cardSub', { ...spotWords(), date: time.utc.slice(0, 10), clock: clock(time.utc) }),
    main: $('#scene'),
    side: $('#map'),
    lines,
    credits: t(osmSpot() ? 'creditsOsm' : 'creditsPlateau'),
    accent: '#f59e0b',
  });
}

// ---------------------------------------------------------------- 3D view interaction
function animate() {
  if (view.auto && point && !point.indoor) {
    view.yaw = (view.yaw + 0.12) % 360;
    drawView();
  }
  requestAnimationFrame(animate);
}

function setupScene() {
  const c = $('#scene');
  let drag = null;
  c.addEventListener('pointerdown', (event) => {
    view.auto = false;
    drag = { x: event.clientX, y: event.clientY };
    c.setPointerCapture(event.pointerId);
  });
  c.addEventListener('pointermove', (event) => {
    if (!drag) return;
    view.yaw = (view.yaw - (event.clientX - drag.x) * 0.4 + 360) % 360;
    view.pitch = Math.max(4, Math.min(89, view.pitch + (event.clientY - drag.y) * 0.3));
    drag = { x: event.clientX, y: event.clientY };
    drawView();
  });
  c.addEventListener('pointerup', () => { drag = null; });
  c.addEventListener('wheel', (event) => {
    event.preventDefault();
    view.auto = false;
    view.zoom = Math.max(0.4, Math.min(5, view.zoom * Math.exp(-event.deltaY * 0.0015)));
    drawView();
  }, { passive: false });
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
const relabelSpots = () => {
  for (const option of $$('#spot option')) option.textContent = SKY_SPOTS[option.value][currentLang()];
};
if (SKY_SPOTS[hash.spot]) state.spot = hash.spot;
if (/^\d+$/.test(hash.h || '')) state.hour = Math.min(23, Number(hash.h));
if (hash.sys === 'G') state.systems = 'G';
if (hash.p) {
  const [lat, lon] = hash.p.split(',').map(Number);
  if (Number.isFinite(lat) && Number.isFinite(lon)) state.point = [lat, lon];
}
$('#spot').value = state.spot;
$('#hour').value = state.hour;
$('#systems').value = state.systems;

for (const button of $$('[data-lang]')) {
  button.onclick = () => {
    setLanguage(button.dataset.lang);
    relabelSpots();
    setPlaying(Boolean(state.playing));
    $('#check').textContent = t(busy ? 'running' : 'checkRun');
    draw();
  };
}
$('#spot').onchange = () => {
  state.spot = $('#spot').value;
  state.point = null;
  check = null;
  refresh();
};
$('#systems').onchange = () => { state.systems = $('#systems').value; highlight = null; draw(); };
$('#echoes').onchange = () => { state.echoes = $('#echoes').checked; drawView(); };
$('#hour').oninput = () => { state.hour = Number($('#hour').value); draw(); };
$('#play').onclick = () => setPlaying(!state.playing);
$('#check').onclick = () => runCheck();
$('#map').addEventListener('click', (event) => {
  if (!grid || !mapTransform || busy) return;
  const rect = event.target.getBoundingClientRect();
  const [e, n] = mapTransform.toLocal(event.clientX - rect.left, event.clientY - rect.top);
  if (Math.hypot(e, n) > grid.radius_m) return;
  state.point = toLatLon(grid, e, n);
  check = null;
  refresh({ newGrid: false });
});
$('#save-png').onclick = () => point && downloadCanvas(card(), `gnss-propagation-${state.spot}-${String(state.hour).padStart(2, '0')}.png`);
$('#copy-link').onclick = async () => {
  if (await copyLink()) {
    $('#copy-link').textContent = t('copied');
    setTimeout(() => { $('#copy-link').textContent = t('copyLink'); }, 1500);
  }
};
window.addEventListener('resize', () => draw());
setupScene();

(async () => {
  if (!(await engineAvailable())) {
    status(t('noEngine'), true);
    return;
  }
  await refresh();
  requestAnimationFrame(animate);
})();
