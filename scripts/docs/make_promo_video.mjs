#!/usr/bin/env node
// Vertical promo videos (1080x1920, for X / Shorts). The default story (~27 s)
// shows three demo pages: radio propagation along a route, the street-level
// visibility map and the spoofing lab. --story logcheck (~23 s) shows the log
// check page on the log of a phone taken over by false signals, --story
// simulator (~30 s) the signal simulator page: a drive through Shibuya in 3D
// with its RTK fix rates (the thumbnail), draw a route, make the data, try RTK, correct the reflections with the city model, and the positions
// GNSS-SDR got from such data. Runs them on the assembled site in headless
// Chromium with a paused page clock, steps it one frame at a time, adds captions over a
// staged layout and joins the scenes with ffmpeg crossfades.
//
//   python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out site/app
//   node scripts/docs/make_promo_video.mjs site out [--story logcheck|simulator] [ja|en ...]
//
// Writes out/promo_<lang>.mp4, out/logcheck_<lang>.mp4 or
// out/simulator_<lang>.mp4 (frames are kept next
// to it). The log check loads a few OpenStreetMap tiles with curl.
// Needs ffmpeg on PATH. The videos are not committed; post them by hand.

import { execFile, execFileSync } from 'node:child_process';
import fs, { createReadStream, existsSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';
import { promisify } from 'node:util';

import { setupHero } from './promo_hero.mjs';

const argv = process.argv.slice(2);
const storyAt = argv.indexOf('--story');
const story = storyAt >= 0 ? argv.splice(storyAt, 2)[1] : 'demos';
const [siteArg, outArg, ...langArgs] = argv;
if (!siteArg || !outArg) {
  console.error('usage: make_promo_video.mjs <site dir> <out dir> [--story demos|logcheck|simulator] [ja|en ...]');
  process.exit(2);
}
const siteDir = resolve(siteArg);
const outRoot = resolve(outArg);
if (!existsSync(join(siteDir, 'app', 'prop.html'))) throw new Error(`no app/prop.html under ${siteDir}`);
const langs = langArgs.length ? langArgs : ['ja', 'en'];

const require = createRequire(process.env.PLAYWRIGHT_PREFIX
  ? join(process.env.PLAYWRIGHT_PREFIX, 'package.json') : join(process.cwd(), 'package.json'));
const { chromium } = require('playwright');

const FPS = 30;
const W = 432, H = 768, DPR = 2.5; // 1080x1920 frames
const FADE = 0.3;
const STORIES = {
  demos: { file: 'promo', scenes: ['prop', 'sky', 'spoof'], segments: ['intro', 'prop', 'sky', 'spoof', 'outro'] },
  logcheck: { file: 'logcheck', scenes: ['logDrop', 'logAttack', 'logBus'], segments: ['intro', 'drop', 'attack', 'bus', 'outro'] },
  simulator: { file: 'simulator', scenes: ['simMake', 'simRtk', 'simHero', 'simAided', 'simSdr'], segments: ['intro', 'draw', 'make', 'drive', 'rtk', 'plain', 'aided', 'files', 'sdr', 'outro'] },
};
if (!STORIES[story]) throw new Error(`unknown story ${story}`);
const SEGMENTS = STORIES[story].segments;

const TYPES = {
  '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.json': 'application/json',
  '.wasm': 'application/wasm', '.png': 'image/png', '.jpg': 'image/jpeg', '.svg': 'image/svg+xml',
};
const server = createServer((req, res) => {
  let path = normalize(join(siteDir, decodeURIComponent(new URL(req.url, 'http://x').pathname)));
  if (!path.startsWith(siteDir) || !existsSync(path)) { res.writeHead(404); res.end(); return; }
  if (statSync(path).isDirectory()) path = join(path, 'index.html');
  res.writeHead(200, { 'content-type': TYPES[extname(path)] || 'application/octet-stream' });
  createReadStream(path).pipe(res);
});
await new Promise((ok) => server.listen(0, '127.0.0.1', ok));
const base = `http://127.0.0.1:${server.address().port}/app/`;

const TEXT = {
  ja: {
    introTitle: 'ビル街の GPS、<br>なぜズレる？',
    introSub: '衛星の電波 × 3D 都市モデルを<br>ブラウザだけでシミュレーション',
    propTag: '① 電波伝搬シミュレーター',
    propCap: 'ビルの反射で、GPS の軌跡（<b class="y">黄</b>）は<br>歩いた道（白）から <b class="y">100 m 以上</b>ズレる',
    skyTag: '② ビル街の衛星見え方マップ',
    skyCap: '路上の地点ごとに、ビルに遮られずに<br>見える衛星の数を <b class="y">1 時間ごと</b>に',
    spoofTag: '③ GPS スプーフィング実験',
    spoofCap: '偽の GPS 信号を送ると受信機は<br>だまされる。それを<b class="r">検知</b>できるか？',
    logIntroTitle: 'スマホの GPS が<br>乗っ取られたら、<br>気づける？',
    logIntroSub: '実際に乗っ取られたスマホの<br>記録を調べてみる',
    replay: '記録を再生中',
    dropTag: 'ログを置くだけ',
    dropCap: 'ファイルは<b class="y">ブラウザの中だけ</b>で処理<br>外には送りません',
    attackTag: '実験室で偽の GPS 信号を当てた Pixel 5a の実データ',
    attackCaps: ['スマホは動いていない', '信号が急に <b class="r">約 100 倍</b>強くなり…', '位置が <b class="r">1 km 先</b>へ飛んだ'],
    busTag: '普通にバスで移動したスマホの実データ',
    busCap: '街なかの移動では、<b class="g">異常なし</b>',
    logOutroTitle: 'あなたのログも<br>調べられます',
    logOutroSub: 'Android（GnssLogger）・RINEX・u‑blox<br>無料・インストール不要<br><small>結果は「疑い」で、証明ではありません</small>',
    logData: 'データ: Argo & Closas / Medina & Lohan (Zenodo, CC BY 4.0)　地図: © OpenStreetMap contributors',
    simHeroTitle: '渋谷で RTK<br>フィックスする？',
    simHeroSub: '走る前に、ブラウザで分かる',
    simHeroBands: ['1 周波', '3 周波'],
    simHeroNote: 'シミュレーションでのフィックス率',
    simHeroKey: ['直接届く電波', 'ビルで反射した電波'],
    simDrawTag: '① 道をなぞる',
    simDrawCap: '東京駅前の 3D 都市モデルの上で<br>走る道を<b class="y">タップ</b>',
    simMakeTag: '② 信号を作る',
    simMakeCap: 'ビルの遮蔽と反射も計算<br>ぜんぶ<b class="y">ブラウザの中</b>で（早送り）',
    simKey: '地面の色 = 見える衛星の数',
    simDriveTag: '③ 受信して、答え合わせ',
    simDriveCap: '<b class="g">緑</b>: 本当の位置<br><b class="y">黄</b>: 受信機が出した位置',
    simPlainTag: '香港のビル街では…',
    simPlainCap: 'ビルの反射にだまされて、位置（<b class="y">黄</b>）が<br><b class="r">大きく外れる</b>',
    simAidedTag: '3D 都市モデルで反射を補正',
    simAidedCap: '補正した位置（<b class="p">ピンク</b>）は<br><b class="g">道の上</b>に戻る',
    simFilesTag: '④ ダウンロード',
    simFilesCap: 'I/Q・RINEX・<b class="y">正解の軌跡</b>まで<br>そろって手に入る',
    simRtkTag: '渋谷で RTK を試すと…',
    simRtkCap: '周波数を増やすと<br>どれだけ<b class="c">フィックス</b>しやすくなるか',
    simRtkKey: ['毎回', 'たまに', '間違い', 'しない'],
    simRtkNote: '16 回ずつ試した平均（基地局は 1 km 先）　地図の点は 3 周波',
    simSdrTag: '別の受信ソフト GNSS-SDR に渡すと…',
    simSdrCap: '作った信号（I/Q）<b class="g">だけ</b>で<br><b class="y">測位できた</b>',
    simSdrNote: 'GNSS-SDR 0.0.19 の記録を再生（ビルなし、GPS）　誤差は平均 1.5 m',
    simOutroTitle: '街に出る前に、<br>ブラウザで試そう',
    simOutroSub: '東京・ニューヨーク・ロンドンなど 8 か所<br>無料・インストール不要<br><small>GPS・みちびき・Galileo・BeiDou<br>L1 はソフトウェア受信機で確認。実機は未確認<br>電波として送信しないでください</small>',
    simData: '建物: 国土交通省 Project PLATEAU（CC BY 4.0）を加工　計算: libgnss++',
    simDataOsm: '建物: © OpenStreetMap contributors　計算: libgnss++　補正は信号を作ったのと同じモデルを使う理想条件',
    outroTitle: 'ぜんぶブラウザで動く',
    outroSub: 'C++ の GNSS ライブラリを WebAssembly に<br>オープンソース <b>libgnss++</b>',
    url: 'rsasaki0109.github.io/gnssplusplus-library',
  },
  en: {
    introTitle: 'Why does GPS drift<br>between skyscrapers?',
    introSub: 'Satellite signals × 3D city models,<br>simulated right in your browser',
    propTag: '① Radio propagation',
    propCap: 'Reflections pull the GPS track (<b class="y">yellow</b>)<br><b class="y">100+ m</b> off the street you walk (white)',
    skyTag: '② Street-level GNSS visibility map',
    skyCap: 'Satellites in view past the buildings,<br>street by street, <b class="y">hour by hour</b>',
    spoofTag: '③ GPS spoofing lab',
    spoofCap: 'Fake GPS signals fool the receiver.<br>Can it <b class="r">detect</b> the attack?',
    logIntroTitle: "Could you tell if<br>your phone's GPS<br>was hijacked?",
    logIntroSub: 'Checking the log of a phone<br>that really was',
    replay: 'Replaying the log',
    dropTag: 'Just drop a log',
    dropCap: 'It is read <b class="y">in your browser only</b>.<br>Nothing is sent',
    attackTag: 'Real log: a Pixel 5a fed fake GPS signals in a lab',
    attackCaps: ['The phone is not moving', 'Signals suddenly <b class="r">~100× stronger</b>…', '…and the phone "jumps" <b class="r">1 km away</b>'],
    busTag: 'Real log: a phone on an ordinary bus ride',
    busCap: 'Everyday city travel: <b class="g">all clear</b>',
    logOutroTitle: 'Check your<br>own log',
    logOutroSub: 'Android (GnssLogger), RINEX, u-blox<br>Free, nothing to install<br><small>A result is a suspicion, not proof</small>',
    logData: 'Data: Argo & Closas / Medina & Lohan (Zenodo, CC BY 4.0) · Map: © OpenStreetMap contributors',
    simHeroTitle: 'Will RTK fix<br>in Shibuya?',
    simHeroSub: 'Find out in your browser first',
    simHeroBands: ['1 band', '3 bands'],
    simHeroNote: 'RTK fix rate, simulated',
    simHeroKey: ['direct signals', 'reflected off buildings'],
    simDrawTag: '① Draw a route',
    simDrawCap: '<b class="y">Tap</b> along a street on a 3D<br>city model of central Tokyo',
    simMakeTag: '② Make the signals',
    simMakeCap: 'Buildings block and reflect them.<br>All <b class="y">in your browser</b> (sped up)',
    simKey: 'Ground = satellites in view',
    simDriveTag: '③ Receive, then check',
    simDriveCap: '<b class="g">Green</b>: true position<br><b class="y">Yellow</b>: what the receiver says',
    simPlainTag: 'Among Hong Kong towers…',
    simPlainCap: 'Reflections pull the position<br>(<b class="y">yellow</b>) <b class="r">far off the street</b>',
    simAidedTag: 'Correct them with a 3D city model',
    simAidedCap: 'The corrected position (<b class="p">pink</b>)<br>is <b class="g">back on the street</b>',
    simFilesTag: '④ Download',
    simFilesCap: 'I/Q samples, RINEX and<br>even the <b class="y">true track</b>',
    simRtkTag: 'Now try RTK, in Shibuya…',
    simRtkCap: 'How much more often it <b class="c">fixes</b><br>with more frequencies',
    simRtkKey: ['every run', 'a few runs', 'wrong', 'no fix'],
    simRtkNote: 'Mean of 16 runs each, base station 1 km away · Dots on the map: 3 bands',
    simSdrTag: 'Feed it to another receiver: GNSS-SDR',
    simSdrCap: 'It finds its position from<br>the <b class="y">I/Q samples alone</b>',
    simSdrNote: 'Replay of a GNSS-SDR 0.0.19 run (no buildings, GPS) · 1.5 m mean error',
    simOutroTitle: 'Try it in your browser<br>before you go out',
    simOutroSub: '8 places: Tokyo, New York, London…<br>Free, nothing to install<br><small>GPS, QZSS, Galileo, BeiDou<br>L1 checked with software receivers, not hardware<br>Do not transmit the signals</small>',
    simData: 'Buildings: MLIT Project PLATEAU (CC BY 4.0), modified · Computed with libgnss++',
    simDataOsm: 'Buildings: © OpenStreetMap contributors · libgnss++ · Best case: same model as the signals',
    outroTitle: 'All in your browser',
    outroSub: 'A C++ GNSS library compiled to WebAssembly<br>Open source: <b>libgnss++</b>',
    url: 'rsasaki0109.github.io/gnssplusplus-library',
  },
};
let T, lang, outDir, rtkRates;

// GNSS-SDR 0.0.19 on the I/Q samples of simulator.html#s=45&o=1 (the example
// drive of Marunouchi, no buildings), with the configuration offered there:
// its positions from 04:00:30.1 to 04:00:36.7 UTC, every 0.2 s, 1.5 m off on
// average (4.1 m at most).
const SDR_FIXES = [
  [35.681812, 139.765331], [35.681836, 139.765342], [35.681860, 139.765327], [35.681881, 139.765352],
  [35.681911, 139.765334], [35.681916, 139.765318], [35.681936, 139.765302], [35.681962, 139.765325],
  [35.681991, 139.765312], [35.681991, 139.765303], [35.682006, 139.765309], [35.682025, 139.765284],
  [35.682027, 139.765264], [35.682039, 139.765253], [35.682048, 139.765244], [35.682098, 139.765242],
  [35.682098, 139.765238], [35.682135, 139.765259], [35.682147, 139.765254], [35.682174, 139.765233],
  [35.682179, 139.765237], [35.682190, 139.765215], [35.682197, 139.765230], [35.682233, 139.765215],
  [35.682244, 139.765204], [35.682263, 139.765195], [35.682285, 139.765205], [35.682306, 139.765189],
  [35.682329, 139.765176], [35.682344, 139.765163], [35.682350, 139.765176], [35.682369, 139.765159],
  [35.682391, 139.765135], [35.682414, 139.765143],
];
const SDR_LOG = [ // some of its lines, shortened
  'Tracking of GPS L1 C/A signal started: PRN 30',
  'Tracking of GPS L1 C/A signal started: PRN 29',
  'Tracking of GPS L1 C/A signal started: PRN 11',
  'New GPS NAV message: subframe 1, PRN 11',
  'New GPS NAV message: subframe 2, PRN 11',
  'New GPS NAV message: subframe 3, PRN 11',
  'First position fix at 2024-Jul-23 04:00:30 UTC',
];

const CSS = `
#promo-stage { position: fixed; inset: 0; z-index: 9000; background: #070b14; display: flex; flex-direction: column;
  gap: 10px; padding: 150px 14px 14px; box-sizing: border-box; overflow: hidden; }
#promo-stage canvas { width: 100% !important; display: block; border-radius: 12px; }
#promo-cap { position: fixed; left: 0; right: 0; top: 0; z-index: 9500; padding: 18px 18px 14px; box-sizing: border-box;
  background: linear-gradient(#070b14 75%, rgba(7,11,20,0)); color: #fff; font-weight: 700; }
#promo-cap .tag { display: inline-block; font-size: 15px; color: #070b14; background: #facc15; border-radius: 6px; padding: 3px 9px; margin-bottom: 9px; }
#promo-cap .cap { white-space: nowrap; font-size: 20px; line-height: 1.45; letter-spacing: .01em; }
.y { color: #facc15; } .r { color: #f87171; } .g { color: #4ade80; } .p { color: #f472b6; } .c { color: #38bdf8; }
#promo-stage .skykey { flex-wrap: nowrap; gap: 8px; margin: 0; font-size: 12px; font-weight: 700; color: #cbd5e1; white-space: nowrap; }
#promo-stage .skykey ol { flex: 1; }
.promo-aided #verdict small:first-of-type { display: none; }
.promo-aided #verdict small { font-size: 13px; }
#promo-full small { font-size: 14px; color: #94a3b8; }
#promo-file { position: fixed; left: 50%; z-index: 9600; padding: 12px 18px; border-radius: 12px; background: #e5e7eb; color: #0b1020;
  font-weight: 800; font-size: 17px; box-shadow: 0 12px 30px rgba(0,0,0,.6); white-space: nowrap; }
#promo-tap { pointer-events: none; position: fixed; z-index: 9600; width: 44px; height: 44px; margin: -22px; border-radius: 50%; box-sizing: border-box;
  border: 3px solid #facc15; background: rgba(250,204,21,.25); }
#promo-frame { position: relative; height: 340px; flex: none; overflow: hidden; border-radius: 12px; }
#promo-frame #map { position: absolute; width: 1500px !important; height: 1500px !important; max-width: none; }
#promo-frame #promo-dots { position: absolute; inset: 0; width: 100% !important; height: 100%; }
#promo-term { font: 600 12.5px/1.75 ui-monospace, monospace; color: #cbd5e1; background: #0b1020; border: 1px solid #334155; border-radius: 12px;
  padding: 10px 12px; white-space: nowrap; overflow: hidden; }
#promo-term div:first-child { color: #94a3b8; } #promo-term .line:last-child { color: #4ade80; }
#promo-data { position: fixed; left: 0; right: 0; bottom: 5px; z-index: 9900; text-align: center; font-size: 8.5px; color: #94a3b8; white-space: nowrap; }
#promo-hook { position: fixed; inset: 0; z-index: 9800; color: #fff; text-align: center; display: flex; flex-direction: column; align-items: center;
  background: linear-gradient(rgba(4,8,20,.82), rgba(4,8,20,.5) 24%, transparent 40%, transparent 62%, rgba(4,8,20,.88) 80%); }
#promo-hook h1 { font-size: 50px; -webkit-text-stroke: 1px #fff; line-height: 1.16; font-weight: 900; margin: 58px 0 10px; white-space: nowrap; letter-spacing: -1.5px; text-shadow: 0 3px 18px #020617, 0 0 4px #020617; }
#promo-hook .sub { font-size: 21px; font-weight: 800; color: #facc15; text-shadow: 0 2px 10px #020617; }
#promo-hook .rates { margin-top: auto; display: flex; align-items: flex-end; gap: 12px; font-weight: 900; line-height: 1; text-shadow: 0 3px 16px #020617; }
#promo-hook .rates span { font-size: 18px; display: block; margin-bottom: 8px; }
#promo-hook .rates b { font-size: 50px; color: #cbd5e1; } #promo-hook .rates b.best { font-size: 80px; color: #38bdf8; } #promo-hook .rates i { font: 900 38px system-ui; margin-bottom: 6px; }
#promo-hook .note { font-size: 15px; font-weight: 700; margin: 12px 0 8px; color: #e2e8f0; }
#promo-hook .key { font-size: 12.5px; font-weight: 700; margin-bottom: 22px; } #promo-hook .key i { display: inline-block; width: 18px; height: 4px; border-radius: 2px; margin: 0 5px 3px 10px; }
#promo-full { position: fixed; inset: 0; z-index: 9800; display: flex; flex-direction: column; justify-content: center;
  align-items: center; text-align: center; color: #fff; background: rgba(7,11,20,.78); padding: 30px; box-sizing: border-box; }
#promo-full h1 { font-size: 33px; white-space: nowrap; line-height: 1.3; margin: 0 0 22px; font-weight: 800; }
#promo-full p { font-size: 19px; line-height: 1.6; margin: 0; color: #cbd5e1; font-weight: 600; }
#promo-full .url { margin-top: 34px; font-size: 14px; white-space: nowrap; color: #070b14; background: #facc15; padding: 9px 14px; border-radius: 10px; font-weight: 800; }
`;

const browser = await chromium.launch();

async function open(url) {
  const page = await browser.newPage({ viewport: { width: W, height: H }, deviceScaleFactor: DPR });
  page.on('pageerror', (e) => console.log('pageerror', e.message));
  await page.clock.install({ time: new Date('2026-12-20T03:00:00Z') });
  await page.clock.pauseAt(new Date('2026-12-20T03:00:10Z'));
  // Map tiles through curl, which follows the machine's proxy settings.
  await page.route('https://tile.openstreetmap.org/**', async (route) => {
    const { stdout } = await promisify(execFile)('curl', ['-sfA', 'gnss-demo-video', route.request().url()], { encoding: 'buffer' });
    await route.fulfill({ body: stdout, contentType: 'image/png', headers: { 'access-control-allow-origin': '*' } });
  });
  await page.goto(base + url);
  return page;
}

// Advance the fake clock while real work (wasm worker, fetches) finishes.
async function pump(page, cond, timeout = 120000) {
  const t0 = Date.now();
  for (;;) {
    await page.clock.runFor(100);
    if (await page.evaluate(cond)) return;
    if (Date.now() - t0 > timeout) throw new Error('timeout: ' + cond);
    await page.waitForTimeout(30);
  }
}

async function stage(page, ids, tag, cap) {
  await page.evaluate(({ ids, tag, cap, css }) => {
    const style = document.createElement('style');
    style.textContent = css;
    document.head.append(style);
    const st = document.createElement('div');
    st.id = 'promo-stage';
    for (const id of ids) st.append(document.querySelector(id));
    document.body.append(st);
    const c = document.createElement('div');
    c.id = 'promo-cap';
    c.innerHTML = `<div class="tag">${tag}</div><div class="cap">${cap}</div>`;
    document.body.append(c);
    window.dispatchEvent(new Event('resize'));
  }, { ids, tag, cap, css: CSS });
}

async function full(page, html) {
  await page.evaluate((html) => {
    let f = document.getElementById('promo-full');
    if (!f) { f = document.createElement('div'); f.id = 'promo-full'; document.body.append(f); }
    f.innerHTML = html;
  }, html);
}

async function record(page, dir, n, each) {
  fs.mkdirSync(dir, { recursive: true });
  for (let i = 0; i < n; i++) {
    if (each) await each(i);
    await page.clock.runFor(1000 / FPS);
    await page.screenshot({ path: `${dir}/${String(i).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 92 });
  }
}

const scenes = {
  async prop() {
    const page = await open(`prop.html#lang=${lang}&spot=midtown&m=route`);
    await pump(page, () => /\d+ ?(m|地点)/.test(document.querySelector('#route-dist')?.textContent || '')
      && document.querySelector('#route-pos').max > 10);
    await page.evaluate(() => { const r = document.querySelector('#route-pos'); r.value = 0; r.dispatchEvent(new Event('input')); });
    await stage(page, ['#scene', '#map'], T.propTag, T.propCap);
    await page.evaluate(() => {
      document.querySelector('#scene').style.height = '290px';
      document.querySelector('#map').style.height = '300px';
      window.dispatchEvent(new Event('resize'));
    });
    await page.clock.runFor(300);
    await page.evaluate(() => { const r = document.querySelector('#route-pos'); r.value = 0; r.dispatchEvent(new Event('input')); });
    // Intro over the moving 3D street, then the scene itself.
    await full(page, `<h1>${T.introTitle}</h1><p>${T.introSub}</p>`);
    await page.evaluate(() => { document.getElementById('promo-cap').style.visibility = 'hidden'; });
    await page.evaluate(() => { if (document.querySelector('#play').textContent.includes('▶')) document.querySelector('#play').click(); });
    await record(page, `${outDir}/intro`, Math.round(2.6 * FPS));
    await page.evaluate(() => { document.getElementById('promo-full').remove(); document.getElementById('promo-cap').style.visibility = ''; });
    await record(page, `${outDir}/prop`, Math.round(9 * FPS));
        await page.close();
  },
  async sky() {
    const page = await open(`sky.html#lang=${lang}&spot=nishishinjuku&h=6`);
    await pump(page, () => /\d/.test(document.querySelector('#clock').textContent) && /\d{3,}/.test(document.querySelector('#status').textContent));
    await stage(page, ['.timebar', '#map', '.legend'], T.skyTag, T.skyCap);
    await page.evaluate(() => {
      document.querySelector('#map').style.height = '470px';
      window.dispatchEvent(new Event('resize'));
      document.querySelector('#play').click();
    });
    await record(page, `${outDir}/sky`, Math.round(8 * FPS));
    await page.close();
  },
  async spoof() {
    const page = await open(`spoof.html#lang=${lang}&place=nishishinjuku`);
    await pump(page, () => !document.querySelector('#run').disabled && document.querySelector('#place').value === 'nishishinjuku');
    await page.evaluate(() => document.querySelector('#run').click());
    await pump(page, () => !document.querySelector('#verdict').hidden);
    await page.clock.runFor(500);
    await stage(page, ['#verdict', '#scene', '#cn0'], T.spoofTag, T.spoofCap);
    await page.evaluate(() => {
      document.querySelector('#scene').style.height = '300px';
      document.querySelector('#cn0').style.height = '200px';
      window.dispatchEvent(new Event('resize'));
      for (const id of ['#verdict', '#cn0']) document.querySelector(id).style.opacity = 0;
    });
    const show = (id) => page.evaluate((id) => { document.querySelector(id).style.opacity = 1; }, id);
    await record(page, `${outDir}/spoof`, Math.round(5.4 * FPS), async (i) => {
      if (i === Math.round(1.2 * FPS)) await show('#verdict');
      if (i === Math.round(2.6 * FPS)) await show('#cn0');
    });
    await full(page, `<h1>${T.outroTitle}</h1><p>${T.outroSub}</p><div class="url">${T.url}</div>`);
    await record(page, `${outDir}/outro`, Math.round(3 * FPS));
    await page.close();
  },
  // Hook, then a file dropped on the page.
  async logDrop() {
    const page = await open(`logcheck.html#lang=${lang}`);
    await pump(page, () => document.querySelector('#drop b').textContent.length > 0);
    await stage(page, ['.hero', '#drop'], T.dropTag, T.dropCap);
    await page.evaluate(() => {
      document.querySelector('#promo-stage').style.paddingTop = '190px';
      document.querySelector('#drop').style.padding = '90px 16px';
    });
    await full(page, `<div style="font-size:84px;line-height:1;margin-bottom:26px">📱</div><h1>${T.logIntroTitle}</h1><p>${T.logIntroSub}</p>`);
    await page.evaluate(() => { document.querySelector('#promo-full').style.background = '#070b14'; });
    await record(page, `${outDir}/intro`, Math.round(3 * FPS));
    await page.evaluate(() => {
      document.querySelector('#promo-full').remove();
      const f = document.createElement('div');
      f.id = 'promo-file';
      f.textContent = '📄 gnss_log.txt';
      document.body.append(f);
    });
    await record(page, `${outDir}/drop`, Math.round(3 * FPS), (i) => page.evaluate((x) => {
      const k = x < 1 ? 1 - (1 - x) ** 3 : 1;
      const box = document.querySelector('#drop').getBoundingClientRect();
      const f = document.querySelector('#promo-file');
      f.style.top = `${innerHeight + 10 + (box.top + 34 - innerHeight - 10) * k}px`;
      f.style.transform = `translateX(-50%) rotate(${(1 - k) * 14 - 3}deg)`;
      document.body.classList.toggle('dragging', x > 0.7);
    }, (i / FPS - 0.3) / 1.4));
    await page.close();
  },
  // The page's own drawings, with only what the phone had recorded by then.
  async logAttack() {
    const page = await openLog('spoofed', T.attackTag, T.attackCaps[0]);
    const { duration, strong, moved } = await page.evaluate(() => {
      const { report, points } = window.promo;
      return {
        duration: report.duration_s,
        strong: report.seconds.find((r) => r.cn0 > 50).s,
        moved: points.find((p) => Math.hypot(p.e, p.n) > 500).s,
      };
    });
    // [video second, log second]: slower around the takeover.
    const keys = [[0, 40], [2.6, strong - 4], [5, strong + 2], [6.4, moved], [8.6, duration], [10, duration]];
    let caption = 0;
    await record(page, `${outDir}/attack`, 10 * FPS, async (i) => {
      const x = i / FPS;
      const k = Math.max(1, keys.findIndex((p) => p[0] >= x));
      const [[x0, s0], [x1, s1]] = [keys[k - 1], keys[k]];
      const s = s0 + ((s1 - s0) * (x - x0)) / (x1 - x0);
      const now = s >= moved ? 2 : s >= strong ? 1 : 0;
      if (now !== caption) {
        caption = now;
        await page.evaluate((c) => { document.querySelector('#promo-cap .cap').innerHTML = c; }, T.attackCaps[now]);
      }
      await page.evaluate(([at, alarm]) => window.promo.draw(at, alarm), [s, s >= moved]);
    });
    await page.close();
  },
  async logBus() {
    const page = await openLog('bus', T.busTag, T.busCap);
    const duration = await page.evaluate(() => window.promo.report.duration_s);
    await record(page, `${outDir}/bus`, Math.round(4.2 * FPS), (i) => page.evaluate(
      ([at, done]) => window.promo.draw(at, done), [Math.min(1, i / FPS / 2.6) * duration, i / FPS > 2.6],
    ));
    await full(page, `<h1>${T.logOutroTitle}</h1><p>${T.logOutroSub}</p><div class="url">${T.url}<br>/app/logcheck.html</div>`);
    await page.evaluate(() => { document.querySelector('#promo-full').style.background = 'rgba(7,11,20,.93)'; });
    await record(page, `${outDir}/outro`, Math.round(3.6 * FPS));
    await page.close();
  },
  // A tapped route, the run, the replay and the files.
  async simMake() {
    const page = await openSimulator('&i=1', T.simDrawTag, T.simDrawCap);
    await layoutSimulator(page, ['#map', '#sky-key', '#route-note'], T.simDrawTag, T.simDrawCap);
    await page.evaluate(() => { document.querySelector('#route-note').style.cssText = 'font-size:20px;font-weight:700;text-align:center;margin:22px 0;color:#e2e8f0'; });
    const taps = await page.evaluate(async () => {
      const { SKY_SPOTS } = await import(new URL('js/commands.js', location.href));
      const { route, lat: lat0, lon: lon0 } = SKY_SPOTS.marunouchi;
      const box = document.querySelector('#map').getBoundingClientRect();
      const k = 111320; // metres per degree, as in skymap.js; the map is 520 m wide
      return route.map(([lat, lon]) => {
        const [e, n] = [(lon - lon0) * k * Math.cos(lat0 * Math.PI / 180), (lat - lat0) * k];
        const scale = Math.min(box.width, box.height) / 520;
        return [box.x + box.width / 2 + e * scale, box.y + box.height / 2 - n * scale];
      });
    });
    await page.evaluate(() => {
      const tap = document.createElement('div');
      tap.id = 'promo-tap';
      document.body.append(tap);
    });
    const at = taps.map((_, i) => 0.6 + i * 1.1); // seconds
    // The first tap also clears the page's own example route.
    await page.mouse.click(...taps[0]);
    await record(page, `${outDir}/draw`, Math.round(4 * FPS), async (i) => {
      const s = i / FPS;
      const k = at.findIndex((v) => Math.round(v * FPS) === i);
      if (k > 0) await page.mouse.click(...taps[k]);
      const next = Math.min(taps.length - 1, Math.max(0, at.findIndex((v) => v >= s) < 0 ? taps.length - 1 : at.findIndex((v) => v >= s)));
      const from = Math.max(0, next - 1);
      const f = next === from ? 1 : Math.min(1, Math.max(0, (s - at[from] - 0.25) / 0.7));
      const ease = f * f * (3 - 2 * f);
      const last = at.filter((v) => v <= s).pop();
      const pulse = last === undefined ? 0 : Math.max(0, 1 - (s - last) / 0.3);
      await page.evaluate(([x, y, p]) => {
        const tap = document.querySelector('#promo-tap');
        tap.style.left = `${x}px`; tap.style.top = `${y}px`;
        tap.style.transform = `scale(${1 - 0.35 * p})`;
      }, [taps[from][0] + (taps[next][0] - taps[from][0]) * ease, taps[from][1] + (taps[next][1] - taps[from][1]) * ease, pulse]);
    });
    await page.evaluate(() => document.querySelector('#promo-tap').remove());
    const before = await page.evaluate(() => document.querySelector('#map').toDataURL());
    await runSimulator(page);
    await layoutSimulator(page, ['#map', '#sky-key', '#steps'], T.simMakeTag, T.simMakeCap);
    // The run took longer than this: its steps are shown again, sped up.
    await page.evaluate(async (before) => {
      if (document.querySelector('#play').textContent.includes('⏸')) document.querySelector('#play').click();
      const image = new Image();
      image.src = before;
      await image.decode();
      const map = document.querySelector('#map');
      const ctx = map.getContext('2d');
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.drawImage(image, 0, 0, map.width, map.height);
      document.querySelector('#steps').style.cssText = 'font-size:15.5px;line-height:1.95;margin:4px 0 0;padding-left:14px;white-space:nowrap';
    }, before);
    await record(page, `${outDir}/make`, Math.round(2.8 * FPS), (i) => page.evaluate((s) => {
      [...document.querySelectorAll('#steps li')].forEach((li, k) => { li.className = s > (k + 1) * 0.5 ? 'done' : s > k * 0.5 ? 'running' : ''; });
    }, i / FPS));
    await layoutSimulator(page, ['#map', '#sky-key', '#verdict', '#chart'], T.simDriveTag, T.simDriveCap);
    await replay(page, 'drive', 3.8);
    await layoutSimulator(page, ['#files'], T.simFilesTag, T.simFilesCap);
    await page.evaluate(() => { document.querySelector('#files').style.cssText = 'font-size:17px;margin-top:20px'; });
    await record(page, `${outDir}/files`, Math.round(2.4 * FPS));
    await page.close();
  },
  // The hook, whose first frame is the thumbnail: driving through Shibuya in 3D,
  // with the fix rates that simRtk got.
  async simHero() {
    const page = await open('prop.html#lang=en&spot=shibuya');
    await setupHero(page);
    await page.evaluate(({ css, T, rates, colors }) => {
      document.head.append(Object.assign(document.createElement('style'), { textContent: css }));
      const hook = document.createElement('div');
      hook.id = 'promo-hook';
      hook.innerHTML = `<h1>${T.simHeroTitle}</h1><div class="sub">${T.simHeroSub}</div>
        <div class="rates"><div><span>${T.simHeroBands[0]}</span><b>${rates[0]}%</b></div><i>→</i><div><span>${T.simHeroBands[1]}</span><b class="best">${rates.at(-1)}%</b></div></div>
        <div class="note">${T.simHeroNote}</div>
        <div class="key">${T.simHeroKey.map((v, i) => `<i style="background:${colors[i]}"></i>${v}`).join('')}</div>`;
      document.body.append(hook);
    }, { css: CSS, T, rates: rtkRates, colors: ['#22c55e', '#f59e0b'] });
    const n = Math.round(3.2 * FPS);
    await record(page, `${outDir}/intro`, n, (i) => page.evaluate(([step, yaw]) => window.promoHero(step, { yaw, pitch: 25, zoom: 1.35, y: 0.06 }), [30 + i * 0.6, 200 + 12 * i / n]));
    await page.close();
  },
  // The same drive with the plain fixes, then with the corrected ones too.
  async simAided() {
    const page = await openSimulator('', T.simPlainTag, T.simPlainCap, 'central');
    await runSimulator(page);
    await layoutSimulator(page, ['#map', '#sky-key', '#verdict', '#chart'], T.simPlainTag, T.simPlainCap);
    await replay(page, 'plain', 3.3);
    await layoutSimulator(page, ['#map', '#sky-key', '#verdict', '#chart'], T.simAidedTag, T.simAidedCap);
    await page.evaluate(() => { document.body.classList.add('promo-aided'); const box = document.querySelector('#show-map'); box.checked = true; box.dispatchEvent(new Event('change')); });
    await replay(page, 'aided', 4.2);
    await page.close();
  },
  // RTK with a base station: the verdict shows its line alone.
  async simRtk() {
    const page = await openSimulator('&q=1&e=1&c=1&k=1', T.simRtkTag, T.simRtkCap, 'shibuya');
    await runSimulator(page);
    await layoutSimulator(page, ['#map', '#verdict', '#chart'], T.simRtkTag, T.simRtkCap);
    rtkRates = await page.evaluate(() => [...document.querySelector('#verdict small:last-child').textContent.matchAll(/(\d+)%/g)].map((m) => Number(m[1])).slice(0, 3));
    await page.evaluate(() => { document.querySelector('#chart').style.height = '132px'; });
    // The map enlarged around the drive, and a key to the RTK colours.
    await page.evaluate(async ({ note, key }) => {
      const { SKY_SPOTS } = await import(new URL('js/commands.js', location.href));
      const { rtkColor } = await import(new URL('js/simulatorview.js', location.href));
      const { lat, lon, route } = SKY_SPOTS.shibuya;
      const style = document.createElement('style');
      style.textContent = '#verdict{font-size:0!important} #verdict small{display:none} #verdict small:last-child{display:block;font-size:12.8px;margin:0} #promo-frame #map{width:1000px!important;height:1000px!important}'
        + '#promo-key{display:flex;justify-content:space-between;font-size:13px;font-weight:700;margin:2px 4px} #promo-key i{display:inline-block;width:12px;height:12px;border-radius:50%;margin-right:5px;vertical-align:-1px}';
      document.head.append(style);
      const map = document.querySelector('#map');
      const frame = document.createElement('div');
      frame.id = 'promo-frame';
      map.before(frame);
      frame.append(map);
      const row = document.createElement('div');
      row.id = 'promo-key';
      row.innerHTML = [[1, 0], [0.3, 0], [0, 1], [0, 0]].map(([share, wrong], i) => `<span><i style="background:${rtkColor({ share, wrong })}"></i>${key[i]}</span>`).join('');
      frame.after(row);
      window.dispatchEvent(new Event('resize'));
      const scale = map.clientWidth / 520; // the map is 520 m wide, north up
      const [la, lo] = [(route[0][0] + route[1][0]) / 2 + 0.0002, (route[0][1] + route[1][1]) / 2];
      map.style.left = `${frame.clientWidth / 2 - map.clientWidth / 2 - (lo - lon) * 111320 * Math.cos(lat * Math.PI / 180) * scale}px`;
      map.style.top = `${frame.clientHeight / 2 - map.clientHeight / 2 + (la - lat) * 111320 * scale}px`;
      document.querySelector('#promo-data').prepend(note, document.createElement('br'));
    }, { note: T.simRtkNote, key: T.simRtkKey });
    await replay(page, 'rtk', 4.6);
    await page.close();
  },
  // GNSS-SDR's own fixes on the page's data for this drive, over its end.
  async simSdr() {
    const page = await openSimulator('&o=1', T.simSdrTag, T.simSdrCap);
    await page.evaluate(({ log, note }) => {
      const frame = document.createElement('div');
      frame.id = 'promo-frame';
      const map = document.querySelector('#map');
      map.before(frame);
      frame.append(map, Object.assign(document.createElement('canvas'), { id: 'promo-dots' }));
      const term = document.createElement('div');
      term.id = 'promo-term';
      term.innerHTML = `<div>$ gnss-sdr --config_file=gnss-sdr.conf</div>${log.map((line) => `<div class="line">${line}</div>`).join('')}`;
      frame.after(document.querySelector('#sky-key'), term);
      document.querySelector('#promo-stage').style.paddingTop = '132px';
      document.querySelector('#promo-data').prepend(note, document.createElement('br'));
      window.dispatchEvent(new Event('resize'));
    }, { log: SDR_LOG, note: T.simSdrNote });
    await page.clock.runFor(300);
    const seconds = 4.6;
    const first = 1.9; // of the video, when the log reaches the first fix
    await record(page, `${outDir}/sdr`, Math.round(seconds * FPS), (i) => page.evaluate(async ({ s, first, fixes }) => {
      const { SKY_SPOTS } = await import(new URL('js/commands.js', location.href));
      const { lat, lon, route } = SKY_SPOTS.marunouchi;
      [...document.querySelectorAll('#promo-term .line')].forEach((el, k, all) => { el.style.visibility = s >= 0.3 + k * (first - 0.3) / (all.length - 1) ? 'visible' : 'hidden'; });
      const map = document.querySelector('#map');
      const dots = document.querySelector('#promo-dots');
      const [w, h] = [dots.clientWidth, dots.clientHeight];
      const scale = map.clientWidth / 520; // the map is 520 m wide, north up
      const local = ([la, lo]) => [(lo - lon) * 111320 * Math.cos(lat * Math.PI / 180) * scale, -(la - lat) * 111320 * scale];
      const [cx, cy] = local(fixes[fixes.length >> 1]);
      map.style.left = `${w / 2 - cx - map.clientWidth / 2}px`;
      map.style.top = `${h / 2 - cy - map.clientHeight / 2}px`;
      const dpr = window.devicePixelRatio;
      dots.width = w * dpr;
      dots.height = h * dpr;
      const ctx = dots.getContext('2d');
      ctx.scale(dpr, dpr);
      const at = (p) => { const [x, y] = local(p); return [x - cx + w / 2, y - cy + h / 2]; };
      ctx.strokeStyle = '#22c55e';
      ctx.lineWidth = 4;
      ctx.lineJoin = 'round';
      ctx.beginPath();
      for (const p of route) ctx.lineTo(...at(p));
      ctx.stroke();
      ctx.fillStyle = '#facc15';
      ctx.strokeStyle = '#070b14';
      ctx.lineWidth = 1;
      const n = Math.ceil(Math.max(0, (s - first) / 2) * fixes.length);
      fixes.slice(0, n).forEach((p, k, shown) => {
        ctx.beginPath();
        ctx.arc(...at(p), k === shown.length - 1 ? 9 : 5, 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      });
    }, { s: i / FPS, first, fixes: SDR_FIXES }));
    await full(page, `<h1>${T.simOutroTitle}</h1><p>${T.simOutroSub}</p><div class="url">${T.url}<br>/app/simulator.html</div>`);
    await page.evaluate(() => { document.querySelector('#promo-full').style.background = 'rgba(7,11,20,.94)'; });
    await record(page, `${outDir}/outro`, Math.round(3.6 * FPS));
    await page.close();
  },
};

/** simulator.html at a place's example, staged with the map alone and the correction hidden. */
async function openSimulator(hash, tag, cap, spot = 'marunouchi') {
  const page = await open(`simulator.html#lang=${lang}&spot=${spot}&s=20${hash}`);
  await pump(page, () => !document.querySelector('#run').disabled);
  await page.evaluate(() => { document.querySelector('#show-map').checked = false; });
  await stage(page, ['#map', '#sky-key'], tag, cap);
  await page.evaluate((key) => { document.querySelector('#sky-key span').textContent = key; }, T.simKey);
  await page.evaluate((data) => {
    const note = document.createElement('div');
    note.id = 'promo-data';
    note.textContent = data;
    document.body.append(note);
  }, spot === 'central' ? T.simDataOsm : T.simData);
  await layoutSimulator(page, ['#map', '#sky-key'], tag, cap);
  return page;
}

async function runSimulator(page) {
  await page.evaluate(() => document.querySelector('#run').click());
  await pump(page, () => {
    const status = document.querySelector('#status');
    if (status.classList.contains('error')) throw new Error(status.textContent);
    return !document.querySelector('#result').hidden && !document.querySelector('#run').disabled;
  }, 300000);
}

/** Show these elements of the page, in this order, under the caption. */
async function layoutSimulator(page, ids, tag, cap) {
  await page.evaluate(({ ids, tag, cap }) => {
    const st = document.querySelector('#promo-stage');
    st.style.paddingTop = '132px';
    for (const id of ids) st.append(document.querySelector(id));
    for (const el of st.children) el.style.display = ids.includes(`#${el.id}`) ? '' : 'none';
    document.querySelector('#map').style.cssText += ';height:358px;aspect-ratio:auto;flex:none';
    document.querySelector('#verdict').style.margin = '2px 0';
    document.querySelector('#verdict').style.padding = '8px 12px';
    document.querySelector('#verdict').style.fontSize = '16px';
    document.querySelector('#chart').style.height = '108px';
    document.querySelector('#promo-cap').innerHTML = `<div class="tag">${tag}</div><div class="cap">${cap}</div>`;
    window.dispatchEvent(new Event('resize'));
  }, { ids, tag, cap });
}

/** The drive over so many seconds of video, then a moment at its end. */
async function replay(page, name, seconds) {
  await record(page, `${outDir}/${name}`, Math.round(seconds * FPS), (i) => page.evaluate((x) => {
    const pos = document.querySelector('#pos');
    pos.value = Math.round(Math.min(1, x) * pos.max);
    pos.dispatchEvent(new Event('input'));
  }, i / FPS / (seconds - 0.6)));
}

/** logcheck.html with a bundled log checked; window.promo.draw(second, showVerdict) draws it up to there. */
async function openLog(name, tag, cap) {
  const page = await open(`logcheck.html#lang=${lang}&sample=${name}&bg=osm`);
  await pump(page, () => !document.querySelector('#details').hidden);
  await stage(page, ['#verdict', '#timeline', '#map'], tag, cap);
  await page.evaluate(async ({ file, data, replay }) => {
    const [view, log, tilesJs, show] = await Promise.all(['logcheckview', 'interference', 'tiles', 'showcase'].map((m) => import(new URL(`js/${m}.js`, location.href))));
    const read = await log.readLog(await show.sample(file));
    const report = log.checkInterference(read.epochs, read.phone);
    const origin = [read.track[0].lat, read.track[0].lon, 0];
    const plane = tilesJs.enuPlane(origin);
    const points = read.track.map((p) => { const [e, n] = plane.toEnu(p.lat, p.lon); return { s: p.tow - report.start_tow, e, n }; });
    const layer = show.newTileLayer(() => {});
    const labels = Object.fromEntries(Object.keys(view.SPAN_COLORS).map((k) => [k, show.t(k)]));
    const all = view.trackView(points);
    document.querySelector('#timeline').style.height = '200px';
    document.querySelector('#map').style.cssText = 'height:268px;aspect-ratio:auto;filter:brightness(.85)';
    document.querySelector('#promo-stage').style.paddingTop = '128px';
    const note = document.createElement('div');
    note.id = 'promo-data';
    note.textContent = data;
    document.body.append(note);
    const jumped = points.find((p) => file.includes('spoofed') && Math.hypot(p.e, p.n) > 500);
    const result = document.querySelector('#verdict');
    const playing = result.cloneNode(true);
    playing.className = 'verdict';
    playing.style.cssText = 'background:#111c33;border-color:#334155;color:#cbd5e1';
    playing.firstChild.textContent = '';
    playing.querySelector('small').style.visibility = 'hidden';
    const draw = (at, verdict) => {
      const episodes = report.episodes.filter((e) => e.start_s < at).map((e) => ({ ...e, end_s: Math.min(e.end_s, at) }));
      // The takeover is only certain once the signals are stronger.
      const known = verdict ? episodes : [];
      view.drawTimeline(document.querySelector('#timeline'), {
        report: { ...report, episodes: known }, at, until: at, labels, yLabel: show.t('yLabel'),
      });
      const past = points.filter((p) => p.s <= at);
      const { tiles, px, py } = view.drawTrack(document.querySelector('#map'), {
        points: past.length ? past : points.slice(0, 1), episodes: known, at, view: all, tiles: show.tilePainter(layer, 'osm', origin),
      });
      const box = document.querySelector('#verdict');
      if (verdict) box.replaceWith(result);
      else {
        if (box === result) box.replaceWith(playing);
        playing.firstChild.textContent = `▶ ${replay} ${view.clock(at)}`;
      }
      if (verdict && jumped) {
        // The jump, drawn large: from the true place to the false one.
        const ctx = document.querySelector('#map').getContext('2d');
        const [x0, y0, x1, y1] = [px(0), py(0), px(jumped.e), py(jumped.n)];
        const a = Math.atan2(y1 - y0, x1 - x0);
        ctx.strokeStyle = ctx.fillStyle = '#e11d48';
        ctx.lineWidth = 5;
        ctx.beginPath(); ctx.moveTo(x0 + 14 * Math.cos(a), y0 + 14 * Math.sin(a)); ctx.lineTo(x1 - 24 * Math.cos(a), y1 - 24 * Math.sin(a)); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(x1 - 11 * Math.cos(a), y1 - 11 * Math.sin(a));
        for (const d of [2.6, -2.6]) ctx.lineTo(x1 - 11 * Math.cos(a) + 20 * Math.cos(a + d), y1 - 11 * Math.sin(a) + 20 * Math.sin(a + d));
        ctx.fill();
        ctx.font = '800 26px system-ui, sans-serif';
        ctx.lineWidth = 6;
        ctx.strokeStyle = '#0b1020';
        const text = `${(Math.hypot(jumped.e, jumped.n) / 1000).toFixed(1)} km`;
        ctx.strokeText(text, (x0 + x1) / 2 + 18, (y0 + y1) / 2 + 9);
        ctx.fillStyle = '#fff';
        ctx.fillText(text, (x0 + x1) / 2 + 18, (y0 + y1) / 2 + 9);
      }
      return tiles.missing;
    };
    window.promo = { report, points, draw };
  }, { file: { spoofed: 'phone_spoofed.txt', bus: 'phone_bus.txt' }[name], data: T.logData, replay: T.replay });
  await pump(page, () => window.promo.draw(0, false) === 0);
  return page;
}


function assemble(dir, out) {
  const inputs = [];
  const lengths = [];
  for (const s of SEGMENTS) {
    lengths.push(fs.readdirSync(join(dir, s)).length / FPS);
    inputs.push('-framerate', String(FPS), '-i', join(dir, s, '%04d.jpg'));
  }
  const filters = [];
  let prev = '0:v';
  let offset = 0;
  for (let i = 1; i < SEGMENTS.length; i++) {
    offset += lengths[i - 1] - FADE;
    filters.push(`[${prev}][${i}:v]xfade=transition=fade:duration=${FADE}:offset=${offset.toFixed(3)}[x${i}]`);
    prev = `x${i}`;
  }
  filters.push(`[${prev}]format=yuv420p[out]`);
  execFileSync('ffmpeg', ['-loglevel', 'error', '-y', ...inputs, '-filter_complex', filters.join(';'),
    '-map', '[out]', '-c:v', 'libx264', '-preset', 'slow', '-crf', '20', '-r', String(FPS),
    '-movflags', '+faststart', out], { stdio: 'inherit' });
}

try {
  for (lang of langs) {
    if (!TEXT[lang]) throw new Error(`unknown language ${lang}`);
    T = TEXT[lang];
    outDir = join(outRoot, `frames-${story === 'demos' ? '' : `${story}-`}${lang}`);
    fs.rmSync(outDir, { recursive: true, force: true });
    for (const name of STORIES[story].scenes) {
      const t0 = Date.now();
      await scenes[name]();
      console.log(`${lang} ${name}: ${((Date.now() - t0) / 1000).toFixed(1)} s`);
    }
    const out = join(outRoot, `${STORIES[story].file}_${lang}.mp4`);
    assemble(outDir, out);
    console.log(`wrote ${out}`);
  }
} finally {
  await browser.close();
  server.close();
}
