#!/usr/bin/env node
// Vertical promo videos (1080x1920, for X / Shorts). The default story (~27 s)
// shows three demo pages: radio propagation along a route, the street-level
// visibility map and the spoofing lab. --story logcheck (~23 s) shows the log
// check page on the log of a phone taken over by false signals. Runs them on the assembled site in headless Chromium with
// a paused page clock, steps it one frame at a time, adds captions over a
// staged layout and joins the scenes with ffmpeg crossfades.
//
//   python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out site/app
//   node scripts/docs/make_promo_video.mjs site out [--story logcheck] [ja|en ...]
//
// Writes out/promo_<lang>.mp4 or out/logcheck_<lang>.mp4 (frames are kept next
// to it). The log check loads a few OpenStreetMap tiles with curl.
// Needs ffmpeg on PATH. The videos are not committed; post them by hand.

import { execFile, execFileSync } from 'node:child_process';
import fs, { createReadStream, existsSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';
import { promisify } from 'node:util';

const argv = process.argv.slice(2);
const storyAt = argv.indexOf('--story');
const story = storyAt >= 0 ? argv.splice(storyAt, 2)[1] : 'demos';
const [siteArg, outArg, ...langArgs] = argv;
if (!siteArg || !outArg) {
  console.error('usage: make_promo_video.mjs <site dir> <out dir> [--story demos|logcheck] [ja|en ...]');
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
    outroTitle: 'All in your browser',
    outroSub: 'A C++ GNSS library compiled to WebAssembly<br>Open source: <b>libgnss++</b>',
    url: 'rsasaki0109.github.io/gnssplusplus-library',
  },
};
let T, lang, outDir;

const CSS = `
#promo-stage { position: fixed; inset: 0; z-index: 9000; background: #070b14; display: flex; flex-direction: column;
  gap: 10px; padding: 150px 14px 14px; box-sizing: border-box; overflow: hidden; }
#promo-stage canvas { width: 100% !important; display: block; border-radius: 12px; }
#promo-cap { position: fixed; left: 0; right: 0; top: 0; z-index: 9500; padding: 18px 18px 14px; box-sizing: border-box;
  background: linear-gradient(#070b14 75%, rgba(7,11,20,0)); color: #fff; font-weight: 700; }
#promo-cap .tag { display: inline-block; font-size: 15px; color: #070b14; background: #facc15; border-radius: 6px; padding: 3px 9px; margin-bottom: 9px; }
#promo-cap .cap { white-space: nowrap; font-size: 20px; line-height: 1.45; letter-spacing: .01em; }
.y { color: #facc15; } .r { color: #f87171; } .g { color: #4ade80; }
#promo-full small { font-size: 14px; color: #94a3b8; }
#promo-file { position: fixed; left: 50%; z-index: 9600; padding: 12px 18px; border-radius: 12px; background: #e5e7eb; color: #0b1020;
  font-weight: 800; font-size: 17px; box-shadow: 0 12px 30px rgba(0,0,0,.6); white-space: nowrap; }
#promo-data { position: fixed; left: 0; right: 0; bottom: 5px; z-index: 9900; text-align: center; font-size: 8.5px; color: #94a3b8; white-space: nowrap; }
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
};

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
