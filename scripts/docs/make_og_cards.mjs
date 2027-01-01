#!/usr/bin/env node
// Link preview cards (Open Graph / X "summary_large_image", 1200x630) for the
// demo pages: runs each demo on the assembled site in headless Chromium, takes
// its main picture and lays it out with the page title.
//
//   python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out site/app
//   node scripts/docs/make_og_cards.mjs site pages/img [name ...]
//
// Writes og-sky.jpg, og-prop.jpg, og-spoof.jpg, og-logcheck.jpg, og-simulator.jpg, og-attitude.jpg, og-antennas.jpg, og-drone.jpg,
// og-echo.jpg, og-imu.jpg and og-home.jpg (the landing page, pages/index.html); the pages' og:image tags at them on the Pages site (pages/ is copied to the site root).

import { createReadStream, existsSync, statSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';

import { setupHero } from './promo_hero.mjs';

const [siteArg, outArg, ...names] = process.argv.slice(2);
if (!siteArg || !outArg) {
  console.error('usage: make_og_cards.mjs <site dir> <out dir> [name ...]');
  process.exit(2);
}
const siteDir = resolve(siteArg);
const outDir = resolve(outArg);
if (!existsSync(join(siteDir, 'app', 'spoof.html'))) throw new Error(`no app/spoof.html under ${siteDir}`);

const require = createRequire(process.env.PLAYWRIGHT_PREFIX
  ? join(process.env.PLAYWRIGHT_PREFIX, 'package.json') : join(process.cwd(), 'package.json'));
const { chromium } = require('playwright');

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

const CARDS = [
  {
    name: 'sky',
    url: 'sky.html#spot=shibuya&h=14&p=35.659550,139.700600&lang=ja',
    ready: () => /機/.test(document.querySelector('#point-headline').textContent),
    shot: '#map',
    title: 'ビル街の<br>衛星見え方<br>マップ',
    sub: '渋谷・丸の内・NY・ロンドンの路上で、ビルに遮られずに見える衛星は？',
    en: 'Street-level GNSS visibility map',
  },
  {
    name: 'prop',
    url: 'prop.html#spot=marunouchi&h=13&lang=ja',
    ready: () => /直接/.test(document.querySelector('#headline').textContent),
    shot: '#scene',
    title: 'ビル街の<br>電波伝搬<br>シミュレーター',
    sub: '全衛星の電波を 3D 建物でレイトレース。反射で位置は何 m ずれる？',
    en: 'GNSS radio propagation through 3D buildings',
  },
  {
    name: 'spoof',
    url: 'spoof.html#target=tower&lang=ja',
    run: '#run',
    ready: () => !document.querySelector('#verdict').hidden,
    shot: ['#verdict', '#map'],
    title: 'GPS<br>スプーフィング<br>攻撃と検知',
    sub: '東京駅の受信機が「東京タワーにいる」と思い込む。見破れるか？',
    en: 'GPS spoofing: attack and detection',
  },
  {
    name: 'logcheck',
    url: 'logcheck.html#sample=spoofed&lang=ja',
    ready: () => !document.querySelector('#details').hidden,
    shot: ['#verdict', '#timeline'],
    title: 'その GPS ログ<br>妨害されて<br>いない？',
    sub: 'スマホのログを置くだけ。妨害や偽信号の疑いを、時間と地図で表示',
    en: 'Was your GPS jammed or spoofed?',
  },
  {
    name: 'simulator',
    url: 'prop.html#lang=ja&spot=shibuya',
    hero: true, // the picture fills the card, under the text
    title: 'この道で RTK<br>フィックスする？',
    sub: '走る前に、ブラウザで分かる',
    en: 'Will RTK fix on this street? Simulate it first',
    foot: '無料の GNSS シミュレータ',
  },
  {
    name: 'attitude',
    url: 'attitude.html#lang=ja&t=14',
    ready: () => /^0:14/.test(document.querySelector('#clock').textContent),
    shot: '#scene',
    title: '車の姿勢を<br>3Dで見る',
    sub: 'GNSS と慣性センサーから求めた傾きと向きを、東京の実走行で再生',
    en: 'See how the car tilts and turns in 3D',
    foot: 'ブラウザで動く',
  },
  {
    name: 'antennas',
    url: 'antennas.html?full#lang=ja',
    closer: 3, // steps of the wheel
    ready: () => /通り/.test(document.querySelector('#verdict').textContent),
    shot: '#scene',
    title: '衛星の電波で<br>ドローンの傾きを<br>当てる',
    sub: 'アンテナ4つに届く波のずれ。それに合う姿勢は、何通りある？',
    en: 'How a drone finds its tilt from satellite waves',
    foot: 'ブラウザで動く（シミュレーション）<br><small>建物：国交省 PLATEAU（新宿区）を加工、CC&nbsp;BY&nbsp;4.0</small>',
  },
  {
    name: 'drone',
    url: 'drone.html?full#lang=ja&t=16',
    ready: () => /誤差/.test(document.querySelector('#verdict').textContent),
    shot: '#scene',
    title: 'アンテナから<br>ドローンの姿勢を<br>計算する',
    sub: 'RINEXファイルとアンテナの位置から、傾きと向きを3Dで再生。',
    en: 'Drone attitude from several GNSS antennas',
    foot: 'ブラウザで動く（見本はシミュレーション）<br><small>建物：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0</small>',
  },
  {
    name: 'echo',
    url: 'echo.html#lang=ja&t=22', // 64 degrees off
    closer: 4,
    css: '#stage { width: 530px; } #scene { width: 530px !important; height: 461px !important; aspect-ratio: auto !important; }', // as wide as the card shows, so that nothing is cut off
    ready: () => /\d/.test(document.querySelector('#max-drop').textContent) && /\d/.test(document.querySelector('#off').textContent),
    shot: '#stage',
    title: 'ビルの反射で<br>ドローンが<br>傾きを間違える',
    sub: '反射した電波を見破って外すと、姿勢はどこまで戻る？',
    en: 'Signals off buildings, and how to leave them out',
    foot: 'ブラウザで動く（シミュレーション）<br><small>建物：国交省 PLATEAU（新宿区）を加工、CC&nbsp;BY&nbsp;4.0</small>',
  },
  {
    name: 'imu',
    url: 'imu.html#lang=ja&sample=moments',
    css: '#charts { width: 646px; background: #0f172a; padding: 14px; } #readout { display: none; } .imu canvas.chart { height: 184px; }',
    ready: () => /向きません/.test(document.querySelector('#verdict').textContent),
    shot: '#charts',
    title: 'その IMU、<br>姿勢計算に<br>使える？',
    sub: 'CSVを置くだけ。揺れ、抜け、モーターによるずれを調べます。',
    en: 'Check an IMU recording in your browser',
    foot: 'ファイルは外に送りません<br>（絵はシミュレーション）',
  },
  {
    name: 'home',
    url: 'drone.html#lang=ja&t=16',
    closer: 1,
    ready: () => /誤差/.test(document.querySelector('#verdict').textContent),
    fill: { width: 1690, height: 740, left: 0, top: -150 }, // the scene fills the card, the drone right of the text
    shot: '#scene',
    title: 'GNSSを<br>ブラウザで<br>試す',
    sub: '測位、ビルの反射、ドローンの姿勢',
    en: 'GNSS in your browser: positioning, reflections, attitude',
    foot: '無料・オープンソース。絵はシミュレーション<br><small>建物：国交省 PLATEAU（新宿区）を加工、CC&nbsp;BY&nbsp;4.0</small>',
  },
];

const browser = await chromium.launch();
const options = { viewport: { width: 1280, height: 900 }, deviceScaleFactor: 1, locale: 'ja-JP' };
const page = await browser.newPage(options);
for (const card of CARDS.filter((c) => !names.length || names.includes(c.name))) {
  const demo = await browser.newPage(card.closer ? { ...options, deviceScaleFactor: 2 } : options);
  const errors = [];
  demo.on('pageerror', (e) => errors.push(e));
  await demo.goto(base + card.url, { waitUntil: 'networkidle' });
  if (card.hero) {
    await demo.setViewportSize({ width: 1200, height: 630 });
    await setupHero(demo);
    await demo.evaluate(() => window.promoHero(30, { yaw: 200, pitch: 24, zoom: 1.45, x: 0.23, y: 0.06 }));
  } else {
    if (card.run) await demo.click(card.run);
    await demo.waitForFunction(card.ready, null, { timeout: 300000 });
    if (card.css) {
      await demo.addStyleTag({ content: card.css });
      await demo.evaluate(() => window.dispatchEvent(new Event('resize'))); // charts are drawn to size
    }
    if (card.fill) {
      await demo.setViewportSize({ width: 1200, height: 630 });
      await demo.addStyleTag({ content: `${card.shot} { position: fixed !important; z-index: 9999; max-width: none !important; max-height: none !important; border-radius: 0 !important; ${Object.entries(card.fill).map(([k, v]) => `${k}: ${v}px !important`).join('; ')} }` });
    }
    if (card.closer) { // hold the waves first: without a graphics card the whole town takes a second a picture
      await demo.evaluate(() => { document.querySelector('#waves')?.click(); });
      await demo.waitForTimeout(4000);
      await demo.evaluate(([sel, n]) => { for (let k = 0; k < n; k += 1) document.querySelector(sel).dispatchEvent(new WheelEvent('wheel', { deltaY: -100, cancelable: true })); }, [card.shot, card.closer]);
      await demo.waitForTimeout(5000);
    }
  }
  await demo.waitForTimeout(500);
  await demo.evaluate(() => { for (const b of document.querySelectorAll('.map-show, #meter button')) b.style.display = 'none'; });
  const shots = [];
  for (const sel of [card.hero ? '#promo-hero' : card.shot].flat()) shots.push((await (card.fill ? demo.screenshot() : demo.locator(sel).screenshot())).toString('base64'));
  await demo.close();
  if (errors.length) throw errors[0];
  const pictures = shots.map((b64) => `<img src="data:image/png;base64,${b64}">`).join('');
  await page.setContent(`<!doctype html><html><head><meta charset="utf-8"><style>
    * { box-sizing: border-box; margin: 0; }
    body { width: 1200px; height: 630px; overflow: hidden; color: #e5e7eb;
      font-family: "Hiragino Sans", "Noto Sans CJK JP", "Noto Sans JP", system-ui, sans-serif;
      background: radial-gradient(900px 500px at 10% -10%, #1e1b4b 0%, #070b16 60%); display: flex; }
    .text { width: 520px; padding: 56px 34px 44px 56px; display: flex; flex-direction: column; }
    .brand { color: #94a3b8; font-weight: 700; font-size: 26px; }
    .brand b { color: #e5e7eb; }
    h1 { margin-top: 40px; font-size: 52px; line-height: 1.18; font-weight: 800; }
    p { margin-top: 26px; font-size: 26px; line-height: 1.5; color: #cbd5e1; }
    .foot { margin-top: auto; font-size: 21px; color: #94a3b8; }
    .foot span { color: #fda4af; font-weight: 700; }
    .pics { width: 680px; padding: 34px 34px 34px 0; display: flex; flex-direction: column; gap: 12px; justify-content: center; }
    .pics img { display: block; width: 100%; min-height: 0; object-fit: cover; object-position: center; border-radius: 16px; flex: 0 1 auto; }
    .pics img:last-child { flex: 1 1 0; }
    .hero .pics { position: absolute; inset: 0; width: 1200px; padding: 0; }
    .hero .pics img { border-radius: 0; }
    .hero .text { position: relative; z-index: 1; width: 1200px; background: linear-gradient(90deg, rgba(4,8,20,.85), rgba(4,8,20,.5) 42%, transparent 62%); text-shadow: 0 3px 16px #020617; }
    .hero h1 { color: #fff; font-size: 78px; font-weight: 900; margin-top: 62px; -webkit-text-stroke: 1.5px #fff; white-space: nowrap; }
    .hero p { font-size: 38px; font-weight: 800; color: #facc15; }
    .hero .foot { font-size: 24px; color: #e2e8f0; } .hero .foot span { color: #7dd3fc; font-size: 28px; }
    .day { color: #1f2937; } .day .text { background: linear-gradient(90deg, rgba(247,244,237,.96), rgba(247,244,237,.88) 36%, rgba(247,244,237,0) 62%); text-shadow: none; }
    .day h1 { color: #1f2937; -webkit-text-stroke: 0; margin-top: 40px; } .day p { color: #0f766e; font-size: 34px; } .day .brand, .day .brand b { color: #1f2937; }
    .day .foot, .day .foot span { color: #374151; font-size: 21px; }
  </style></head><body class="${card.hero ? 'hero' : card.fill ? 'hero day' : ''}">
    <div class="text"><div class="brand"><b>libgnss++</b> Web</div><h1>${card.title}</h1><p>${card.sub}</p>
      <div class="foot">${card.en}<br><span>${card.foot || 'ブラウザで動く（WebAssembly）'}</span></div></div>
    <div class="pics">${pictures}</div></body></html>`);
  await page.evaluate(() => Promise.all([...document.images].map((i) => i.decode())));
  const jpg = await page.screenshot({ type: 'jpeg', quality: 82, clip: { x: 0, y: 0, width: 1200, height: 630 } });
  const out = join(outDir, `og-${card.name}.jpg`);
  writeFileSync(out, jpg);
  console.log(`${out}: ${jpg.length} bytes`);
}
await browser.close();
server.close();
