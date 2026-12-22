#!/usr/bin/env node
// Vertical promo video (1080x1920, ~27 s, for X / Shorts) of the three demo
// pages: radio propagation along a route, the street-level visibility map and
// the spoofing lab. Runs them on the assembled site in headless Chromium with
// a paused page clock, steps it one frame at a time, adds captions over a
// staged layout and joins the scenes with ffmpeg crossfades.
//
//   python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out site/app
//   node scripts/docs/make_promo_video.mjs site out [ja|en ...]
//
// Writes out/promo_<lang>.mp4 (frames are kept under out/frames-<lang>/).
// Needs ffmpeg on PATH. The videos are not committed; post them by hand.

import { execFileSync } from 'node:child_process';
import fs, { createReadStream, existsSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';

const [siteArg, outArg, ...langArgs] = process.argv.slice(2);
if (!siteArg || !outArg) {
  console.error('usage: make_promo_video.mjs <site dir> <out dir> [ja|en ...]');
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
const SEGMENTS = ['intro', 'prop', 'sky', 'spoof', 'outro'];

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
.y { color: #facc15; } .r { color: #f87171; }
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
};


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
    outDir = join(outRoot, `frames-${lang}`);
    fs.rmSync(outDir, { recursive: true, force: true });
    for (const [name, fn] of Object.entries(scenes)) {
      const t0 = Date.now();
      await fn();
      console.log(`${lang} ${name}: ${((Date.now() - t0) / 1000).toFixed(1)} s`);
    }
    const out = join(outRoot, `promo_${lang}.mp4`);
    assemble(outDir, out);
    console.log(`wrote ${out}`);
  }
} finally {
  await browser.close();
  server.close();
}
