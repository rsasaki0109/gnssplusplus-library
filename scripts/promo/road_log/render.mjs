#!/usr/bin/env node
// Render the road-log promo (1080x1920, 30 fps, ja; why.html and trust.html also with PROMO_LANG=en) from scene.html.
//
//   python3 scripts/promo/road_log/prepare_scene.py --out <work>/data
//   (cd <work> && npm i three @fontsource/noto-sans-jp)
//   node scripts/promo/road_log/render.mjs <work> <out.mp4>          full video
//   node scripts/promo/road_log/render.mjs <work> <dir> 1 5.5 10     stills
//
// An optional <work>/music.wav is used as the soundtrack. Needs Playwright and
// ffmpeg. The video is not committed; post it by hand.
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import { createRequire } from 'node:module';
import { dirname, extname, join, normalize, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const { chromium } = createRequire(import.meta.url)('playwright');
const [workArg, outArg, ...stills] = process.argv.slice(2);
if (!outArg) { console.error('usage: render.mjs <work> <out.mp4 | stills dir> [seconds ...]'); process.exit(2); }
const scene = process.env.SCENE || 'scene.html'; // or blame.html, why.html or trust.html
const here = dirname(fileURLToPath(import.meta.url));
const repo = resolve(here, '../../..'), work = resolve(workArg), out = resolve(outArg);
const FPS = 30, WORKERS = +(process.env.WORKERS || 4); // why.html needs about 4.5 GB each
const types = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json', '.png': 'image/png', '.jpg': 'image/jpeg', '.woff2': 'font/woff2' };
const server = http.createServer((req, res) => {
  const p = normalize(decodeURIComponent(new URL(req.url, 'http://x').pathname));
  const f = p === '/' ? join(here, scene) : p.startsWith('/repo/docs/') ? join(repo, p.slice(5)) : join(work, p);
  if (!fs.existsSync(f)) { res.writeHead(404); res.end(); return; }
  res.writeHead(200, { 'content-type': types[extname(f)] || 'application/octet-stream' });
  fs.createReadStream(f).pipe(res);
});
await new Promise((ok) => server.listen(0, '127.0.0.1', ok));
const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
async function open() {
  const page = await browser.newPage({ viewport: { width: 1080, height: 1920 } });
  page.on('pageerror', (e) => { console.error('page error:', e.message); process.exit(1); });
  await page.goto(`http://127.0.0.1:${server.address().port}/?lang=${process.env.PROMO_LANG || 'ja'}`);
  await page.waitForFunction('window.READY', null, { timeout: 120000 });
  return page;
}
async function shot(page, t, opts) {
  await page.evaluate((x) => window.renderAt(x), t);
  return page.screenshot(opts);
}
if (stills.length) {
  fs.mkdirSync(out, { recursive: true });
  const page = await open();
  for (const t of stills) await shot(page, +t, { path: join(out, `t${t}.png`) });
} else {
  const pages = await Promise.all(Array.from({ length: WORKERS }, open));
  const n = Math.round(await pages[0].evaluate('window.DURATION') * FPS);
  const dir = join(work, 'frames');
  fs.rmSync(dir, { recursive: true, force: true });
  fs.mkdirSync(dir, { recursive: true });
  let next = 0;
  await Promise.all(pages.map(async (page) => {
    while (next < n) {
      const i = next++;
      await shot(page, i / FPS, { path: join(dir, String(i).padStart(5, '0') + '.jpg'), type: 'jpeg', quality: 95 });
      if (i % 90 === 0) console.log(`${i}/${n}`);
    }
  }));
  const music = join(work, 'music.wav');
  const audio = fs.existsSync(music) ? ['-i', music, '-c:a', 'aac', '-b:a', '192k', '-shortest'] : [];
  const ff = spawn('ffmpeg', ['-y', '-v', 'error', '-framerate', String(FPS), '-i', join(dir, '%05d.jpg'), ...audio,
    '-c:v', 'libx264', '-crf', '18', '-preset', 'medium', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], { stdio: 'inherit' });
  const code = await new Promise((ok) => ff.on('close', ok));
  if (code) process.exit(code);
}
await browser.close();
server.close();
