// Render the vertical film of film.js: node render.cjs DATA_DIR OUT.mp4 [ja|en] [only these frames, e.g. 30,280,500]
//
// DATA_DIR holds flight.csv and turn.csv, the outputs of `gnss multi-antenna` on tests/fixtures/multi_antenna_flight
// (without IMU) and tests/fixtures/multi_antenna_turntable, and page_ja.png / page_en.png, made from the page with
//   node render.cjs DATA_DIR --page https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html
// Needs Playwright with Chromium and ffmpeg. With a list of frames it writes OUT.mp4.<frame>.jpg instead.

const { chromium } = require('playwright');
const { execFileSync } = require('node:child_process');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');

const [data, out, lang = 'ja', only] = process.argv.slice(2);
const ROOT = path.resolve(__dirname, '../../..');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.png': 'image/png' };

async function pages(url) {
  const browser = await chromium.launch();
  await Promise.all(['ja', 'en'].map(async (l) => {
    const page = await browser.newPage({ viewport: { width: 390, height: 844 }, deviceScaleFactor: 3 });
    await page.emulateMedia({ reducedMotion: 'reduce' });
    await page.goto(`${url}#lang=${l}&t=14.6`);
    await page.waitForFunction(() => /2\.2/.test(document.querySelector('#verdict').textContent), null, { timeout: 60000 });
    await page.addStyleTag({ content: '.top, footer { display: none !important }' });
    await page.waitForTimeout(500);
    await page.screenshot({ path: path.join(data, `page_${l}.png`), fullPage: true });
  }));
  await browser.close();
}

async function main() {
  if (out === '--page') { await pages(lang); return; }
  const server = http.createServer((request, response) => {
    const name = path.posix.normalize(request.url.split('?')[0]);
    const file = name.startsWith('/data/') ? path.join(data, name.slice(6)) : path.join(ROOT, name);
    fs.readFile(file, (error, body) => {
      response.writeHead(error ? 404 : 200, { 'content-type': TYPES[path.extname(file)] || 'text/plain' });
      response.end(body);
    });
  });
  await new Promise((resolve) => { server.listen(0, '127.0.0.1', resolve); });
  const work = fs.mkdtempSync(path.join(os.tmpdir(), 'drone_page_'));
  let frames = only ? only.split(',').map(Number) : null;
  const workers = Math.min(4, os.cpus().length, frames ? frames.length : 4);
  await Promise.all(Array.from({ length: workers }, async (_, k) => {
    const browser = await chromium.launch(); // one each: pages of one browser draw one after the other
    const page = await browser.newPage({ viewport: { width: 1080, height: 1920 } });
    page.on('pageerror', (error) => { console.error(error.message); process.exitCode = 1; });
    await page.goto(`http://127.0.0.1:${server.address().port}/scripts/promo/drone_page/index.html?lang=${lang}`);
    await page.waitForFunction('window.ready');
    if (!frames) { const count = await page.evaluate('window.frames'); frames ||= Array.from({ length: count }, (_, i) => i); }
    if (!k) console.log(JSON.stringify(await page.evaluate('window.info')));
    for (let n = k; n < frames.length; n += workers) {
      const picture = await page.evaluate((i) => window.frame(i), frames[n]);
      fs.writeFileSync(only ? `${out}.${frames[n]}.jpg` : path.join(work, `${String(frames[n]).padStart(4, '0')}.jpg`), Buffer.from(picture.split(',')[1], 'base64'));
    }
    await browser.close();
  }));
  server.close();
  if (!only) {
    execFileSync('ffmpeg', ['-y', '-v', 'error', '-framerate', '30', '-i', path.join(work, '%04d.jpg'),
      '-c:v', 'libx264', '-preset', 'medium', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out]);
  }
  fs.rmSync(work, { recursive: true });
}

main().catch((error) => { console.error(error); process.exit(1); });
