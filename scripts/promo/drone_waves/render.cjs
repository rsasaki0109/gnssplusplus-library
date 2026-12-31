// Render the film of drone_waves/film.js: node render.cjs DATA_DIR OUT [en,ja] [only these frames, e.g. 30,280,700]
// It writes OUT_en.mp4 and OUT_ja.mp4: the town takes most of the time, so both are drawn over one picture.
// DATA_DIR holds drone.json, made with prepare.py from a flight of scripts/analysis/simulate_drone_flight.py.
// Needs Playwright with Chromium and ffmpeg. With a list of frames it writes OUT_en.<frame>.jpg instead.

const { chromium } = require('playwright');
const { execFileSync } = require('node:child_process');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');

const [data, out, spoken = 'en', only] = process.argv.slice(2);
const langs = spoken.split(',');
const ROOT = path.resolve(__dirname, '../../..');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json' };
const FRAMES = 33 * 30;
const [W, H] = [1920, 1080];

const server = http.createServer((request, response) => {
  const name = path.posix.normalize(request.url.split('?')[0]);
  const file = name.startsWith('/data/') ? path.join(data, name.slice(6)) : path.join(ROOT, name);
  fs.readFile(file, (error, body) => {
    response.writeHead(error ? 404 : 200, { 'content-type': TYPES[path.extname(file)] || 'text/plain' });
    response.end(body);
  });
});

async function main() {
  await new Promise((resolve) => { server.listen(0, '127.0.0.1', resolve); });
  const work = fs.mkdtempSync(path.join(os.tmpdir(), 'drone_waves_'));
  const frames = only ? only.split(',').map(Number) : Array.from({ length: FRAMES }, (_, i) => i);
  for (const lang of langs) fs.mkdirSync(path.join(work, lang));
  const workers = Math.min(3, os.cpus().length, frames.length);
  await Promise.all(Array.from({ length: workers }, async (_, k) => {
    const browser = await chromium.launch(); // one each: pages of one browser draw one after the other
    const page = await browser.newPage();
    page.on('pageerror', (error) => { console.error(error.message); process.exitCode = 1; });
    await page.goto(`http://127.0.0.1:${server.address().port}/scripts/promo/drone_waves/index.html`);
    await page.waitForFunction('window.ready');
    for (let n = k; n < frames.length; n += workers) {
      for (const lang of langs) {
        const picture = await page.evaluate(([i, w, h, l]) => window.frame(i, w, h, l), [frames[n], W, H, lang]);
        const file = only ? `${out}_${lang}.${frames[n]}.jpg` : path.join(work, lang, `${String(frames[n]).padStart(4, '0')}.jpg`);
        fs.writeFileSync(file, Buffer.from(picture.split(',')[1], 'base64'));
      }
    }
    await browser.close();
  }));
  server.close();
  if (!only) for (const lang of langs) {
    execFileSync('ffmpeg', ['-y', '-v', 'error', '-framerate', '30', '-i', path.join(work, lang, '%04d.jpg'),
      '-c:v', 'libx264', '-preset', 'slow', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', `${out}_${lang}.mp4`]);
  }
  fs.rmSync(work, { recursive: true });
}

main().catch((error) => { console.error(error); process.exit(1); });
