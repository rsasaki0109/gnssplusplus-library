// Render the film of mounting_pitch/film.js: node render.cjs DATA_DIR OUT.mp4 [en|ja] [wide|tall] [only these frames, e.g. 30,280,700]
// DATA_DIR holds run1.att.csv and run1.pos of the whole PPC-Dataset Tokyo run1, made with
//   gnss fuse --data-dir tokyo/run1 --lever-arm 0.31,0,0.55 --preset vehicle-attitude --out run1.pos --attitude-csv run1.att.csv
//     --attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0.5,0.5,1 --attitude-mounting-pitch
// Needs Playwright with Chromium and ffmpeg. With a list of frames it writes OUT.mp4.<frame>.jpg instead.

const { chromium } = require('playwright');
const { execFileSync } = require('node:child_process');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');

const [data, out, lang = 'en', shape = 'wide', only] = process.argv.slice(2);
const ROOT = path.resolve(__dirname, '../../..');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript' };
const FRAMES = 27 * 30;
const [W, H] = shape === 'tall' ? [1080, 1920] : [1920, 1080];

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
  const work = fs.mkdtempSync(path.join(os.tmpdir(), 'mounting_pitch_'));
  const frames = only ? only.split(',').map(Number) : Array.from({ length: FRAMES }, (_, i) => i);
  const workers = Math.min(4, os.cpus().length, frames.length);
  await Promise.all(Array.from({ length: workers }, async (_, k) => {
    const browser = await chromium.launch(); // one each: pages of one browser draw one after the other
    const page = await browser.newPage();
    page.on('pageerror', (error) => { console.error(error.message); process.exitCode = 1; });
    await page.goto(`http://127.0.0.1:${server.address().port}/scripts/promo/mounting_pitch/index.html?lang=${lang}`);
    await page.waitForFunction('window.ready');
    for (let n = k; n < frames.length; n += workers) {
      const picture = await page.evaluate(([i, w, h]) => window.frame(i, w, h), [frames[n], W, H]);
      const file = only ? `${out}.${frames[n]}.jpg` : path.join(work, `${String(frames[n]).padStart(4, '0')}.jpg`);
      fs.writeFileSync(file, Buffer.from(picture.split(',')[1], 'base64'));
    }
    await browser.close();
  }));
  server.close();
  if (!only) {
    execFileSync('ffmpeg', ['-y', '-v', 'error', '-framerate', '30', '-i', path.join(work, '%04d.jpg'),
      '-c:v', 'libx264', '-preset', 'slow', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out]);
  }
  fs.rmSync(work, { recursive: true });
}

main().catch((error) => { console.error(error); process.exit(1); });
