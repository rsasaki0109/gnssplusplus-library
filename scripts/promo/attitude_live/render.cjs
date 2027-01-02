// Render the vertical film of film.js: node render.cjs DATA_DIR OUT.mp4 [ja|en] [only these frames, e.g. 30,280,500]
// FILM=attitude_gap, attitude_check, antenna_layout, antenna_map, overview, flexible_frame, rotor_shake, imu_check, imu_warning or city_flight renders the film of that folder beside this one instead (its data: make_data.sh, .py or .mjs there).
//
// DATA_DIR holds live.csv, made with `bash make_data.sh DATA_DIR`. Needs Playwright with Chromium and ffmpeg.
// With a list of frames it writes OUT.mp4.<frame>.jpg instead.

const { chromium } = require('playwright');
const { spawn } = require('node:child_process');
const { once } = require('node:events');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');

const [data, out, lang = 'ja', only] = process.argv.slice(2);
const ROOT = path.resolve(__dirname, '../../..');
const TYPES = { '.html': 'text/html', '.js': 'text/javascript' };
const WORKERS = 4;

async function main() {
  const server = http.createServer((request, response) => {
    const name = path.posix.normalize(request.url.split('?')[0]);
    const file = name.startsWith('/data/') ? path.join(data, name.slice(6)) : path.join(ROOT, name);
    fs.readFile(file, (error, body) => {
      response.writeHead(error ? 404 : 200, { 'content-type': TYPES[path.extname(file)] || 'text/plain' });
      response.end(body);
    });
  });
  await new Promise((resolve) => { server.listen(0, '127.0.0.1', resolve); });
  const pages = await Promise.all(Array.from({ length: WORKERS }, async () => {
    const browser = await chromium.launch(); // one each: pages of one browser draw one after the other
    const page = await browser.newPage({ viewport: { width: 1080, height: 1920 } });
    page.on('pageerror', (error) => { console.error(error.message); process.exitCode = 1; });
    await page.goto(`http://127.0.0.1:${server.address().port}/scripts/promo/${process.env.FILM || 'attitude_live'}/index.html?lang=${lang}`);
    await page.waitForFunction('window.ready');
    return page;
  }));
  console.log(JSON.stringify(await pages[0].evaluate('window.info')));
  const frames = only ? only.split(',').map(Number) : Array.from({ length: await pages[0].evaluate('window.frames') }, (_, i) => i);
  const film = only ? null : spawn('ffmpeg', ['-y', '-v', 'error', '-f', 'image2pipe', '-c:v', 'mjpeg', '-framerate', '30', '-i', '-',
    '-c:v', 'libx264', '-preset', 'medium', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], { stdio: ['pipe', 'inherit', 'inherit'] });
  const ended = film && once(film, 'close');
  for (let k = 0; k < frames.length; k += WORKERS) { // straight into ffmpeg: no pictures on the disk
    const batch = await Promise.all(frames.slice(k, k + WORKERS).map((n, i) => pages[i].evaluate((m) => window.frame(m), n)));
    for (const [i, picture] of batch.entries()) {
      const bytes = Buffer.from(picture.split(',')[1], 'base64');
      if (only) fs.writeFileSync(`${out}.${frames[k + i]}.jpg`, bytes);
      else if (!film.stdin.write(bytes)) await once(film.stdin, 'drain');
    }
  }
  if (film) { film.stdin.end(); const [code] = await ended; if (code) throw new Error(`ffmpeg ended with ${code}`); }
  await Promise.all(pages.map((page) => page.context().browser().close()));
  server.close();
}

main().catch((error) => { console.error(error); process.exit(1); });
