// Pictures of web/imu.html for film.js: node page_shots.cjs SITE_DIR DATA_DIR [ja|en]; SITE_DIR is what wasm/assemble_site.py made (--out SITE_DIR/app).
// The two recordings are opened as a visitor would: the file chosen, then "tied down" ticked.
const { chromium } = require('playwright');
const fs = require('node:fs');
const http = require('node:http');
const path = require('node:path');

const [site, data, lang = 'ja'] = process.argv.slice(2);
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css' };
(async () => {
  const server = http.createServer((request, response) => {
    const file = path.join(site, path.posix.normalize(request.url.split('?')[0]));
    fs.readFile(file, (error, body) => { response.writeHead(error ? 404 : 200, { 'content-type': TYPES[path.extname(file)] || 'text/plain' }); response.end(body); });
  });
  await new Promise((resolve) => { server.listen(0, '127.0.0.1', resolve); });
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 520, height: 1400 }, deviceScaleFactor: 2 });
  await page.goto(`http://127.0.0.1:${server.address().port}/app/imu.html#lang=${lang}`, { waitUntil: 'networkidle' });
  await page.waitForSelector('#charts:not([hidden])');
  const card = page.locator('.stage .card').first();
  const shot = async (name) => { const box = await card.boundingBox(); await page.screenshot({ path: path.join(data, `page_${name}_${lang}.png`), clip: { x: box.x, y: box.y, width: box.width, height: 800 } }); };
  await page.setInputFiles('#file', { name: 'x.csv', mimeType: 'text/csv', buffer: Buffer.from('a,b\n') }); // none open: as before the first file
  await page.waitForSelector('#charts', { state: 'hidden' });
  await page.evaluate(() => { document.querySelector('#status').textContent = ''; });
  await shot('empty');
  for (const name of ['moments', 'means']) {
    await page.setInputFiles('#file', { name: 'imu.csv', mimeType: 'text/csv', buffer: fs.readFileSync(path.resolve(__dirname, `../../../tests/fixtures/imu_check/${name}.csv`)) });
    await page.waitForFunction(() => /^imu.csv ·/.test(document.querySelector('#status').textContent));
    await page.evaluate(() => { document.querySelector('#tied').checked = false; });
    await page.click('#tied');
    console.log(name, await page.textContent('#verdict'), JSON.stringify(await card.boundingBox()));
    await page.evaluate(() => window.scrollTo(0, 0));
    await shot(name);
  }
  await browser.close();
  server.close();
})();
