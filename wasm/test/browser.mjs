// Browser end-to-end test of the GUI with the real WebAssembly tools.
//
//   node wasm/test/browser.mjs <site dir> [--samples <samples dir>] [--screenshots <dir>]
//
// <site dir> is the output of wasm/assemble_site.py's parent (the GUI under
// <site dir>/app/; with scripts/docs/assemble_pages_root.py also the landing
// page at its root). The site is served on localhost and driven in headless
// Chromium with Playwright: the demo pipeline, RTK + IMU, FGO, SPP and PPP
// runs, the urban canyon demo, the visibility map, radio propagation, spoofing and log check pages, the Observations and Plot views (map tiles answered locally, error
// colouring, PNG export) and "Keep files after reload"; with --samples, also
// Galileo HAS (IDD and E6-B pages), MADOCA-PPP and CLAS on the public samples
// (smoke.mjs PPP_SAMPLES) added through the file input. It fails on any page error, console error or
// request to another site than the map tile hosts.
// Playwright is resolved from $PLAYWRIGHT_PREFIX/node_modules when set (CI
// installs it there), else from the usual module paths.
import { strict as assert } from 'node:assert';
import { createReadStream, existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize, resolve } from 'node:path';
import { deflateSync } from 'node:zlib';

import { PPP_SAMPLES } from './smoke.mjs';

const args = process.argv.slice(2);
const siteDir = resolve(args[0] || 'site');
const shotsAt = args.indexOf('--screenshots');
const shotsDir = shotsAt >= 0 ? resolve(args[shotsAt + 1]) : null;
const samplesAt = args.indexOf('--samples');
const samplesDir = samplesAt >= 0 ? resolve(args[samplesAt + 1]) : null;
if (!existsSync(join(siteDir, 'app', 'index.html'))) throw new Error(`no app/index.html under ${siteDir}`);
if (shotsDir) mkdirSync(shotsDir, { recursive: true });

const require = createRequire(process.env.PLAYWRIGHT_PREFIX
  ? join(process.env.PLAYWRIGHT_PREFIX, 'package.json') : import.meta.url);
const { chromium } = require('playwright');

const TYPES = {
  '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css',
  '.json': 'application/json', '.wasm': 'application/wasm', '.png': 'image/png', '.svg': 'image/svg+xml',
};
const server = createServer((req, res) => {
  const url = new URL(req.url, 'http://localhost');
  let path = normalize(join(siteDir, decodeURIComponent(url.pathname)));
  if (!path.startsWith(siteDir) || !existsSync(path)) { res.writeHead(404); res.end(); return; }
  if (statSync(path).isDirectory()) path = join(path, 'index.html');
  res.writeHead(200, { 'content-type': TYPES[extname(path)] || 'application/octet-stream' });
  createReadStream(path).pipe(res);
});
await new Promise((ok) => server.listen(0, '127.0.0.1', ok));
const base = `http://127.0.0.1:${server.address().port}/app/`;

// A plain 256x256 tile so the map path runs without the network.
function tilePng() {
  const crcTable = Array.from({ length: 256 }, (_, n) => {
    let c = n;
    for (let k = 0; k < 8; k += 1) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    return c >>> 0;
  });
  const crc = (buf) => { let c = 0xffffffff; for (const b of buf) c = crcTable[(c ^ b) & 0xff] ^ (c >>> 8); return (c ^ 0xffffffff) >>> 0; };
  const chunk = (type, data) => {
    const body = Buffer.concat([Buffer.from(type), data]);
    const out = Buffer.alloc(12 + data.length);
    out.writeUInt32BE(data.length, 0); body.copy(out, 4); out.writeUInt32BE(crc(body), 8 + data.length);
    return out;
  };
  const ihdr = Buffer.alloc(13);
  ihdr.writeUInt32BE(256, 0); ihdr.writeUInt32BE(256, 4); ihdr[8] = 8; ihdr[9] = 2;
  const raw = Buffer.alloc(256 * (1 + 256 * 3));
  for (let y = 0; y < 256; y += 1) for (let x = 0; x < 256; x += 1) raw.set([226, 232, 222], y * 769 + 1 + x * 3);
  return Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), chunk('IHDR', ihdr),
    chunk('IDAT', deflateSync(raw)), chunk('IEND', Buffer.alloc(0))]);
}
const TILE = tilePng();
const TILE_HOSTS = ['tile.openstreetmap.org', 'cyberjapandata.gsi.go.jp'];

const browser = await chromium.launch();
const context = await browser.newContext({
  viewport: { width: 1440, height: 1000 }, deviceScaleFactor: shotsDir ? 2 : 1, acceptDownloads: true,
  // The spoofing page's "Try it where you are" (London).
  geolocation: { latitude: 51.5007, longitude: -0.1246, accuracy: 12 }, permissions: ['geolocation'],
});
const page = await context.newPage();
const problems = [];
const external = [];
let tiles = 0;
page.on('pageerror', (e) => problems.push(`page error: ${e.message}`));
page.on('console', (m) => { if (m.type() === 'error') problems.push(`console error: ${m.text()}`); });
page.on('dialog', (d) => d.accept());
await context.route(/^https?:\/\//, (route) => {
  const url = new URL(route.request().url());
  if (url.hostname === '127.0.0.1') return route.continue();
  if (TILE_HOSTS.includes(url.hostname)) {
    tiles += 1;
    return route.fulfill({ status: 200, contentType: 'image/png', headers: { 'access-control-allow-origin': '*' }, body: TILE });
  }
  external.push(url.href);
  return route.abort();
});

const log = (...a) => console.log(...a);
const text = (sel) => page.textContent(sel).then((t) => (t || '').replace(/\s+/g, ' ').trim());
const files = () => page.$$eval('#file-list li:not(.empty) .name', (els) => els.map((e) => e.firstChild.textContent));
const shot = async (name, locator) => { if (shotsDir) await (locator || page).screenshot({ path: join(shotsDir, name) }); };

try {
  await page.goto(base, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => !document.querySelector('#run-sample').disabled, null, { timeout: 60000 });
  assert.match(await text('#engine'), /WebAssembly/);
  log('engine:', await text('#engine'));

  // Demo pipeline: RTCM3 -> RINEX -> observations -> RTK -> Plot vs reference.
  let t0 = Date.now();
  await page.click('#run-sample');
  await page.waitForFunction(() => /Demo pipeline (finished|stopped)/.test(document.querySelector('#status').textContent), null, { timeout: 300000 });
  assert.match(await text('#status'), /Demo pipeline finished/);
  const stats = await text('#plot-stats');
  const fix = Number((stats.match(/FIX\s*(\d+)/) || [])[1]);
  assert.ok(fix >= 180, `demo RTK FIX epochs: ${fix}`);
  log(`demo pipeline: ${((Date.now() - t0) / 1000).toFixed(1)} s, ${fix} FIX`);
  for (const name of ['rover.obs', 'base.obs', 'base.nav', 'rover_vis.csv', 'rover_rtk.pos', 'rover_rtk.kml']) {
    assert.ok((await files()).includes(name), `missing ${name}`);
  }
  assert.ok(await page.locator('#cv-sky').count(), 'observation skyplot');

  const post = async (label, setup, expectOutputs) => {
    await page.click('button[data-tool="post"]');
    await setup();
    await page.waitForTimeout(150);
    const cmd = await text('#tool-post [data-cmd]');
    assert.ok(!cmd.startsWith('#'), `${label}: ${cmd}`);
    t0 = Date.now();
    await page.click('#post-form button[type="submit"]');
    await page.waitForFunction(() => /Done|Exit code|Failed|Error/.test(document.querySelector('#tool-post [data-meta]').textContent), null, { timeout: 600000 });
    const meta = await text('#tool-post [data-meta]');
    assert.match(meta, /^Done/, `${label}: ${meta}`);
    const outputs = await text('#tool-post [data-outputs]');
    for (const name of expectOutputs) assert.ok(outputs.includes(name), `${label}: missing output ${name} in ${outputs}`);
    log(`${label}: ${((Date.now() - t0) / 1000).toFixed(1)} s · $ ${cmd}`);
  };
  const mode = (m) => page.selectOption('#post-form select[name="mode"]', m);

  // A checkbox ticked in one mode and hidden in the next is not passed on.
  await page.click('button[data-tool="post"]');
  await mode('kinematic');
  await page.check('#post-form input[name="realtime"]');
  assert.match(await text('#tool-post [data-cmd]'), /--realtime/);
  await mode('rtk-imu');
  assert.doesNotMatch(await text('#tool-post [data-cmd]'), /real-time|--realtime/);
  await mode('kinematic');
  await page.uncheck('#post-form input[name="realtime"]');
  await post('RTK + IMU', async () => {
    await mode('rtk-imu');
    await page.selectOption('#post-form select[name="imu"]', 'imu.csv');
    await page.dispatchEvent('#post-form select[name="imu"]', 'change');
  }, ['rover_fused.pos', 'rover_fused_rtk.pos', 'rover_fused.kml']);
  assert.equal(await page.inputValue('#post-form input[name="leverX"]'), '0.31', 'sample IMU lever arm');
  // Vehicle preset, and its attitude in the 3D viewer: a new tab that asks this one for the files.
  await post('RTK + IMU, vehicle-attitude', async () => {
    await page.selectOption('#post-form select[name="preset"]', 'vehicle-attitude');
    assert.match(await text('#tool-post [data-cmd]'), /--preset vehicle-attitude --attitude-csv rover_fused\.att\.csv --attitude-tilt-sigma-scaling --attitude-sigma-floor-deg 0\.5,0\.5,1 --attitude-mounting-pitch --outage-output 0\.2/);
    assert.doesNotMatch(await text('#tool-post [data-cmd]'), /navi776-tc/);
  }, ['rover_fused.pos', 'rover_fused.att.csv']);
  const [viewer] = await Promise.all([context.waitForEvent('page'), page.click('#tool-post [data-outputs] .view-3d')]);
  viewer.on('pageerror', (e) => problems.push(`viewer: ${e.message}`));
  viewer.on('console', (m) => { if (m.type() === 'error') problems.push(`viewer: ${m.text()}`); });
  const shown = () => viewer.waitForFunction(() => document.querySelector('#status').textContent.includes('rover_fused.att.csv'));
  await shown();
  assert.ok(!(await viewer.getAttribute('#status', 'class') || '').includes('error'), await viewer.textContent('#status'));
  assert.match(await viewer.textContent('#speed-now'), /\d/, 'positions came along');
  await viewer.reload();
  await shown();
  log(`View in 3D: ${(await viewer.textContent('#status')).trim()}, ${await viewer.textContent('#clock')}`);
  if (shotsDir) await viewer.screenshot({ path: join(shotsDir, 'web_app_view_in_3d.png') });
  await viewer.close();
  await page.selectOption('#post-form select[name="preset"]', '');
  // Files picked one after another: rover and base end up in their own fields, in either order.
  const obs = (name) => ({ name, mimeType: 'text/plain', buffer: Buffer.from('     3.04           OBSERVATION DATA    M                   RINEX VERSION / TYPE\n') });
  for (const order of [['rover.obs', 'base.obs'], ['base.obs', 'rover.obs'], ['a.obs', 'b.obs']]) {
    const fresh = await context.newPage();
    await fresh.goto(base);
    for (const name of order) await fresh.setInputFiles('#file-input', [obs(name)]);
    await fresh.waitForFunction(() => document.querySelectorAll('#file-list li:not(.empty)').length === 2);
    const chosen = await Promise.all(['rover', 'base'].map((n) => fresh.inputValue(`#post-form select[name="${n}"]`)));
    assert.deepEqual(chosen, order[0] === 'a.obs' ? order : ['rover.obs', 'base.obs'], order.join(', '));
    await fresh.close();
  }
  await shot('web_app_post.png');
  await post('FGO real-data-float', async () => {
    await mode('fgo');
    await page.selectOption('#post-form select[name="fgoPreset"]', 'real-data-float');
  }, ['rover_fgo.pos', 'rover_fgo_summary.json']);
  await post('FGO real-data-fixed', async () => {
    await page.selectOption('#post-form select[name="fgoPreset"]', 'real-data-fixed');
    await page.fill('#post-form input[name="out"]', 'rover_fgo_fixed.pos');
  }, ['rover_fgo_fixed.pos']);
  await post('SPP', async () => { await page.fill('#post-form input[name="out"]', ''); await mode('single'); }, ['rover_spp.pos']);
  await post('PPP static', async () => {
    await mode('ppp-static');
    await page.selectOption('#post-form select[name="rover"]', 'synthetic_ppp.obs');
    await page.waitForFunction(() => document.querySelector('#post-form select[name="nav"]').value === '', null, { timeout: 10000 });
    assert.match(await text('#status'), /navigation set to \(none\)/);
    await page.selectOption('#post-form select[name="sp3"]', 'synthetic_ppp.sp3');
    await page.selectOption('#post-form select[name="clk"]', 'synthetic_ppp.clk');
  }, ['synthetic_ppp_ppp.pos']);

  // Code biases (Bias-SINEX) are offered with SP3 / CLK products only.
  await page.setInputFiles('#file-input', {
    name: 'sample.bia',
    mimeType: 'text/plain',
    buffer: Buffer.from('%=BIA 1.00 COD 2022:331:13573 IGS 2022:328:00000 2022:329:00000 A 00000001\n+BIAS/SOLUTION\n'
      + ' OSB  G063 G01           C1C       2022:328:00000 2022:329:00000 ns                 -1.5036      0.0067\n-BIAS/SOLUTION\n'),
  });
  await page.waitForFunction(() => [...document.querySelectorAll('#file-list .name')].some((e) => e.textContent.includes('sample.bia')), null, { timeout: 30000 });
  await page.click('button[data-tool="post"]');
  await mode('ppp-static');
  await page.selectOption('#post-form select[name="pppCorr"]', 'products');
  assert.ok(await page.isVisible('#post-form select[name="dcb"]'), 'bias file field with products');
  assert.doesNotMatch(await text('#tool-post [data-cmd]'), /--dcb/);
  await page.selectOption('#post-form select[name="dcb"]', 'sample.bia');
  await page.dispatchEvent('#post-form select[name="dcb"]', 'change');
  assert.match(await text('#tool-post [data-cmd]'), /--dcb sample\.bia/);
  await page.selectOption('#post-form select[name="pppCorr"]', 'has-idd');
  await page.dispatchEvent('#post-form select[name="pppCorr"]', 'change');
  assert.ok(!(await page.isVisible('#post-form select[name="dcb"]')), 'no bias file field with SSR corrections');
  assert.doesNotMatch(await text('#tool-post [data-cmd]'), /--dcb/);
  await page.selectOption('#post-form select[name="pppCorr"]', 'products');
  await page.dispatchEvent('#post-form select[name="pppCorr"]', 'change');
  await page.selectOption('#post-form select[name="dcb"]', '');
  await page.dispatchEvent('#post-form select[name="dcb"]', 'change');

  // Plot: no tile request before a map is chosen; then map, error colours, PNG.
  assert.equal(tiles, 0, 'tiles requested before choosing a map');
  await page.click('button[data-tool="plot"]');
  await page.selectOption('#plot-sol1', 'rover_rtk.pos');
  await page.selectOption('#plot-sol2', 'rover_fused.pos');
  await page.selectOption('#plot-ref', 'reference.csv');
  await page.selectOption('#plot-color', 'error');
  await page.selectOption('#plot-map', 'osm');
  await page.waitForFunction(() => /Map zoom \d+$/.test(document.querySelector('#plot-map-note span')?.textContent || ''), null, { timeout: 30000 });
  assert.ok(tiles > 0, 'map tiles requested');
  assert.match(await text('#plot-legend'), /horizontal error:/);
  assert.match(await text('#plot-stats'), /Horizontal RMS/);
  await shot('web_app_plot.png', page.locator('.card.gt'));
  const [png] = await Promise.all([page.waitForEvent('download'), page.click('[data-png="gt"]')]);
  const pngPath = await png.path();
  assert.ok(statSync(pngPath).size > 10000, 'ground-track PNG');
  log(`plot: map ${await text('#plot-map-note')}, PNG ${statSync(pngPath).size} bytes, ${tiles} tile requests`);

  // Keep files across a reload, then clean up.
  const before = await files();
  await page.check('#keep-files');
  await page.waitForFunction(() => /kept: \d+ files/.test(document.querySelector('#keep-files-note').textContent), null, { timeout: 60000 });
  await page.reload({ waitUntil: 'networkidle' });
  await page.waitForFunction((n) => document.querySelectorAll('#file-list li:not(.empty)').length === n, before.length, { timeout: 60000 });
  assert.deepEqual(await files(), before);
  await page.uncheck('#keep-files');
  await page.waitForTimeout(500);
  log(`keep files: ${before.length} files restored after reload`);

  if (samplesDir) {
    // PPP corrections: the samples go in through the file input like a user's files.
    const paths = Object.entries(PPP_SAMPLES).flatMap(([tree, list]) => list.map((path) => join(samplesDir, tree, path)));
    const names = paths.map((path) => path.split('/').pop());
    await page.setInputFiles('#file-input', paths);
    await page.waitForFunction((want) => {
      const have = [...document.querySelectorAll('#file-list li:not(.empty) .name')].map((e) => e.firstChild.textContent);
      return want.every((name) => have.includes(name));
    }, names, { timeout: 60000 });
    const fixedSolutions = async () => Number((/PPP fixed solutions: (\d+)/.exec(await text('#tool-post [data-log]')) || [])[1]);

    await post('MADOCA-PPP (L6E + L6D, AR)', async () => {
      await mode('ppp-kinematic');
      await page.selectOption('#post-form select[name="pppCorr"]', 'madoca');
      await page.selectOption('#post-form select[name="rover"]', 'MIZU00JPN_R_20250910000_01D_30S_MO.rnx');
      await page.selectOption('#post-form select[name="nav"]', 'BRDM00DLR_S_20250910000_01D_MN.rnx');
      await page.selectOption('#post-form select[name="antex"]', 'igs20.atx');
      await page.check('#post-form input[name="enableAr"]');
      await page.fill('#post-form input[name="maxEpochs"]', '120');
      const ticked = (list) => page.$$eval(`${list} input:checked`, (els) => els.map((e) => e.value));
      assert.deepEqual(await ticked('#post-l6e'), ['2025091A.204.l6', '2025091A.206.l6'], 'L6E logs ticked by kind');
      assert.deepEqual(await ticked('#post-l6d'), ['2025091A.200.l6', '2025091A.201.l6'], 'L6D logs ticked by kind');
      assert.ok(await page.isHidden('#post-form select[name="sp3"]'), 'SP3 hidden for MADOCA');
    }, ['MIZU00JPN_R_20250910000_01D_30S_MO_madoca.pos', 'MIZU00JPN_R_20250910000_01D_30S_MO_madoca.kml']);
    const madocaFix = await fixedSolutions();
    assert.ok(madocaFix >= 85, `MADOCA PPP fixed solutions: ${madocaFix}`);
    log(`MADOCA-PPP: ${madocaFix} PPP fixed solutions`);
    await shot('web_app_madoca.png');

    await post('CLAS (L6, experimental)', async () => {
      await mode('ppp-static');
      await page.selectOption('#post-form select[name="pppCorr"]', 'clas');
      await page.selectOption('#post-form select[name="rover"]', '0627239Q.obs');
      await page.selectOption('#post-form select[name="nav"]', 'sept_2019239.nav');
      await page.selectOption('#post-form select[name="clasL6"]', '2019239Q.l6');
      await page.selectOption('#post-form select[name="antex"]', '');
      await page.fill('#post-form input[name="maxEpochs"]', '60');
      assert.ok(await page.isHidden('#post-form input[name="enableAr"]'), 'AR hidden for CLAS');
    }, ['0627239Q_clas.pos']);
    assert.match(await text('#tool-post [data-cmd]'), /--ssr 2019239Q\.l6 --clas-osr/);

    await post('Galileo HAS (IDD)', async () => {
      await mode('ppp-static');
      await page.selectOption('#post-form select[name="pppCorr"]', 'has-idd');
      await page.selectOption('#post-form select[name="rover"]', 'OBE42023229c.obs');
      await page.selectOption('#post-form select[name="nav"]', 'OBE42023229c.nav');
      await page.selectOption('#post-form select[name="hasIdd"]', 'idd2023229c.rtc');
      await page.fill('#post-form input[name="maxEpochs"]', '600');
      assert.ok(await page.isHidden('#post-form input[name="enableAr"]'), 'AR hidden for HAS');
    }, ['OBE42023229c_has.pos']);
    assert.match(await text('#tool-post [data-cmd]'), /--ssr-rtcm idd2023229c\.rtc --ssr-rtcm-profile has-idd/);

    await post('Galileo HAS (E6-B pages)', async () => {
      await page.selectOption('#post-form select[name="pppCorr"]', 'has-sis');
      await page.selectOption('#post-form select[name="rover"]', '046r_rnx.obs');
      await page.selectOption('#post-form select[name="nav"]', '046r_rnx.nav');
      await page.selectOption('#post-form select[name="hasPages"]', '046r_gale6.txt');
      await page.fill('#post-form input[name="maxEpochs"]', '600');
    }, ['046r_rnx_has.pos']);
    assert.match(await text('#tool-post [data-cmd]'), /--has-pages 046r_gale6\.txt --has-pages-format cssrlib/);
    await shot('web_app_has.png');

    await post('BeiDou PPP-B2b', async () => {
      await page.selectOption('#post-form select[name="pppCorr"]', 'b2b');
      await page.selectOption('#post-form select[name="rover"]', '046r_rnx.obs');
      await page.selectOption('#post-form select[name="nav"]', '046r_rnx.nav');
      // The B2b log is sniffed as its own kind, apart from the HAS pages.
      assert.deepEqual(await page.$$eval('#post-form select[name="b2bLog"] option', (els) => els.map((e) => e.value)),
        ['046r_bdsb2b.txt']);
      await page.selectOption('#post-form select[name="antex"]', 'igs20.atx');
      await page.fill('#post-form input[name="elevationMask"]', '10');
      await page.fill('#post-form input[name="maxEpochs"]', '600');
      assert.ok(await page.isHidden('#post-form input[name="enableAr"]'), 'AR hidden for PPP-B2b');
    }, ['046r_rnx_b2b.pos']);
    assert.match(await text('#tool-post [data-cmd]'), /--b2b 046r_bdsb2b\.txt --antex igs20\.atx/);
    assert.match(await text('#tool-post [data-log]'), /b2b: C59: \d+ messages \(0 CRC failures/);
    await shot('web_app_b2b.png');

    // Plot: PPP convergence of the HAS IDD run against the OBE4 coordinate.
    await page.click('button[data-tool="plot"]');
    await page.selectOption('#plot-map', '');
    await page.selectOption('#plot-sol1', 'OBE42023229c_has.pos');
    await page.selectOption('#plot-sol2', '');
    await page.selectOption('#plot-ref', '');
    await page.selectOption('#plot-color', 'quality');
    await page.fill('#plot-ref-point', '4186704.2262 834903.7677 4723664.9337');
    await page.dispatchEvent('#plot-ref-point', 'change');
    await page.selectOption('#plot-aux', 'herr');
    await page.waitForFunction(() => /Converged: H < 0\.2 m after/.test(document.querySelector('#plot-stats').textContent), null, { timeout: 30000 });
    const conv = await text('#plot-stats');
    const hMin = Number((/Converged: H < 0\.2 m after\s*(\d+\.\d) min/.exec(conv) || [])[1]);
    // Native gnss ppp: H < 0.2 m from 5.8 min of the 10-minute run.
    assert.ok(hMin > 5 && hMin < 7, `HAS IDD convergence: ${conv}`);
    assert.match(conv, /H \/ U at 10 min \(m\)/);
    log(`plot convergence: HAS IDD H < 0.2 m after ${hMin} min`);
    await shot('web_app_convergence.png', page.locator('#plot-grid'));
  }

  // Canyon demo: moving the street azimuth slider re-runs simulate -> receive
  // -> SPP / map-aided when it is released.
  await page.click('button[data-tool="canyon"]');
  await page.fill('#canyon-form input[name="duration"]', '3');
  const tc = Date.now();
  await page.locator('#canyon-form input[name="azimuth"]').fill('135');
  assert.equal(await text('#canyon-form output[data-for="azimuth"]'), '135°');
  await page.waitForFunction(() => /Canyon demo:|Run failed|Error/.test(document.querySelector('#status').textContent), null, { timeout: 300000 });
  const canyonStatus = await text('#status');
  const [, canyonSpp, canyonMap] = canyonStatus.match(/Canyon demo: SPP ([\d.]+) m, map-aided ([\d.]+) m/) || [];
  assert.ok(Number(canyonMap) < 4 && Number(canyonSpp) > 10, canyonStatus);
  assert.ok(await page.isVisible('#cv-canyon-street') && await page.isVisible('#cv-canyon-sky'), 'canyon views');
  assert.match(await text('#canyon-stats'), /Map-aided/);
  assert.equal(await page.inputValue('#canyon-form select[name="nav"]'), 'signal_sim.nav');
  const canyonFiles = await files();
  assert.ok(canyonFiles.includes('canyon_map.pos') && canyonFiles.includes('signal_sim.nav'), canyonFiles.join(' '));
  assert.ok(!canyonFiles.includes('canyon.bin'), 'the I/Q capture is dropped after the receiver run');
  await shot('web_app_canyon.png', page.locator('#tool-canyon'));
  log(`canyon demo: ${((Date.now() - tc) / 1000).toFixed(1)} s · ${canyonStatus}`);

  // A failed run shows its error line above the log, not only in it.
  await page.setInputFiles('#file-input', {
    name: 'empty.nav',
    mimeType: 'text/plain',
    buffer: Buffer.from(`${'     3.04           N: GNSS NAV DATA    M'.padEnd(60)}RINEX VERSION / TYPE\n${''.padEnd(60)}END OF HEADER\n`),
  });
  await page.waitForFunction(() => [...document.querySelectorAll('#file-list .name')].some((e) => e.textContent.includes('empty.nav')), null, { timeout: 30000 });
  await page.click('button[data-tool="post"]');
  await mode('single');
  await page.selectOption('#post-form select[name="nav"]', 'empty.nav');
  await page.dispatchEvent('#post-form select[name="nav"]', 'change');
  await page.click('#post-form button[type="submit"]');
  await page.waitForFunction(() => /Done|Exit code|Failed|Error/.test(document.querySelector('#tool-post [data-meta]').textContent), null, { timeout: 120000 });
  assert.match(await text('#tool-post [data-meta]'), /^Exit code 1/);
  assert.ok(await page.isVisible('#tool-post [data-reason]'), 'the reason of a failed run is shown');
  assert.match(await text('#tool-post [data-reason]'), /failed to read navigation data/);
  log(`failed run: ${await text('#tool-post [data-reason]')}`);

  // Visibility map page: Shibuya at 14:00 JST with a street point from the hash,
  // no tile request until a map background is chosen, then a PNG share card.
  const ts = Date.now();
  const tilesBefore = tiles;
  await page.goto(`${base}sky.html#spot=shibuya&h=14&p=35.659550,139.700600&lang=en`, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => /in view/.test(document.querySelector('#point-headline').textContent), null, { timeout: 120000 });
  const skyStatus = await text('#status');
  const pointHeadline = await text('#point-headline');
  log(`sky page: ${((Date.now() - ts) / 1000).toFixed(1)} s · ${skyStatus} · ${pointHeadline}`);
  assert.match(skyStatus, /Shibuya/);
  const [, seen, above] = pointHeadline.match(/(\d+) of (\d+) satellites/) || [];
  assert.ok(Number(above) > 30 && Number(seen) > 0 && Number(seen) < Number(above), pointHeadline);
  assert.equal(tiles, tilesBefore, 'no map tiles before a background is chosen');
  await page.selectOption('#spot', 'umeda');
  await page.waitForFunction(() => /Umeda/.test(document.querySelector('#status').textContent)
    && !/Computing/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  assert.match(page.url(), /spot=umeda/);
  await page.selectOption('#bg', 'gsi-photo');
  for (let i = 0; i < 100 && tiles === tilesBefore; i += 1) await page.waitForTimeout(100);
  assert.ok(tiles > tilesBefore, 'map tiles after choosing a background');
  const [skyPng] = await Promise.all([page.waitForEvent('download'), page.click('#save-png')]);
  assert.match(skyPng.suggestedFilename(), /\.png$/);
  assert.match(await page.getAttribute('#post', 'href'), /^https:\/\/x\.com\/intent\/post\?/);
  await shot('web_app_sky.png');

  // Outside Japan: New York on OpenStreetMap buildings, in local time (EDT).
  await page.selectOption('#bg', 'none');
  await page.selectOption('#spot', 'midtown');
  await page.waitForFunction(() => /New York/.test(document.querySelector('#status').textContent)
    && !/Computing/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  const nyClock = await text('#clock');
  log(`sky page, New York: ${await text('#status')} · ${nyClock}`);
  assert.match(nyClock, /^14:00 EDT$/); // the same local hour as in Shibuya
  await shot('web_app_sky_newyork.png');

  // Radio propagation page: the Marunouchi demo point ray-traced in 3D, a
  // satellite highlighted from the table, then the signal-level check.
  const tp = Date.now();
  await page.goto(`${base}prop.html#spot=marunouchi&h=13&lang=en`, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => /direct/.test(document.querySelector('#headline').textContent), null, { timeout: 120000 });
  const propHeadline = await text('#headline');
  log(`propagation page: ${((Date.now() - tp) / 1000).toFixed(1)} s · ${propHeadline} · ${await text('#stats')}`);
  const [, nlos] = propHeadline.match(/(\d+) reflection only/) || [];
  assert.ok(Number(nlos) > 3, propHeadline);
  assert.match(await text('#stats'), /\d+ m off horizontally/);
  assert.match(decodeURIComponent(page.url()), /p=35\.68164\d,139\.76383\d/);
  await page.click('#sats tr[data-id] >> nth=0');
  assert.equal(await page.locator('#sats tr.on').count(), 1);
  const tpc = Date.now();
  await page.click('#check');
  await page.waitForFunction(() => document.querySelector('#check-stats').textContent.length > 0, null, { timeout: 300000 });
  const checkStats = await text('#check-stats');
  log(`propagation check: ${((Date.now() - tpc) / 1000).toFixed(1)} s · ${checkStats}`);
  const [, sppOff] = checkStats.match(/Normal fix \(GPS\)\s*([\d.]+) m off/) || [];
  const [, mapOff] = checkStats.match(/3D-map-aided fix\s*([\d.]+) m off/) || [];
  assert.ok(Number(mapOff) < 5 && Number(sppOff) > Number(mapOff), checkStats);
  const [propPng] = await Promise.all([page.waitForEvent('download'), page.click('#save-png')]);
  assert.match(propPng.suggestedFilename(), /^gnss-propagation-marunouchi-13\.png$/);
  await shot('web_app_prop.png');

  // ... and walking a route: the demo route ray-traced point by point and
  // played back, then a route drawn on the map (kept in the link).
  const tr = Date.now();
  await page.click('#mode-route');
  await page.waitForFunction(() => /a \d+ m route, \d+ points/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  log(`propagation route: ${((Date.now() - tr) / 1000).toFixed(1)} s · ${await text('#status')} · ${await text('#stats')}`);
  assert.match(await text('#stats'), /Mean \/ worst error\s*\d+ m \/ \d+ m/);
  assert.equal(await page.isVisible('#check'), false);
  assert.match(page.url(), /m=route/);
  await page.waitForFunction(() => Number(document.querySelector('#route-pos').value) > 5, null, { timeout: 30000 });
  await shot('web_app_prop_route.png');
  const mapBox = await page.locator('#map').boundingBox();
  for (const [fx, fy] of [[0.5, 0.5], [0.62, 0.5]]) await page.mouse.click(mapBox.x + fx * mapBox.width, mapBox.y + fy * mapBox.height);
  assert.match(await text('#route-hint'), /^2 points/);
  await page.click('#route-run');
  await page.waitForFunction(() => /m=route.*r=/.test(decodeURIComponent(location.hash)) && /a \d+ m route/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  log(`propagation drawn route: ${await text('#status')}`);
  await page.click('#mode-point');
  await page.waitForFunction(() => document.querySelector('#check').offsetParent !== null);

  // Spoofing page: the Tokyo Tower attack is detected and moves the fix ~3 km.
  const tsp = Date.now();
  await page.goto(`${base}spoof.html#target=tower&lang=en`, { waitUntil: 'networkidle' });
  await page.click('#run');
  await page.waitForFunction(() => !document.querySelector('#verdict').hidden, null, { timeout: 300000 });
  const verdict = await text('#verdict');
  log(`spoof page: ${((Date.now() - tsp) / 1000).toFixed(1)} s · ${verdict}`);
  assert.match(verdict, /spoof/i);
  assert.match(verdict, /3\.\d km/);
  const [, dup] = (await text('#checks')).match(/twice on (\d+) of \d+ satellites/) || [];
  assert.ok(Number(dup) >= 2, await text('#checks'));
  await shot('web_app_spoof.png');

  // Jamming: one click takes the position away, the next one (the notch in
  // the verdict) brings it back.
  await page.click('#try-jam');
  await page.waitForSelector('#retry-notch:not([disabled])', { timeout: 300000 });
  const jamVerdict = await text('#verdict');
  log(`spoof page, jammed: ${jamVerdict}`);
  assert.match(jamVerdict, /Jamming detected: no position/);
  assert.equal(await page.isVisible('#spectrum'), true);
  assert.equal(await page.isVisible('#cn0'), false); // no satellite, no bars
  await shot('web_app_jam.png');
  await page.click('#retry-notch');
  await page.waitForFunction(() => /position back/.test(document.querySelector('#verdict').textContent), null, { timeout: 300000 });
  log(`spoof page, notched: ${await text('#verdict')}`);
  assert.match(page.url(), /attack=0&j=cw&notch=1/);
  await shot('web_app_jam_notch.png');
  await page.selectOption('select[name=jam]', '');
  await page.check('input[name=attack]');
  assert.equal(await page.isVisible('#jam-options'), false);

  // ... and at the visitor's own position: never in the link, fix 3 km east.
  // The page takes the satellites of the current UTC hour. Pin it: at 08 h the mixed
  // signals leave no fix here (a valid outcome of the demo, not the one tested).
  await page.evaluate(() => { Date.prototype.getUTCHours = () => 15; });
  await page.click('#use-here');
  await page.waitForFunction(() => !document.querySelector('#here-note').hidden);
  await page.selectOption('select[name=target]', 'e3k');
  await page.click('#run');
  await page.waitForFunction(() => !document.querySelector('#verdict').hidden, null, { timeout: 300000 });
  const hereVerdict = await text('#verdict');
  log(`spoof page at your position: ${hereVerdict}`);
  assert.match(hereVerdict, /spoof/i);
  assert.match(hereVerdict, /not moved.*3\.0 km to the east/);
  const hereHash = decodeURIComponent(new URL(page.url()).hash);
  assert.doesNotMatch(hereHash, /51\.5|0\.12/, hereHash);
  assert.doesNotMatch(await page.getAttribute('#post', 'href'), /51\.5|0\.12/);
  assert.match(await text('#key-truth'), /where you are/);
  // No tiles until the visitor asks; the button over the map turns on OpenStreetMap.
  assert.equal(await page.isVisible('#show-map'), true);
  const spoofTilesBefore = tiles;
  await page.click('#show-map');
  for (let i = 0; i < 100 && tiles === spoofTilesBefore; i += 1) await page.waitForTimeout(100);
  assert.ok(tiles > spoofTilesBefore, 'map tiles after Show the map');
  assert.equal(await page.inputValue('#bg'), 'osm');
  assert.equal(await page.isVisible('#show-map'), false);
  assert.match(await text('#tile-credit'), /OpenStreetMap/);
  await shot('web_app_spoof_here.png');
  // Fake place 300 km away: too wide for tiles, said so instead of a blank map.
  await page.selectOption('select[name=target]', 'w300k');
  await page.click('#run');
  await page.waitForFunction(() => /300 km/.test(document.querySelector('#tile-credit').textContent), null, { timeout: 300000 });
  await page.selectOption('#bg', 'none');

  // ... and in a New York street (OpenStreetMap buildings): ray-traced in 3D,
  // the spoofer drags the fix 300 m north.
  await page.selectOption('#place', 'midtown');
  await page.waitForFunction(() => /On the street in New York/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  assert.equal(await page.isVisible('#scene'), true);
  await page.selectOption('select[name=target]', 'n300');
  await page.click('#run');
  await page.waitForFunction(() => !document.querySelector('#verdict').hidden, null, { timeout: 300000 });
  const streetVerdict = await text('#verdict');
  log(`spoof page in a New York street: ${await text('#status')} · ${streetVerdict}`);
  assert.match(streetVerdict, /street of New York, Midtown.*(2\d\d|3\d\d) m to the north/);
  assert.match(page.url(), /place=midtown/);
  await shot('web_app_spoof_city.png');

  // Log check page: a spoofed phone and a bus ride from the samples, then
  // files of the visitor's own (RTCM3 is converted and positioned with wasm).
  await page.goto(`${base}logcheck.html#lang=en`, { waitUntil: 'networkidle' });
  const checked = (what) => page.waitForFunction((re) => new RegExp(re).test(document.querySelector('#status').textContent), what, { timeout: 120000 });
  await page.click('[data-sample="spoofed"]');
  await checked('^Phone log');
  assert.match(await text('#verdict'), /Suspected false signals/);
  assert.match(await text('#spans'), /^1:34 – .*ranges of 9 satellites jumped/s);
  assert.equal(await page.isVisible('#map'), true);
  await page.click('#spans tr');
  assert.match(await text('#readout'), /False signals/);
  const [saved] = await Promise.all([page.waitForEvent('download'), page.click('#save-png')]);
  assert.equal(saved.suggestedFilename(), 'gps-log-check.png');
  if (shotsDir) await saved.saveAs(join(shotsDir, 'web_app_logcheck_card.png'));
  await shot('web_app_logcheck.png');
  await page.click('[data-lang="ja"]');
  assert.match(await text('#verdict'), /偽の信号/);
  await page.click('[data-lang="en"]');
  await page.click('[data-sample="bus"]');
  await page.waitForFunction(() => /No sign/.test(document.querySelector('#verdict').textContent) && !document.querySelector('#details').hidden);
  // rover.rtcm has no ephemerides, so no map; base.rtcm has.
  for (const [name, map] of [['rover.rtcm', false], ['base.rtcm', true]]) {
    await page.setInputFiles('#files', { name, mimeType: 'application/octet-stream', buffer: await (await page.request.get(`${base}samples/${name}`)).body() });
    await page.waitForFunction((want) => /^Receiver log/.test(document.querySelector('#status').textContent)
      && document.querySelector('#map-box').hidden !== want && document.querySelector('#no-map').hidden === want, map, { timeout: 120000 });
  }
  log(`log check page, RTCM3: ${await text('#verdict')}`);
  await page.setInputFiles('#files', { name: 'notes.txt', mimeType: 'text/plain', buffer: Buffer.from('hello') });
  await checked('^Unknown format');
  assert.equal(await page.isVisible('#result'), false);

  // Signal simulator page: a drawn route turned into data, then a jammer.
  await page.goto(`${base}simulator.html#lang=en&s=10&i=1`, { waitUntil: 'networkidle' });
  await page.waitForSelector('#run:not([disabled])', { timeout: 120000 });
  const simBox = await page.locator('#map').boundingBox();
  // Two points of the demo street (the map is 520 m wide, north up).
  for (const [e, n] of [[-205, 65], [-60, 42]]) {
    await page.mouse.click(simBox.x + (0.5 + e / 520) * simBox.width, simBox.y + (0.5 - n / 520) * simBox.height);
  }
  assert.match(await text('#sky-key'), /satellites in view[^]*0–3\s*4–7\s*8–11\s*12–17\s*18–25\s*26\+/);
  assert.match(await text('#route-note'), /^Route: 1[34]\d m, 10 s of driving/);
  const made = (re) => page.waitForFunction((r) => !document.querySelector('#result').hidden && new RegExp(r).test(document.querySelector('#verdict').textContent), re, { timeout: 300000 });
  await page.click('#run');
  await made('Off by');
  log(`simulator page: ${await text('#status')} · ${await text('#verdict')}`);
  assert.ok(Number((await text('#verdict')).match(/Off by ([\d.]+) m/)[1]) < 15);
  assert.match(await text('#verdict'), /Corrected with the 3D city model: [\d.]+ m on average/);
  await page.uncheck('#show-map');
  assert.doesNotMatch(await text('#verdict'), /Corrected/);
  await page.check('#show-map');
  assert.match(await text('#verdict'), /Corrected/);
  assert.match(decodeURIComponent(page.url()), /spot=marunouchi.*r=35\.68/);
  const [iqFile] = await Promise.all([page.waitForEvent('download'), page.click('#files button >> nth=0')]);
  assert.equal(iqFile.suggestedFilename(), 'gnss-sim-marunouchi-13h.sigmf-data');
  assert.equal(statSync(await iqFile.path()).size, 2 * 2048000 * 10);
  const [metaFile] = await Promise.all([page.waitForEvent('download'), page.click('#files button >> nth=1')]);
  assert.equal(JSON.parse(readFileSync(await metaFile.path(), 'utf8')).global['core:sample_rate'], 2048000);
  await shot('web_app_simulator.png');
  // Without the signal file it takes seconds, and the observations come first.
  await page.uncheck('#iq');
  assert.equal(await page.isVisible('#steps [data-step="rx"]'), false);
  await page.check('#qzss');
  await page.check('#galileo');
  await page.check('#beidou');
  const terms = await page.evaluate(async () => (await fetch(document.querySelector('a[href*="galileo-e1-codes"]').href)).text());
  assert.match(terms, /TERMS OF USE AND DISCLAIMERS/);
  assert.match(page.url(), /&q=1&e=1&c=1/);
  assert.equal(await page.isVisible('#result'), false);
  await page.click('#run');
  await made('Off by');
  assert.match(await text('#cmdline'), /--qzss --galileo --beidou/);
  const [obsFile] = await Promise.all([page.waitForEvent('download'), page.click('#files button >> nth=0')]);
  assert.equal(obsFile.suggestedFilename(), 'gnss-sim-marunouchi-13h-qzss-galileo-beidou.obs');
  assert.match(readFileSync(await obsFile.path(), 'utf8'), /^J\d\d [^]*^E\d\d [^]*^C\d\d /m);
  await page.uncheck('#qzss');
  await page.uncheck('#galileo');
  await page.uncheck('#beidou');
  // RTK on 1, 2 and 3 frequencies with a base station, under an open sky.
  await page.check('#galileo');
  await page.check('#rtk');
  await page.check('#open');
  assert.match(page.url(), /&e=1&k=1&o=1/);
  await page.click('#run');
  await made('RTK fix rate');
  log(`simulator page, RTK: ${await text('#status')} · ${await text('#verdict')}`);
  const shares = (await text('#verdict')).match(/RTK fix rate: 1 band (\d+)%, 2 bands (\d+)%, 3 bands (\d+)%/).slice(1).map(Number);
  assert.ok(shares[0] >= 50 && shares[1] >= 70 && shares[2] >= 70, String(shares));
  assert.match(await text('#cmdline'), /gnss solve --rover rover3_1.obs --base base_1.obs/);
  for (const end of ['-base.obs', '-2band.obs', '-3band.obs']) assert.equal(await page.isVisible(`#files button[data-file$="${end}"]`), true, end);
  await page.selectOption('#rtk-level', '0');
  await shot('web_app_simulator_rtk.png');
  for (const id of ['#galileo', '#rtk', '#open']) await page.uncheck(id);
  await page.selectOption('#interference', 'chirp');
  assert.equal(await page.isVisible('#result'), false); // the old data no longer match the settings
  await page.fill('#jam', '45');
  await page.click('#run');
  await made('No position');
  assert.match(await text('#verdict'), /jammer drowned/);
  assert.doesNotMatch(await text('#verdict'), /city model/);
  assert.match(page.url(), /x=chirp&js=45/);

  // Attitudes that fit the waves of a tilted drone: fewer with every satellite, one in the end; a lost satellite cannot be chosen.
  await page.goto(`${base}antennas.html#lang=en`, { waitUntil: 'networkidle' });
  const fitsNow = (re) => page.waitForFunction((s) => new RegExp(s).test(document.querySelector('#verdict').textContent), re);
  await fitsNow('^8 attitudes');
  assert.equal(await page.isVisible('#scene'), true, 'the drone is drawn');
  await page.click('#more');
  await fitsNow('^2 attitudes');
  await page.click('#more');
  await fitsNow('^One is left$');
  assert.match(await text('#detail'), /^2\.1° from the truth$/);
  await page.waitForFunction(() => document.querySelector('#narrow').textContent === '∞2 satellites83 satellites24 satellites15 satellites');
  assert.match(page.url(), /sats=G11%2CG20%2CG06%2CG05%2CG13/);
  assert.equal(await page.locator('#chips button:disabled').count(), 2);
  await shot('web_app_antennas.png');
  await page.click('#sway');
  await page.waitForTimeout(1500);
  await page.click('#sway');
  await fitsNow('^One is left$');
  await page.click('[data-lang="ja"]');
  await fitsNow('^1つに決まった$');
  log('drone attitudes page: ok');

  // Attitude of a drone: gnss multi-antenna on the simulated flight without and with IMU, then the same files as a visitor's own.
  await page.goto(`${base}drone.html#lang=en&t=14`, { waitUntil: 'networkidle' });
  const solvedNow = (re) => page.waitForFunction((s) => new RegExp(s).test(document.querySelector('#verdict').textContent), re, { timeout: 120000 });
  await solvedNow('^Within 2\\.2° for 95%');
  assert.match(await text('#detail'), /^Attitude at 396 of 396 epochs/);
  assert.match(await text('#now'), /^At this moment: \d+ satellites, \d\.\d° from the truth$/);
  await shot('web_app_drone.png');
  await page.click('[data-imu="1"]');
  await solvedNow('^Within 1\\.1° for 95%');
  assert.match(page.url(), /imu=1/);
  await page.locator('#shake').fill('30'); // vibration that the samples of the IMU take for slow turns
  await solvedNow('^Within 9\\.\\d° for 95%');
  assert.match(await text('#warned-text'), /At \d+\.\d s the program warned that the IMU does not fit/);
  const warnedAt = async () => /At (\d+\.\d) s/.exec(await text('#warned-text'))[1], first = await warnedAt();
  await page.click('#warned-doubt');
  await solvedNow('^Within [12]\\.\\d° for 95%');
  assert.match(await text('#warned-text'), /brought the error from 9\.\d° to [12]\.\d°/);
  assert.equal(await warnedAt(), first);
  assert.ok(await page.isChecked('#doubt'));
  assert.match(await text('#detail'), /The IMU was doubted at \d+ of them/);
  assert.match(await text('#cmdline'), /--imu drone_imu_shaken\.csv --imu-check on/);
  await shot('web_app_drone_shake.png');
  await page.uncheck('#doubt');
  await solvedNow('^Within 9\\.\\d° for 95%');
  await page.click('[data-means="1"]');
  await solvedNow('^Within 1\\.\\d° for 95%');
  assert.match(page.url(), /shake=30&means=1/);
  assert.equal(await page.isVisible('#warned'), false);
  await page.click('[data-sample="turn"]'); // the real recording has no truth
  await solvedNow('^A turn of about 90° comes out as 89\\.7°$');
  assert.match(await text('#detail'), /^Attitude at 80 of 81 epochs/);
  assert.match(await text('#source'), /Kapralov.*CC BY 4\.0/);
  assert.equal(await page.isVisible('#error-box'), false);
  assert.match(page.url(), /data=turn/);
  await shot('web_app_drone_turn.png');
  const droneFile = async (name) => ({ name, mimeType: 'text/plain', buffer: await (await page.request.get(`${base}samples/${name}`)).body() });
  const droneFiles = await Promise.all(['drone_ant1.obs', 'drone_ant2.obs', 'drone_ant3.obs', 'signal_sim.nav'].map(droneFile));
  await page.setInputFiles('#files', droneFiles.slice(0, 3));
  await page.waitForFunction(() => /navigation file/.test(document.querySelector('#status').textContent));
  await page.setInputFiles('#files', droneFiles);
  await page.waitForSelector('#places tbody tr:nth-child(3)');
  await page.click('#compute');
  assert.match(await text('#status'), /every place/);
  for (const [i, v] of [0.2, 0.2, 0, 0.2, -0.2, 0, -0.2, -0.2, 0].entries()) await page.locator('#places input').nth(i).fill(String(v));
  await page.click('#compute');
  await solvedNow('^Attitude at \\d+% of the epochs$');
  assert.equal(await page.isVisible('#error-box'), false, 'no truth for own files');
  log(`drone page: ${await text('#verdict')} with three antennas`);

  // Drone between towers: the same recording with every signal and without the reflections.
  await page.goto(`${base}echo.html#lang=en&t=21.6`, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => /^Both computations took/.test(document.querySelector('#status').textContent), null, { timeout: 120000 });
  assert.equal(await page.isVisible('#scene'), true, 'the city is drawn');
  assert.deepEqual([await text('#max-keep'), await text('#max-drop')], ['64°', '1.2°']);
  assert.deepEqual([await text('#off'), await text('#verdict'), await text('#n-cut')], ['64°', 'Fooled by the echoes', '0']);
  await shot('web_app_echo.png');
  await page.click('#try');
  await page.waitForFunction(() => parseFloat(document.querySelector('#off').textContent) < 2 && Number(document.querySelector('#n-cut').textContent) > 0);
  assert.match(await text('#cmdline'), /--reflections drop/);
  assert.match(page.url(), /drop=1/);
  log(`echo page: ${await text('#max-keep')} with every signal, ${await text('#max-drop')} without reflections`);

  // IMU check: the two simulated examples, a file of the visitor's own, and one that is none.
  await page.goto(`${base}imu.html#lang=en`, { waitUntil: 'networkidle' });
  const marks = async () => (await page.$$eval('#points td.mark', (cells) => cells.map((c) => c.textContent.slice(2)))).join(' ');
  const opened = (what) => page.waitForFunction((re) => new RegExp(re).test(document.querySelector('#status').textContent), what);
  await opened('^Simulated example');
  assert.match(await text('#verdict'), /Not fit/);
  assert.equal(await marks(), 'good good good good bad');
  await page.hover('#turn', { position: { x: 300, y: 60 } });
  assert.match(await text('#readout'), /s · vibration .* · turning/);
  await shot('web_app_imu.png');
  await page.click('[data-sample="means"]');
  await page.waitForFunction(() => /Everything checked is fine/.test(document.querySelector('#verdict').textContent));
  assert.match(page.url(), /sample=means/);
  await page.setInputFiles('#file', { name: 'mine.csv', mimeType: 'text/csv', buffer: await (await page.request.get(`${base}samples/drone_imu.csv`)).body() });
  await opened('^mine.csv');
  assert.equal(await marks(), 'good good good unknown unknown');
  await page.click('#tied');
  assert.doesNotMatch(await marks(), /unknown$/);
  assert.match(await page.textContent('#cmdline'), /--tied/);
  await page.fill('#from', '9');
  await page.click('#motors button');
  await opened('^Give both times');
  await page.setInputFiles('#file', { name: 'notes.txt', mimeType: 'text/plain', buffer: Buffer.from('hello') });
  await opened('^No column for "time"');
  assert.equal(await page.isVisible('#charts'), false);
  log('IMU check page: both examples, an own file, a file that is none');

  // Attitude viewer: the bundled drive plays, then files of the visitor's own.
  await page.goto(`${base}attitude.html#lang=en&t=14`, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => /^Sample/.test(document.querySelector('#status').textContent));
  await page.waitForFunction(() => document.querySelector('#clock').textContent === '0:14 / 1:08');
  assert.equal(await text('#pitch'), '+6.6°');
  assert.match(await text('#car-pitch'), /^The car itself: \+4\.0°.*\+2\.6° ±0\.1°/);
  assert.equal(await page.isVisible('#scene'), true, 'the 3D view is drawn');
  const shades = await page.$eval('#scene', (canvas) => { // the scene holds light and dark parts, not one colour
    const c = Object.assign(document.createElement('canvas'), { width: 40, height: 25 });
    c.getContext('2d').drawImage(canvas, 0, 0, 40, 25);
    const d = c.getContext('2d').getImageData(0, 0, 40, 25).data;
    const v = Array.from({ length: 1000 }, (_, i) => d[4 * i]);
    return [Math.min(...v), Math.max(...v)];
  });
  assert.ok(shades[0] < 120 && shades[1] > 220, `3D view: ${shades}`);
  await shot('web_app_attitude.png');
  await page.click('[data-view="side"]');
  await page.click('#play');
  await page.waitForFunction(() => !document.querySelector('#clock').textContent.startsWith('0:14'));
  await page.click('#play');
  const attitudeFile = async (name) => ({ name, mimeType: 'text/plain', buffer: await (await page.request.get(`${base}samples/${name}`)).body() });
  await page.setInputFiles('#files', [await attitudeFile('tokyo_run1.pos')]);
  await page.waitForFunction(() => /attitude CSV is needed/.test(document.querySelector('#status').textContent));
  await page.setInputFiles('#files', [await attitudeFile('tokyo_run1.att.csv')]);
  await page.waitForFunction(() => /^tokyo_run1.att.csv.*on the spot/.test(document.querySelector('#status').textContent));
  await page.click('[data-sample="outage"]');
  await page.waitForFunction(() => document.querySelectorAll('#apart tbody tr').length === 2);
  await page.click('#play');
  await page.fill('#seek', '26');
  await page.waitForFunction(() => /^158 m/.test(document.querySelector('#apart tr[data-other="0"] td').textContent));
  assert.match(await text('#apart tr[data-other="1"] td'), /^2\.\d m$/);
  await shot('web_app_attitude_compare.png');
  // Save a film: 54 s of the drive at 20 times the speed are 2.7 s, cars laid over included.
  await page.fill('#seek', '0');
  await page.selectOption('#rate', '20');
  await page.selectOption('#film-length', '5');
  assert.ok(await page.isVisible('#film-save'), 'an encoder in this browser');
  await page.click('#film-save');
  await page.click('#film-stop');
  await page.waitForFunction(() => !document.body.classList.contains('filming'));
  const [film] = await Promise.all([page.waitForEvent('download', { timeout: 120000 }), page.click('#film-save')]);
  const filmBytes = readFileSync(await film.path());
  if (shotsDir) writeFileSync(join(shotsDir, 'web_app_film.mp4'), filmBytes);
  const played = await page.evaluate(async (data) => {
    const video = document.createElement('video');
    video.src = URL.createObjectURL(new Blob([Uint8Array.from(atob(data), (c) => c.charCodeAt(0))], { type: 'video/mp4' }));
    await new Promise((resolve, reject) => { video.onloadeddata = resolve; video.onerror = () => reject(new Error(video.error.message)); });
    video.currentTime = 2.5;
    await new Promise((resolve) => { video.onseeked = resolve; });
    return [video.videoWidth, video.videoHeight, video.duration];
  }, filmBytes.toString('base64'));
  assert.deepEqual(played.slice(0, 2), [1920, 1080]);
  assert.ok(Math.abs(played[2] - 2.7) < 0.05, `film of ${played[2]} s`);
  log(`film: ${film.suggestedFilename()}, ${(filmBytes.length / 1e6).toFixed(1)} MB, ${await text('#film-note')}`);
  await page.selectOption('#rate', '1');
  await page.fill('#seek', '26');
  await page.click('#remove-others');
  assert.equal(await page.isVisible('#compare'), false);
  await page.setInputFiles('#others', [await attitudeFile('outage_plain.att.csv'), await attitudeFile('outage_plain.pos')]);
  await page.waitForFunction(() => /^158 m/.test(document.querySelector('#apart tr[data-other="0"] td')?.textContent));
  await page.setInputFiles('#others', [await attitudeFile('tokyo_run1.att.csv')]);
  await page.waitForFunction(() => /do not overlap/.test(document.querySelector('#status').textContent));
  log(`attitude viewer, two results: ${await text('#apart tbody')}`);

  // Landing page at the site root (scripts/docs/assemble_pages_root.py),
  // when it was assembled: the demos and the GUI one click away, and the
  // old docs addresses redirect to /docs/.
  const root = new URL('../', base).href;
  if ((await page.request.get(root)).ok() && existsSync(join(siteDir, 'index.html'))) {
    await page.goto(`${root}?lang=en`, { waitUntil: 'networkidle' });
    assert.match(await page.title(), /libgnss\+\+/);
    const hrefs = await page.$$eval('a', (as) => as.map((a) => a.getAttribute('href')));
    for (const target of ['app/', 'app/sky.html', 'app/prop.html', 'app/spoof.html', 'app/logcheck.html', 'app/simulator.html', 'docs/']) {
      assert.ok(hrefs.includes(target), `landing page links to ${target}`);
    }
    assert.ok(await page.$$eval('img', (imgs) => imgs.every((i) => i.complete && i.naturalWidth > 0)), 'landing images load');
    if (existsSync(join(siteDir, 'docs', 'quickstart', 'index.html'))) {
      const stub = await (await page.request.get(`${root}quickstart/`)).text();
      assert.match(stub, /url=\.\.\/docs\/quickstart\//);
    }
    await shot('site_landing.png');
    log('landing page: ok');
  }

  assert.deepEqual(external, [], `requests to other sites: ${external.join(', ')}`);
  assert.deepEqual(problems, []);
  log('browser test passed');
} catch (error) {
  if (shotsDir || process.env.CI) await page.screenshot({ path: join(shotsDir || '.', 'browser-test-failure.png'), fullPage: true }).catch(() => {});
  console.error(problems.join('\n'));
  throw error;
} finally {
  await browser.close();
  server.close();
}
