// node shoot.cjs <three package> <data folder> <output folder> <scene> <WxH> <samples> <first> <end> <step> <text scale>: frames at 30 a second.
const {chromium} = require('playwright'), http = require('http'), fs = require('fs'), path = require('path');
const [three, data, out, scene, size, samples, first, end, step, text] = process.argv.slice(2);
const [W, H] = size.split('x').map(Number), roots = {three, data};
const types = {'.js': 'text/javascript', '.html': 'text/html', '.json': 'application/json'};
(async () => {
  const server = http.createServer((request, response) => {
    const parts = path.posix.normalize(request.url.split('?')[0]).split('/').filter(Boolean);
    const root = roots[parts[0]] ? roots[parts.shift()] : __dirname;
    fs.readFile(path.join(root, ...parts), (error, body) => {
      response.writeHead(error ? 404 : 200, {'content-type': types[path.extname(request.url)] || 'text/plain'});
      response.end(error ? '' : body);
    });
  });
  await new Promise(done => server.listen(0, '127.0.0.1', done));
  const browser = await chromium.launch({args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader']});
  try {
    const page = await browser.newPage({viewport: {width: W, height: H}});
    page.on('pageerror', error => console.error(error.message));
    await page.goto(`http://127.0.0.1:${server.address().port}/index.html`);
    await page.waitForFunction('window.shot', null, {timeout: 10000});
    await page.evaluate(([w, h, name, text]) => init(w, h, name, text), [W, H, scene, +text]);
    fs.mkdirSync(out, {recursive: true});
    for (let i = +first; i < +end; i += +step) {
      const name = path.join(out, String(i).padStart(4, '0'));
      const marks = await page.evaluate(([s, n]) => shot(s, n), [i / 30, +samples]);
      await page.screenshot({path: `${name}.png`});
      fs.writeFileSync(`${name}.json`, JSON.stringify(marks));
    }
  } finally {
    await browser.close();
    server.close();
  }
})().catch(error => { console.error(error); process.exit(1); });
