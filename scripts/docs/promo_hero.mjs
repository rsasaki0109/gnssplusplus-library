// The key picture of the simulator (first frame of its video, link card):
// Shibuya in 3D with the satellites' rays, direct and reflected, and the drive
// as a line of light. For make_promo_video.mjs and make_og_cards.mjs.

/**
 * On an open prop.html, cover the page with the picture. Afterwards
 * window.promoHero(i, view) draws the car at step i (0.5 m apart, HERO_STEPS
 * of them) of a stretch between the buildings, seen from view
 * { yaw, pitch, zoom, x, y (car right of and below the middle, as parts of
 * the width and height) }.
 */
export const HERO_STEPS = 100;

export async function setupHero(page) {
  await page.evaluate(async (steps) => {
    const load = (name) => import(new URL(`js/${name}.js`, location.href));
    const [{ buildCityTrackCommand, buildCityVisibilityCommand, SKY_NAV, SKY_SPOTS }, { run, sample, text }, sky, view3d] = await Promise.all(
      ['commands', 'showcase', 'skymap', 'propview'].map(load),
    );
    const spot = SKY_SPOTS.shibuya;
    const files = new Map();
    for (const name of [SKY_NAV, spot.file]) files.set(name, await sample(name));
    const seen = await run(buildCityVisibilityCommand({ spot: 'shibuya' }), files);
    const grid = sky.parseCityGrid(text(seen.outputs.get('shibuya_sky.json')));
    const start = grid.times[sky.timeIndexForHour(grid, 13)].utc.slice(0, 16);
    // The second street of the example drive, from 45 m behind the corner.
    const [, a, b] = spot.route;
    const length = Math.hypot((b[0] - a[0]) * 111320, (b[1] - a[1]) * 111320 * Math.cos(a[0] * Math.PI / 180));
    const at = (m) => [0, 1].map((k) => a[k] + (b[k] - a[k]) * m / length);
    const job = buildCityTrackCommand({ spot: 'shibuya', route: [at(45), at(45 + steps * 0.5)], start, step: 0.5 });
    files.set(job.csvName, new Blob([job.csv]));
    const traced = await run(job.command, files);
    const { points } = JSON.parse(text(traced.outputs.get('shibuya_track.json')));
    const route = spot.route.map((ll) => sky.toLocal(grid, ...ll));

    const css = 'position:fixed;inset:0;z-index:9700;width:100vw;height:100vh;background:#070e27';
    const frame = Object.assign(document.createElement('div'), { id: 'promo-hero' });
    frame.style.cssText = `${css};overflow:hidden`;
    const canvas = document.createElement('canvas');
    canvas.style.cssText = 'position:absolute;left:0;top:0;max-width:none;border-radius:0;border:0';
    frame.append(canvas);
    document.body.append(frame);
    window.promoHero = (i, { yaw, pitch, zoom, x = 0, y = 0 }) => {
      const point = points[Math.min(points.length - 1, Math.max(0, Math.round(i)))];
      canvas.style.width = `${100 * (1 + 2 * x)}%`;
      canvas.style.height = `${100 * (1 + 2 * y)}%`;
      const scene = view3d.localScene(grid, point, 230);
      const sats = view3d.satellitesFor(point, 0).filter((s) => s.state !== 'blocked');
      const cam = view3d.drawScene(canvas, scene, sats, { view: { yaw, pitch, zoom }, labels: false });
      const ctx = canvas.getContext('2d');
      const line = [];
      route.slice(1).forEach((to, k) => {
        for (let m = 0; m <= 60; m += 1) line.push([0, 1].map((c) => route[k][c] + (to[c] - route[k][c]) * m / 60 - scene.origin[c]));
      });
      const path = line.map(([e, n]) => cam.project([e, n, scene.ground + 0.3])).filter(Boolean);
      ctx.save();
      ctx.lineJoin = ctx.lineCap = 'round';
      for (const [w, color] of [[22, 'rgba(56,189,248,0.16)'], [12, 'rgba(56,189,248,0.35)'], [5, '#7dd3fc']]) {
        ctx.lineWidth = w;
        ctx.strokeStyle = color;
        ctx.beginPath();
        path.forEach((p, k) => (k ? ctx.lineTo(...p) : ctx.moveTo(...p)));
        ctx.stroke();
      }
      const [cx, cy] = cam.project([0, 0, 0]);
      const glow = ctx.createRadialGradient(cx, cy, 4, cx, cy, 34);
      glow.addColorStop(0, 'rgba(255,255,255,0.95)');
      glow.addColorStop(0.3, 'rgba(125,211,252,0.6)');
      glow.addColorStop(1, 'rgba(56,189,248,0)');
      ctx.fillStyle = glow;
      ctx.beginPath(); ctx.arc(cx, cy, 34, 0, 2 * Math.PI); ctx.fill();
      ctx.fillStyle = '#fff';
      ctx.beginPath(); ctx.arc(cx, cy, 7, 0, 2 * Math.PI); ctx.fill();
      ctx.restore();
    };
  }, HERO_STEPS);
}
