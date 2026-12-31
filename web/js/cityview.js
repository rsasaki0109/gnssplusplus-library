// 3D view of echo.html: a drone between towers at dusk and the ways of every satellite signal to its antennas, straight or off a wall.
// The look is that of the film in scripts/promo/city_flight; the ways come with the sample, nothing is traced here.
import * as THREE from '../vendor/three/three.min.js';
import { geometry, makeDrone, placeDrone } from './dronemodel.js';
import { roofTriangles } from './prop_city.js';

export const COLORS = Object.freeze({ direct: '#4fc3ff', bounced: '#ffab2e', cut: '#ff3b30', fooled: '#ff6fb5', cleaned: '#3df0c0', hidden: '#6f7aa5' });
const [REPEAT, ADD, MANY, GLOWS] = [1000, 2, 900, 90]; // the vendored three.js does not name the first two
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor;
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, u) => a + (b - a) * u, smooth = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); };
const V = (...p) => new THREE.Vector3(...p), E = (v) => V(v[0], v[2], -v[1]); // east, north, up to the scene

function picture(w, h, draw) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = 'srgb'; return t; }
const spin = (R) => new Quaternion().setFromRotationMatrix(new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1));
const rowsOf = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };

function buildCity(scene, buildings) {
  let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }; const haze = '#3a4668'; scene.fog = new THREE.Fog(haze, 120, 620);
  const sky = new THREE.Mesh(new THREE.SphereGeometry(1500, 48, 32), new THREE.MeshBasicMaterial({ side: 1, fog: false, depthWrite: false, map: picture(1024, 1024, (c) => {
    const g = c.createLinearGradient(0, 0, 0, 1024); [[0, '#070d20'], [0.25, '#12204a'], [0.4, '#33426f'], [0.475, '#8a6a86'], [0.5, '#e59a78'], [0.515, haze], [1, haze]].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 1024, 1024);
    for (let i = 0; i < 260; i += 1) { c.fillStyle = `rgba(255,255,255,${0.2 + 0.6 * rnd()})`; c.fillRect(1024 * rnd(), 330 * rnd(), 1.3, 1.3); }
  }) })); scene.add(sky);
  scene.add(new THREE.HemisphereLight(0x8fa6e0, 0x2a2430, 1.5)); const low = new THREE.DirectionalLight(0xffb48a, 1.7); low.position.set(-300, 90, 120); scene.add(low); const moon = new THREE.DirectionalLight(0xaac4ff, 0.9); moon.position.set(120, 260, -160); scene.add(moon);
  const looks = [['#39435c', ['#ffd9a0', '#ffe9c8', '#ffc987'], 0.3], ['#454a5e', ['#e8f1ff', '#cfe2ff', '#ffe9c8'], 0.36], ['#4e4a55', ['#ffe0b0', '#ffd08a'], 0.22]].map(([tint, lit, many]) => {
    const map = picture(512, 512, (c) => { c.fillStyle = tint; c.fillRect(0, 0, 512, 512); for (let y = 0; y < 16; y += 1) { const row = rnd() < 0.25 ? 0.75 : many; for (let x = 0; x < 16; x += 1) { const on = rnd() < row; c.fillStyle = on ? lit[Math.floor(rnd() * lit.length)] : 'rgba(18,24,42,0.85)'; c.globalAlpha = on ? 0.55 + 0.45 * rnd() : 1; c.fillRect(x * 32 + 4, y * 32 + 9, 24, 16); c.globalAlpha = 1; } } });
    map.wrapS = map.wrapT = REPEAT; map.anisotropy = 8; return new THREE.MeshLambertMaterial({ map, emissive: 0xffffff, emissiveMap: map, emissiveIntensity: 0.55, side: THREE.DoubleSide });
  });
  const walls = looks.map(() => [[], []]), roofs = [];
  buildings.forEach(([ring, bottom, top], n) => {
    const base = Math.min(bottom, 0) - 2, [pos, uv] = walls[n % 3]; let way = 0;
    ring.forEach((a, i) => { const b = ring[(i + 1) % ring.length], long = Math.hypot(b[0] - a[0], b[1] - a[1]), [u0, u1, v0, v1] = [way / 52, (way + long) / 52, base / 62, top / 62]; way += long; const P = (q, z) => [q[0], z, -q[1]]; pos.push(...P(a, base), ...P(b, base), ...P(b, top), ...P(a, base), ...P(b, top), ...P(a, top)); uv.push(u0, v0, u1, v0, u1, v1, u0, v0, u1, v1, u0, v1); });
    roofTriangles(ring).forEach(([x, y]) => roofs.push(x, top, -y));
  });
  walls.forEach(([pos, uv], i) => { const g = geometry(pos); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.computeVertexNormals(); scene.add(new THREE.Mesh(g, looks[i])); });
  const g = geometry(roofs); g.computeVertexNormals(); scene.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: '#4a5168', side: THREE.DoubleSide })));
  const map = picture(1024, 1024, (c) => { c.fillStyle = '#20273a'; c.fillRect(0, 0, 1024, 1024); c.fillStyle = '#2b3349'; for (let i = 0; i < 4; i += 1) { c.fillRect(i * 256 + 100, 0, 56, 1024); c.fillRect(0, i * 256 + 100, 1024, 56); } for (let i = 0; i < 900; i += 1) { const along = Math.floor(rnd() * 4) * 256 + 128 + (rnd() < 0.5 ? -14 : 14), s = 1024 * rnd(); c.fillStyle = rnd() < 0.5 ? 'rgba(255,214,150,0.9)' : 'rgba(255,90,70,0.8)'; if (rnd() < 0.5) c.fillRect(along, s, 4, 7); else c.fillRect(s, along, 7, 4); } });
  map.wrapS = map.wrapT = REPEAT; map.repeat.set(5, 5); map.anisotropy = 8; const ground = new THREE.Mesh(new THREE.PlaneGeometry(1600, 1600), new THREE.MeshBasicMaterial({ map })); ground.rotation.x = -Math.PI / 2; ground.rotation.z = 0.16; ground.position.y = -0.5; scene.add(ground);
  return sky;
}

/** Between two samples of a signal's way: { free: how far the straight way is open (m, 0: all of it), spot: where it touches a wall, or 0 }. */
export function wayAt(way, tenths) {
  const x = clamp(tenths, 0, way.length - 1.001), i = Math.floor(x), [a, b] = [way[i], way[i + 1]]; let spot = a[1]; if (a[1] && b[1] && Math.hypot(...a[1].map((v, k) => v - b[1][k])) < 6) spot = a[1].map((v, k) => mix(v, b[1][k], x - i));
  return { free: a[0] ? (b[0] && Math.abs(b[0] - a[0]) < 8 ? mix(a[0], b[0], x - i) : a[0]) : 0, spot };
}

export function makeCityView(canvas, data) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true }), scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(58, 1, 0.05, 3000), sky = buildCity(scene, data.buildings);
  const drone = makeDrone(data.places, ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e']); scene.add(drone.group); const lamp = new THREE.DirectionalLight(0xfff1dd, 1.1); scene.add(lamp, lamp.target);
  // Light drawn into the scene, so that the towers hide it.
  const light = geometry(new Array(MANY * 18).fill(0), new Array(MANY * 24).fill(0), true), uvs = []; for (let i = 0; i < MANY; i += 1) uvs.push(0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1); light.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  const soft = picture(128, 128, (c) => { for (let y = 0; y < 128; y += 1) { const u = Math.abs(y - 63.5) / 63.5, a = 0.85 * Math.exp(-((u / 0.2) ** 2)) + 0.3 * Math.exp(-((u / 0.55) ** 2)) * (1 - u); c.fillStyle = `rgba(255,255,255,${a})`; c.fillRect(0, y, 128, 1); } });
  const lightMesh = new THREE.Mesh(light, new THREE.MeshBasicMaterial({ map: soft, vertexColors: true, transparent: true, blending: ADD, depthWrite: false, side: THREE.DoubleSide, fog: false })); lightMesh.frustumCulled = false; scene.add(lightMesh);
  const halo = picture(128, 128, (c) => { const g = c.createRadialGradient(64, 64, 0, 64, 64, 64); [[0, 'rgba(255,255,255,1)'], [0.18, 'rgba(255,255,255,0.7)'], [0.5, 'rgba(255,255,255,0.16)'], [1, 'rgba(255,255,255,0)']].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 128, 128); });
  const glows = Array.from({ length: GLOWS }, () => { const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: halo, transparent: true, blending: ADD, depthWrite: false, fog: false })); scene.add(m); return m; });
  const names = Object.keys(data.sats); let [used, lit, focal, yaw, lift, far] = [0, 0, 500, 0.5, 0.3, 1.75];

  /** A streak of light, `wide` CSS pixels across. */
  function streak(a, b, wide, color, alpha0, alpha1 = alpha0) {
    if (used >= MANY || (alpha0 <= 0 && alpha1 <= 0)) return; const eye = camera.position, d = b.clone().sub(a), near = a.distanceTo(eye) < b.distanceTo(eye) ? a : b, side = d.clone().cross(near.clone().sub(eye)).normalize(), size = (p) => (wide * 2.6 * Math.max(0.3, p.distanceTo(eye))) / focal, [p, q] = [light.attributes.position, light.attributes.color], c = new THREE.Color(color);
    const [sa, sb] = [side.clone().multiplyScalar(size(a)), side.clone().multiplyScalar(size(b))], P = [a.clone().sub(sa), b.clone().sub(sb), b.clone().add(sb), a.clone().sub(sa), b.clone().add(sb), a.clone().add(sa)];
    P.forEach((v, i) => { p.setXYZ(used * 6 + i, v.x, v.y, v.z); q.setXYZW(used * 6 + i, c.r, c.g, c.b, i === 1 || i === 2 || i === 4 ? alpha1 : alpha0); }); used += 1;
  }
  function glow(at, wide, color, alpha = 1) { if (lit >= GLOWS) return; const m = glows[lit]; lit += 1; const away = at.distanceTo(camera.position); m.visible = true; m.position.copy(at).lerp(camera.position, Math.min(0.02, 0.6 / away)); m.quaternion.copy(camera.quaternion); m.scale.setScalar((wide * away) / focal); m.material.color.set(color); m.material.opacity = alpha; }
  const last = data.p.length - 1.001;
  function flight(t) { const x = clamp(t / data.step, 0, last), i = Math.floor(x), u = x - i; return [E(data.p[i].map((v, k) => mix(v, data.p[i + 1][k], u))), spin(data.R[i]).slerp(spin(data.R[i + 1]), u)]; }
  const onBody = (v, q, place) => E(V(...v).applyQuaternion(q).toArray()).add(place);
  function watch(t, place) { // behind and above, turned by the visitor
    const ahead = V(0, 0, 0); for (let k = -6; k <= 6; k += 1) ahead.add(flight(t + 0.25 * k + 0.3)[0].sub(flight(t + 0.25 * k - 0.3)[0])); ahead.y = 0; if (ahead.length() < 0.2) ahead.copy(E(V(1, 0, 0).applyQuaternion(flight(t)[1]).toArray())).setY(0); ahead.normalize(); const side = V(-ahead.z, 0, ahead.x);
    const calm = V(0, 0, 0); for (let k = -5; k <= 5; k += 1) calm.addScaledVector(flight(t + 0.12 * k)[0], 1 / 11);
    camera.position.copy(calm).addScaledVector(ahead, -far * Math.cos(lift) * Math.cos(yaw)).addScaledVector(side, far * Math.cos(lift) * Math.sin(yaw)).add(V(0, far * Math.sin(lift), 0)); const target = calm.lerp(place, 0.5); camera.lookAt(target.x, target.y + 0.12, target.z);
  }
  /** The computed attitude as a frame through the drone, wider than it, with a point to the front. */
  function frame(q, place, color, wide) {
    const P = (x, y) => onBody([x, y, 0.03], q, place), r = 0.36, way = [[r, r], [r + 0.2, 0], [r, -r], [-r, -r], [-r, r]].map((p) => P(...p));
    way.forEach((a, k) => { streak(a, way[(k + 1) % way.length], wide, color, 0.95); glow(a, 12, color, 0.7); }); streak(way[2], way[4], wide * 0.5, color, 0.5); streak(way[0], way[3], wide * 0.5, color, 0.5);
  }

  return {
    names,
    turn(dx, dy) { yaw += dx * 0.008; lift = clamp(lift + dy * 0.006, -0.5, 1.4); },
    zoom(by) { far = clamp(far * by, 1.1, 40); },
    /** `t` seconds into the flight; `solved` the computed rotation (row major) or null, in `color`; `left` satellite -> Set of tenths of a second at which it was left out. Returns how many signals come straight, off a wall, and are left out. */
    draw({ t, solved, color, left }) {
      const [w, h] = [canvas.clientWidth, canvas.clientHeight]; renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1)); renderer.setSize(w, h, false); camera.aspect = w / h; camera.fov = w < h ? 66 : 52; camera.updateProjectionMatrix(); focal = h / 2 / Math.tan((camera.fov * Math.PI) / 360);
      const [place, q] = flight(t); watch(t, place); camera.updateMatrixWorld(); placeDrone(drone.group, rowsOf(q), place); drone.rotors.forEach((r, n) => { r.rotation.y = (n % 2 ? -1 : 1) * (t * 61 + n); }); lamp.position.copy(camera.position).add(V(0, 1.5, 0)); lamp.target.position.copy(place); sky.position.copy(camera.position); used = 0; lit = 0;
      const counts = { direct: 0, bounced: 0, cut: 0 }, shown = Math.min(1, w / 640) * 0.55 + 0.45, now = Math.round(t * 10);
      names.forEach((name, order) => {
        const d = E(data.sats[name]), { free, spot } = wayAt(data.ways[name], t * 10), out = left && left.get(name); let since = -1; if (out && out.has(now)) { since = 0; while (since < 12 && out.has(now - since - 1)) since += 1; since = since / 10 + (t * 10 - now) / 10 + 0.05; }
        const broken = since >= 0 && Boolean(spot || !free), gone = broken ? smooth(since / 0.35) : 0, flash = broken ? Math.max(0, 1 - since / 0.5) : 0;
        if (broken) counts.cut += 1; else if (spot) counts.bounced += 1; else if (!free) counts.direct += 1;
        if (free) { const wall = place.clone().addScaledVector(d, free); streak(wall, wall.clone().addScaledVector(d, 170), 1.2 * shown, COLORS.hidden, 0.4, 0.04); }
        data.places.forEach((p, k) => {
          const foot = onBody([p[0], p[1], p[2] + 0.015], q, place), beat = (t * 0.85 + 0.41 * order + 0.07 * k) % 1;
          const ray = (way, long, c, bright, tail, wide) => {
            const at = (m) => foot.clone().addScaledVector(way, Math.min(m, long));
            if (gone > 0) { const stop = 0.95 * gone; streak(at(stop), at(long), 1.5 * shown, COLORS.cut, 0.6, tail); streak(at(0), at(stop), 1.2 * shown, COLORS.cut, 0.25 * flash); if (k === 0 || flash > 0) glow(at(stop), 8 + 22 * flash, COLORS.cut, 0.55 + 0.45 * flash); return; }
            streak(at(0), at(long), 1.35 * wide * shown, c, 0.34 * wide, tail); const a = 0.25 + Math.min(long, 7) * (1 - beat) ** 2; streak(at(a), at(a * 1.1 + 0.08), 2 * wide * shown, bright, 0.6 * Math.min(1.5, wide));
          };
          if (!free) ray(d, 260, COLORS.direct, '#a9dcff', 0.03, 0.8);
          if (spot) { const wall = E(spot), way = wall.clone().sub(foot), long = way.length(); if (free || !broken) ray(way.normalize(), long, COLORS.bounced, '#ffd27a', 0.6, 2); if (!k) { const c = broken ? COLORS.cut : COLORS.bounced; streak(wall, wall.clone().addScaledVector(d, 200), 3 * shown, c, 0.8, 0.05); glow(wall, 80, c, 1); } }
        });
      });
      if (solved) frame(spin(solved), place, color, 5 * shown);
      light.setDrawRange(0, used * 6); light.attributes.position.needsUpdate = true; light.attributes.color.needsUpdate = true; for (let i = lit; i < GLOWS; i += 1) glows[i].visible = false;
      renderer.render(scene, camera); return counts;
    },
  };
}
