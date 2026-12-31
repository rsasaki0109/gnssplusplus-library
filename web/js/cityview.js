// 3D view of echo.html: a drone between towers and the ways of every satellite signal to its antennas, straight or off a wall.
// The look is that of the film in scripts/promo/city_flight; the ways come with the sample, nothing is traced here.
import * as THREE from '../vendor/three/three.min.js';
import { makeDetailedDrone } from './dronedetail.js';
import { geometry, placeDrone } from './dronemodel.js';
import { makeCityscape, makePace } from './cityscape.js';

export const COLORS = Object.freeze({ direct: '#4fc3ff', bounced: '#ffab2e', cut: '#ff3b30', fooled: '#ff6fb5', cleaned: '#3df0c0', hidden: '#6f7aa5' });
const [MANY, GLOWS] = [900, 90], { Quaternion, Matrix4 } = THREE;
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, u) => a + (b - a) * u, smooth = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); };
const V = (...p) => new THREE.Vector3(...p), E = (v) => V(v[0], v[2], -v[1]); // east, north, up to the scene

function picture(w, h, draw) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = 'srgb'; return t; }
const spin = (R) => new Quaternion().setFromRotationMatrix(new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1));
const rowsOf = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };

/** Between two samples of a signal's way: { free: how far the straight way is open (m, 0: all of it), spot: where it touches a wall, or 0 }. */
export function wayAt(way, tenths) {
  const x = clamp(tenths, 0, way.length - 1.001), i = Math.floor(x), [a, b] = [way[i], way[i + 1]]; let spot = a[1]; if (a[1] && b[1] && Math.hypot(...a[1].map((v, k) => v - b[1][k])) < 6) spot = a[1].map((v, k) => mix(v, b[1][k], x - i));
  return { free: a[0] ? (b[0] && Math.abs(b[0] - a[0]) < 8 ? mix(a[0], b[0], x - i) : a[0]) : 0, spot };
}

export function makeCityView(canvas, data, { slim = false } = {}) {
  const renderer = new THREE.WebGLRenderer({ canvas, powerPreference: 'high-performance' }), scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(58, 1, 0.05, 3000), town = makeCityscape(renderer, scene, data.buildings, data.p, { light: slim });
  const drone = makeDetailedDrone(data.places, ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e']); scene.add(drone.group); drone.rotors.forEach((rotor) => { // blades too quick to see
    const blur = new THREE.Mesh(new THREE.CircleGeometry(0.119, 48), new THREE.MeshBasicMaterial({ transparent: true, depthWrite: false, side: THREE.DoubleSide, map: picture(256, 256, (c) => { const g = c.createRadialGradient(128, 128, 12, 128, 128, 127); [[0, 'rgba(20,24,34,0.5)'], [0.7, 'rgba(40,48,66,0.3)'], [0.93, 'rgba(150,170,205,0.34)'], [1, 'rgba(150,170,205,0)']].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 256, 256); }) }));
    blur.rotation.x = -Math.PI / 2; blur.position.copy(rotor.position); blur.scale.setScalar(rotor.userData.blades.scale.x); blur.position.y += 0.002; rotor.userData.blades.visible = false; drone.group.add(blur);
  }); const lamp = new THREE.DirectionalLight(0xffffff, 0.7); scene.add(lamp, lamp.target);
  // Light drawn into the scene, so that the towers hide it.
  const light = geometry(new Array(MANY * 18).fill(0), new Array(MANY * 24).fill(0), true), uvs = []; for (let i = 0; i < MANY; i += 1) uvs.push(0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1); light.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  const soft = picture(128, 128, (c) => { for (let y = 0; y < 128; y += 1) { const u = Math.abs(y - 63.5) / 63.5, a = clamp((0.42 - u) / 0.1); c.fillStyle = `rgba(255,255,255,${a})`; c.fillRect(0, y, 128, 1); } });
  const lightMesh = new THREE.Mesh(light, new THREE.MeshBasicMaterial({ map: soft, vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide, fog: false })); lightMesh.frustumCulled = false; scene.add(lightMesh);
  const halo = picture(128, 128, (c) => { const g = c.createRadialGradient(64, 64, 0, 64, 64, 64); [[0, 'rgba(255,255,255,1)'], [0.42, 'rgba(255,255,255,1)'], [0.5, 'rgba(255,255,255,0)'], [1, 'rgba(255,255,255,0)']].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 128, 128); });
  const glows = Array.from({ length: GLOWS }, () => { const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: halo, transparent: true, depthWrite: false, fog: false })); scene.add(m); return m; });
  const names = Object.keys(data.sats); let [used, lit, focal, yaw, lift, far, share] = [0, 0, 500, 0.5, 0.3, 1.75, 1];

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
    way.forEach((a, k) => { streak(a, way[(k + 1) % way.length], wide, color, 0.95); glow(a, 9, color, 1); }); streak(way[2], way[4], wide * 0.5, color, 0.5); streak(way[0], way[3], wide * 0.5, color, 0.5);
  }

  return {
    names,
    /** Call it with the time of every frame (ms): on a slow machine it draws fewer pixels, then fewer things. */
    pace: makePace((crawling) => { if (crawling && town.simpler()) return; if (share > 0.5) share *= 0.75; else town.simpler(); }),
    turn(dx, dy) { yaw += dx * 0.008; lift = clamp(lift + dy * 0.006, -0.5, 1.4); },
    /** Where the camera is from the drone: round it (0: behind), above it (rad), and how far (m). */
    look(round, above, away) { [yaw, lift, far] = [round, above, away]; },
    zoom(by) { far = clamp(far * by, 1.1, 40); },
    /** `t` seconds into the flight; `solved` the computed rotation (row major) or null, in `color`; `left` satellite -> Set of tenths of a second at which it was left out. Returns how many signals come straight, off a wall, and are left out. */
    draw({ t, solved, color, left }) {
      const [w, h] = [canvas.clientWidth, canvas.clientHeight]; renderer.setPixelRatio(Math.min(slim ? 1.5 : 2, window.devicePixelRatio || 1) * share); renderer.setSize(w, h, false); camera.aspect = w / h; camera.fov = w < h ? 66 : 52; camera.updateProjectionMatrix(); focal = h / 2 / Math.tan((camera.fov * Math.PI) / 360);
      const [place, q] = flight(t); watch(t, place); camera.updateMatrixWorld(); placeDrone(drone.group, rowsOf(q), place); drone.rotors.forEach((r, n) => { r.rotation.y = (n % 2 ? -1 : 1) * (t * 61 + n); }); lamp.position.copy(camera.position).add(V(0, 1.5, 0)); lamp.target.position.copy(place); used = 0; lit = 0;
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
            streak(at(0), at(long), 1.1 * wide * shown, c, Math.min(0.95, 0.75 * wide), tail); const a = 0.25 + Math.min(long, 7) * (1 - beat) ** 2; streak(at(a), at(a * 1.05 + 0.05), 1.1 * wide * shown, bright, 0.95);
          };
          if (!free) ray(d, 260, '#1c93ea', '#ffffff', 0.3, 0.9);
          if (spot) { const wall = E(spot), way = wall.clone().sub(foot), long = way.length(); if (free || !broken) ray(way.normalize(), long, COLORS.bounced, '#ffffff', 0.9, 1.2); if (!k) { const c = broken ? COLORS.cut : COLORS.bounced; streak(wall, wall.clone().addScaledVector(d, 200), 3 * shown, c, 0.8, 0.05); glow(wall, 22, c, 1); } }
        });
      });
      data.places.forEach((p) => glow(onBody([p[0] * 0.8, p[1] * 0.8, -0.05], q, place), 9, p[0] < 0 ? '#ffffff' : p[1] > 0 ? '#ff3020' : '#30ff60', 0.9)); if (solved) frame(spin(solved), place, color, 3 * shown);
      light.setDrawRange(0, used * 6); light.attributes.position.needsUpdate = true; light.attributes.color.needsUpdate = true; for (let i = lit; i < GLOWS; i += 1) glows[i].visible = false;
      town.render(camera, t); return counts;
    },
  };
}
