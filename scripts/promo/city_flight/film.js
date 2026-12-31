// Vertical film of a drone between the towers of Nishi-Shinjuku: every signal of the simulation on its way past, into and off the walls, and the
// attitude that gnss multi-antenna finds from them, with and without the weak ones. One flight, at its own speed.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Flight, paths and attitudes come from make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { geometry, makeDrone, placeDrone } from '../../../web/js/dronemodel.js';
import { roofTriangles } from '../../../web/js/prop_city.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: { heads: [['ビルの谷間で', '衛星の電波を追う'], ['反射にだまされて', '向きが65°ずれる'], ['弱い電波を捨てる', 'ずれは最大2.1°']], tag: 'すべてシミュレーション', real: '等倍速', direct: '直接届く', blocked: 'ビルで遮られる', bounced: 'ビルで反射',
    plain: 'そのまま計算', strict: '弱い電波を捨てる', off: '姿勢のずれ', count: '機', end: ['10回飛ばして', '60°以上狂った回数'], times: '回', same: '同じ街・同じ衛星で、揺れ方と雑音を変えた模擬飛行', note: 'アンテナ4本＋IMU。実際の街では未確認', city: '建物：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0', arrow: '矢印 ＝ 計算した機首の向き' },
  en: { heads: [['Between the towers,', 'signal by signal'], ['Fooled by echoes:', '65° off'], ['Drop the weak ones:', '2.1° at most']], tag: 'All simulated', real: 'real time', direct: 'straight', blocked: 'blocked', bounced: 'off a wall',
    plain: 'As received', strict: 'Weak signals dropped', off: 'Attitude error', count: '', end: ['Ten flights: how many', 'went 60° wrong'], times: '', same: 'Same city and satellites, other weaving and noise, simulated', note: 'Four antennas and an IMU. Not tried in a real city', city: 'Buildings: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0', arrow: 'Arrows: where the nose is computed to point' },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif', [BLUE, RED, AMBER, TEAL, PINK] = ['#4fc3ff', '#ff4a3d', '#ffab2e', '#3df0c0', '#ff5a6e'];
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u, V = (...p) => new THREE.Vector3(...p), E = (v) => V(v[0], v[2], -v[1]); // east, north, up to the scene
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor, REPEAT = 1000, ADD = 2; // the vendored three.js does not name them
const D = await (await fetch('/data/city.json')).json();
const START = 7.0, END = 22.6, LENGTH = 26.6, TURNS = [10.3, 16.6], when = (s) => START + (s < END ? s : END + (s - END) * 0.5);

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = '#fff', weight = 700, align = 'left', alpha = 1, max = W - 120 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function box(x, y, w, h, r, color) { ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); }
function picture(w, h, draw) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = 'srgb'; return t; }
let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };

// ---------------------------------------------------------------- the city at dusk
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false);
const scene = new THREE.Scene(), HAZE = '#3a4668'; scene.fog = new THREE.Fog(HAZE, 120, 620); const camera = new THREE.PerspectiveCamera(58, W / H, 0.05, 3000);
const sky = new THREE.Mesh(new THREE.SphereGeometry(1500, 48, 32), new THREE.MeshBasicMaterial({ side: 1, fog: false, depthWrite: false, map: picture(1024, 1024, (c) => { const g = c.createLinearGradient(0, 0, 0, 1024); [[0, '#070d20'], [0.25, '#12204a'], [0.4, '#33426f'], [0.475, '#8a6a86'], [0.5, '#e59a78'], [0.515, HAZE], [1, HAZE]].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 1024, 1024); for (let i = 0; i < 260; i += 1) { c.fillStyle = `rgba(255,255,255,${0.2 + 0.6 * rnd()})`; c.fillRect(1024 * rnd(), 330 * rnd(), 1.3, 1.3); } }) })); scene.add(sky);
scene.add(new THREE.HemisphereLight(0x8fa6e0, 0x2a2430, 1.5)); const low = new THREE.DirectionalLight(0xffb48a, 1.7); low.position.set(-300, 90, 120); scene.add(low); const moon = new THREE.DirectionalLight(0xaac4ff, 0.9); moon.position.set(120, 260, -160); scene.add(moon);
const facade = (tint, lit, many) => picture(512, 512, (c) => { c.fillStyle = tint; c.fillRect(0, 0, 512, 512); for (let y = 0; y < 16; y += 1) { const row = rnd() < 0.25 ? 0.75 : many; for (let x = 0; x < 16; x += 1) { const on = rnd() < row; c.fillStyle = on ? lit[Math.floor(rnd() * lit.length)] : 'rgba(18,24,42,0.85)'; c.globalAlpha = on ? 0.55 + 0.45 * rnd() : 1; c.fillRect(x * 32 + 4, y * 32 + 9, 24, 16); c.globalAlpha = 1; } } });
const LOOKS = [['#39435c', ['#ffd9a0', '#ffe9c8', '#ffc987'], 0.3], ['#454a5e', ['#e8f1ff', '#cfe2ff', '#ffe9c8'], 0.36], ['#4e4a55', ['#ffe0b0', '#ffd08a'], 0.22]].map((x) => { const map = facade(...x); map.wrapS = map.wrapT = REPEAT; map.anisotropy = 8; return new THREE.MeshLambertMaterial({ map, emissive: 0xffffff, emissiveMap: map, emissiveIntensity: 0.55, side: THREE.DoubleSide }); });
const walls = LOOKS.map(() => [[], []]), roofs = [], beacons = [];
D.buildings.forEach(([ring, bottom, top], n) => {
  const base = Math.min(bottom, 0) - 2, [pos, uv] = walls[n % 3]; let run = 0;
  ring.forEach((a, i) => { const b = ring[(i + 1) % ring.length], long = Math.hypot(b[0] - a[0], b[1] - a[1]), [u0, u1, v0, v1] = [run / 52, (run + long) / 52, base / 62, top / 62]; run += long; const P = (q, z) => [q[0], z, -q[1]]; pos.push(...P(a, base), ...P(b, base), ...P(b, top), ...P(a, base), ...P(b, top), ...P(a, top)); uv.push(u0, v0, u1, v0, u1, v1, u0, v0, u1, v1, u0, v1); });
  roofTriangles(ring).forEach(([x, y]) => roofs.push(x, top, -y)); if (top > 100) ring.filter((_, i) => i % Math.ceil(ring.length / 4) === 0).forEach((q) => beacons.push(V(q[0], top + 1, -q[1])));
});
walls.forEach(([pos, uv], i) => { const g = geometry(pos); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.computeVertexNormals(); scene.add(new THREE.Mesh(g, LOOKS[i])); });
{ const g = geometry(roofs); g.computeVertexNormals(); scene.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: '#4a5168', side: THREE.DoubleSide }))); }
{ const m = picture(1024, 1024, (c) => { c.fillStyle = '#20273a'; c.fillRect(0, 0, 1024, 1024); c.fillStyle = '#2b3349'; for (let i = 0; i < 4; i += 1) { c.fillRect(i * 256 + 100, 0, 56, 1024); c.fillRect(0, i * 256 + 100, 1024, 56); } for (let i = 0; i < 900; i += 1) { const along = Math.floor(rnd() * 4) * 256 + 128 + (rnd() < 0.5 ? -14 : 14), s = 1024 * rnd(); c.fillStyle = rnd() < 0.5 ? 'rgba(255,214,150,0.9)' : 'rgba(255,90,70,0.8)'; if (rnd() < 0.5) c.fillRect(along, s, 4, 7); else c.fillRect(s, along, 7, 4); } }); m.wrapS = m.wrapT = REPEAT; m.repeat.set(5, 5); m.anisotropy = 8; const ground = new THREE.Mesh(new THREE.PlaneGeometry(1600, 1600), new THREE.MeshBasicMaterial({ map: m })); ground.rotation.x = -Math.PI / 2; ground.rotation.z = 0.16; ground.position.y = -0.5; scene.add(ground); }

// ---------------------------------------------------------------- the drone, and light drawn into the scene so that the towers hide it
const drone = makeDrone(D.places, ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e']); scene.add(drone.group); const lamp = new THREE.DirectionalLight(0xfff1dd, 1.1); scene.add(lamp, lamp.target);
const MANY = 900, light = geometry(new Array(MANY * 18).fill(0), new Array(MANY * 24).fill(0), true), uvs = []; for (let i = 0; i < MANY; i += 1) uvs.push(0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1); light.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
const soft = picture(128, 128, (c) => { for (let y = 0; y < 128; y += 1) { const u = Math.abs(y - 63.5) / 63.5, a = 0.85 * Math.exp(-((u / 0.2) ** 2)) + 0.3 * Math.exp(-((u / 0.55) ** 2)) * (1 - u); c.fillStyle = `rgba(255,255,255,${a})`; c.fillRect(0, y, 128, 1); } });
const lightMesh = new THREE.Mesh(light, new THREE.MeshBasicMaterial({ map: soft, vertexColors: true, transparent: true, blending: ADD, depthWrite: false, side: THREE.DoubleSide, fog: false })); lightMesh.frustumCulled = false; scene.add(lightMesh);
let used = 0;
/** A streak of light, `wide` pixels across. */
function streak(a, b, wide, color, alpha0, alpha1 = alpha0) {
  if (used >= MANY || (alpha0 <= 0 && alpha1 <= 0)) return; const eye = camera.position, d = b.clone().sub(a), near = a.distanceTo(eye) < b.distanceTo(eye) ? a : b; const side = d.clone().cross(near.clone().sub(eye)).normalize(), size = (p) => (wide * 2.6 * Math.max(0.3, p.distanceTo(eye))) / 1730, [p, q] = [light.attributes.position, light.attributes.color], c = new THREE.Color(color);
  const [sa, sb] = [side.clone().multiplyScalar(size(a)), side.clone().multiplyScalar(size(b))], P = [a.clone().sub(sa), b.clone().sub(sb), b.clone().add(sb), a.clone().sub(sa), b.clone().add(sb), a.clone().add(sa)];
  P.forEach((v, i) => { p.setXYZ(used * 6 + i, v.x, v.y, v.z); q.setXYZW(used * 6 + i, c.r, c.g, c.b, i === 1 || i === 2 || i === 4 ? alpha1 : alpha0); }); used += 1;
}
const GLOWS = 90, halo = picture(128, 128, (c) => { const g = c.createRadialGradient(64, 64, 0, 64, 64, 64); [[0, 'rgba(255,255,255,1)'], [0.18, 'rgba(255,255,255,0.7)'], [0.5, 'rgba(255,255,255,0.16)'], [1, 'rgba(255,255,255,0)']].forEach(([k, v]) => g.addColorStop(k, v)); c.fillStyle = g; c.fillRect(0, 0, 128, 128); });
const glows = Array.from({ length: GLOWS }, () => { const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: halo, transparent: true, blending: ADD, depthWrite: false, fog: false })); scene.add(m); return m; }); let lit = 0;
function glow(at, wide, color, alpha = 1) { if (lit >= GLOWS) return; const m = glows[lit]; lit += 1; const far = at.distanceTo(camera.position); m.visible = true; m.position.copy(at).lerp(camera.position, Math.min(0.02, 0.6 / far)); m.quaternion.copy(camera.quaternion); m.scale.setScalar((wide * far) / 1730); m.material.color.set(color); m.material.opacity = alpha; }

// ---------------------------------------------------------------- what happens at a time of the flight
const spin = (R) => new Quaternion().setFromRotationMatrix(new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1)), rowsOf = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };
function flight(t) { const x = clamp(t / (D.t[1] - D.t[0]), 0, D.t.length - 1.001), i = Math.floor(x), u = x - i; return [E(D.p[i].map((v, k) => mix(v, D.p[i + 1][k], u))), spin(D.R[i]).slerp(spin(D.R[i + 1]), u)]; }
function computed(series, t) { const i = series.t.findLastIndex((x) => x <= t + 1e-6), j = Math.min(i + 1, series.t.length - 1), apart = Math.abs(series.off[j] - series.off[i]) > 15 ? 0 : clamp((t - series.t[i]) / 0.1); return [spin(series.R[i]).slerp(spin(series.R[j]), apart), mix(series.off[i], series.off[j], apart)]; }
const NAMES = Object.keys(D.sats), state = (name, t) => { const w = D.ways[name], x = clamp(t * 10, 0, w.length - 1.001), i = Math.floor(x), [a, b] = [w[i], w[i + 1]]; let spot = a[1]; if (a[1] && b[1] && Math.hypot(...a[1].map((v, k) => v - b[1][k])) < 6) spot = a[1].map((v, k) => mix(v, b[1][k], x - i)); return { free: a[0] ? (b[0] && Math.abs(b[0] - a[0]) < 8 ? mix(a[0], b[0], x - i) : a[0]) : 0, spot }; };
const turnBody = (v, q, place) => E(V(...v).applyQuaternion(q).toArray()).add(place);

function watch(s, t, place) {
  // Behind and above the drone, swinging slowly; at first high above the street.
  let ahead = V(0, 0, 0); for (let k = -6; k <= 6; k += 1) ahead.add(flight(t + 0.25 * k + 0.3)[0].sub(flight(t + 0.25 * k - 0.3)[0])); ahead.y = 0; ahead.normalize(); const side = V(-ahead.z, 0, ahead.x);
  let calm = V(0, 0, 0); for (let k = -5; k <= 5; k += 1) calm.addScaledVector(flight(t + 0.12 * k)[0], 1 / 11);
  const swing = 0.75 * Math.sin(0.42 * s + 0.4), back = mix(2.3, 1.95, ease((s - 9) / 3)), near = calm.clone().addScaledVector(ahead, -back * Math.cos(swing)).addScaledVector(side, back * Math.sin(swing)).add(V(0, 0.62, 0)), high = calm.clone().addScaledVector(ahead, -34).add(V(7, 17, 0)), u = ease(s / 3.4) ** 0.7;
  camera.position.copy(high.lerp(near, u)); const target = calm.clone().lerp(place, 0.5).add(V(0, mix(4, 0.06, u), 0)).addScaledVector(ahead, 0.35); camera.lookAt(target.x, target.y, target.z);
}
function arrow(q, place, color, strength) { // where the computed attitude has the nose
  const P = (v) => turnBody(v, q, place), tip = P([1.05, 0, 0.03]); streak(P([0.2, 0, 0.03]), tip, 9, color, 0.9 * strength); streak(tip, P([0.88, 0.1, 0.03]), 9, color, 0.9 * strength); streak(tip, P([0.88, -0.1, 0.03]), 9, color, 0.9 * strength); glow(tip, 70, color, 0.7 * strength);
}
function drawScene(s) {
  const t = when(s), [place, q] = flight(t); watch(s, t, place); placeDrone(drone.group, rowsOf(q), place); drone.rotors.forEach((r, n) => { r.rotation.y = (n % 2 ? -1 : 1) * (t * 61 + n); }); lamp.position.copy(camera.position).add(V(0, 1.5, 0)); lamp.target.position.copy(place); sky.position.copy(camera.position); used = 0; lit = 0;
  const far = 1 - ease(s / 3.2), counts = [0, 0, 0];
  for (const name of NAMES) {
    const d = E(D.sats[name]), { free, spot } = state(name, t), whole = mix(1, 1.5, far);
    if (free) { counts[1] += 1; const wall = place.clone().addScaledVector(d, free); streak(wall, wall.clone().addScaledVector(d, 170), 3 * whole, RED, 0.6, 0.05); streak(place, wall, 2 * whole, RED, 0.02, 0.2); glow(wall, 70, RED, 0.85); } else counts[0] += 1;
    if (spot) counts[2] += 1;
    D.places.forEach((p, k) => {
      const foot = turnBody([p[0], p[1], p[2] + 0.015], q, place), pulse = (t * 0.85 + 0.41 * NAMES.indexOf(name) + 0.07 * k) % 1, show = k === 0 ? 1 : 1 - far;
      if (!free) { streak(foot, foot.clone().addScaledVector(d, 260), 2.6 * whole, BLUE, 0.42 * show, 0.03 * show); const a = 7 * (1 - pulse) ** 2; streak(foot.clone().addScaledVector(d, a), foot.clone().addScaledVector(d, a * 1.18 + 0.12), 6, '#c9efff', 0.95 * show); }
      if (spot) { const wall = E(spot), way = wall.clone().sub(foot), long = way.length(); way.normalize(); streak(foot, wall, 2.8 * whole, AMBER, 0.42 * show); const a = Math.min(long, 7) * (1 - pulse) ** 2; streak(foot.clone().addScaledVector(way, a), foot.clone().addScaledVector(way, Math.min(long, a * 1.18 + 0.12)), 6, '#ffe2a8', 0.95 * show); if (!k) { streak(wall, wall.clone().addScaledVector(d, 200), 3.4 * whole, AMBER, 0.75, 0.03); glow(wall, 110, AMBER, 0.95); } }
    });
  }
  D.places.forEach((p) => glow(turnBody([p[0], p[1], p[2] + 0.02], q, place), 46 * (1 - far) + 14, '#d8f3ff', 0.5)); beacons.forEach((b, i) => glow(b, 16, RED, 0.25 + 0.6 * ease(Math.sin(2.2 * t + i % 3) * 2)));
  if (far > 0) glow(place, 90 * far, '#ffffff', far);
  const errors = [D.plain, D.strict].map((series) => computed(series, t)), seen = ease((s - 3) / 0.6); arrow(errors[1][0], place, TEAL, seen); arrow(errors[0][0], place, PINK, seen);
  light.setDrawRange(0, used * 6); light.attributes.position.needsUpdate = true; light.attributes.color.needsUpdate = true; for (let i = lit; i < GLOWS; i += 1) glows[i].visible = false;
  camera.aspect = W / H; camera.updateProjectionMatrix(); camera.updateMatrixWorld(); renderer.render(scene, camera); ctx.drawImage(canvas, 0, 0, W, H); return [t, counts, errors.map((e) => e[1])];
}

// ---------------------------------------------------------------- the words
function chart(x, y, w, h, t) {
  const from = START, to = START + END, X = (v) => x + (w * (v - from)) / (to - from), Y = (deg) => y + h - (h * Math.min(deg, 72)) / 72; [0, 30, 60].forEach((deg) => { box(x, Y(deg), w, 2, 1, 'rgba(255,255,255,0.16)'); write(`${deg}°`, x - 14, Y(deg) + 9, 26, { align: 'right', weight: 600, color: 'rgba(255,255,255,0.6)' }); });
  [[D.plain, PINK], [D.strict, TEAL]].forEach(([series, color]) => { ctx.strokeStyle = color; ctx.lineWidth = 6; ctx.lineJoin = 'round'; ctx.beginPath(); let last = null; series.t.forEach((v, i) => { if (v < from || v > Math.min(t, to)) return; if (last === null) ctx.moveTo(X(v), Y(series.off[i])); else ctx.lineTo(X(v), Y(series.off[i])); last = [X(v), Y(series.off[i])]; }); ctx.stroke(); if (last) { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(...last, 10, 0, 7); ctx.fill(); } });
}
function drawWords(s, t, counts, off) {
  let g = ctx.createLinearGradient(0, 0, 0, 640); g.addColorStop(0, 'rgba(5,9,22,0.86)'); g.addColorStop(0.55, 'rgba(5,9,22,0.5)'); g.addColorStop(1, 'rgba(5,9,22,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 640); g = ctx.createLinearGradient(0, 1240, 0, H); g.addColorStop(0, 'rgba(5,9,22,0)'); g.addColorStop(0.35, 'rgba(5,9,22,0.72)'); g.addColorStop(1, 'rgba(5,9,22,0.94)'); ctx.fillStyle = g; ctx.fillRect(0, 1240, W, H - 1240);
  const last = ease((s - END) / 0.5), i = s < TURNS[0] ? 0 : s < TURNS[1] ? 1 : 2, u = i ? ease((s - TURNS[i - 1]) / 0.3) : 1; ctx.save(); ctx.globalAlpha = 1 - last; TEXT.heads[i].forEach((words, n) => write(words, 60, 200 + 118 * n + 22 * (1 - u), 100, { weight: 800, alpha: u, color: n ? [BLUE, PINK, TEAL][i] : '#fff' })); write(`${TEXT.tag}・${TEXT.real}`.replace('・', lang === 'ja' ? '・' : ', '), 62, 384, 34, { weight: 600, color: 'rgba(255,255,255,0.8)' });
  [[TEXT.direct, BLUE], [TEXT.blocked, RED], [TEXT.bounced, AMBER]].forEach(([words, color], k) => { const x = 60 + 326 * k; box(x, 1432, 48, 10, 5, color); write(words, x + 62, 1448, 32, { weight: 600, max: 246 }); write(`${counts[k]}`, x, 1534, 84, { weight: 800, color }); if (TEXT.count) write(TEXT.count, x + (counts[k] > 9 ? 112 : 62), 1534, 34, { weight: 600, color }); });
  const there = ease((s - 3) / 0.5); ctx.globalAlpha = there * (1 - last); [[TEXT.plain, PINK, off[0]], [TEXT.strict, TEAL, off[1]]].forEach(([words, color, deg], k) => { const y = 1628 + 122 * k; write(words, 60, y, 32, { weight: 600, max: 330 }); write(`${deg.toFixed(deg < 10 ? 1 : 0)}°`, 60, y + 72, 76, { weight: 800, color }); }); chart(500, 1604, 500, 196, t); write(`${TEXT.off}（${TEXT.arrow}）`.replace('（', lang === 'ja' ? '（' : ' (').replace(/）$/, lang === 'ja' ? '）' : ')'), 420, 1838, 26, { weight: 500, color: 'rgba(255,255,255,0.7)', max: 600 }); ctx.restore();
  if (last > 0) {
    ctx.save(); ctx.globalAlpha = last; ctx.fillStyle = 'rgba(5,9,22,0.62)'; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, n) => write(words, 60, 330 + 122 * n, 98, { weight: 800 }));
    [[TEXT.plain, PINK, 5], [TEXT.strict, TEAL, 1]].forEach(([words, color, n], k) => { const y = 640 + 330 * k; write(words, 60, y, 48, { weight: 700 }); write(`${n}`, 60, y + 180, 190, { weight: 800, color }); if (TEXT.times) write(TEXT.times, 188, y + 176, 60, { weight: 700, color }); for (let j = 0; j < 10; j += 1) { ctx.globalAlpha = last * ease((s - END - 0.3 - 0.05 * j) / 0.25); box(330 + 68 * j, y + 86, 52, 84, 14, j < n ? color : 'rgba(255,255,255,0.16)'); } ctx.globalAlpha = last; });
    write(TEXT.same, 60, 1300, 36, { weight: 600, color: 'rgba(255,255,255,0.86)', max: 960 }); write(TEXT.note, 60, 1356, 36, { weight: 600, color: 'rgba(255,255,255,0.86)', max: 960 }); box(60, 1440, 960, 108, 24, 'rgba(255,255,255,0.12)'); ctx.font = '600 34px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.fillText('$ gnss multi-antenna --imu … --min-cn0 38', 92, 1506, 896); write('github.com/rsasaki0109/gnssplusplus-library', 60, 1640, 38, { weight: 700, color: TEAL }); ctx.restore();
  }
  write(TEXT.city, 60, 1886, 24, { weight: 500, color: 'rgba(255,255,255,0.6)' });
}
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => { const s = n / FPS; drawWords(s, ...drawScene(s)); return out.toDataURL('image/jpeg', 0.95); };
window.info = { sats: NAMES.length, buildings: D.buildings.length }; window.ready = true;
