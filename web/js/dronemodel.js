// The simple drone and the made-up village: live.html, older films, and antennas.html without its town. x forward, y up, z right; metres.
import * as THREE from '../vendor/three/three.min.js';

const mat = (c, more = {}) => new THREE.MeshLambertMaterial({ color: c, side: THREE.DoubleSide, ...more });
const mix = (a, b, u) => a + (b - a) * u;
const gloss = (c, r = 0.4, more = {}) => new THREE.MeshPhysicalMaterial({ color: c, roughness: r, clearcoat: 0.5, clearcoatRoughness: 0.3, ...more });
export const geometry = (pos, col, alpha) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); if (col) g.setAttribute('color', new THREE.Float32BufferAttribute(col, alpha ? 4 : 3)); return g; };
let seed = 11;
export const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
/** Copies of one shape as a single mesh: list of [place, size, colour, turn about up]. */
function many(scene, shape, list, cast = true) {
  const g0 = shape.index ? shape.toNonIndexed() : shape; const [q, m] = [g0.attributes.position, g0.attributes.normal]; const [pos, nor, col] = [[], [], []];
  for (const [p, k, c, a = 0] of list) {
    const rgb = new THREE.Color(c), [C, S] = [Math.cos(a), Math.sin(a)];
    for (let i = 0; i < q.count; i += 1) {
      const [x, z] = [q.getX(i) * k[0], q.getZ(i) * k[2]], u = [m.getX(i) / k[0], m.getY(i) / k[1], m.getZ(i) / k[2]], l = Math.hypot(...u);
      pos.push(x * C + z * S + p[0], q.getY(i) * k[1] + p[1], -x * S + z * C + p[2]); nor.push((u[0] * C + u[2] * S) / l, u[1] / l, (-u[0] * S + u[2] * C) / l); col.push(rgb.r, rgb.g, rgb.b);
    }
  }
  const g = geometry(pos, col); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  const x = new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: 0xffffff, vertexColors: true })); x.castShadow = cast; x.receiveShadow = true; scene.add(x); return x;
}
/** A made-up village on the plane y = 0; fewer houses and trees for a page that must stay quick. */
export function buildVillage(scene, { houses = 330, trees = 950, ball = [14, 10] } = {}) {
  seed = 11;
  const river = (x) => 34 + 7 * Math.sin(x / 26) + 3 * Math.sin(x / 11 + 1), lane = (z) => -6 + 5 * Math.sin(z / 31); // z of the river, x of the road
  const earth = new THREE.Mesh(new THREE.PlaneGeometry(900, 900), mat(0xd9dcc4)); earth.rotation.x = -Math.PI / 2; earth.receiveShadow = true; scene.add(earth);
  const ribbon = (fn, half, y, color, from, to, along) => { const pos = []; for (let s = from; s < to; s += 2) { const [a, b] = [fn(s), fn(s + 2)]; const P = (q, v) => (along ? [q, y, v] : [v, y, q]); pos.push(...P(s, a - half), ...P(s, a + half), ...P(s + 2, b - half), ...P(s + 2, b - half), ...P(s, a + half), ...P(s + 2, b + half)); } const g = geometry(pos); g.computeVertexNormals(); const m = new THREE.Mesh(g, mat(color)); m.receiveShadow = true; scene.add(m); };
  ribbon(river, 7.2, 0.03, 0xf0eadb, -300, 300, true); ribbon(river, 5.8, 0.06, 0x9fc4cb, -300, 300, true);
  ribbon(lane, 2.4, 0.09, 0xf5f1e8, -300, 300, false); ribbon(lane, 1.7, 0.12, 0xb4b2ac, -300, 300, false); ribbon((x) => 8 + 3 * Math.sin(x / 40), 1.3, 0.1, 0xc9c4b8, -300, 300, true);
  const cube = new THREE.BoxGeometry(1, 1, 1); const roof = geometry([[-1, 0, 1], [1, 0, 1], [1, 1, 0], [-1, 0, 1], [1, 1, 0], [-1, 1, 0], [1, 0, -1], [-1, 0, -1], [-1, 1, 0], [1, 0, -1], [-1, 1, 0], [1, 1, 0], [1, 0, 1], [1, 0, -1], [1, 1, 0], [-1, 0, -1], [-1, 0, 1], [-1, 1, 0]].flat()); roof.computeVertexNormals();
  const [walls, roofs, wins, trunks, crowns, fields, rows] = [[], [], [], [], [], [], []];
  const free = (x, z, r) => Math.abs(z - river(x)) > 7 + r && Math.abs(x - lane(z)) > 2.6 + r && Math.abs(z - 8 - 3 * Math.sin(x / 40)) > 1.6 + r;
  const taken = []; const clear = (x, z, r) => free(x, z, r) && taken.every(([a, b, c]) => Math.hypot(a - x, b - z) > c + r);
  for (let i = 0; i < 2600 && walls.length < houses; i += 1) {
    const [x, z] = [mix(-150, 130, rnd()), mix(-120, 170, rnd())], [w, d, h] = [5 + 4 * rnd(), 4.5 + 2.5 * rnd(), 2.8 + 2.6 * rnd()], a = 0.25 * Math.sin(x / 40) + (rnd() < 0.4 ? Math.PI / 2 : 0); if (!clear(x, z, 4.6)) continue; taken.push([x, z, 4.6]);
    walls.push([[x, h / 2, z], [w, h, d], ['#fbf8f1', '#f4eee2', '#efe6d6'][Math.floor(3 * rnd())], a]); roofs.push([[x, h, z], [w / 2 + 0.35, 1.5 + rnd(), d / 2 + 0.45], ['#c9785a', '#b9674c', '#d08b68', '#7f8b93', '#a3563f'][Math.floor(5 * rnd())], a]);
    for (const side of [-1, 1]) for (let q = -w / 2 + 1.2; q < w / 2 - 0.6; q += 1.7) { const [C, S] = [Math.cos(a), Math.sin(a)], zz = side * d / 2; wins.push([[x + q * C + zz * S, h * 0.55, z - q * S + zz * C], [0.8, 1, 0.08], '#8fa6ad', a]); }
  }
  for (let i = 0; i < 60; i += 1) { const [x, z, a] = [mix(-190, 190, rnd()), mix(-170, 210, rnd()), 0.2 * rnd()], w = 10 + 9 * rnd(); if (!clear(x, z, w * 0.62)) continue; taken.push([x, z, w * 0.62]); fields.push([[x, 0.03, z], [w, 0.05, w * 0.75], ['#c9d3a2', '#e3d6a4', '#b9c98f'][i % 3], a]); for (let k = -0.45; k < 0.46; k += 0.1) rows.push([[x + Math.sin(a) * k * w * 0.75, 0.1, z + Math.cos(a) * k * w * 0.75], [w * 0.94, 0.14, 0.28], ['#aebb82', '#cfbf85', '#9db172'][i % 3], a]); }
  for (let i = 0; i < 3600 && crowns.length < trees; i += 1) { const [x, z] = [mix(-190, 190, rnd()), mix(-170, 210, rnd())], r = 0.9 + 1.3 * rnd(); if (!clear(x, z, r * 0.6)) continue; trunks.push([[x, 0.8, z], [0.13, 1.6, 0.13], '#9b8468']); crowns.push([[x, 1.2 + r, z], [r, r * 1.15, r], ['#93ab78', '#a5bb88', '#84a06f', '#b7c593'][i % 4]]); }
  many(scene, cube, walls); many(scene, roof, roofs); many(scene, cube, wins, false); many(scene, cube, fields, false); many(scene, cube, rows, false); many(scene, new THREE.CylinderGeometry(1, 1, 1, 7), trunks); many(scene, new THREE.SphereGeometry(1, ...ball), crowns);
}

const part = (g, m, to, p = [0, 0, 0], cast = true) => { const x = new THREE.Mesh(g, m); x.position.set(...p); x.castShadow = cast; x.receiveShadow = true; to.add(x); return x; };
const tube = (a, b, r, m, to, r1 = r) => { const [p, q] = [new THREE.Vector3(...a), new THREE.Vector3(...b)], d = q.clone().sub(p); const x = part(new THREE.CylinderGeometry(r1, r, d.length(), 24), m, to); x.position.copy(p).addScaledVector(d, 0.5); x.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()); return x; };
const blob = (sx, sy, sz, power = 0.6) => { const g = new THREE.SphereGeometry(1, 56, 36), p = g.attributes.position; for (let i = 0; i < p.count; i += 1) { const c = (v) => Math.sign(v) * Math.abs(v) ** power; p.setXYZ(i, sx * c(p.getX(i)), sy * c(p.getY(i)), sz * c(p.getZ(i))); } g.computeVertexNormals(); return g; };
/**
 * A drone with an antenna (phase centre) at each of `places` (forward, left, up), marked in `colors`.
 * Its matrix is set by hand: see placeDrone. Returns { group, rotors }.
 */
export function makeDrone(places, colors) {
  const drone = new THREE.Group(); drone.matrixAutoUpdate = false;
  const body = new THREE.Group(); drone.add(body);
  const rotors = [], hubs = places.map((p) => [p[0], p[2], -p[1]]);
  const arm = Math.min(...hubs.map(([x, , z]) => Math.min(Math.abs(x), Math.abs(z)))); // half the side of the square
  const size = Math.min(1, Math.max(0.55, arm / 0.2)), rotorSize = Math.min(1, (0.93 * arm) / 0.12); body.scale.set(size, size, size);
  const white = gloss(0xfbfaf6, 0.35), dark = gloss(0x2e3134, 0.45), metal = gloss(0xb9bec2, 0.3), glass = gloss(0x15181c, 0.12), accent = gloss(0xc2491d, 0.4);
  part(blob(0.125, 0.032, 0.066), white, body, [0, -0.032, 0]); part(blob(0.108, 0.014, 0.055), dark, body, [-0.004, -0.066, 0]); part(blob(0.05, 0.012, 0.036), dark, body, [-0.03, -0.002, 0]);
  part(blob(0.012, 0.006, 0.05, 0.8), accent, body, [0.1, -0.012, 0]); // bow
  part(blob(0.024, 0.021, 0.024, 0.8), dark, body, [0.112, -0.078, 0]); const lens = tube([0.128, -0.08, 0], [0.142, -0.081, 0], 0.013, glass, body); lens.castShadow = false; tube([0.09, -0.055, 0], [0.108, -0.066, 0], 0.007, metal, body);
  hubs.forEach((h, i) => {
    const [x, , z] = h; tube([x * 0.28, -0.036, z * 0.2], [x, -0.036, z], 0.0125, dark, drone, 0.0095); tube([x * 0.78, -0.036, z * 0.76], [x * 0.84, -0.036, z * 0.83], 0.0118, h[0] > 0 ? accent : white, drone);
    tube([x, -0.05, z], [x, -0.022, z], 0.021, dark, drone); tube([x, -0.068, z], [x, -0.05, z], 0.017, metal, drone); // motor under the arm, rotor below it
    const rotor = new THREE.Group(); rotor.position.set(x, -0.074, z); drone.add(rotor); tube([0, -0.006, 0], [0, 0.004, 0], 0.011, dark, rotor);
    for (const s of [1, -1]) { const pos = []; const n = 14; const P = (k, e) => { const r = 0.008 + 0.112 * k / n, w = 0.0135 * Math.sin(Math.PI * Math.min(1, 0.16 + 0.8 * k / n)) + 0.002, a = (0.5 - 0.36 * k / n); return [s * r, e * w * Math.sin(a) * (i % 2 ? 1 : -1), s * e * w * Math.cos(a)]; }; for (let k = 0; k < n; k += 1) pos.push(...P(k, -1), ...P(k + 1, -1), ...P(k, 1), ...P(k, 1), ...P(k + 1, -1), ...P(k + 1, 1)); const g = geometry(pos); g.computeVertexNormals(); part(g, mat(0x3b3f43), rotor); }
    rotor.scale.set(rotorSize, 1, rotorSize); rotors.push(rotor);
    // antenna: mast, ground plane, dome; its phase centre is at the given place
    tube([x, -0.03, z], [x, -0.012, z], 0.006, metal, drone); part(new THREE.CylinderGeometry(0.036, 0.036, 0.004, 48), metal, drone, [x, -0.01, z]); part(new THREE.CylinderGeometry(0.0285, 0.0305, 0.007, 48), gloss(colors[i], 0.35), drone, [x, -0.0045, z]);
    const dome = part(new THREE.SphereGeometry(0.028, 40, 20, 0, 2 * Math.PI, 0, Math.PI / 2), white, drone, [x, -0.001, z]); dome.scale.set(1, 0.55, 1);
  });
  for (const s of [-1, 1]) { for (const e of [-1, 1]) tube([e * 0.06, -0.07, s * 0.045], [e * 0.085, -0.15, s * 0.1], 0.0045, dark, body); tube([-0.12, -0.15, s * 0.1], [0.12, -0.15, s * 0.1], 0.006, dark, body); }
  return { group: drone, rotors };
}

/** Antennas a quadcopter could carry: one in each corner around the middle, level, at most 60 cm out. */
export const isQuad = (places) => places.length === 4 && new Set(places.map(([x, y]) => `${x > 0}${y > 0}`)).size === 4
  && places.every(([x, y, z]) => Math.min(Math.abs(x), Math.abs(y)) >= 0.07 && Math.hypot(x, y) <= 0.6 && Math.abs(z) < 0.05);

/** Any other set of antennas: a plain frame from its middle to every antenna, with an arrow to the front. Same result as makeDrone. */
export function makeRig(places, colors) {
  const rig = new THREE.Group(); rig.matrixAutoUpdate = false;
  const hubs = places.map((p) => [p[0], p[2], -p[1]]); const mid = [0, 1, 2].map((k) => hubs.reduce((sum, h) => sum + h[k] / hubs.length, 0));
  const k = Math.max(0.2, ...hubs.map((h) => Math.hypot(h[0], h[2]))) / 0.283; // sizes as on the drone, grown with the frame
  const white = gloss(0xfbfaf6, 0.35), dark = gloss(0x2e3134, 0.45), metal = gloss(0xb9bec2, 0.3), accent = gloss(0xc2491d, 0.4);
  const centre = [mid[0], mid[1] - 0.03 * k, mid[2]];
  part(blob(0.06 * k, 0.018 * k, 0.045 * k), white, rig, centre); part(blob(0.02 * k, 0.012 * k, 0.03 * k), accent, rig, [centre[0] + 0.055 * k, centre[1], centre[2]]);
  hubs.forEach(([x, y, z], i) => {
    tube(centre, [x, y - 0.03 * k, z], 0.009 * k, dark, rig); tube([x, y - 0.034 * k, z], [x, y - 0.006 * k, z], 0.007 * k, metal, rig);
    part(new THREE.CylinderGeometry(0.036 * k, 0.036 * k, 0.004 * k, 48), metal, rig, [x, y - 0.01 * k, z]); part(new THREE.CylinderGeometry(0.0285 * k, 0.0305 * k, 0.007 * k, 48), gloss(colors[i % colors.length], 0.35), rig, [x, y - 0.0045 * k, z]);
    const dome = part(new THREE.SphereGeometry(0.028 * k, 40, 20, 0, 2 * Math.PI, 0, Math.PI / 2), white, rig, [x, y - 0.001 * k, z]); dome.scale.set(1, 0.55, 1);
  });
  return { group: rig, rotors: [] };
}

/** Without the gloss, for the daylight of cityscape.js. */
export const matte = (group) => group.traverse((m) => { if (m.material && 'clearcoat' in m.material) Object.assign(m.material, { clearcoat: 0, roughness: 0.85 }); });

/** Put the drone at `at` (x east, y up, z south) with the row-major rotation R from forward-left-up to east-north-up. */
export function placeDrone(drone, R, at) {
  drone.matrix.set(R[0], R[2], -R[1], at.x, R[6], R[8], -R[7], at.y, -R[3], -R[5], R[4], at.z, 0, 0, 0, 1); drone.matrixWorldNeedsUpdate = true;
}
