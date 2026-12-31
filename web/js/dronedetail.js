// A closely modelled survey drone for the close views of cityview.js and droneview.js: hull with seams, screws and wear, carbon arms with clamps and cables, motors with
// windings, folding propellers, camera on a gimbal, landing gear.  Made up, no real product.  x forward, y up, z right; metres.  Same result as makeDrone in dronemodel.js.
import * as THREE from '../vendor/three/three.min.js';
import { block, loft, smooth, TAU, turned, UP } from './shapes3d.js';

const V = (p) => new THREE.Vector3(...p);
let seed = 5; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };

// ---------------------------------------------------------------- pictures on the parts
function canvas(w, h, draw, { repeat = false, color = true } = {}) {
  const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h); const t = new THREE.CanvasTexture(c); if (color) t.colorSpace = THREE.SRGBColorSpace; if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8; return t;
}
const weave = () => canvas(64, 64, (x) => { for (let i = 0; i < 8; i += 1) for (let j = 0; j < 8; j += 1) { const over = (i + j) % 4 < 2, g = x.createLinearGradient(i * 8, j * 8, i * 8 + (over ? 8 : 0), j * 8 + (over ? 0 : 8)); g.addColorStop(0, over ? '#26282b' : '#17181a'); g.addColorStop(0.5, over ? '#3a3d41' : '#212326'); g.addColorStop(1, over ? '#26282b' : '#17181a'); x.fillStyle = g; x.fillRect(i * 8, j * 8, 8, 8); } }, { repeat: true });
/** The upper shell unrolled: u from tail to nose, v from right to left over the top. As a height map: grey, dark is low. */
const shell = (height) => (x, w, h) => {
  seed = 5; const ink = (c) => (height ? '#000' : c); x.fillStyle = height ? '#c8c8c8' : '#dddcd6'; x.fillRect(0, 0, w, h);
  if (!height) { // sun, dust and handling
    for (let i = 0; i < 900; i += 1) { x.fillStyle = `rgba(${rnd() < 0.5 ? '255,255,250' : '90,84,74'},${0.02 + 0.035 * rnd()})`; x.beginPath(); x.ellipse(w * rnd(), h * rnd(), 6 + 60 * rnd(), 4 + 26 * rnd(), 3 * rnd(), 0, TAU); x.fill(); }
    for (const v of [0, h]) { const g = x.createLinearGradient(0, v, 0, v ? h * 0.8 : h * 0.2); g.addColorStop(0, 'rgba(70,62,50,0.42)'); g.addColorStop(1, 'rgba(70,62,50,0)'); x.fillStyle = g; x.fillRect(0, 0, w, h); }
    x.lineCap = 'round'; for (let i = 0; i < 150; i += 1) { const [a, b, l, q] = [w * rnd(), h * rnd(), 8 + 60 * rnd(), 0.5 - rnd()]; x.strokeStyle = `rgba(${rnd() < 0.6 ? '60,56,50' : '255,255,255'},${0.10 + 0.22 * rnd()})`; x.lineWidth = 0.8 + 1.2 * rnd(); x.beginPath(); x.moveTo(a, b); x.lineTo(a + l * Math.cos(q), b + l * Math.sin(q)); x.stroke(); }
    x.fillStyle = '#c4521f'; x.fillRect(w * 0.835, 0, w * 0.035, h); x.fillStyle = '#2b2d30'; x.fillRect(w * 0.875, 0, w * 0.008, h);
  }
  const round = (a, b, c, d, r) => { x.beginPath(); x.roundRect(a * w, b * h, c * w, d * h, r); };
  x.strokeStyle = ink('#4b4a46'); x.lineWidth = height ? 7 : 4.5; round(0.12, 0.27, 0.42, 0.46, 46); x.stroke(); for (const u of [0.07, 0.6, 0.81]) { x.beginPath(); x.moveTo(u * w, 0); x.lineTo(u * w, h); x.stroke(); }
  x.lineWidth = height ? 5 : 3; for (const v of [0.2, 0.8]) { x.beginPath(); x.moveTo(0.07 * w, v * h); x.lineTo(0.6 * w, v * h); x.lineTo(0.66 * w, (v < 0.5 ? 0.3 : 0.7) * h); x.lineTo(0.81 * w, (v < 0.5 ? 0.3 : 0.7) * h); x.stroke(); }
  for (const v of [0.07, 0.86]) for (let i = 0; i < 9; i += 1) { x.fillStyle = ink('#1d1e20'); round(0.30 + 0.022 * i, v, 0.012, 0.075, 8); x.fill(); } // vents
  if (!height) { x.fillStyle = '#34363a'; round(0.63, 0.38, 0.15, 0.24, 30); x.fill(); for (let i = 0; i < 4; i += 1) { x.fillStyle = i < 3 ? '#57d98b' : '#46504a'; x.beginPath(); x.arc((0.665 + 0.027 * i) * w, 0.5 * h, 9, 0, TAU); x.fill(); } } // charge lights
  const screws = [[0.14, 0.31], [0.14, 0.69], [0.52, 0.31], [0.52, 0.69], [0.09, 0.12], [0.09, 0.88], [0.57, 0.12], [0.57, 0.88], [0.62, 0.16], [0.62, 0.84], [0.79, 0.2], [0.79, 0.8], [0.79, 0.5]];
  for (const [u, v] of screws) { const [a, b] = [u * w, v * h]; x.fillStyle = height ? '#555' : '#77766f'; x.beginPath(); x.arc(a, b, 12, 0, TAU); x.fill(); x.fillStyle = height ? '#a0a0a0' : '#9d9c96'; x.beginPath(); x.arc(a, b, 9, 0, TAU); x.fill(); x.strokeStyle = ink('#2a2a28'); x.lineWidth = 3; x.beginPath(); x.moveTo(a - 5, b - 3); x.lineTo(a + 5, b + 3); x.moveTo(a + 3, b - 5); x.lineTo(a - 3, b + 5); x.stroke(); }
};
/** Black plastic and rubber with dust. */
const dusty = () => canvas(512, 512, (x) => { seed = 9; x.fillStyle = '#fff'; x.fillRect(0, 0, 512, 512); for (let i = 0; i < 1500; i += 1) { x.fillStyle = `rgba(${rnd() < 0.6 ? '150,146,136' : '255,255,255'},${0.05 + 0.10 * rnd()})`; x.beginPath(); x.arc(512 * rnd(), 512 * rnd(), 1 + 13 * rnd() * rnd(), 0, TAU); x.fill(); } }, { repeat: true });

/** Collects parts and joins those of one material into one mesh. */
export function kit() {
  const bins = new Map(); return {
    add(g, material, at = [0, 0, 0], turn = null, scale = null) { const M = new THREE.Matrix4().compose(V(at), turn || new THREE.Quaternion(), scale ? V(scale) : new THREE.Vector3(1, 1, 1)); if (!bins.has(material)) bins.set(material, []); bins.get(material).push((g.index ? g.toNonIndexed() : g.clone()).applyMatrix4(M)); },
    /** From a to b, `r` thick; `r1` at its end; the picture runs once each `lap` metres. */
    rod(a, b, r, material, r1 = r, sides = 20, lap = 0.02) { const [p, q] = [V(a), V(b)], d = q.clone().sub(p), g = new THREE.CylinderGeometry(r1, r, d.length(), sides), uv = g.attributes.uv; for (let i = 0; i < uv.count; i += 1) uv.setXY(i, Math.round((TAU * r) / lap) * uv.getX(i) || uv.getX(i), (uv.getY(i) * d.length()) / lap); this.add(g, material, p.addScaledVector(d, 0.5).toArray(), new THREE.Quaternion().setFromUnitVectors(UP, d.normalize())); },
    /** A cable through the points. */
    cable(points, r, material) { const line = smooth(points, 7); for (let i = 0; i + 1 < line.length; i += 1) this.rod(line[i], line[i + 1], r, material, r, 7); },
    into(group) { for (const [material, list] of bins) { const g = new THREE.BufferGeometry(); for (const [name, size] of [['position', 3], ['normal', 3], ['uv', 2]]) { const all = new Float32Array(list.reduce((n, q) => n + q.attributes[name].count * size, 0)); let k = 0; for (const q of list) { all.set(q.attributes[name].array, k); k += q.attributes[name].array.length; } g.setAttribute(name, new THREE.BufferAttribute(all, size)); } const m = new THREE.Mesh(g, material); m.castShadow = true; m.receiveShadow = true; group.add(m); } },
  };
}

export const std = (color, roughness, more = {}) => new THREE.MeshStandardMaterial({ color, roughness, ...more });
let kept = null; // drawn once: the page of antennas.html makes a new drone at every step of its size
export { makeMaterials as partMaterials };
function makeMaterials() {
  if (kept) return kept;
  const dust = dusty();
  const top = std('#ffffff', 0.62, { map: canvas(2048, 1024, shell(false)), bumpMap: canvas(2048, 1024, shell(true), { color: false }), bumpScale: 1.6, side: THREE.DoubleSide }), black = std('#34363a', 0.78, { map: dust, side: THREE.DoubleSide }), rubber = std('#1b1c1e', 0.95, { map: dust }), carbon = std('#ffffff', 0.5, { map: weave() });
  const alloy = std('#a9adb2', 0.42, { metalness: 0.55 }), dark = std('#53575d', 0.45, { metalness: 0.5 }), copper = std('#a35a2a', 0.5, { metalness: 0.35 }), brass = std('#b8923c', 0.4, { metalness: 0.6 }), glass = std('#0c1016', 0.18), orange = std('#c4521f', 0.65, { map: dust }), dome = std('#e6e4dc', 0.6), wire = std('#121315', 0.8), red = std('#8e2420', 0.7), blue = std('#27507f', 0.4);
  kept = { top, black, rubber, carbon, alloy, dark, copper, brass, glass, orange, dome, wire, red, blue }; for (const m of Object.values(kept)) m.userData.kept = true; return kept;
}
/** An antenna with its phase centre at the place: mast, plate, coloured ring and cover. */
function antenna(all, m, [x, py, z], color) {
    all.add(turned([[0.0090, -0.0250], [0.0090, -0.0215], [0.0052, -0.0205], [0.0052, -0.0125], [0, -0.0125]]), m.carbon, [x, py, z]); // antenna: mast, plate, coloured ring, cover, plug and cable
    all.add(turned([[0, -0.0125], [0.0372, -0.0125], [0.0380, -0.0118], [0.0380, -0.0098], [0.0372, -0.0090], [0, -0.0090]], 64), m.alloy, [x, py, z]); for (let k = 0; k < 6; k += 1) { const a = (TAU * (k + 0.5)) / 6; all.rod([x + 0.0340 * Math.cos(a), py - 0.0092, z + 0.0340 * Math.sin(a)], [x + 0.0340 * Math.cos(a), py - 0.0076, z + 0.0340 * Math.sin(a)], 0.0017, m.dark, 0.0017, 6); }
    all.add(turned([[0, -0.0088], [0.0306, -0.0088], [0.0308, -0.0030], [0.0290, -0.0022], [0, -0.0022]], 64), std(color, 0.6), [x, py, z]); all.add(turned([[0.0286, -0.0022], [0.0288, 0.0006], ...Array.from({ length: 14 }, (_, k) => [0.0286 * Math.cos((TAU / 4) * (k / 13)) ** 0.8, 0.0012 + 0.0135 * Math.sin((TAU / 4) * (k / 13))])], 64), m.dome, [x, py, z]);
}

const LARGE_M = 0.45; // farthest antenna from the middle up to which the parts have their real size
/** `make` with parts that grow on a larger vehicle: seen from far enough to fit in, thin bars and small antennas would vanish. */
export function grown(make) {
  return (places, colors) => {
    const k = Math.max(...places.map((p) => Math.hypot(p[0], p[1]))) / LARGE_M; if (!(k > 1)) return make(places, colors);
    const { group: inner, rotors } = make(places.map((p) => p.map((v) => v / k)), colors), group = new THREE.Group(); inner.matrix.makeScale(k, k, k); group.matrixAutoUpdate = false; group.add(inner); return { group, rotors };
  };
}

/** Antennas on aluminium bars about a hub, for places that are no quadcopter; same result as makeRig in dronemodel.js. */
export function makeDetailedRig(places, colors) {
  const rig = new THREE.Group(); rig.matrixAutoUpdate = false; const all = kit(), m = makeMaterials(), low = Math.min(...places.map((p) => p[2])) - 0.040;
  all.add(turned([[0, 0.026], [0.050, 0.026], [0.056, 0.020], [0.056, -0.014], [0.070, -0.018], [0.070, -0.028], [0.030, -0.034], [0.030, -0.060], [0, -0.060]], 56), m.dark, [0, low, 0]); for (let k = 0; k < 6; k += 1) { const a = (TAU * k) / 6; all.rod([0.036 * Math.cos(a), low + 0.026, 0.036 * Math.sin(a)], [0.036 * Math.cos(a), low + 0.031, 0.036 * Math.sin(a)], 0.0042, m.alloy, 0.0042, 6); } all.rod([0, low + 0.026, 0], [0, low + 0.034, 0], 0.013, m.orange, 0.012, 24);
  places.forEach(([f, l, u], i) => {
    const [x, z] = [f, -l], long = Math.hypot(x, z) || 1e-3, [c, s] = [x / long, z / long], turn = new THREE.Quaternion().setFromAxisAngle(UP, -Math.atan2(s, c)), on = (r, y, side = 0) => [r * c - side * s, y, r * s + side * c], end = long + 0.022;
    all.add(block(end - 0.045, 0.020, 0.020, 0.0015), m.alloy, on((end + 0.045) / 2, low), turn); for (const e of [-1, 1]) { all.add(block(end - 0.05, 0.0055, 0.0008, 0.0002), m.rubber, on((end + 0.045) / 2, low, e * 0.0101), turn); } all.add(block(end - 0.05, 0.0008, 0.0055, 0.0002), m.rubber, on((end + 0.045) / 2, low + 0.0101), turn); all.add(block(0.003, 0.021, 0.021, 0.001), m.black, on(end, low), turn);
    all.add(block(0.034, 0.008, 0.030, 0.002), m.black, on(long, low + 0.013), turn); all.rod([x, low + 0.013, z], [x, u - 0.024, z], 0.0065, m.alloy, 0.0065, 20); antenna(all, m, [x, u, z], colors[i % colors.length]);
    all.cable([on(long - 0.018, u - 0.013), on(long - 0.030, u - 0.024), on(long - 0.050, low + 0.013, 0.003), on(long * 0.7, low + 0.0125, 0.003), on(long * 0.4, low + 0.0125, 0.003), on(0.050, low + 0.028, 0.004)], 0.0017, m.wire); for (const k of [0.35, 0.65]) all.add(block(0.004, 0.022, 0.0225, 0.001), m.wire, on(long * k, low), turn);
  }); all.into(rig); return { group: rig, rotors: [] };
}
/** A surveyor's tripod, its top at y = 0. */
export function makeTripod(height) {
  const g = new THREE.Group(), all = kit(), m = makeMaterials(), wood = std('#a9743c', 0.75, { map: m.black.map }); all.add(turned([[0, 0], [0.034, 0], [0.034, -0.030], [0.075, -0.034], [0.082, -0.040], [0.082, -0.056], [0.050, -0.062], [0, -0.062]], 48), m.dark); for (let k = 0; k < 3; k += 1) {
    const a = (TAU * k) / 3 + 0.4, [c, s] = [Math.cos(a), Math.sin(a)], p = (r, y, side = 0) => [r * c - side * s, y, r * s + side * c], mid = -0.55 * height, out = 0.055 + 0.40 * 0.55 * height; all.rod(p(0.06, -0.05, -0.034), p(0.06, -0.05, 0.034), 0.011, m.alloy);
    for (const e of [-1, 1]) all.rod(p(0.06, -0.05, e * 0.030), p(out + 0.03, mid - 0.06, e * 0.017), 0.0095, wood, 0.0095, 14); all.rod(p(0.07 + 0.38 * 0.3 * height, -0.32 * height), p(0.055 + 0.40 * height, -height + 0.02), 0.011, wood, 0.010, 16); all.add(block(0.042, 0.050, 0.060, 0.004), m.dark, p(out, mid)); all.rod(p(out + 0.012, mid, 0.030), p(out + 0.012, mid, 0.052), 0.012, m.orange, 0.012, 12); all.rod(p(0.052 + 0.40 * height, -height + 0.05), p(0.058 + 0.40 * height, -height), 0.013, m.alloy, 0.004, 14); all.rod(p(0.052 + 0.40 * height, -height + 0.045), p(0.092 + 0.40 * height, -height + 0.045), 0.006, m.alloy);
  } all.into(g); return g;
}

/** Plug and cable of an antenna at x, y, z on an arm, which leaves the body at `root` from the middle. */
function lead(all, m, [x, py, z], root) {
  const long = Math.hypot(x, z), [c, s] = [x / long, z / long], Y = -0.036, on = (r, y, side = 0) => [r * c - side * s, y, r * s + side * c];
  all.rod(on(long - 0.020, py - 0.0125), on(long - 0.020, py - 0.0190), 0.0030, m.brass, 0.0030, 6); all.cable([on(long - 0.020, py - 0.0190), on(long - 0.024, py - 0.0250), on(long - 0.036, Y + 0.0135, 0.004), on(long - 0.050, Y + 0.0125, 0.004), on(root + 0.055, Y + 0.0130, 0.004)], 0.0014, m.wire);
}
/** One antenna with its cable (`wired`) for a `bare` drone, to be put in the group of the drone. */
export function makeArmAntenna([f, l, u], color, wired = true) { const g = new THREE.Group(), all = kit(), m = makeMaterials(); antenna(all, m, [f, u, -l], color); if (wired) lead(all, m, [f, u, -l], 0.058); all.into(g); return g; }

/** A drone with an antenna (phase centre) at each of `places` (forward, left, up), marked in `colors`. Its matrix is set by hand: see placeDrone in dronemodel.js. Returns { group, rotors }, each rotor with its blades in userData.blades. `bare`: without the antennas. */
export function makeDetailedDrone(places, colors, { bare = false } = {}) {
  const drone = new THREE.Group(); drone.matrixAutoUpdate = false; const all = kit(), rotors = [], hubs = places.map((p) => [p[0], p[2], -p[1]]), arm = Math.min(...hubs.map(([x, , z]) => Math.min(Math.abs(x), Math.abs(z)))), size = Math.min(1, Math.max(0.55, arm / 0.2)), rotorSize = Math.min(1, (0.93 * arm) / 0.12);
  const mats = makeMaterials(), { top, black, rubber, carbon, alloy, dark, copper, brass, glass, orange, dome, wire, red, blue } = mats;
  const body = new THREE.Group(), hull = kit(); body.scale.setScalar(size); drone.add(body); const mid = -0.034;

  // Hull: an upper and a lower shell with a gap between them, and the battery that slides in from behind.
  const lines = smooth([[-0.142, 0.030, 0.010, 0.012, mid, 0.55], [-0.134, 0.046, 0.020, 0.022, mid, 0.55], [-0.105, 0.060, 0.031, 0.030, mid, 0.55], [-0.040, 0.068, 0.037, 0.034, mid, 0.56], [0.030, 0.066, 0.036, 0.034, mid, 0.58], [0.085, 0.054, 0.029, 0.029, mid, 0.62], [0.120, 0.038, 0.019, 0.020, mid, 0.68], [0.139, 0.021, 0.010, 0.011, mid, 0.75], [0.146, 0.003, 0.002, 0.002, mid, 0.9]]);
  hull.add(loft(lines, 0.035, Math.PI - 0.035, 64), top); hull.add(loft(lines, Math.PI + 0.035, TAU - 0.035, 64), black); hull.add(loft(lines.map(([x, w, u, d, m, p]) => [x * 0.985, w * 0.955, u * 0.93, d * 0.93, m, p]), 0, TAU, 40), rubber);
  hull.add(block(0.030, 0.034, 0.066, 0.004), black, [-0.142, mid + 0.002, 0]); for (let i = -3; i <= 3; i += 1) hull.add(block(0.004, 0.026, 0.0045), rubber, [-0.158, mid + 0.002, i * 0.008]); hull.add(block(0.012, 0.005, 0.022), orange, [-0.150, mid + 0.0215, 0]);
  for (const s of [-1, 1]) { hull.rod([-0.150, mid + 0.010, s * 0.026], [-0.161, mid + 0.010, s * 0.026], 0.0028, brass); hull.add(block(0.052, 0.0035, 0.007), black, [-0.045, mid + 0.0375, s * 0.030]); }
  for (let i = 0; i < 9; i += 1) hull.add(block(0.0035, 0.004, 0.066, 0.001), rubber, [-0.085 + 0.012 * i, mid - 0.0335, 0]); // cooling ribs
  for (const s of [-1, 1]) { // eyes for distance at the nose and at the sides
    hull.rod([0.108, mid + 0.006, s * 0.030], [0.127, mid + 0.006, s * 0.032], 0.0088, black, 0.0082, 28); hull.rod([0.1272, mid + 0.006, s * 0.032], [0.1282, mid + 0.006, s * 0.0321], 0.0062, glass, 0.0062, 28);
    hull.add(block(0.030, 0.013, 0.006, 0.003), black, [0.010, mid - 0.006, s * 0.0665]); for (const x of [0.002, 0.018]) hull.rod([x, mid - 0.006, s * 0.069], [x, mid - 0.006, s * 0.0703], 0.0042, glass);
  }
  hull.rod([0.030, mid + 0.034, 0], [0.030, mid + 0.040, 0], 0.007, alloy, 0.006); hull.rod([-0.118, mid + 0.02, 0.024], [-0.128, mid + 0.074, 0.030], 0.0021, wire, 0.0016); hull.rod([-0.118, mid + 0.02, -0.024], [-0.128, mid + 0.074, -0.030], 0.0021, wire, 0.0016); // button and whips

  // Camera on a gimbal under the nose, on rubber dampers.
  const [cx, cy] = [0.083, -0.098]; hull.add(block(0.046, 0.003, 0.046, 0.001), carbon, [cx - 0.006, cy + 0.036, 0]); for (const [a, b] of [[-1, -1], [-1, 1], [1, -1], [1, 1]]) { hull.add(new THREE.SphereGeometry(0.0046, 14, 10), rubber, [cx - 0.006 + a * 0.018, cy + 0.0415, b * 0.018]); }
  hull.add(turned([[0, 0.034], [0.0125, 0.034], [0.0135, 0.031], [0.0135, 0.024], [0.0115, 0.022], [0, 0.022]]), dark, [cx - 0.01, cy, 0]); hull.add(block(0.012, 0.005, 0.066, 0.0015), dark, [cx - 0.01, cy + 0.0205, 0]);
  for (const s of [-1, 1]) { hull.add(block(0.013, 0.030, 0.0048, 0.0015), dark, [cx - 0.008, cy + 0.007, s * 0.0315]); hull.rod([cx - 0.004, cy, s * 0.024], [cx - 0.004, cy, s * 0.0375], 0.0108, dark, 0.0102, 30); hull.rod([cx - 0.004, cy, s * 0.0376], [cx - 0.004, cy, s * 0.0384], 0.004, alloy); }
  hull.add(block(0.042, 0.034, 0.045, 0.005), black, [cx, cy, 0]); hull.rod([cx + 0.018, cy + 0.001, 0], [cx + 0.030, cy + 0.001, 0], 0.0150, dark, 0.0146, 40); for (let i = 0; i < 3; i += 1) hull.rod([cx + 0.0205 + 0.003 * i, cy + 0.001, 0], [cx + 0.0215 + 0.003 * i, cy + 0.001, 0], 0.0158, rubber, 0.0158, 40);
  hull.rod([cx + 0.0301, cy + 0.001, 0], [cx + 0.0304, cy + 0.001, 0], 0.0118, glass, 0.0118, 40); hull.add(new THREE.SphereGeometry(0.0112, 30, 16), blue, [cx + 0.0298, cy + 0.001, 0], null, [0.2, 0.75, 0.75]); hull.add(new THREE.SphereGeometry(0.0112, 30, 16), glass, [cx + 0.0304, cy + 0.001, 0], null, [0.2, 0.62, 0.62]); hull.rod([cx + 0.0212, cy + 0.0128, 0.0165], [cx + 0.0222, cy + 0.0128, 0.0165], 0.0035, glass); hull.cable([[cx - 0.02, cy + 0.034, 0.010], [cx - 0.034, cy + 0.016, 0.014], [cx - 0.030, cy, 0.008], [cx - 0.021, cy + 0.002, 0.004]], 0.0014, wire);

  // Landing gear.
  for (const s of [-1, 1]) {
    for (const x of [-0.062, 0.050]) { hull.add(block(0.022, 0.012, 0.018, 0.003), black, [x, -0.066, s * 0.046]); hull.rod([x, -0.064, s * 0.046], [x * 1.18, -0.158, s * 0.100], 0.0052, carbon, 0.0048); hull.add(block(0.018, 0.013, 0.014, 0.003), black, [x * 1.18, -0.158, s * 0.100]); hull.rod([x, -0.0655, s * 0.0552], [x, -0.0655, s * 0.0565], 0.0022, alloy); }
    hull.rod([-0.128, -0.162, s * 0.101], [0.122, -0.162, s * 0.101], 0.0052, carbon); for (const x of [-0.106, 0.098]) hull.rod([x - 0.022, -0.162, s * 0.101], [x + 0.022, -0.162, s * 0.101], 0.0088, rubber); for (const x of [-0.128, 0.122]) hull.rod([x - 0.002, -0.162, s * 0.101], [x + 0.002, -0.162, s * 0.101], 0.0062, black);
  }
  hull.into(body);

  hubs.forEach((h, i) => {
    const [x, py, z] = h, long = Math.hypot(x, z), [c, s] = [x / long, z / long], turn = new THREE.Quaternion().setFromAxisAngle(UP, -Math.atan2(s, c)), Y = -0.036, on = (r, y, side = 0) => [r * c - side * s, y, r * s + side * c], root = 0.058 * size, spun = i % 2 ? 1 : -1;
    // Arm: a carbon tube in a hinge at the body and a clamp at the motor, with its cable.
    all.rod(on(root * 0.7, Y), on(long - 0.018, Y), 0.0118, carbon, 0.0100, 28, 0.016); all.add(block(0.044, 0.030, 0.034, 0.005), black, on(root + 0.012, Y), turn); all.rod(on(root + 0.018, Y - 0.018, 0.0), on(root + 0.018, Y + 0.018, 0.0), 0.0062, alloy, 0.0062, 6); all.add(block(0.020, 0.0045, 0.010, 0.001), orange, on(root + 0.012, Y + 0.0165, 0.0085), turn);
    for (const r of [root + 0.046, long - 0.062]) { all.rod(on(r, Y), on(r + 0.010, Y), 0.0140, dark, 0.0140, 28); all.rod(on(r + 0.005, Y + 0.012), on(r + 0.005, Y + 0.0162), 0.0024, alloy); }
    all.rod(on(root + 0.075, Y), on(root + 0.092, Y), 0.0126, h[0] > 0 ? orange : dome, 0.0124, 28); all.cable([on(root + 0.03, Y - 0.013, 0.004), on(root + 0.06, Y - 0.0145, 0.004), on(long - 0.06, Y - 0.0135, 0.004), on(long - 0.036, Y - 0.013, 0.006), on(long - 0.02, Y - 0.02, 0.008)], 0.0021, wire); for (const r of [root + 0.115, long - 0.085]) all.rod(on(r, Y), on(r + 0.0025, Y), 0.0130, wire, 0.0130, 24);
    // Head: speed controller, motor with its windings below, antenna above.
    all.add(block(0.052, 0.022, 0.034, 0.006), black, on(long - 0.012, Y), turn); for (let k = 0; k < 6; k += 1) all.add(block(0.0022, 0.004, 0.024, 0.0005), alloy, on(long - 0.026 + 0.005 * k, Y + 0.012), turn); all.rod(on(long + 0.013, Y, 0), on(long + 0.0155, Y, 0), 0.0045, std(h[2] > 0 ? '#1f8a4c' : '#b3261e', 0.4));
    all.add(turned([[0, -0.0465], [0.0225, -0.0465], [0.0225, -0.0495], [0.0135, -0.0500], [0, -0.0500]]), alloy, [x, 0, z]); for (let k = 0; k < 12; k += 1) { const a = (TAU * k) / 12; all.add(block(0.0062, 0.0062, 0.0036, 0.0012), copper, [x + 0.0150 * Math.cos(a), -0.0535, z + 0.0150 * Math.sin(a)], new THREE.Quaternion().setFromAxisAngle(UP, -a)); }
    const rotor = new THREE.Group(), blades = new THREE.Group(), spin = kit(), wings = kit(); rotor.add(blades); rotor.userData.blades = blades; rotor.position.set(x, -0.074, z); drone.add(rotor); // the bell turns with the propeller
    spin.add(turned([[0.0195, 0.0175], [0.0212, 0.0175], [0.0212, 0.0055], [0.0196, 0.0035], [0.0085, 0.0028], [0.0085, 0.0010], [0, 0.0010]]), dark); for (let k = 0; k < 7; k += 1) { const a = (TAU * k) / 7; spin.add(block(0.0070, 0.0012, 0.0030, 0.0004), rubber, [0.0142 * Math.cos(a), 0.0026, 0.0142 * Math.sin(a)], new THREE.Quaternion().setFromAxisAngle(UP, -a)); } spin.rod([0.0213, 0.012, 0], [0.0215, 0.012, 0], 0.0022, orange);
    spin.add(turned([[0, 0.002], [0.0100, 0.002], [0.0112, 0.000], [0.0112, -0.0060], [0.0095, -0.0085], [0.0040, -0.0095], [0, -0.0095]]), black); spin.rod([0, -0.013, 0], [0, -0.009, 0], 0.0032, alloy, 0.0042, 6);
    for (const e of [1, -1]) { // a folding blade: a wing section that twists and narrows
      spin.rod([e * 0.0085, 0.001, 0], [e * 0.0085, -0.0078, 0], 0.0046, alloy, 0.0046, 18); const n = 26, m = 12, pos = [], uv = [], index = [];
      for (let k = 0; k <= n; k += 1) { const u = k / n, r = (0.010 + 0.112 * u), wide = 0.0052 + 0.0128 * Math.sin(Math.PI * Math.min(1, 0.05 + 0.86 * u) ** 0.8) * (u > 0.94 ? Math.sqrt(Math.max(0.02, (1 - u) / 0.06)) : 1), pitch = 0.50 - 0.34 * u, sweep = -0.006 * u * u, thick = 0.0026 * (1 - 0.72 * u); for (let q = 0; q <= m; q += 1) { const a = (TAU * q) / m, cx1 = wide * Math.cos(a) + sweep, cy1 = thick * Math.sin(a) + 0.0011 * (1 - Math.cos(a) ** 2); pos.push(e * r, -0.0035 + cy1 * Math.cos(pitch) + spun * cx1 * Math.sin(pitch), e * (cx1 * Math.cos(pitch) - spun * cy1 * Math.sin(pitch))); uv.push(u * 2, q / m); } }
      for (let k = 0; k < n; k += 1) for (let q = 0; q < m; q += 1) { const [a, b, c1, d] = [k * (m + 1) + q, k * (m + 1) + q + 1, (k + 1) * (m + 1) + q, (k + 1) * (m + 1) + q + 1]; index.push(a, c1, b, b, c1, d); }
      const piece = (from, to) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.setIndex(index); g.computeVertexNormals(); g.setIndex(index.slice(from * m * 6, to * m * 6)); return g; }; wings.add(piece(0, 22), twoSided(black)); wings.add(piece(22, n), twoSided(orange));
    }
    spin.into(rotor); wings.into(blades); blades.scale.set(rotorSize, 1, rotorSize); rotors.push(rotor);
    if (!bare) { antenna(all, mats, [x, py, z], colors[i % colors.length]); lead(all, mats, h, root); }
  });
  all.into(drone); return { group: drone, rotors };
}
const twoSided = (m) => { if (!m.userData.twin) { m.userData.twin = m.clone(); m.userData.twin.side = THREE.DoubleSide; } return m.userData.twin; };
