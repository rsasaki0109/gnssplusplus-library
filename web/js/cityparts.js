// Models for the town of cityscape.js: cars, people, street and roof furniture, shop signs.  All made up.  x along, y up, z to the right; metres.
import * as THREE from '../vendor/three/three.min.js';
import { closed, loft, TAU, turned, UP } from './shapes3d.js';

const V = (p) => new THREE.Vector3(...p);
/** Joins coloured parts into one shape: attributes position, normal and aPaint (colour, 1 where the copy's own colour goes). */
function pack() {
  const [pos, nor, paint] = [[], [], []]; const me = {
    add(g, color, at = [0, 0, 0], turn = null, size = null) {
      const q = (g.index ? g.toNonIndexed() : g.clone()).applyMatrix4(new THREE.Matrix4().compose(V(at), turn || new THREE.Quaternion(), size ? V(size) : new THREE.Vector3(1, 1, 1))), c = new THREE.Color(color || '#ffffff'); for (const x of q.attributes.position.array) pos.push(x); for (const x of q.attributes.normal.array) nor.push(x); for (let i = 0; i < q.attributes.position.count; i += 1) paint.push(c.r, c.g, c.b, color ? 0 : 1); return me;
    },
    box(x, y, z, color, at, turn) { return me.add(new THREE.BoxGeometry(x, y, z), color, at, turn); },
    rod(a, b, r, color, r1 = r, sides = 8) { const [p, q] = [V(a), V(b)], d = q.clone().sub(p); return me.add(new THREE.CylinderGeometry(r1, r, d.length(), sides), color, p.addScaledVector(d, 0.5).toArray(), new THREE.Quaternion().setFromUnitVectors(UP, d.normalize())); },
    done() { const g = new THREE.BufferGeometry(); for (const [name, data, size] of [['position', pos, 3], ['normal', nor, 3], ['aPaint', paint, 4]]) g.setAttribute(name, new THREE.Float32BufferAttribute(data, size)); return g; },
  }; return me;
}
const [GLASS, TYRE, TRIM, LAMP, TAIL, PLATE, RIM] = ['#141a20', '#141415', '#24262a', '#d8dce0', '#7a1512', '#d9dcd2', '#8c9095'];
const wheels = (p, xs, half, r) => { for (const x of xs) for (const s of [-1, 1]) { p.rod([x, r, s * (half - 0.2)], [x, r, s * half], r, TYRE, r, 12); p.rod([x, r, s * half], [x, r, s * (half + 0.012)], r * 0.62, RIM, r * 0.58, 10); p.rod([x, r, s * (half - 0.22)], [x, r, s * (half - 0.19)], r * 1.16, '#0c0c0d', r * 1.16, 8); } };
const ends = (p, front, back, half, y) => { for (const s of [-1, 1]) { p.box(0.07, 0.13, 0.36, LAMP, [front, y, s * (half - 0.25)]); p.box(0.06, 0.16, 0.26, TAIL, [back, y + 0.05, s * (half - 0.18)]); } p.box(0.05, 0.17, 0.9, TRIM, [front + 0.02, y - 0.16, 0]); p.box(0.03, 0.12, 0.33, PLATE, [front + 0.05, y - 0.2, 0]); p.box(0.03, 0.12, 0.33, PLATE, [back - 0.03, y - 0.14, 0]); };

function sedan() {
  const p = pack(), body = [[-2.18, 0.72, 0.16, 0.20, 0.62, 0.3], [-2.08, 0.82, 0.29, 0.32, 0.62, 0.28], [-1.3, 0.87, 0.33, 0.36, 0.62, 0.26], [0.2, 0.88, 0.32, 0.36, 0.62, 0.26], [1.1, 0.87, 0.28, 0.36, 0.62, 0.26], [1.85, 0.82, 0.20, 0.33, 0.62, 0.3], [2.12, 0.70, 0.08, 0.24, 0.62, 0.36], [2.18, 0.55, 0.02, 0.14, 0.6, 0.4]];
  p.add(closed(body, 16), null); const cabin = [[-1.72, 0.66, 0.02, 0.1, 0.92, 0.3], [-1.0, 0.72, 0.48, 0.1, 0.92, 0.3], [-0.55, 0.73, 0.55, 0.1, 0.92, 0.3], [0.1, 0.73, 0.54, 0.1, 0.92, 0.3], [0.45, 0.72, 0.46, 0.1, 0.92, 0.3], [1.18, 0.66, 0.01, 0.1, 0.92, 0.3]]; p.add(closed(cabin, 16), GLASS);
  const grown = (list, k) => list.map(([x, w, u, d, m, q]) => [x, w * k, u * k, d, m, q]); p.add(loft(grown(cabin.slice(1, 5), 1.02), 0.78, Math.PI - 0.78, 8), null); for (const x of [-0.95, -0.3, 0.38]) p.add(loft(grown([[x - 0.045, ...cabin[2].slice(1)], [x + 0.045, ...cabin[2].slice(1)]], x > 0 ? 0.985 : x < -0.5 ? 0.99 : 1.012), 0, Math.PI, 14), null);
  p.box(3.5, 0.10, 1.70, TRIM, [0, 0.27, 0]); for (const s of [-1, 1]) { p.box(0.16, 0.11, 0.16, null, [0.72, 1.0, s * 0.86]); for (const x of [-0.95, 0.02, 0.95]) p.box(0.014, 0.5, 0.012, TRIM, [x, 0.68, s * 0.874]); for (const x of [-0.2, -1.12 + 0.3]) p.box(0.16, 0.03, 0.02, RIM, [x, 0.80, s * 0.885]); } wheels(p, [-1.32, 1.34], 0.86, 0.32); ends(p, 2.09, -2.14, 0.84, 0.68); return p.done();
}
function wagon() {
  const p = pack(), body = [[-2.26, 0.78, 0.30, 0.30, 0.68, 0.25], [-2.2, 0.85, 0.36, 0.38, 0.68, 0.22], [1.2, 0.86, 0.36, 0.38, 0.68, 0.22], [1.95, 0.83, 0.24, 0.36, 0.68, 0.26], [2.24, 0.70, 0.10, 0.26, 0.66, 0.34]], cabin = [[-2.2, 0.78, 0.70, 0.1, 1.0, 0.2], [-2.0, 0.80, 0.86, 0.1, 1.0, 0.2], [0.55, 0.80, 0.88, 0.1, 1.0, 0.2], [0.95, 0.78, 0.76, 0.1, 1.0, 0.22], [1.72, 0.74, 0.03, 0.1, 1.0, 0.26]];
  p.add(closed(body, 16), null); p.add(closed(cabin, 16), GLASS); p.add(loft(cabin.slice(0, 4).map(([x, w, u, d, m, q]) => [x, w * 1.015, u * 1.015, d, m, q]), 0.62, Math.PI - 0.62, 8), null); for (const x of [-2.12, -0.95, 0.12]) p.add(loft([[x - 0.06, 0.81, 0.885, 0, 1.0, 0.2], [x + 0.06, 0.81, 0.885, 0, 1.0, 0.2]], 0, Math.PI, 14), null);
  p.box(3.7, 0.10, 1.68, TRIM, [0, 0.29, 0]); for (const s of [-1, 1]) { p.box(0.16, 0.2, 0.18, TRIM, [1.12, 1.14, s * 0.9]); p.box(1.9, 0.03, 0.02, TRIM, [-0.9, 1.0, s * 0.865]); for (const x of [-0.95, 0.12, 1.05]) p.box(0.014, 0.62, 0.012, TRIM, [x, 0.7, s * 0.862]); } wheels(p, [-1.45, 1.42], 0.85, 0.33); ends(p, 2.17, -2.25, 0.84, 0.78); return p.done();
}
function truck() {
  const p = pack(); p.box(4.7, 2.25, 2.12, '#d6d6d0', [-0.95, 1.95, 0]); for (const x of [-3.28, -2.1, -0.95, 0.2, 1.38]) for (const s of [-1, 1]) p.box(0.05, 2.25, 0.03, '#a8a9a5', [x, 1.95, s * 1.07]); p.box(0.04, 2.1, 0.05, '#77797b', [-3.32, 1.95, 0]); p.box(6.2, 0.22, 0.9, TRIM, [-0.1, 0.68, 0]);
  p.add(closed([[1.55, 0.98, 0.98, 0.72, 1.28, 0.16], [2.75, 0.98, 0.98, 0.72, 1.28, 0.16], [3.15, 0.95, 0.42, 0.72, 1.28, 0.2], [3.25, 0.90, 0.2, 0.6, 1.2, 0.24]], 16), null); p.add(loft([[2.72, 0.86, 0.80, 0, 1.42, 0.2], [3.17, 0.84, 0.32, 0, 1.42, 0.24]], 0.2, Math.PI - 0.2, 10), GLASS); for (const s of [-1, 1]) { p.box(0.75, 0.55, 0.03, GLASS, [2.25, 1.75, s * 0.985]); p.box(0.1, 0.34, 0.12, TRIM, [2.95, 1.75, s * 1.14]); p.box(1.6, 0.4, 0.05, '#6f7275', [-0.6, 0.62, s * 0.98]); }
  wheels(p, [-2.15, 2.35], 1.0, 0.42); ends(p, 3.24, -3.3, 1.0, 0.86); return p.done();
}
function bus() {
  const p = pack(); p.add(closed([[-5.2, 1.18, 1.36, 1.30, 1.66, 0.12], [-5.1, 1.24, 1.42, 1.34, 1.66, 0.12], [5.0, 1.24, 1.42, 1.34, 1.66, 0.12], [5.22, 1.16, 1.32, 1.28, 1.66, 0.14]], 16), null); for (const s of [-1, 1]) { p.box(9.6, 0.95, 0.03, GLASS, [-0.1, 2.05, s * 1.235]); for (let i = 0; i < 8; i += 1) p.box(0.07, 0.95, 0.045, TRIM, [-4.4 + 1.24 * i, 2.05, s * 1.236]); p.box(10.0, 0.28, 0.035, '#e9e6dc', [0, 1.22, s * 1.235]); p.box(0.14, 0.4, 0.16, TRIM, [5.2, 2.3, s * 1.36]); } for (const x of [1.0, 4.1]) p.box(1.05, 2.05, 0.05, '#2b3238', [x, 1.5, 1.24]);
  p.box(0.05, 1.35, 2.1, GLASS, [5.2, 1.95, 0]); p.box(0.06, 0.28, 1.6, '#e8a33a', [5.21, 2.78, 0]); p.box(0.05, 0.8, 1.9, GLASS, [-5.19, 2.1, 0]); for (const x of [-3.2, 1.6]) p.box(1.7, 0.28, 1.5, '#cfd0cc', [x, 3.2, 0]); wheels(p, [-2.9, 3.0], 1.22, 0.48); ends(p, 5.17, -5.17, 1.2, 0.85); return p.done();
}
/** For the lanes far off. */
export function plainCar() { const p = pack(); return p.box(4.4, 0.62, 1.76, null, [0, 0.62, 0]).box(2.3, 0.5, 1.5, GLASS, [-0.25, 1.15, 0]).box(1.5, 0.06, 1.4, null, [-0.3, 1.43, 0]).box(3.6, 0.3, 1.6, TYRE, [0, 0.2, 0]).done(); }
/** [shape, length, height, width]; the longer ones are rarer. */
export const vehicles = () => [[sedan(), 4.4, 1.5, 1.8], [wagon(), 4.6, 1.95, 1.75], [truck(), 6.7, 3.1, 2.2], [bus(), 10.5, 3.4, 2.5]];

/** Legs move apart: the vertex code finds them below 0.82 m, left and right of the middle. */
export function person() {
  const p = pack(); for (const s of [-1, 1]) { p.rod([0, 0.06, s * 0.09], [0, 0.84, s * 0.085], 0.065, '#23262d', 0.085, 6); p.box(0.25, 0.08, 0.09, '#17181a', [0.04, 0.04, s * 0.09]); p.rod([0.02, 0.86, s * 0.25], [0, 1.38, s * 0.21], 0.042, null, 0.055, 6); }
  p.add(closed([[-0.13, 0.12, 0.28, 0.26, 1.14, 0.5], [-0.07, 0.20, 0.31, 0.32, 1.14, 0.5], [0.07, 0.20, 0.31, 0.32, 1.14, 0.5], [0.13, 0.12, 0.28, 0.26, 1.14, 0.5]], 10), null); p.rod([0, 1.42, 0], [0, 1.52, 0], 0.05, '#c79a78', 0.05, 6); p.add(new THREE.SphereGeometry(0.105, 9, 7), '#c79a78', [0.01, 1.62, 0]); p.add(new THREE.SphereGeometry(0.115, 9, 7), '#221c18', [-0.02, 1.655, 0]); return p.done();
}

/** One balcony, 1 wide, z out of the wall. */
export function balcony() { return pack().box(1, 0.16, 1.35, null, [0, 0, 0.67]).box(1, 0.95, 0.07, null, [0, 0.55, 1.3]).box(1, 0.05, 0.12, '#7d8083', [0, 1.08, 1.3]).box(0.012, 2.6, 1.25, '#b9b6ae', [0.497, 1.35, 0.65]).box(0.14, 0.62, 0.32, '#dcdcd6', [-0.36, 0.4, 0.3]).box(0.10, 0.75, 0.02, '#c8cdd4', [0.12, 1.5, 0.95]).box(0.07, 0.6, 0.02, '#9fb0c4', [0.23, 1.58, 0.95]).box(0.5, 0.025, 0.025, '#a3a6a8', [0.15, 1.9, 0.95]).done(); }

/** Things along the street; the pavement is at y = 0, the road at negative z. */
export function streetThings() {
  const lights = pack().rod([0, 0, 0], [0, 6.2, 0], 0.11, '#8b8f90', 0.08).rod([0, 5.8, 0], [0, 6.1, -4.6], 0.05, '#8b8f90', 0.045).box(1.3, 0.45, 0.22, '#d5d7d2', [0, 5.85, -4.2]).box(0.5, 0.75, 0.3, '#55585a', [0, 1.5, 0.05]); ['#2c7a58', '#6d5a22', '#6d2420'].forEach((c, i) => { for (const s of [-1, 1]) lights.rod([0.4 - 0.4 * i, 5.85, -4.2 + s * 0.1], [0.4 - 0.4 * i, 5.85, -4.2 + s * 0.13], 0.15, c, 0.15, 12); }); lights.box(0.26, 0.6, 0.24, '#d5d7d2', [0.25, 2.8, 0]);
  const rail = pack(); for (const x of [-1.5, 0]) rail.rod([x, 0, 0], [x, 0.85, 0], 0.035, '#d9d9d2'); for (const y of [0.4, 0.62, 0.84]) rail.rod([-1.5, y, 0], [1.5, y, 0], 0.026, '#d9d9d2');
  const hedge = pack().box(3, 0.22, 0.95, '#a39f96', [0, 0.11, 0]); { const g = new THREE.BoxGeometry(2.96, 0.62, 0.78, 20, 5, 6), q = g.attributes.position; for (let i = 0; i < q.count; i += 1) { const [x, y, z] = [q.getX(i), q.getY(i), q.getZ(i)], n = 0.045 * (Math.sin(x * 9 + z * 7) + Math.sin(y * 13 + x * 5) + Math.sin(z * 17 - x * 14)); q.setXYZ(i, x, y * (1 + n) + n * 0.5, z * (1 + n)); } g.computeVertexNormals(); hedge.add(g, '#4f6d36', [0, 0.5, 0]); }
  const lamp = pack().rod([0, 0, 0], [0, 0.9, 0], 0.13, '#6b6f72', 0.11).rod([0, 0.9, 0], [0, 8.2, 0], 0.085, '#7d8184', 0.06).rod([0, 8.1, 0], [0, 8.75, -1.7], 0.05, '#7d8184', 0.04).box(0.32, 0.12, 0.85, '#5d6063', [0, 8.76, -2.0]).box(0.24, 0.03, 0.7, '#dfe2df', [0, 8.69, -2.0]);
  const sign = pack().rod([0, 0, 0], [0, 3.2, 0], 0.038, '#a5a8a8').rod([0, 2.85, -0.05], [0, 2.85, -0.07], 0.32, '#e4e4e0', 0.32, 20).rod([0, 2.85, -0.071], [0, 2.85, -0.075], 0.29, '#24559c', 0.29, 20).box(0.5, 0.2, 0.02, '#e4e4e0', [0, 2.35, -0.05]);
  const seat = pack().box(1.6, 0.06, 0.42, '#8a6847', [0, 0.44, 0]).box(1.6, 0.34, 0.05, '#8a6847', [0, 0.72, 0.2]); for (const x of [-0.65, 0.65]) seat.box(0.06, 0.44, 0.4, '#3e4144', [x, 0.22, 0]);
  const stop = pack().box(4.2, 0.1, 1.5, '#5b6166', [0, 2.6, 0]).box(4.0, 1.7, 0.04, '#6d858c', [0, 1.35, 0.68]).box(0.08, 1.9, 1.2, '#cfd3cf', [-2, 1.3, 0]).box(2.4, 0.07, 0.4, '#8a6847', [0.3, 0.46, 0.4]); for (const x of [-2, 2]) for (const z of [-0.6, 0.66]) stop.rod([x, 0, z], [x, 2.6, z], 0.045, '#5b6166');
  const vending = pack().box(1.02, 1.83, 0.7, null, [0, 0.92, 0]).box(0.86, 0.85, 0.02, '#c9d4d8', [0, 1.32, -0.355]).box(0.7, 0.2, 0.03, '#1b1d20', [0, 0.32, -0.355]); for (let i = 0; i < 3; i += 1) for (let k = 0; k < 6; k += 1) vending.rod([-0.34 + 0.135 * k, 1.0 + 0.26 * i, -0.37], [-0.34 + 0.135 * k, 1.17 + 0.26 * i, -0.37], 0.036, ['#b8332b', '#2c6e49', '#d6a72c', '#2f5f9e', '#e8e4da', '#6b3b20'][(i * 2 + k) % 6], 0.036, 6);
  const bike = pack(); for (const x of [-0.52, 0.52]) bike.add(turned([[0.33, -0.02], [0.35, 0], [0.33, 0.02], [0.31, 0], [0.33, -0.02]], 18), '#1c1c1d', [x, 0.35, 0], new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), TAU / 4)); for (const [a, b] of [[[-0.52, 0.35, 0], [-0.12, 0.3, 0]], [[-0.12, 0.3, 0], [-0.24, 0.82, 0]], [[-0.12, 0.3, 0], [0.38, 0.78, 0]], [[-0.22, 0.74, 0], [0.38, 0.78, 0]], [[0.52, 0.35, 0], [0.36, 0.95, 0]], [[-0.52, 0.35, 0], [-0.22, 0.74, 0]]]) bike.rod(a, b, 0.018, null, 0.018, 5); bike.rod([0.36, 0.95, -0.25], [0.36, 0.95, 0.25], 0.014, '#8d9092', 0.014, 5).box(0.24, 0.05, 0.13, '#1c1c1d', [-0.25, 0.86, 0]).box(0.26, 0.2, 0.3, '#8d9092', [0.58, 0.85, 0]);
  return Object.fromEntries(Object.entries({ lights, rail, hedge, lamp, sign, seat, stop, vending, bike }).map(([k, v]) => [k, v.done()]));
}

/** Things on roofs, standing at y = 0. */
export function roofThings() {
  const cooler = pack().box(2.0, 1.45, 0.95, null, [0, 0.85, 0]).box(2.06, 0.1, 1.0, '#5b5e61', [0, 0.07, 0]); for (const x of [-0.5, 0.5]) { cooler.rod([x, 1.57, 0], [x, 1.68, 0], 0.42, '#3a3c3f', 0.42, 18); cooler.rod([x, 1.68, 0], [x, 1.69, 0], 0.36, '#17181a', 0.36, 18); for (let k = 0; k < 3; k += 1) cooler.box(0.7, 0.015, 0.05, '#6d7073', [x, 1.70, 0], new THREE.Quaternion().setFromAxisAngle(UP, k * 1.05)); } for (let i = 0; i < 9; i += 1) for (const s of [-1, 1]) cooler.box(1.84, 0.035, 0.02, '#6d7073', [0, 0.32 + 0.13 * i, s * 0.485]);
  const far = pack().box(2.0, 1.5, 0.95, null, [0, 0.82, 0]).box(1.84, 0.06, 0.02, '#6d7073', [0, 0.5, 0.485]).box(1.84, 0.06, 0.02, '#6d7073', [0, 1.0, 0.485]); for (const x of [-0.5, 0.5]) far.rod([x, 1.57, 0], [x, 1.66, 0], 0.42, '#1f2123', 0.42, 8); // the same from a distance
  const tower = pack().add(turned([[1.55, 0.7], [1.75, 0.9], [1.75, 2.6], [1.25, 3.2], [1.25, 3.7], [1.1, 3.7], [1.1, 3.3], [0, 3.3]], 24), '#c9c8bf').rod([0, 3.35, 0], [0, 3.45, 0], 1.0, '#232527', 1.0, 18); for (let i = 0; i < 6; i += 1) { const a = (TAU * i) / 6; tower.rod([1.35 * Math.cos(a), 0, 1.35 * Math.sin(a)], [1.35 * Math.cos(a), 0.8, 1.35 * Math.sin(a)], 0.07, '#5f6366'); } tower.box(0.05, 3.2, 0.45, '#8f9396', [1.8, 1.9, 0]);
  const tank = pack().box(2.6, 0.14, 2.0, '#6a6d6f', [0, 1.05, 0]).box(2.4, 1.9, 1.8, null, [0, 2.08, 0]); for (const x of [-1.15, 1.15]) for (const z of [-0.85, 0.85]) tank.rod([x, 0, z], [x, 1.05, z], 0.07, '#6a6d6f'); for (let i = -1; i <= 1; i += 1) { tank.box(0.04, 1.94, 1.86, '#a9aca6', [i * 0.6, 2.08, 0]); tank.box(2.46, 0.04, 1.86, '#a9aca6', [0, 2.08 + i * 0.5, 0]); } tank.rod([0.3, 3.03, 0], [0.3, 3.12, 0], 0.32, '#8d918c', 0.3, 14); for (const z of [-0.18, 0.18]) tank.rod([1.32, 0, z], [1.32, 3.2, z], 0.02, '#8d918c', 0.02, 5); for (let i = 0; i < 10; i += 1) tank.rod([1.32, 0.3 * i + 0.2, -0.18], [1.32, 0.3 * i + 0.2, 0.18], 0.015, '#8d918c', 0.015, 5);
  const hut = pack().box(4.2, 3.1, 3.2, null, [0, 1.55, 0]).box(4.7, 0.22, 3.7, '#8b8b86', [0, 3.2, 0]).box(0.95, 2.1, 0.06, '#5d676b', [0.9, 1.05, -1.62]).box(0.06, 0.12, 0.05, '#c9c9c4', [0.55, 1.05, -1.67]).box(1.0, 0.6, 0.05, '#3a444a', [-1.0, 2.0, -1.61]).box(1.4, 0.1, 0.9, '#8b8b86', [0.9, 2.35, -1.95]);
  const solar = pack(); for (let i = -2; i <= 2; i += 1) { solar.box(1.0, 0.04, 1.7, '#1d2a44', [i * 1.04, 0.62, 0], new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 0.35)); solar.rod([i * 1.04, 0, 0.7], [i * 1.04, 0.36, 0.7], 0.025, '#9a9da0', 0.025, 5).rod([i * 1.04, 0, -0.7], [i * 1.04, 0.86, -0.7], 0.025, '#9a9da0', 0.025, 5); }
  const pipes = pack(); for (const [z, r] of [[-0.3, 0.11], [0, 0.14], [0.32, 0.09]]) { pipes.rod([-4, 0.4, z], [4, 0.4, z], r, '#b3b3ab', r, 10); pipes.rod([4, 0.4, z], [4, 0, z], r, '#b3b3ab', r, 10); } for (const x of [-3, -1, 1, 3]) pipes.box(0.09, 0.3, 1.0, '#5f6366', [x, 0.15, 0]);
  const dish = pack().rod([0, 0, 0], [0, 1.3, 0], 0.05, '#8f9396').add(turned([[0.02, 0], [0.4, 0.05], [0.7, 0.18], [0.85, 0.32], [0.7, 0.2], [0.4, 0.07], [0.02, 0.02]], 22), '#d7d8d3', [0, 1.45, 0], new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 0.9)).rod([0, 1.45, 0], [0, 1.95, 0.6], 0.015, '#8f9396', 0.015, 5);
  const mast = pack(); for (const [x, z] of [[-0.35, -0.2], [0.35, -0.2], [0, 0.4]]) mast.rod([x, 0, z], [x * 0.3, 12, z * 0.3], 0.045, '#b9bab5', 0.035, 6); for (let i = 0; i < 11; i += 1) { const k = 1 - 0.7 * (i / 11); mast.rod([-0.35 * k, 1.05 * i + 0.5, -0.2 * k], [0.35 * k, 1.05 * i + 1.0, -0.2 * k], 0.02, '#b9bab5', 0.02, 5).rod([0.35 * k, 1.05 * i + 0.5, -0.2 * k], [0, 1.05 * i + 1.0, 0.4 * k], 0.02, '#b9bab5', 0.02, 5); } for (const a of [0, 2.1, 4.2]) mast.box(0.28, 1.9, 0.14, '#dfe0da', [0.45 * Math.cos(a), 10.6, 0.45 * Math.sin(a)], new THREE.Quaternion().setFromAxisAngle(UP, TAU / 4 - a));
  const fence = pack(); for (const x of [-1.5, 0]) fence.rod([x, 0, 0], [x, 1.1, 0], 0.03, '#c2c4c0', 0.03, 5); for (const y of [0.55, 1.1]) fence.rod([-1.5, y, 0], [1.5, y, 0], 0.025, '#c2c4c0', 0.025, 5);
  return Object.fromEntries(Object.entries({ cooler, far, tower, tank, hut, solar, pipes, dish, mast, fence }).map(([k, v]) => [k, v.done()]));
}

/** Upright shop signs as one picture: 16 beside each other, weathered. Words anyone could use, no real shop. */
export function signPicture() {
  const c = document.createElement('canvas'); c.width = 2048; c.height = 640; const x = c.getContext('2d'); let seed = 3; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  const words = ['喫茶', '薬局', '歯科', '書店', 'ホテル', '駐車場', 'そば', '居酒屋', '英会話', '不動産', '文具', '眼科', 'カフェ', '写真館', '花店', '食堂'], tones = [['#f1ede2', '#7a2f1d'], ['#2f6b4f', '#f4f1e6'], ['#e9eef0', '#1f5b8c'], ['#24324d', '#f0ead8'], ['#6d1f2b', '#f3e7c8'], ['#2456a0', '#ffffff'], ['#efe6cf', '#2a2420'], ['#a63220', '#f7efdc'], ['#f3c63f', '#23262c'], ['#e8e6e0', '#a63220']];
  words.forEach((word, i) => {
    const [back, ink] = tones[(i * 7) % tones.length], left = i * 128; x.fillStyle = back; x.fillRect(left, 0, 128, 640); x.strokeStyle = 'rgba(40,40,40,0.8)'; x.lineWidth = 7; x.strokeRect(left + 3, 3, 122, 634); x.fillStyle = ink; x.textAlign = 'center'; x.textBaseline = 'middle'; const n = word.length, step = Math.min(150, 520 / n); x.font = `700 ${Math.min(96, step * 0.92)}px "Hiragino Sans", "Noto Sans CJK JP", "Noto Sans JP", sans-serif`; [...word].forEach((q, k) => x.fillText(q, left + 64, 320 + (k - (n - 1) / 2) * step));
    for (let k = 0; k < 30; k += 1) { const a = left + 128 * rnd(), g = x.createLinearGradient(0, 0, 0, 200 + 400 * rnd()); g.addColorStop(0, `rgba(60,50,38,${0.05 + 0.16 * rnd()})`); g.addColorStop(1, 'rgba(60,50,38,0)'); x.fillStyle = g; x.fillRect(a, 0, 2 + 5 * rnd(), 640); }
  }); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
}
