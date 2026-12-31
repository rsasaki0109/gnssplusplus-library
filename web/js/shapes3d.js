// Shapes for the models of dronedetail.js and cityparts.js; x along, y up, z to the right; metres.
import * as THREE from '../vendor/three/three.min.js';

export const TAU = 2 * Math.PI, UP = new THREE.Vector3(0, 1, 0);

/** A hull through sections [x, half width, height above, depth below, middle, power], the part between the angles a0 and a1 around it (0: right, a quarter: top). */
export function loft(sections, a0, a1, n = 44) {
  const [pos, uv, index] = [[], [], []], sq = (c, p) => Math.sign(c) * Math.abs(c) ** p, last = sections.length - 1;
  sections.forEach(([x, w, up, down, mid, p], i) => { for (let k = 0; k <= n; k += 1) { const a = a0 + ((a1 - a0) * k) / n, [c, s] = [Math.cos(a), Math.sin(a)]; pos.push(x, mid + (s > 0 ? up : down) * sq(s, p), w * sq(c, p)); uv.push((x - sections[0][0]) / (sections[last][0] - sections[0][0]), k / n); } });
  for (let i = 0; i < last; i += 1) for (let k = 0; k < n; k += 1) { const [a, b, c, d] = [i * (n + 1) + k, i * (n + 1) + k + 1, (i + 1) * (n + 1) + k, (i + 1) * (n + 1) + k + 1]; index.push(a, c, b, b, c, d); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.setIndex(index); g.computeVertexNormals(); return g;
}
/** The same with both ends closed. */
export function closed(sections, n = 14) { const flat = ([x, , , , mid, p]) => [x, 1e-4, 1e-4, 1e-4, mid, p], [a, b] = [sections[0], sections[sections.length - 1]]; return loft([flat(a), a, a, ...sections.slice(1, -1), b, b, flat(b)], 0, TAU, n); }
/** Sections in between, on a smooth curve. */
export function smooth(list, steps = 6) { const out = []; for (let i = 0; i + 1 < list.length; i += 1) for (let k = 0; k < steps; k += 1) { const u = k / steps, P = [Math.max(0, i - 1), i, i + 1, Math.min(list.length - 1, i + 2)].map((j) => list[j]); out.push(P[1].map((_, q) => { const [a, b, c, d] = P.map((p) => p[q]); return 0.5 * (2 * b + (c - a) * u + (2 * a - 5 * b + 4 * c - d) * u * u + (3 * b - a - 3 * c + d) * u ** 3); })); } out.push(list[list.length - 1]); return out; }
/** A turned part: profile [radius, height] around the up axis. */
export function turned(profile, n = 40) {
  const [pos, uv, index] = [[], [], []]; profile.forEach(([r, y], i) => { for (let k = 0; k <= n; k += 1) { const a = (TAU * k) / n; pos.push(r * Math.cos(a), y, r * Math.sin(a)); uv.push(k / n, i / (profile.length - 1)); } });
  for (let i = 0; i + 1 < profile.length; i += 1) for (let k = 0; k < n; k += 1) { const [a, b, c, d] = [i * (n + 1) + k, i * (n + 1) + k + 1, (i + 1) * (n + 1) + k, (i + 1) * (n + 1) + k + 1]; index.push(a, c, b, b, c, d); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); g.setIndex(index); const flat = g.toNonIndexed(); flat.computeVertexNormals(); // edges stay crisp along the profile, round about it
  const [p, m] = [flat.attributes.position, flat.attributes.normal]; for (let i = 0; i < p.count; i += 3) { const nr = [0, 1, 2].map((j) => Math.hypot(m.getX(i + j), m.getZ(i + j))); for (let j = 0; j < 3; j += 1) { const r = Math.hypot(p.getX(i + j), p.getZ(i + j)); if (r > 1e-6 && nr[j] > 1e-3) { const out = Math.sign(m.getX(i + j) * p.getX(i + j) + m.getZ(i + j) * p.getZ(i + j)) || 1; m.setXYZ(i + j, (out * nr[j] * p.getX(i + j)) / r, m.getY(i + j), (out * nr[j] * p.getZ(i + j)) / r); } } } return flat;
}
/** A box with its edges cut. */
export function block(x, y, z, cut = 0.0015) { const c = Math.min(cut, x / 3, y / 3, z / 3); return loft([[-x / 2, z / 2 - c, y / 2 - c, y / 2 - c, 0, 0.12], [-x / 2 + c, z / 2, y / 2, y / 2, 0, 0.12], [x / 2 - c, z / 2, y / 2, y / 2, 0, 0.12], [x / 2, z / 2 - c, y / 2 - c, y / 2 - c, 0, 0.12]], 0, TAU, 32); }
