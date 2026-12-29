// Attitudes that fit the carrier phases of several antennas (antennas.html).
// Plain arithmetic without a page, so that Node can test it. East, north, up; body axes forward, left, up; metres and radians.
// Phases against the first antenna and the highest satellite, whole waves unknown, attitudes upside down left out, answers closer
// than APART_DEG taken as one.

export const LAMBDA = 299792458 / 1575.42e6;
export const APART_DEG = 4;
/** Degrees above the plane of the antennas under which a satellite counts as lost. */
export const MASK_DEG = 10;
const RAD = Math.PI / 180;

/** Directions of the GPS satellites over the simulated flight of docs/multi_antenna_attitude.md, highest first. */
export const SATELLITES = [
  ['G11', 20, 83], ['G20', -34, 60], ['G06', 124, 46], ['G05', -69, 38], ['G13', -153, 34],
  ['G30', 121, 30], ['G07', 83, 29], ['G09', 44, 22], ['G29', -45, 18], ['G19', 175, 11],
].map(([name, az, el]) => ({ name, az, el, dir: [Math.sin(az * RAD) * Math.cos(el * RAD), Math.cos(az * RAD) * Math.cos(el * RAD), Math.sin(el * RAD)] }));

/** Four antennas on the corners of a square, front left first and then clockwise. */
export const square = (side) => [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([x, y]) => [(x * side) / 2, (y * side) / 2, 0]);

/** Row-major rotation from forward-left-up to east-north-up; + roll is right side down, + pitch nose up, heading from north to east. */
export function rotation(rollDeg, pitchDeg, headingDeg) {
  const [r, p, h] = [rollDeg * RAD, pitchDeg * RAD, headingDeg * RAD];
  const [cr, sr, cp, sp, ch, sh] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(h), Math.sin(h)];
  // columns: forward, left, up
  return [
    cp * sh, -(sr * sp * sh + cr * ch), -(cr * sp * sh - sr * ch),
    cp * ch, -(sr * sp * ch - cr * sh), -(cr * sp * ch + sr * sh),
    sp, sr * cp, cr * cp,
  ];
}

export const apply = (R, p) => [0, 1, 2].map((i) => R[3 * i] * p[0] + R[3 * i + 1] * p[1] + R[3 * i + 2] * p[2]);
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
/** Angle between two rotations in degrees, good for small angles too. */
export function angleBetween(A, B) {
  let s = 0;
  for (let i = 0; i < 9; i += 1) s += (A[i] - B[i]) ** 2;
  return (2 * Math.asin(Math.min(1, Math.sqrt(s / 8)))) / RAD;
}

/** Is the satellite high enough above the plane of the antennas? */
export const received = (R, dir) => dot([R[2], R[5], R[8]], dir) > Math.sin(MASK_DEG * RAD);

function generator(seed) { // mulberry32
  let a = seed >>> 0;
  return () => { a = (a + 0x6d2b79f5) >>> 0; let x = a; x = Math.imul(x ^ (x >>> 15), x | 1); x ^= x + Math.imul(x ^ (x >>> 7), x | 61); return ((x ^ (x >>> 14)) >>> 0) / 4294967296; };
}
function normal(next) { return Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next()); }

/** The errors of one draw in units of sigma, [satellite][antenna]; the same draw for the same number. */
export function errorDraw(draw, antennas = 4) {
  const next = generator(1000 + draw);
  return SATELLITES.map(() => Array.from({ length: antennas }, () => normal(next)));
}

/** Path difference in metres of the wave at each antenna against the vehicle's centre, with errors; a longer way is negative. */
export function measure(R, places, sats, errors, sigma) {
  return sats.map((s) => places.map((p, k) => dot(apply(R, p), SATELLITES[s].dir) + sigma * errors[s][k]));
}

/** Largest misfit (RMS, metres) taken as a fit: 1.65 times what the errors give in differences of four phases, at least 4 mm. */
export const tolerance = (sigma) => Math.max(0.004, 3.3 * sigma);

let starts = null;
/** Attitudes to begin from, all over the sphere of rotations, not upside down. */
function beginnings(n) {
  if (starts && starts.length >= 9 * n) return starts;
  const next = generator(3);
  const out = new Float64Array(9 * n);
  for (let i = 0; i < n;) {
    let [w, x, y, z] = [normal(next), normal(next), normal(next), normal(next)];
    const l = Math.hypot(w, x, y, z); w /= l; x /= l; y /= l; z /= l;
    if (1 - 2 * (x * x + y * y) <= 0) continue;
    out.set([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 9 * i);
    i += 1;
  }
  starts = out;
  return out;
}

/**
 * All attitudes that fit. measured: metres [satellite][antenna] as from measure(); sats: indices into SATELLITES, the first is the
 * reference. Returns { fits: [{ R, rms }] } with the best first. With two satellites the attitudes that fit form unbroken curves
 * (turns about one direction stay free), so the fits are samples of them; with three or more each is an answer of its own.
 */
export function search(measured, sats, places, limit, { begin = 30000, refine = 6000, rounds = 25 } = {}) {
  const K = places.length - 1;
  const n = (sats.length - 1) * K;
  if (n < 1) return { fits: [] };
  const arms = places.slice(1).map((p) => p.map((v, i) => v - places[0][i]));
  const view = sats.slice(1).map((s) => SATELLITES[s].dir.map((v, i) => v - SATELLITES[sats[0]].dir[i]));
  const seen = [];
  for (let s = 1; s < sats.length; s += 1) for (let k = 1; k <= K; k += 1) seen.push(measured[s][k] - measured[s][0] - measured[0][k] + measured[0][0]);
  const r = new Float64Array(n);
  const b = new Float64Array(3 * K);
  const misfit = (R, o) => {
    for (let k = 0; k < K; k += 1) { const p = arms[k]; for (let i = 0; i < 3; i += 1) b[3 * k + i] = R[o + 3 * i] * p[0] + R[o + 3 * i + 1] * p[1] + R[o + 3 * i + 2] * p[2]; }
    let sum = 0;
    for (let s = 0, m = 0; s < view.length; s += 1) {
      const [x, y, z] = view[s];
      for (let k = 0; k < K; k += 1, m += 1) { let d = (seen[m] - x * b[3 * k] - y * b[3 * k + 1] - z * b[3 * k + 2]) / LAMBDA; d = (d - Math.round(d)) * LAMBDA; r[m] = d; sum += d * d; }
    }
    return sum / n;
  };
  const from = beginnings(begin);
  const first = new Float64Array(begin);
  for (let i = 0; i < begin; i += 1) first[i] = misfit(from, 9 * i);
  const cut = Float64Array.from(first).sort()[Math.min(begin, refine) - 1];
  const found = [];
  const R = new Float64Array(9);
  const limit2 = limit * limit;
  for (let i = 0; i < begin; i += 1) {
    if (first[i] > cut) continue;
    for (let j = 0; j < 9; j += 1) R[j] = from[9 * i + j];
    let settled = false;
    for (let round = 0; !settled && round < rounds; round += 1) {
      misfit(R, 0);
      let [a00, a01, a02, a11, a12, a22, g0, g1, g2] = [1e-6, 0, 0, 1e-6, 0, 1e-6, 0, 0, 0];
      for (let s = 0, m = 0; s < view.length; s += 1) {
        const [x, y, z] = view[s];
        for (let k = 0; k < K; k += 1, m += 1) { // change of the predicted path with a turn: arm x view
          const [p, q, w] = [b[3 * k], b[3 * k + 1], b[3 * k + 2]];
          const [u, v, t] = [q * z - w * y, w * x - p * z, p * y - q * x];
          a00 += u * u; a01 += u * v; a02 += u * t; a11 += v * v; a12 += v * t; a22 += t * t; g0 += u * r[m]; g1 += v * r[m]; g2 += t * r[m];
        }
      }
      const [c0, c1, c2] = [a11 * a22 - a12 * a12, a02 * a12 - a01 * a22, a01 * a12 - a02 * a11];
      const det = a00 * c0 + a01 * c1 + a02 * c2;
      let x = (c0 * g0 + c1 * g1 + c2 * g2) / det;
      let y = (c1 * g0 + (a00 * a22 - a02 * a02) * g1 + (a01 * a02 - a00 * a12) * g2) / det;
      let z = (c2 * g0 + (a01 * a02 - a00 * a12) * g1 + (a00 * a11 - a01 * a01) * g2) / det;
      const size = Math.hypot(x, y, z);
      if (size > 0.1) { x *= 0.1 / size; y *= 0.1 / size; z *= 0.1 / size; }
      turn(R, x, y, z);
      settled = size < 1e-4;
    }
    if (!settled && view.length > 1) continue; // still sliding, or between two sets of whole waves
    const rms2 = misfit(R, 0);
    if (rms2 < limit2 && R[8] > 0) found.push({ R: Array.from(R), rms: Math.sqrt(rms2) });
  }
  found.sort((p, q) => p.rms - q.rms);
  const fits = [];
  const near = 8 * Math.sin((APART_DEG * RAD) / 2) ** 2;
  for (const f of found) {
    let own = true;
    for (let i = 0; own && i < fits.length; i += 1) { const Q = fits[i].R; let s = 0; for (let j = 0; j < 9; j += 1) s += (Q[j] - f.R[j]) ** 2; own = s > near; }
    if (own) fits.push(f);
  }
  return { fits };
}

/** R <- turn by the vector (x, y, z), then R. */
function turn(R, x, y, z) {
  const a = Math.hypot(x, y, z);
  if (a < 1e-12) return;
  const [c, s, k] = [Math.cos(a), Math.sin(a) / a, (1 - Math.cos(a)) / (a * a)];
  const [t0, t1, t2, t3, t4, t5, t6, t7, t8] = [c + k * x * x, k * x * y - s * z, k * x * z + s * y, k * x * y + s * z, c + k * y * y, k * y * z - s * x, k * x * z - s * y, k * y * z + s * x, c + k * z * z];
  for (let j = 0; j < 3; j += 1) {
    const [p, q, w] = [R[j], R[3 + j], R[6 + j]];
    R[j] = t0 * p + t1 * q + t2 * w; R[3 + j] = t3 * p + t4 * q + t5 * w; R[6 + j] = t6 * p + t7 * q + t8 * w;
  }
}
