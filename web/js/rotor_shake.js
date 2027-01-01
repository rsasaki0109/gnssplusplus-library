// drone.html: what shaking rotors add to the IMU of the simulated flight, as in scripts/analysis/study_vibration.py. No drawing here.
// The IMU gives either its state at the moment of each sample, and then vibration near the sample rate looks like slow turns, or the mean
// between its samples. The antennas move by a tenth of a millimetre or so, which is left out here.

const FINE = 20; // steps between two samples of the IMU, 200 a second
const RATE = 200;
const [MASS, INERTIA, HOVER_HZ, G] = [1.5, [0.02, 0.02, 0.035], 85, 9.80665]; // kg, kg m^2
const TURNING = INERTIA[0] / (4 * 0.2) / ((MASS * G) / 4); // load of an arm per rad/s^2
const ARMS = [[0.2, 0.2], [0.2, -0.2], [-0.2, -0.2], [-0.2, 0.2]]; // forward, left
const REST_S = 3;
const SEED = 3; // of the numbers 1 to 8 the one whose errors are nearest to the middle

/** The same numbers between 0 and 1 in every browser. */
function numbers(seed) { let a = seed; return () => { a = (a + 0x6d2b79f5) | 0; let x = Math.imul(a ^ (a >>> 15), 1 | a); x = (x + Math.imul(x ^ (x >>> 7), 61 | x)) ^ x; return ((x ^ (x >>> 14)) >>> 0) / 4294967296; }; }

/** Mean of `a` over `half` values to both sides, its ends carried on. */
function smooth(a, half) {
  const [n, out] = [a.length, new Float64Array(a.length)], at = (i) => a[Math.min(n - 1, Math.max(0, i))]; let sum = 0;
  for (let i = -half; i <= half; i += 1) sum += at(i);
  for (let i = 0; i < n; i += 1) { out[i] = sum / (2 * half + 1); sum += at(i + half + 1) - at(i - half); } return out;
}

/** Load of every rotor at each sample, 1 in the hover and 0 before the take-off, from what the calm IMU feels. */
function loads(imu) {
  const thrust = smooth(Float64Array.from(imu, (r) => Math.hypot(r[2], r[3], r[4]) / G), 20);
  const change = [5, 6].map((k) => { const w = smooth(Float64Array.from(imu, (r) => (r[k] * Math.PI) / 180), 20); return w.map((_, i) => ((w[Math.min(w.length - 1, i + 1)] - w[Math.max(0, i - 1)]) * RATE) / 2); });
  // Left up is a roll to the right, nose up a turn against the axis to the left.
  return ARMS.map(([x, y]) => smooth(thrust.map((v, i) => (i < REST_S * RATE ? 0 : v + TURNING * (change[0][i] * Math.sign(y) - change[1][i] * Math.sign(x)))), 30));
}

/**
 * The IMU file of a calm flight, taken apart once: shaken(level, means) gives it with that vibration (m/s^2, standard deviation
 * of the strongest axis in flight) as text, unchanged at level 0.
 */
export function rotorShake(text, seed = SEED) {
  const lines = text.split(/\r?\n/).filter(Boolean), header = lines.shift(), imu = lines.map((l) => l.split(',').map(Number)), n = imu.length, steps = n * FINE;
  const [accel, turn, rate] = [0, 1, 2].map(() => [0, 1, 2].map(() => new Float64Array(steps))), random = numbers(seed), dt = 1 / (RATE * FINE);
  loads(imu).forEach((load, k) => {
    let angle = 2 * Math.PI * random(); const own = 0.5 + random(), blades = 2 * Math.PI * random(), way = k % 2 ? 1 : -1, [x, y] = ARMS[k]; // neighbours turn against each other
    for (let i = 0; i < steps; i += 1) {
      const j = Math.floor(i / FINE), u = i / FINE - j, now = load[j] + (load[Math.min(n - 1, j + 1)] - load[j]) * u, spin = HOVER_HZ * Math.sqrt(Math.max(0, now));
      angle += 2 * Math.PI * spin * dt; const size = own * (spin / HOVER_HZ) ** 2; if (!size) continue;
      const [w1, w2] = [Math.max(2 * Math.PI * spin, 10 * Math.PI), Math.max(4 * Math.PI * spin, 10 * Math.PI)];
      // Out of balance a rotor pulls around once a turn: force (c, way s, 0), its integral (s, -way c, 0) / w1.
      const c = Math.cos(angle) * size, s = way * Math.sin(angle) * size, q = Math.sin(angle) * size, r = -way * Math.cos(angle) * size;
      accel[0][i] += c / MASS; accel[1][i] += s / MASS; rate[2][i] += (x * r - y * q) / INERTIA[2] / w1; turn[2][i] -= (x * s - y * c) / INERTIA[2] / (w1 * w1);
      // Its two blades push up twice a turn.
      const up = 0.5 * Math.cos(2 * angle + blades) * size, later = 0.5 * Math.sin(2 * angle + blades) * size;
      accel[2][i] += up / MASS; rate[0][i] += (y * later) / INERTIA[0] / w2; rate[1][i] -= (x * later) / INERTIA[1] / w2; turn[0][i] -= (y * up) / INERTIA[0] / (w2 * w2); turn[1][i] += (x * up) / INERTIA[1] / (w2 * w2);
    }
  });
  const strongest = Math.max(...accel.map((a) => { let [sum, square] = [0, 0]; const [from, to] = [5 * RATE * FINE, steps - RATE * FINE]; for (let i = from; i < to; i += 1) { sum += a[i]; square += a[i] * a[i]; } const m = to - from; return Math.sqrt(square / m - (sum / m) ** 2); }));
  for (const x of [...accel, ...turn, ...rate]) for (let i = 0; i < steps; i += 1) x[i] /= strongest;

  /** The vibration the IMU feels at level 1: what grows with the level (acceleration, rate) and with its square (rate). */
  const radians = Math.PI / 180;
  const felt = (means) => imu.map((_, j) => {
    const sum = new Float64Array(9), [from, to] = means ? [j * FINE - FINE / 2, j * FINE + FINE / 2] : [j * FINE, j * FINE + 1];
    for (let i = from; i < to; i += 1) {
      const m = Math.min(steps - 1, Math.max(0, i)), calm = imu[Math.floor(m / FINE)];
      for (let a = 0, b = 1, c = 2; a < 3; a += 1, b = (b + 1) % 3, c = (c + 1) % 3) {
        sum[a] += accel[a][m] - (turn[b][m] * calm[2 + c] - turn[c][m] * calm[2 + b]);
        sum[3 + a] += rate[a][m] - radians * (turn[b][m] * calm[5 + c] - turn[c][m] * calm[5 + b]);
        sum[6 + a] -= 0.5 * (turn[b][m] * rate[c][m] - turn[c][m] * rate[b][m]);
      }
    }
    return sum.map((v) => v / (to - from));
  });
  const kinds = new Map();
  return {
    shaken(level, means) {
      if (!(level > 0)) return text; if (!kinds.has(means)) kinds.set(means, felt(means)); const add = kinds.get(means);
      return `${header}\n${imu.map((r, j) => [r[0].toFixed(4), r[1], ...[0, 1, 2].map((a) => (r[2 + a] + level * add[j][a]).toFixed(6)), ...[0, 1, 2].map((a) => (r[5 + a] + (level * add[j][3 + a] + level * level * add[j][6 + a]) / radians).toFixed(6))].join(',')).join('\n')}\n`;
    },
  };
}
