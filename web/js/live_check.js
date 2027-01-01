// What the lines of `gnss multi-antenna-live --status` mean: a verdict per antenna and the likely reasons, most basic first. No drawing here.
import { quantile } from './live_data.js';

const [SILENT_S, NEEDED, WEAK_DB] = [2.5, 5, 6]; // satellites an antenna should have; dB below the others

/** The same satellites as seen by the others, by their median: how much stronger (dB), or null. */
function behind(antennas, index) {
  const strength = antennas.map((a) => new Map(a.satellites.map(([name, cn0]) => [name, cn0])));
  const gaps = []; for (const [name, cn0] of strength[index]) { const others = strength.filter((s, i) => i !== index && s.has(name)).map((s) => s.get(name)); if (others.length) gaps.push(quantile(others, 0.5) - cn0); }
  return gaps.length >= 3 ? quantile(gaps, 0.5) : null;
}

/** One line: { antennas: [{ state, used, seen, cn0, weaker }], findings: [{ key, level: 'bad' | 'wait', ...values }], ready }. Antennas count from 1. */
export function judge(status) {
  const findings = []; const say = (key, level, values = {}) => findings.push({ key, level, ...values });
  const antennas = status.antennas.map((a, i) => {
    const seen = a.satellites.length, used = a.satellites.filter((s) => s[3] === 'used').length, cn0 = seen ? quantile(a.satellites.map((s) => s[1]), 0.5) : null, weaker = seen ? behind(status.antennas, i) : null;
    let state = 'good'; const n = i + 1;
    if (a.silent_s === null || a.silent_s > SILENT_S) { state = 'bad'; say(a.silent_s === null ? 'nothing' : 'silent', 'bad', { n, s: a.silent_s }); }
    else if (!a.measured) { state = 'bad'; say('noMeasurements', 'bad', { n }); }
    else if (seen < NEEDED) { state = 'bad'; say('fewSatellites', 'bad', { n, seen }); }
    else if (a.apart) { state = 'bad'; say('apart', 'bad', { n }); }
    else if (weaker !== null && weaker >= WEAK_DB) { state = 'bad'; say('weak', 'bad', { n, db: weaker }); }
    else if (used < NEEDED) state = 'wait';
    return { state, used, seen, cn0, weaker };
  });
  const names = new Set(), orbits = new Set(); for (const a of status.antennas) for (const [name, , , state] of a.satellites) { names.add(name); if (state !== 'no_orbit') orbits.add(name); }
  const solving = status.epochs > 0 && 2 * status.fixed >= status.epochs;
  if (names.size && orbits.size < NEEDED) say('orbits', 'wait', { have: orbits.size, all: names.size });
  if (status.orders.length) {
    const swaps = status.orders.map((order) => order.map((place, i) => [i + 1, place + 1]).filter(([i, place]) => i !== place));
    if (swaps.every((moved) => moved.length === 2)) say('swapped', 'bad', { pairs: swaps.map((moved) => moved[0]) }); else say('order', 'bad', { moved: swaps[0] });
  } else if (status.without >= 0) say('oddOne', 'bad', { n: status.without + 1 });
  else if (!solving && status.epochs > 0 && !findings.length) say(status.fixed ? 'rarely' : 'noFit', 'wait');
  if (status.imu_fits === false) say('imuMisfit', 'bad');
  // An antenna that does not fit is not good, however strong its signals.
  for (const f of findings) { if (f.key === 'swapped' && f.pairs.length === 1) for (const n of f.pairs[0]) antennas[n - 1].state = 'bad'; if (f.key === 'order') for (const [n] of f.moved) antennas[n - 1].state = 'bad'; if (f.key === 'oddOne') antennas[f.n - 1].state = 'bad'; }
  return { antennas, findings, ready: solving && !findings.length, solving };
}

/** Cells per ring of AntennaCoverage (antenna_phase_map.hpp): 15 degrees of elevation each from the horizon of the vehicle up, from the front to the left. */
export const RINGS = [24, 22, 19, 15, 9, 3];
/** The share of cells from which a map took more than half of the error away (scripts/analysis/study_antenna_map_coverage.py), and one where it began to help steadily. */
export const [ENOUGH, SOME] = [0.85, 0.5];
const mean = (list) => list.reduce((sum, x) => sum + x, 0) / Math.max(1, list.length);
/** From where the antennas have received signals so far: { antennas: [{ share, cells }], share (of the least), state: 'good' | 'some' | 'wait', advice: 'turn' | 'tilt' | null }, or null. */
export function coverage(status) {
  const size = RINGS.reduce((a, b) => a + b, 0), seen = status.antennas.map((a) => a.seen); if (seen.length < 2 || seen.some((s) => typeof s !== 'string' || s.length !== size)) return null;
  const antennas = seen.map((s) => { const cells = [...s].map((c) => c === '1'); return { cells, share: mean(cells.map(Number)) }; }), share = Math.min(...antennas.map((a) => a.share));
  const from = RINGS[0] + RINGS[1], middle = Math.min(...antennas.map((a) => mean(a.cells.slice(from, from + RINGS[2]).map(Number)))); // a full turn fills the ring at 30 to 45 degrees, tilting the others
  return { antennas, share, state: share >= ENOUGH ? 'good' : share >= SOME ? 'some' : 'wait', advice: share >= ENOUGH ? null : middle < 0.8 ? 'turn' : 'tilt' };
}
/** Outlines of the cells seen from above, front up, on a disc of radius 1: the horizon of the vehicle is its edge. */
export function cellOutlines() {
  return RINGS.flatMap((count, ring) => Array.from({ length: count }, (_, k) => {
    const [out, into] = [1 - ring / RINGS.length, 1 - (ring + 1) / RINGS.length], [a, b] = [k, k + 1].map((x) => (2 * Math.PI * x) / count), at = (radius, angle) => `${(-radius * Math.sin(angle)).toFixed(4)} ${(-radius * Math.cos(angle)).toFixed(4)}`;
    return `M${at(out, a)}A${out} ${out} 0 0 0 ${at(out, b)}L${at(into, b)}${into > 0 ? `A${into} ${into} 0 0 1 ${at(into, a)}` : ''}Z`;
  }));
}
