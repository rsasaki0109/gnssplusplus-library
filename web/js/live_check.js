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
  // An antenna that does not fit is not good, however strong its signals.
  for (const f of findings) { if (f.key === 'swapped' && f.pairs.length === 1) for (const n of f.pairs[0]) antennas[n - 1].state = 'bad'; if (f.key === 'order') for (const [n] of f.moved) antennas[n - 1].state = 'bad'; if (f.key === 'oddOne') antennas[f.n - 1].state = 'bad'; }
  return { antennas, findings, ready: solving && !findings.length, solving };
}
