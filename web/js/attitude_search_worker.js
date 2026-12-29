// Runs attitude_search.js off the page's thread: one message in, a message for all satellites first, then one for each smaller number.
import { search } from './attitude_search.js';

let latest = 0;
self.onmessage = async ({ data }) => {
  latest = data.id;
  const { id, measured, sats, places, limit } = data;
  for (const n of [sats.length, ...Array.from({ length: Math.max(0, sats.length - 2) }, (_, i) => i + 2)]) {
    await new Promise((next) => { setTimeout(next, 0); }); // let a newer question in
    if (id !== latest) return;
    const { fits } = search(measured.slice(0, n), sats.slice(0, n), places, limit);
    self.postMessage({ id, n, all: n === sats.length, fits: n === sats.length ? fits : null, count: fits.length });
  }
};
