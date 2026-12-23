// Runs the interference check off the page's thread.
// In: a Blob (RINEX observations or a GnssLogger text log). Out: { progress },
// then { report, track, kind } or { error }.

import { checkInterference, readLog } from './interference.js';

self.onmessage = async ({ data: blob }) => {
  try {
    let shown = 0;
    const log = await readLog(blob, (progress) => {
      if (progress - shown > 0.02) { shown = progress; self.postMessage({ progress }); }
    });
    if (!log.epochs.size) throw new Error('empty');
    self.postMessage({ report: checkInterference(log.epochs, log.phone), track: log.track, kind: log.kind });
  } catch (error) {
    self.postMessage({ error: error.message || String(error) });
  }
};
