// "View in 3D": the attitude page, opened from the app, asks the app's tab for
// the files of a result. They go from tab to tab in this browser; nothing is
// stored or uploaded.

const ASK = 'gnsspp-attitude-ask';
const GIVE = 'gnsspp-attitude-give';

/** The solution file that goes with an attitude CSV. */
export const positionsOf = (attitude) => attitude.replace(/\.att\.csv$/i, '.pos');

/** App side: open the viewer on the attitude CSV `name`; false when the browser blocked the tab. */
export function openViewer(name) {
  return Boolean(window.open(`attitude.html#from=app&file=${encodeURIComponent(name)}`, '_blank'));
}

/** App side: answer the viewers opened from this tab. find(name): Blob or null. */
export function serveViewers(find) {
  window.addEventListener('message', (event) => {
    if (event.origin !== location.origin || event.data?.type !== ASK || !event.source) return;
    const name = String(event.data.file);
    const names = [...new Set([name, positionsOf(name)])];
    const files = names.map((n) => ({ name: n, blob: find(n) })).filter((f) => f.blob);
    event.source.postMessage({ type: GIVE, file: name, files: files[0]?.name === name ? files : [] }, event.origin);
  });
}

/** Viewer side: the files [{ name, blob }] of the result `file`, or null when the app's tab has none or is gone. */
export function askApp(file, wait = 4000) {
  const app = window.opener;
  if (!app) return Promise.resolve(null);
  return new Promise((resolve) => {
    let timer = 0;
    const hear = (event) => {
      if (event.origin !== location.origin || event.source !== app || event.data?.type !== GIVE || event.data.file !== file) return;
      done(event.data.files.length ? event.data.files : null);
    };
    const done = (files) => {
      window.removeEventListener('message', hear);
      clearTimeout(timer);
      resolve(files);
    };
    timer = setTimeout(() => done(null), wait);
    window.addEventListener('message', hear);
    app.postMessage({ type: ASK, file }, location.origin);
  });
}
