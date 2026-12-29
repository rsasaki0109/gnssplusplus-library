// Shared plumbing of the one-screen showcase pages (sky.html, spoof.html):
// language switch, bundled sample files, tool runs in a worker, the page
// state in the URL hash, a share card PNG and the optional map background.
// Like the main GUI, the pages request nothing from other sites except map
// tiles, and only after the user picks a map background.

import { startJob, wasmAvailable } from './runner.js';
import { enuPlane, TILE_SOURCES, TileLayer } from './tiles.js';

export const $ = (sel, root = document) => root.querySelector(sel);
export const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];

// ---------------------------------------------------------------- language
let dictionary = { ja: {}, en: {} };
let lang = 'ja';

export function currentLang() {
  return lang;
}

/** t('key', { n: 3 }) -> the current language's string with {n} filled in. */
export function t(key, vars = {}) {
  const text = (dictionary[lang] && dictionary[lang][key]) ?? dictionary.en[key] ?? key;
  return text.replace(/\{(\w+)\}/g, (_, k) => (k in vars ? String(vars[k]) : `{${k}}`));
}

/** Pick ja / en from ?lang= / the hash / the browser, fill [data-i18n] elements. */
export function setupLanguage(dict, initial) {
  dictionary = dict;
  const browser = (navigator.language || 'en').toLowerCase().startsWith('ja') ? 'ja' : 'en';
  lang = initial === 'ja' || initial === 'en' ? initial : browser;
  applyLanguage();
}

export function setLanguage(next) {
  lang = next === 'en' ? 'en' : 'ja';
  applyLanguage();
}

function applyLanguage() {
  document.documentElement.lang = lang;
  for (const el of $$('[data-i18n]')) el.textContent = t(el.dataset.i18n);
  for (const el of $$('[data-i18n-html]')) el.innerHTML = t(el.dataset.i18nHtml);
  for (const el of $$('[data-i18n-title]')) el.title = t(el.dataset.i18nTitle);
  for (const el of $$('[data-lang]')) el.setAttribute('aria-pressed', String(el.dataset.lang === lang));
  if (dictionary[lang] && dictionary[lang].pageTitle) document.title = dictionary[lang].pageTitle;
}

// ---------------------------------------------------------------- page state in the hash
export function readHash() {
  const out = {};
  for (const part of location.hash.replace(/^#/, '').split('&')) {
    if (!part) continue;
    const [k, v = ''] = part.split('=');
    out[decodeURIComponent(k)] = decodeURIComponent(v);
  }
  return out;
}

export function writeHash(state) {
  const text = Object.entries(state)
    .filter(([, v]) => v !== undefined && v !== null && v !== '')
    .map(([k, v]) => `${encodeURIComponent(k)}=${encodeURIComponent(v)}`)
    .join('&');
  history.replaceState(null, '', `#${text}`);
}

// ---------------------------------------------------------------- samples and runs
const sampleCache = new Map();

/** A bundled sample (samples/<name>) as a Blob, fetched once. */
export async function sample(name) {
  if (!sampleCache.has(name)) {
    sampleCache.set(name, fetch(`samples/${name}`).then((r) => {
      if (!r.ok) throw new Error(`could not fetch samples/${name} (${r.status})`);
      return r.blob();
    }));
  }
  try {
    return await sampleCache.get(name);
  } catch (error) {
    sampleCache.delete(name);
    throw error;
  }
}

export function engineAvailable() {
  return wasmAvailable('gnss_spp');
}

/**
 * Run one built command (commands.js) with its inputs from `files`
 * (name -> Blob). An exit code in `okCodes` is not an error. Resolves { exitCode, outputs: Map(name -> Uint8Array), log }.
 */
export async function run(cmd, files, { onLine, okCodes = [0] } = {}) {
  const inputs = cmd.inputs.map((name) => {
    if (!files.has(name)) throw new Error(`missing input ${name}`);
    return { name, data: files.get(name) };
  });
  const log = [];
  const job = startJob({ tool: cmd.tool, args: cmd.args, inputs }, {
    onLog: (stream, line) => { log.push(line); if (onLine) onLine(line); },
  });
  const result = await job.done;
  if (!okCodes.includes(result.exitCode)) {
    const reason = log.filter((l) => /error/i.test(l)).slice(-2).join(' ') || `exit code ${result.exitCode}`;
    throw new Error(`gnss ${cmd.commandLine.split(' ')[1]}: ${reason}`);
  }
  return { ...result, outputs: new Map(result.outputs.map((o) => [o.name, o.data])), log };
}

export const text = (bytes) => new TextDecoder().decode(bytes);

// ---------------------------------------------------------------- map background
/**
 * Map tiles under a canvas view. Returns a painter for drawSkyMap /
 * drawSpoofMap's `tiles` option, or null for no background.
 */
export function tilePainter(layer, sourceKey, origin) {
  const source = TILE_SOURCES[sourceKey];
  if (!source) return null;
  const plane = enuPlane(origin);
  return (ctx, view, rect, tr) => {
    const result = layer.paint(ctx, source, plane, view, rect, tr);
    ctx.fillStyle = 'rgba(11, 16, 32, 0.25)';
    ctx.fillRect(0, 0, rect.width, rect.height);
    return result;
  };
}

export function newTileLayer(onChange) {
  return new TileLayer({ onChange });
}

export function tileAttribution(sourceKey) {
  const source = TILE_SOURCES[sourceKey];
  return source ? source.attribution : '';
}

// ---------------------------------------------------------------- share
/**
 * A 1200 x 630 share card: title lines, the main canvas on the left, a side
 * canvas and caption lines on the right, credits at the bottom.
 */
export function shareCard({ title, subtitle, main, side, lines = [], credits = '', accent = '#e11d48' }) {
  const W = 1200;
  const H = 630;
  const card = document.createElement('canvas');
  card.width = W;
  card.height = H;
  const ctx = card.getContext('2d');
  const g = ctx.createLinearGradient(0, 0, W, H);
  g.addColorStop(0, '#0b1020');
  g.addColorStop(1, '#1e1b4b');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, W, H);
  ctx.fillStyle = accent;
  ctx.fillRect(0, 0, W, 6);
  ctx.fillStyle = '#f8fafc';
  ctx.font = '700 40px system-ui, sans-serif';
  ctx.fillText(title, 36, 64);
  ctx.fillStyle = '#cbd5e1';
  ctx.font = '500 22px system-ui, sans-serif';
  if (subtitle) ctx.fillText(subtitle, 36, 98);
  const box = H - 120 - 52;
  if (main) ctx.drawImage(main, 36, 120, box * (main.width / main.height), box);
  const sideX = 36 + box * (main ? main.width / main.height : 1) + 28;
  let y = 120;
  if (side) {
    const sw = Math.min(W - sideX - 36, 300);
    const sh = sw * (side.height / side.width);
    ctx.drawImage(side, sideX, y, sw, sh);
    y += sh + 26;
  } else {
    y += 24;
  }
  ctx.fillStyle = '#f1f5f9';
  for (const [i, line] of lines.entries()) {
    ctx.font = i === 0 ? '700 26px system-ui, sans-serif' : '500 20px system-ui, sans-serif';
    ctx.fillText(line, sideX, y + 4);
    y += i === 0 ? 36 : 30;
  }
  ctx.fillStyle = '#94a3b8';
  ctx.font = '400 15px system-ui, sans-serif';
  ctx.fillText(credits, 36, H - 22);
  return card;
}

export function download(name, blob) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

export function downloadCanvas(canvas, name) {
  canvas.toBlob((blob) => download(name, blob), 'image/png');
}

/** Copy the page URL; returns true when the clipboard took it. */
export async function copyLink() {
  try {
    await navigator.clipboard.writeText(location.href);
    return true;
  } catch {
    return false;
  }
}

/** An X (Twitter) post intent link: opened by the user, not requested by the page. */
export function postIntent(message) {
  return `https://x.com/intent/post?text=${encodeURIComponent(message)}&url=${encodeURIComponent(location.href)}`;
}
