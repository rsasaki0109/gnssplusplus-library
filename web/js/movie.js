// Films of the attitude viewer: every frame is drawn for its own moment and
// encoded in the browser (WebCodecs), so a slow computer takes longer but the
// film stays smooth.

import { mp4File } from './mp4.js';

export const FPS = 30;
export const SHAPES = { wide: [1920, 1080], tall: [1080, 1920] };
const PAPER = 'rgba(255, 253, 248, 0.94)';
const INK = '#26282b';
const SOFT = '#5d5f60';
const FONT = 'system-ui, -apple-system, "Segoe UI", "Hiragino Sans", "Noto Sans CJK JP", "Noto Sans JP", sans-serif';

/** The first encoder setting this browser takes, H.264 before VP9, or null. */
export async function findEncoder([width, height] = SHAPES.wide) {
  if (typeof VideoEncoder === 'undefined' || typeof VideoFrame === 'undefined') return null;
  for (const codec of ['avc1.640028', 'avc1.4d0028', 'avc1.42e028', 'vp09.00.40.08']) {
    const config = { codec, width, height, bitrate: 12e6, framerate: FPS, latencyMode: 'quality' };
    try {
      if ((await VideoEncoder.isConfigSupported(config)).supported) return config;
    } catch { /* not a codec this browser knows */ }
  }
  return null;
}

const breathe = () => new Promise((resolve) => {
  const { port1, port2 } = new MessageChannel(); // not slowed down in a background tab as timers are
  port1.onmessage = () => { port1.close(); resolve(); };
  port2.postMessage(0);
});

/**
 * drawFrame(context, i) paints frame i of `frames`; onProgress(share) is told how far it is; signal stops it.
 * Returns the film as a Blob.
 */
export async function makeFilm({ config, frames, drawFrame, onProgress = () => {}, signal }) {
  const { width, height } = config;
  const canvas = Object.assign(document.createElement('canvas'), { width, height });
  const ctx = canvas.getContext('2d', { alpha: false });
  const chunks = [];
  let decoder = null;
  let failed = null;
  const encoder = new VideoEncoder({
    output: (chunk, meta) => {
      const data = new Uint8Array(chunk.byteLength);
      chunk.copyTo(data);
      chunks.push({ data, timestamp: chunk.timestamp, key: chunk.type === 'key' });
      if (meta?.decoderConfig && !decoder) decoder = { ...meta.decoderConfig, codec: config.codec };
    },
    error: (error) => { failed = error; },
  });
  try {
    encoder.configure(config);
    for (let i = 0; i < frames; i += 1) {
      drawFrame(ctx, i);
      const frame = new VideoFrame(canvas, { timestamp: Math.round((i * 1e6) / FPS), duration: Math.round(1e6 / FPS) });
      encoder.encode(frame, { keyFrame: i % (2 * FPS) === 0 });
      frame.close();
      onProgress((i + 1) / frames);
      do {
        await breathe();
        signal?.throwIfAborted();
        if (failed) throw failed;
      } while (encoder.encodeQueueSize > 6);
    }
    await encoder.flush();
    if (failed) throw failed;
  } finally {
    if (encoder.state !== 'closed') encoder.close();
  }
  if (chunks.length !== frames || !decoder) throw new Error(`the encoder gave ${chunks.length} of ${frames} frames`);
  return new Blob(mp4File({ chunks, config: decoder, width, height, fps: FPS }), { type: 'video/mp4' });
}

// ---------------------------------------------------------------- what is written on the picture
/** Fit `value` into `room` by making the letters smaller. */
function write(ctx, value, x, y, size, room, { weight = 400, color = INK, align = 'left' } = {}) {
  ctx.textAlign = align;
  ctx.fillStyle = color;
  ctx.font = `${weight} ${size}px ${FONT}`;
  const wide = ctx.measureText(value).width;
  if (wide > room) ctx.font = `${weight} ${(size * room) / wide}px ${FONT}`;
  ctx.fillText(value, x, y);
}

function card(ctx, x, y, w, h) {
  ctx.fillStyle = PAPER;
  ctx.beginPath();
  ctx.roundRect(x, y, w, h, 24);
  ctx.fill();
}

const EDGE = 40;
const PAD = 36;
const numbersHeight = (tall) => (tall ? 270 : 206);
const COLUMN = 620; // of the results laid over, on the right of a wide picture
const rowHeight = (tall) => (tall ? 56 : 104);
const titleHeight = (tall) => (tall ? 0 : 44);
const apartHeight = (apart, tall) => 88 + titleHeight(tall) + apart.rows.length * rowHeight(tall) + (apart.note ? 44 : 0);

/** How many pixels along the edges writeOnFilm() leaves no room for the cars in. */
export function writtenOver([w, h], apart) {
  const tall = h > w;
  return { top: tall && apart ? EDGE + apartHeight(apart, tall) : 0, right: !tall && apart ? EDGE + COLUMN : 0, bottom: EDGE + numbersHeight(tall) };
}

/**
 * say: { angles: [{ name, value }], facts: [text], apart: null or { title, heads: [text], rows: [{ color, name, cells: [text] }] }, credit }
 */
export function writeOnFilm(ctx, say) {
  const { width: w, height: h } = ctx.canvas;
  const tall = h > w;
  const [edge, pad] = [EDGE, PAD];
  ctx.textBaseline = 'alphabetic';
  // the angles, the clock and the speed
  const cardH = numbersHeight(tall);
  const top = h - edge - cardH;
  card(ctx, edge, top, w - 2 * edge, cardH);
  const inner = w - 2 * edge - 2 * pad;
  const factsW = tall ? 0 : inner * 0.3;
  const column = (inner - factsW) / 3;
  say.angles.forEach((a, i) => {
    const x = edge + pad + i * column;
    write(ctx, a.name, x, top + 52, 30, column - 20, { color: SOFT });
    write(ctx, a.value, x, top + 132, 80, column - 20, { weight: 700 });
  });
  if (tall) write(ctx, say.facts.join('   '), edge + pad, top + 188, 32, inner);
  else say.facts.forEach((f, i) => write(ctx, f, w - edge - pad, top + 56 + i * 42, 30, factsW - 10, { align: 'right' }));
  write(ctx, say.credit, edge + pad, top + cardH - 22, 22, inner, { color: SOFT });
  if (!say.apart) return;
  // the results laid over: a line each, or on a wide picture two, the name above
  const { title, heads, rows, note } = say.apart;
  const boxW = tall ? w - 2 * edge : COLUMN;
  const x0 = w - edge - boxW + pad;
  const room = boxW - 2 * pad;
  const row = rowHeight(tall);
  card(ctx, x0 - pad, edge, boxW, apartHeight(say.apart, tall));
  const nameW = tall ? room * 0.42 : 0;
  const cellW = (room - nameW) / heads.length;
  const cells = (values, y, size, style) => values.forEach((v, c) => write(ctx, v, x0 + nameW + (c + 1) * cellW, y, size, cellW - 12, { align: 'right', ...style }));
  write(ctx, title, x0, edge + 50, 28, (nameW || room) - 20, { color: SOFT });
  const y0 = edge + titleHeight(tall);
  cells(heads, y0 + 50, 26, { color: SOFT });
  rows.forEach((r, i) => {
    const y = y0 + 104 + i * row;
    ctx.fillStyle = r.color;
    ctx.beginPath();
    ctx.arc(x0 + 11, y - 11, 11, 0, 2 * Math.PI);
    ctx.fill();
    write(ctx, r.name, x0 + 36, y, tall ? 30 : 27, (nameW || room) - 50, { weight: 600 });
    cells(r.cells, tall ? y : y + 46, 34, { weight: 600 });
  });
  if (note) write(ctx, note, x0, y0 + 74 + rows.length * row + 32, 24, room, { color: SOFT });
}
