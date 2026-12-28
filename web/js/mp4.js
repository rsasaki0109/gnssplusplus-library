// A small MP4 writer for one silent video track with a constant frame rate:
// what a WebCodecs VideoEncoder gives (H.264 or VP9) becomes a file that
// players and social networks take. ISO/IEC 14496-12, -15 and the VP9 binding.

const text = (s) => Uint8Array.from(s, (c) => c.charCodeAt(0));
const bytes = (size, ...values) => {
  const out = new DataView(new ArrayBuffer(size * values.length));
  values.forEach((v, i) => { if (size === 1) out.setUint8(i, v); else if (size === 2) out.setUint16(2 * i, v); else out.setUint32(4 * i, v); });
  return new Uint8Array(out.buffer);
};
const u8 = (...v) => bytes(1, ...v);
const u16 = (...v) => bytes(2, ...v);
const u32 = (...v) => bytes(4, ...v);

function join(parts) {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let at = 0;
  for (const p of parts) { out.set(p, at); at += p.length; }
  return out;
}
const box = (type, ...parts) => { const body = join(parts); return join([u32(body.length + 8), text(type), body]); };
const full = (type, version, flags, ...parts) => box(type, u32(version * 2 ** 24 + flags), ...parts);

const TICKS = 90000; // per second, of the track
const MATRIX = u32(0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000);

/** How the frames are coded, from the decoderConfig that comes with the first one. */
function sampleEntry({ codec, description, colorSpace }, width, height) {
  const head = [u8(0, 0, 0, 0, 0, 0), u16(1), new Uint8Array(16), u16(width, height), u32(0x480000, 0x480000, 0), u16(1), new Uint8Array(32), u16(0x18, 0xffff)];
  const nclx = { bt709: 1, 'iec61966-2-1': 13, smpte170m: 6, bt470bg: 5, rgb: 0 };
  const c = colorSpace || {};
  const colour = [c.primaries, c.transfer, c.matrix].map((name) => nclx[name] ?? 2); // 2: not given
  const colr = box('colr', text('nclx'), u16(...colour), u8(c.fullRange ? 0x80 : 0));
  if (codec.startsWith('avc1')) {
    const d = description;
    const avcC = ArrayBuffer.isView(d) ? new Uint8Array(d.buffer, d.byteOffset, d.byteLength) : new Uint8Array(d);
    return box('avc1', ...head, box('avcC', avcC), colr);
  }
  const [, profile, level, depth] = codec.split('.').map(Number); // vp09.PP.LL.DD
  return box('vp09', ...head, full('vpcC', 1, 0, u8(profile, level, depth * 16 + 2 + (c.fullRange ? 1 : 0), ...colour), u16(0)), colr);
}

/**
 * chunks: [{ data: Uint8Array, timestamp: microseconds, key: boolean }] in the order the encoder gave them.
 * config: its decoderConfig. Returns the parts of the file, for new Blob().
 */
export function mp4File({ chunks, config, width, height, fps }) {
  const step = TICKS / fps;
  const n = chunks.length;
  const total = n * step;
  // Frames coded ahead of the ones shown before them: show all later, and start the picture later by as much.
  const shown = chunks.map((c, i) => Math.round((c.timestamp * fps) / 1e6) * step - i * step);
  const late = Math.max(0, ...shown.map((v) => -v));
  const offsets = shown.map((v) => v + late);
  const keys = chunks.flatMap((c, i) => (c.key ? [i + 1] : []));

  const ftyp = box('ftyp', text('isom'), u32(0x200), text('isomiso2mp41'));
  const size = chunks.reduce((sum, c) => sum + c.data.length, 0);
  if (size > 0xf0000000) throw new Error('the film is too large');
  const moov = (at) => box('moov',
    full('mvhd', 0, 0, u32(0, 0, TICKS, total, 0x10000), u16(0x100, 0), u32(0, 0), MATRIX, new Uint8Array(24), u32(2)),
    box('trak',
      full('tkhd', 0, 3, u32(0, 0, 1, 0, total, 0, 0), u16(0, 0, 0, 0), MATRIX, u32(width * 65536, height * 65536)),
      ...(late ? [box('edts', full('elst', 0, 0, u32(1, total, late, 0x10000)))] : []),
      box('mdia',
        full('mdhd', 0, 0, u32(0, 0, TICKS, total), u16(0x55c4, 0)),
        full('hdlr', 0, 0, u32(0), text('vide'), new Uint8Array(12), text('video\0')),
        box('minf',
          full('vmhd', 0, 1, u16(0, 0, 0, 0)),
          box('dinf', full('dref', 0, 0, u32(1), full('url ', 0, 1))),
          box('stbl',
            full('stsd', 0, 0, u32(1), sampleEntry(config, width, height)),
            full('stts', 0, 0, u32(1, n, step)),
            ...(late ? [full('ctts', 0, 0, u32(n, ...offsets.flatMap((o) => [1, o])))] : []),
            full('stss', 0, 0, u32(keys.length, ...keys)),
            full('stsc', 0, 0, u32(1, 1, n, 1)),
            full('stsz', 0, 0, u32(0, n, ...chunks.map((c) => c.data.length))),
            full('stco', 0, 0, u32(1, at)))))));
  // the index goes first, so that a player can start while it still loads
  const start = ftyp.length + moov(0).length + 8;
  return [ftyp, moov(start), u32(size + 8), text('mdat'), ...chunks.map((c) => c.data)];
}
