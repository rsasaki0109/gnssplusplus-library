// Vertical film of a drone between the towers of Nishi-Shinjuku, in the town of web/echo.html: signals reflected off the walls mislead the attitude that
// gnss multi-antenna finds; then the same flight again without those it finds to be reflected (--reflections drop). At the flight's own speed.
// Open index.html at 1.5 device pixels per CSS pixel. window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Flight, ways of the signals and attitudes come from make_data.py.
import { makeCityView } from '../../../web/js/cityview.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: { heads: [['ビルの谷間では', '衛星の電波が反射する'], ['反射にだまされて', '姿勢が64°ずれる'], ['反射を外すと', 'ずれは最大1.2°']], again: '同じ飛行をもう一度', tag: 'すべてシミュレーション・等倍速', kinds: ['全部の電波で計算', '反射を外して計算'], off: '姿勢のずれ',
    counts: ['まっすぐ', '反射', '外した'], key: ['機体 ＝ 本当の姿勢', '枠 ＝ 計算した姿勢'], end: ['別の街で200回飛ばして', '10°以上狂った回数'], times: '回', same: '香港とシンガポールの街での模擬飛行。アンテナ4本＋IMU', note: '実験的な機能。実際の街では未確認', city: '建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像' },
  en: { heads: [['Between towers,', 'signals bounce'], ['Fooled by them:', '64° off'], ['Leave them out:', '1.2° at most']], again: 'The same flight again', tag: 'All simulated, real time', kinds: ['Every signal used', 'Reflections left out'], off: 'Attitude error',
    counts: ['straight', 'reflected', 'left out'], key: ['drone = truth', 'frame = computed'], end: ['200 flights, new cities:', 'over 10° wrong'], times: '', same: 'Simulated in Hong Kong and Singapore. Four antennas and an IMU', note: 'Experimental. Not tried in a real city', city: 'Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up' },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif', PINK = '#ff6fb5', TEAL = '#3df0c0', TONES = ['#4fc3ff', '#ffab2e', '#ff5046'];
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
const D = await (await fetch('/data/city.json')).json(), scene = { ...D, step: D.t[1] - D.t[0] }, LEFT = new Map(Object.entries(D.left).map(([k, v]) => [k, new Set(v)]));

// Seconds of the film -> of the flight: with every signal, quickly back, once more without the reflections, then the numbers of other flights.
const [T0, BACK, AGAIN, END, LENGTH] = [14.2, 10.4, 11.2, 19.4, 24]; const T1 = T0 + BACK, T2 = 18.6;
const when = (s) => (s < BACK ? T0 + s : s < AGAIN ? mix(T1, T2, ease((s - BACK) / (AGAIN - BACK))) : T2 + Math.min(s, END) - AGAIN + 0.35 * Math.max(0, s - END));

const out = document.querySelector('#out'), canvas = document.querySelector('#scene'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d'), view = makeCityView(canvas, scene);
function write(words, x, y, size, { color = '#fff', weight = 700, align = 'left', alpha = 1, max = W - 120 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function box(x, y, w, h, r, color) { ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); }
function shade(y0, y1, stops) { const g = ctx.createLinearGradient(0, y0, 0, y1); stops.forEach(([k, a]) => g.addColorStop(k, `rgba(5,9,22,${a})`)); ctx.fillStyle = g; ctx.fillRect(0, y0, W, y1 - y0); }

/** The attitude found last at `t`: [rows of its rotation, degrees from the truth]. */
function computed(series, t) { const i = Math.max(0, series.t.findLastIndex((x) => x <= t + 1e-6)), j = Math.min(i + 1, series.t.length - 1), near = Math.abs(series.off[j] - series.off[i]) < 15 && t - series.t[i] > (series.t[j] - series.t[i]) / 2 ? j : i; return [series.R[near], series.off[near]]; }

function drawScene(s, t, drop) {
  const u = ease(s / 4.2), swing = 0.5 + 0.35 * Math.sin(0.33 * s - 0.9); view.look(mix(0.06, swing, u), mix(0.13, 0.3 + 0.05 * Math.sin(0.5 * s), u), mix(30, 1.95, u ** 0.5)); if (s > END) view.look(swing, mix(0.33, 0.5, ease((s - END) / 4)), mix(1.95, 7, ease((s - END) / 4)));
  const [R, off] = computed(drop ? D.drop : D.plain, t), counts = view.draw({ t, solved: s > 2.4 ? R : null, color: drop ? TEAL : PINK, left: drop ? LEFT : null }); ctx.drawImage(canvas, 0, 0, W, H); return [off, [counts.direct, counts.bounced, counts.cut]];
}
function chart(x, y, w, h, t, drop) {
  const [from, to] = [T0, T2 + END - AGAIN], X = (v) => x + (w * (v - from)) / (to - from), Y = (deg) => y + h - (h * Math.min(deg, 70)) / 70; for (const deg of [0, 30, 60]) { box(x, Y(deg), w, 2, 1, 'rgba(255,255,255,0.18)'); write(`${deg}°`, x - 14, Y(deg) + 9, 26, { align: 'right', weight: 600, color: 'rgba(255,255,255,0.65)' }); }
  for (const [series, color, until] of [[D.plain, PINK, drop ? T1 : t], [D.drop, TEAL, drop ? t : 0]]) { ctx.strokeStyle = color; ctx.lineWidth = 6; ctx.lineJoin = 'round'; ctx.beginPath(); let last = null; series.t.forEach((v, i) => { if (v < from || v > until) return; last = [X(v), Y(series.off[i])]; ctx.lineTo(...last); }); ctx.stroke(); if (last) { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(...last, 10, 0, 7); ctx.fill(); } }
}
const TURN = D.plain.t.find((t, i) => t > T0 && D.plain.off[i] > 30) - T0; // s of the film at which it goes wrong
function drawWords(s, t, drop, off, counts) {
  const there = ease((s - 2.4) / 0.5); shade(0, 620, [[0, 0.88], [0.55, 0.5], [1, 0]]); shade(1230, H, [[0, 0], [0.35, 0.74 * there], [1, mix(0.8, 0.95, there)]]);
  const last = ease((s - END) / 0.5), i = drop ? 2 : s < TURN + 0.15 ? 0 : 1, u = [1, ease((s - TURN - 0.15) / 0.3), ease((s - AGAIN) / 0.3)][i], color = drop ? TEAL : PINK; ctx.save(); ctx.globalAlpha = 1 - last;
  if (s > BACK && s < AGAIN) { write(`◀◀ ${TEXT.again}`, 60, 270, 84, { weight: 800 }); } else TEXT.heads[i].forEach((words, n) => write(words, 60, 200 + 118 * n + 22 * (1 - u), 100, { weight: 800, alpha: u, color: n ? ['#ffab2e', PINK, TEAL][i] : '#fff' }));
  write(TEXT.tag, 62, 384, 34, { weight: 600, color: 'rgba(255,255,255,0.85)' });
  ctx.globalAlpha *= there; TEXT.counts.forEach((words, k) => { const x = 60 + 326 * k; box(x, 1412, 296, 8, 4, TONES[k]); write(words, x, 1464, 34, { weight: 600, max: 200 }); write(`${counts[k]}`, x + 296, 1474, 64, { weight: 800, align: 'right' }); });
  box(60, 1532, 20, 20, 5, color); write(TEXT.kinds[drop ? 1 : 0], 94, 1555, 36, { weight: 700, max: 330 }); write(`${off.toFixed(off < 10 ? 1 : 0)}°`, 54, 1704, 150, { weight: 800, color: off > 10 ? '#ff8a80' : '#fff' }); write(TEXT.off, 60, 1756, 32, { weight: 600, color: 'rgba(255,255,255,0.8)' });
  chart(520, 1540, 490, 190, t, drop); write(TEXT.key.join('　'), 1010, 1790, 28, { align: 'right', weight: 600, color: 'rgba(255,255,255,0.8)', max: 560 }); ctx.restore();
  if (last > 0) {
    ctx.save(); ctx.globalAlpha = last; ctx.fillStyle = 'rgba(5,9,22,0.66)'; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, n) => write(words, 60, 330 + 122 * n, 98, { weight: 800 }));
    [[0, PINK, 74], [1, TEAL, 3]].forEach(([k, tone, n]) => { // of 200 flights: docs/multi_antenna_reflections_holdout.md
      const y = 610 + 350 * k; write(TEXT.kinds[k], 60, y, 48, { weight: 700 }); write(`${n}`, 60, y + 190, 190, { weight: 800, color: tone }); if (TEXT.times) write(TEXT.times, n > 9 ? 312 : 192, y + 186, 60, { weight: 700, color: tone });
      for (let j = 0; j < 200; j += 1) { ctx.globalAlpha = last * ease((s - END - 0.3 - 0.004 * j) / 0.2); box(420 + 30 * (j % 20), y + 26 + 20 * Math.floor(j / 20), 23, 13, 3, j < n ? tone : 'rgba(255,255,255,0.17)'); } ctx.globalAlpha = last; });
    write(TEXT.same, 60, 1310, 36, { weight: 600, color: 'rgba(255,255,255,0.9)', max: 960 }); write(TEXT.note, 60, 1366, 36, { weight: 600, color: 'rgba(255,255,255,0.9)', max: 960 }); write('github.com/rsasaki0109/gnssplusplus-library', 60, 1500, 40, { weight: 700, color: TEAL }); ctx.restore();
  }
  write(TEXT.city, 60, 1880, 24, { weight: 500, color: 'rgba(255,255,255,0.7)' });
}
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => { const s = n / FPS, t = when(s), drop = s >= AGAIN, [off, counts] = drawScene(s, t, drop); drawWords(s, t, drop, off, counts); return out.toDataURL('image/jpeg', 0.95); };
window.ready = true;
