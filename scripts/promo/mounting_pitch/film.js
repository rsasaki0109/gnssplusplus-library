// Film of `gnss fuse --attitude-mounting-pitch` finding the mounting pitch of the IMU on PPC-Dataset Tokyo run1.
// Every number comes from the two result files. Rendered by render.cjs; draws with the modules of web/.

import { buildDrive, parseAttitudeCsv, between } from '/web/js/attitude_data.js';
import { makeScene } from '/web/js/attitudeview.js';
import * as THREE from '/web/vendor/three/three.min.js';
import { parseSolution } from '/web/js/formats.js';
const get = async (n) => (await fetch(n)).text();
const csv = await get('/data/run1.att.csv');
const attitude = parseAttitudeCsv('a.csv', csv);
const rows = csv.trim().split('\n').slice(1).map((l) => l.split(',').map(Number));
const est = { v: rows.map((r) => r[10]), s: rows.map((r) => r[11]) };
// the estimate moves once a second: spread each step over the second after it
for (const k of ['v', 's']) { const raw = est[k]; est[k] = raw.map((_, i) => { const a = raw.slice(Math.max(0, i - 4), i + 1); return a.reduce((x, y) => x + y, 0) / a.length; }); }
const drive = buildDrive(attitude, parseSolution('run1.pos', await get('/data/run1.pos')));
const t0 = attitude.t[0];
const TRUE = attitude.mountPitch.value; const TIMES = 5; const RAD = Math.PI / 180;
const ORANGE = '#c2491d', TEAL = '#00897b', INK = '#26282b', SOFT = '#5d5f60', PAPER = '#fffdf8';
export const FPS = 30, END = 27;
const estAt = (t) => { const [i, j, u] = between(attitude.t, t0 + t); const m = (c) => c[i] + (c[j] - c[i]) * u; return [m(est.v), m(est.s)]; };
const ease = (x) => { const u = Math.min(1, Math.max(0, x)); return u * u * (3 - 2 * u); };
// film second -> drive second and speed of time
const B = 13.5, C = 19.5, FROM = 146.5, HILL = 2273.5;
const CLEN = C - B, GAIN = (205 - (FROM + B) - CLEN) / (CLEN / 2);
const when = (f) => {
  if (f < B) return [FROM + f, 1];
  if (f < C) { const x = (f - B) / CLEN; return [FROM + B + (f - B) + GAIN * CLEN * (x / 2 - Math.sin(2 * Math.PI * x) / (4 * Math.PI)), 1 + GAIN * Math.sin(Math.PI * x) ** 2]; }
  return [HILL + (f - C), 1];
};
const canvas = document.createElement('canvas');
canvas.style.cssText = 'width:100px;height:100px'; document.body.append(canvas);
const view = makeScene(canvas); view.setDrive(drive); view.setView('side');
const { car, camera } = view;
// ---- the sensor on the roof
const rig = new THREE.Group(); rig.position.set(-0.35, 1.68, 0); car.add(rig);
const lambert = (c) => new THREE.MeshLambertMaterial({ color: c });
const tilted = new THREE.Group(); tilted.rotation.z = TRUE * TIMES * RAD; rig.add(tilted);
const box = new THREE.Mesh(new THREE.BoxGeometry(0.62, 0.24, 0.5), lambert(0xe07a45)); box.castShadow = true; tilted.add(box);
const nose = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.12, 0.26), lambert(0x26282b)); nose.position.x = 0.32; tilted.add(nose);
const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.36, 20), lambert(0x5d5f60)); foot.position.set(0, -0.18, 0); rig.add(foot);
const basic = (c, o = 1) => new THREE.MeshBasicMaterial({ color: c, transparent: o < 1, opacity: o, side: THREE.DoubleSide, depthWrite: o === 1, fog: false });
const LONG = 3.3;
const bar = (color, len) => { const g = new THREE.CylinderGeometry(0.022, 0.022, len, 12); g.rotateZ(Math.PI / 2); g.translate(len / 2, 0, 0); return new THREE.Mesh(g, basic(color)); };
const travel = bar(TEAL, LONG); rig.add(travel);
const tip = new THREE.Mesh(new THREE.CylinderGeometry(0, 0.075, 0.24, 20).rotateZ(-Math.PI / 2).translate(LONG + 0.08, 0, 0), basic(TEAL)); rig.add(tip);
const guess = bar(ORANGE, LONG); rig.add(guess);
const fan = new THREE.Mesh(new THREE.BufferGeometry(), basic(ORANGE, 0.28)); rig.add(fan);
function setFan(v, s, L) {
  travel.scale.x = guess.scale.x = L / LONG; tip.position.x = L - LONG; guess.visible = s < 2.99;
  guess.rotation.z = v * TIMES * RAD;
  const n = 48, pos = [], index = [];
  pos.push(0, 0, 0);
  for (let i = 0; i <= n; i += 1) { const a = (v - s + (2 * s * i) / n) * TIMES * RAD; pos.push(L * Math.cos(a), L * Math.sin(a), 0); if (i) index.push(0, i, i + 1); }
  fan.geometry.dispose(); fan.geometry = new THREE.BufferGeometry();
  fan.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); fan.geometry.setIndex(index);
}
// ---- writing
const FONT = '"Noto Sans CJK JP","Noto Sans JP","IPAGothic",sans-serif';
let ctx;
const write = (text, x, y, size, { color = INK, weight = 500, align = 'left', max } = {}) => { ctx.font = `${weight} ${size}px Inter,${FONT}`; ctx.fillStyle = color; ctx.textAlign = align; ctx.fillText(text, x, y, max); };
const card = (x, y, w, h) => { ctx.save(); ctx.shadowColor = 'rgba(60,50,30,.16)'; ctx.shadowBlur = 24; ctx.shadowOffsetY = 6; ctx.fillStyle = PAPER; ctx.beginPath(); ctx.roundRect(x, y, w, h, 22); ctx.fill(); ctx.restore(); };
const signed = (v) => `${v < -0.05 ? '−' : v > 0.05 ? '+' : ''}${Math.abs(v).toFixed(1)}°`;
const TEXT = {
  ja: {
    a: ['車のセンサーは、少し傾いて付いている', '何度かは、まだ分からない'], b: ['走り出すと、進む向きと比べて角度が絞られる', ''],
    c: ['走るほど、確かになっていく', ''], d: ['約35分後の坂道', '取り付け角を引くと、車体の傾きになる'],
    seconds: (n) => `${n}秒`, start: '走り出し', body: '車体の向き', travel: '車の進む向き', sensor: 'センサーの向き', unknown: 'センサーの向き ？', ask: '？', rate: (n) => `${n}倍速`,
    mount: 'センサーの取り付け角', speed: (v) => `時速 ${v} km`, slow: (v) => `時速 ${v} km（18 km から使う）`, parked: '停車中',
    sum: ['センサーの傾き', '取り付け角', '車体の傾き'],
    model: '図の取り付け角は5倍に強調。センサーの大きさと位置は模型。', data: 'データ: PPC-Dataset 東京 run1（© 2025 Taro Suzuki、MIT）を libgnss++ で計算',
  },
  en: {
    a: ['The sensor sits at an angle on the car', 'How much is not known yet'], b: ['The direction of travel gives it away', ''],
    c: ['The longer it drives, the surer the angle', ''], d: ['A slope, about 35 minutes later', 'Without the mounting angle: the tilt of the car'],
    seconds: (n) => `${n} s`, start: 'drives off', body: 'car', travel: 'direction of travel', sensor: 'sensor', unknown: 'sensor ?', ask: '?', rate: (n) => `${n}× speed`,
    mount: 'Mounting angle of the sensor', speed: (v) => `${v} km/h`, slow: (v) => `${v} km/h (used from 18)`, parked: 'parked',
    sum: ['Tilt of the sensor', 'Mounting angle', 'Tilt of the car'],
    model: 'Mounting angle drawn 5 times larger; size and place of the sensor are made up. ', data: 'Data: PPC-Dataset Tokyo run1 (© 2025 Taro Suzuki, MIT), solved with libgnss++',
  },
}[new URLSearchParams(window.location.search).get('lang') || 'ja'];
const CAPTIONS = [[0, 3.6, TEXT.a], [3.6, B, TEXT.b], [B, C, TEXT.c], [C, 99, TEXT.d]];
function chart(x, y, w, h, t) {
  const [a, b, lo, hi] = [FROM, 205, -3.4, 5.2];
  const X = (q) => x + 52 + ((q - a) / (b - a)) * (w - 60); const Y = (v) => y + h - 30 - ((v - lo) / (hi - lo)) * (h - 40);
  for (const v of [-3, 0, 3]) { ctx.strokeStyle = '#e3dfd6'; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(X(a), Y(v)); ctx.lineTo(X(b), Y(v)); ctx.stroke(); write(`${v < 0 ? '−3' : v}°`, x + 42, Y(v) + 8, 22, { color: SOFT, align: 'right' }); }
  for (const q of [160, 180, 200]) write(TEXT.seconds(q - 150), X(q), y + h, 22, { color: SOFT, align: 'center' });
  write(TEXT.start, X(150), y + h, 22, { color: SOFT, align: 'center' });
  const top = [], low = [], mid = [];
  for (let i = 0; i < attitude.n; i += 1) { const q = attitude.t[i] - t0; if (q < a || q > t) continue; top.push([X(q), Y(est.v[i] + est.s[i])]); low.push([X(q), Y(est.v[i] - est.s[i])]); mid.push([X(q), Y(est.v[i])]); }
  if (!mid.length) return;
  const [v, s] = estAt(t); top.push([X(t), Y(v + s)]); low.push([X(t), Y(v - s)]); mid.push([X(t), Y(v)]);
  ctx.globalAlpha = 0.25; ctx.fillStyle = ORANGE; ctx.beginPath(); for (const p of [...top, ...low.reverse()]) ctx.lineTo(...p); ctx.fill(); ctx.globalAlpha = 1;
  ctx.strokeStyle = ORANGE; ctx.lineWidth = 4; ctx.lineJoin = 'round'; ctx.beginPath(); for (const p of mid) ctx.lineTo(...p); ctx.stroke();
  ctx.fillStyle = ORANGE; ctx.beginPath(); ctx.arc(X(t), Y(v), 8, 0, 7); ctx.fill();
}
let acc, actx;
export function frame(i, W, H) {
  const f = i / FPS; const tall = H > W;
  const out = document.querySelector('#c'); if (out.width !== W || out.height !== H) { out.width = W; out.height = H; acc = new OffscreenCanvas(W, H); actx = acc.getContext('2d'); }
  ctx = out.getContext('2d');
  const [t, rate] = when(f); const [v, s] = estAt(t); const hill = f >= C;
  const L = tall ? 2.15 : LONG; setFan(v, s, L);
  const cardH = tall ? 520 : 290;
  const orbit = hill ? 78 - 1.2 * (f - C) : 77 - 17 * ease(f / 9);
  Object.assign(view.view, { az: orbit, el: hill ? 8 : 9 + 4 * ease(f / 9), dist: tall ? 8.2 : 10.8 });
  const n = rate > 2 ? Math.min(8, Math.ceil(rate)) : 1;
  let shot;
  for (let k = 0; k < n; k += 1) {
    const q = t0 + when(f + (n > 1 ? (k / n) / FPS : 0))[0];
    const st = drive.at(q);
    view.draw(st, drive.calmYaw(q), [], { size: [W, H], top: tall ? 330 : 200, right: 0, bottom: cardH + 40 });
    actx.globalAlpha = 1 / (k + 1); actx.drawImage(canvas, 0, 0); shot = st;
  }
  ctx.drawImage(acc, 0, 0);
  const at = drive.at(t0 + t);
  // names of the lines, at their tips
  const place = (angle, r) => { const p = new THREE.Vector3(r * Math.cos(angle * RAD), r * Math.sin(angle * RAD), 0).add(rig.position).applyMatrix4(car.matrix).project(camera); return [(p.x + 1) / 2 * W, (1 - p.y) / 2 * H]; };
  const size = tall ? 34 : 32;
  const tag = (text, [x, y], color, dy) => { ctx.font = `700 ${size}px Inter,${FONT}`; const w = ctx.measureText(text).width; const px = Math.min(W - w / 2 - 40, Math.max(w / 2 + 40, x)); ctx.fillStyle = 'rgba(255,253,248,.88)'; ctx.beginPath(); ctx.roundRect(px - w / 2 - 14, y + dy - size, w + 28, size * 1.45, 10); ctx.fill(); write(text, px, y + dy, size, { color, weight: 700, align: 'center' }); };
  const known = s < 2.99;
  tag(hill ? TEXT.body : TEXT.travel, place(0, L + 0.2), TEAL, 74);
  tag(known ? TEXT.sensor : TEXT.unknown, place((v + s) * TIMES, L), ORANGE, -34);
  // caption
  const [from, to, lines] = CAPTIONS.find((c) => f >= c[0] && f < c[1]);
  ctx.globalAlpha = Math.min(ease((f - from) / 0.4), to > 90 ? 1 : ease((to - f) / 0.3)); if (f < 0.4) ctx.globalAlpha = 1;
  const big = tall ? 50 : 56;
  write(lines[0], tall ? W / 2 : 70, tall ? 150 : 110, big, { weight: 700, align: tall ? 'center' : 'left', max: W - 80 });
  if (lines[1]) write(lines[1], tall ? W / 2 : 70, tall ? 222 : 176, tall ? 40 : 40, { color: SOFT, align: tall ? 'center' : 'left', max: W - 80 });
  ctx.globalAlpha = 1;
  if (rate > 1.5) write(TEXT.rate(Math.round(rate)), W - 60, tall ? 300 : 100, 38, { align: 'right', color: SOFT, weight: 700 });
  // card
  { const g = ctx.createLinearGradient(0, H - 130, 0, H - 60); g.addColorStop(0, 'rgba(230,225,215,0)'); g.addColorStop(1, 'rgba(230,225,215,.86)'); ctx.fillStyle = g; ctx.fillRect(0, H - 130, W, 62); }
  const [x, y, w] = [40, H - cardH - 74, W - 80]; card(x, y, w, cardH);
  const kmh = at.speed.toFixed(0);
  const pace = known ? TEXT.speed(kmh) : at.speed > 1 ? TEXT.slow(kmh) : TEXT.parked;
  if (!hill) {
    const nw = tall ? w - 80 : 480;
    write(TEXT.mount, x + 40, y + 58, 32, { color: SOFT });
    if (known) { write(signed(v), x + 40, y + 168, 104, { weight: 700, color: ORANGE }); write(`±${s.toFixed(1)}°`, x + (tall ? 330 : 330), y + 168, 52, { color: SOFT, weight: 700 }); }
    else write(TEXT.ask, x + 40, y + 168, 104, { weight: 700, color: ORANGE });
    if (!tall) write(pace, x + 40, y + 240, 32, { color: SOFT });
    else write(pace, x + w - 40, y + 58, 30, { color: SOFT, align: 'right' });
    if (tall) chart(x + 30, y + 205, w - 70, 285, t); else chart(x + nw + 90, y + 28, w - nw - 130, 236, t);
  } else {
    const items = [[TEXT.sum[0], signed(at.pitch), INK], [TEXT.sum[1], signed(v), ORANGE], [TEXT.sum[2], signed(Number(at.pitch.toFixed(1)) - Number(v.toFixed(1))), TEAL]];
    if (tall) items.forEach(([name, val, c], k) => { const yy = y + 130 + k * 155; write(`${['', '− ', '＝ '][k]}${name}`, x + 50, yy, 44, { color: SOFT }); write(val, x + w - 50, yy + 12, 112, { weight: 700, color: c, align: 'right' }); });
    else items.forEach(([name, val, c], k) => { const cx = x + w * (0.17 + 0.33 * k); write(name, cx, y + 76, 36, { color: SOFT, align: 'center' }); write(val, cx, y + 208, 124, { weight: 700, color: c, align: 'center' }); if (k) write(['', '−', '＝'][k], x + w * (0.335 + 0.33 * (k - 1)), y + 196, 84, { color: SOFT, align: 'center' }); });
  }
  const { model: foot1, data: foot2 } = TEXT;
  ctx.fillStyle = 'rgba(230,225,215,.86)'; ctx.fillRect(0, H - 74 + 6, W, 74);
  if (tall) { write(foot1, W / 2, H - 42, 22, { color: SOFT, align: 'center' }); write(foot2, W / 2, H - 12, 22, { color: SOFT, align: 'center' }); }
  else write(`${foot1}${foot2}`, W / 2, H - 26, 23, { color: SOFT, align: 'center', max: W - 80 });
  // cut to the hill through the paper colour
  const veil = Math.max(0, 1 - Math.abs(f - C) / 0.35); if (veil) { ctx.globalAlpha = veil; ctx.fillStyle = '#e6e1d7'; ctx.fillRect(0, 0, W, H); ctx.globalAlpha = 1; }
  return out.toDataURL('image/jpeg', 0.95);
}
window.frame = frame;
window.ready = true;
