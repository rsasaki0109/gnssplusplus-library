// Vertical film about web/drone.html: the simulated flight, the real recording on the turning platform, the page itself.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every number comes from the CSVs, see render.cjs.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { between } from '../../../web/js/attitude_data.js';
import { angleBetween, received, rotation, SATELLITES } from '../../../web/js/attitude_search.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS, makeDroneView } from '../../../web/js/droneview.js';
import { attitudeAt, DRONE_SAMPLE, errorSummary, headingChange, median, parseFlight, STILL_S, TURN_SAMPLE } from '../../../web/js/flight_data.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    a: ['アンテナだけで、', 'ドローンの傾きが分かる'], aTag: 'シミュレーション', aSub: ['機体は本当の姿勢。緑の枠が、', '4つのアンテナの電波から計算した姿勢'], roll: '左右の傾き', pitch: '前後の傾き', heading: '向き', error: (e) => `誤差 ${e}° 以内`, share: '95%の時間で（シミュレーションの40秒間）',
    b: ['実際の電波でも計算', '台を約90°回すと？'], bTag: '実際の記録・3.5倍速', turned: '計算した回転の角度', bNote: ['アンテナ5つ、モスクワで記録。本当の角度の記録はない', '台の絵は想像。灰色は姿勢が決まらず、前後をつないだ区間'], credit: 'Data: F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761, CC BY 4.0（短縮・間引き）',
    c: ['ブラウザで、', '自分のデータも計算できる'], cSub: ['アンテナごとの観測データ（RINEX）と位置を入れる', 'ファイルは外に送らない'], north: '北', town: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像',
  },
  en: {
    a: ['A drone’s tilt,', 'from its antennas alone'], aTag: 'Simulation', aSub: ['The drone shows the true attitude, the green frame', 'the one computed from the signals at four antennas'], roll: 'Roll', pitch: 'Pitch', heading: 'Heading', error: (e) => `Within ${e}°`, share: 'for 95% of the time (simulated flight, 40 s)',
    b: ['With real signals, too', 'A platform turned by about 90°'], bTag: 'Real recording · 3.5× speed', turned: 'Turn computed from the signals', bNote: ['Five antennas, recorded in Moscow. The true angle was not recorded', 'The look of the platform is made up. Grey: no attitude, joined across'], credit: 'Data: F. Kapralov, A. Kozlov, Sensors 2025, 25(21):6761, CC BY 4.0 (cut, thinned out)',
    c: ['Compute your own data', 'in the browser'], cSub: ['Add the RINEX file and the place of every antenna', 'Your files are not sent anywhere'], north: 'N', town: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30]; const [PAPER, INK, MUTED, TEAL, RED] = ['#f1ede5', '#25282c', '#6a6862', '#00796c', '#c2491d'];
const FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)); const ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }; const mix = (a, b, u) => a + (b - a) * u;
const [A_END, B_END] = [7.2, 14.8]; const FADE = 0.5; const FLIGHT_FROM = 12.9; // s
const TURN = { from: 8, to: 29, rate: 3.5, begin: A_END + 0.3 };
const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');

const load = async (name) => parseFlight(name, await (await fetch(`/data/${name}`)).text());
const picture = async (name) => { const image = new Image(); image.src = `/data/${name}`; await image.decode(); return image; };
const [flight, turn, truth, page] = [await load('flight.csv'), await load('turn.csv'), parseFlight('truth', await (await fetch('/tests/fixtures/multi_antenna_flight/truth.csv')).text()), await picture(`page_${lang}.png`)];
const p95 = errorSummary(flight, truth).p95.toFixed(1), turned = Math.abs(headingChange(turn));

// ---------------------------------------------------------------- text
function write(text, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 2 * 70 } = {}) {
  ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.textBaseline = 'alphabetic'; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(text).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(text, x, y); ctx.restore();
}
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(text, y, color) { ctx.font = `700 34px ${FONT}`; const w = ctx.measureText(text).width + 56; panel(70, y, w, 62, 31, color, 0); write(text, 98, y + 43, 34, { color: '#fff' }); }
function heading(lines, tagText, color) {
  const g = ctx.createLinearGradient(0, 0, 0, 640); g.addColorStop(0, 'rgba(241,237,229,0.97)'); g.addColorStop(0.7, 'rgba(241,237,229,0.95)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 640);
  lines.forEach((line, i) => write(line, 70, 250 + 104 * i, 84, { weight: 800 })); if (tagText) tag(tagText, 400, color);
}
const signed = (v) => `${v < -0.5 ? '−' : v >= 0.5 ? '+' : ''}${Math.abs(v).toFixed(0)}°`;

// ---------------------------------------------------------------- the flight
const scene = document.querySelector('#scene'); const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json(), drone = makeDroneView(scene, { label: 2, town: { buildings } }); drone.setPlaces(DRONE_SAMPLE.antennas.map((a) => a.place));
function drawFlight(s) {
  const t = truth.t[0] + FLIGHT_FROM + s, real = attitudeAt(truth, t), solved = attitudeAt(flight, t);
  drone.view.az = 196 - 5 * s; drone.view.el = 19 + 3 * Math.sin(s / 2.4); drone.view.dist = mix(2.0, 2.2, ease(s / 2.5));
  drone.setFits(solved ? [{ R: solved.R }] : [], Boolean(solved));
  drone.draw({ R: real.R, used: SATELLITES.map((_, n) => n).filter((n) => received(real.R, SATELLITES[n].dir)), wave: null, shift: 0.07 * s, spin: 34 * s, seconds: s }); ctx.drawImage(scene, 0, 0, W, H);
  heading(TEXT.a, TEXT.aTag, RED);
  panel(50, 1330, W - 100, 440, 44, 'rgba(255,254,250,0.95)');
  TEXT.aSub.forEach((line, i) => write(line, 100, 1396 + 46 * i, 33, { weight: 500, color: MUTED, max: W - 200 }));
  ['roll', 'pitch', 'heading'].forEach((key, i) => { const x = 100 + 300 * i; write(TEXT[key], x, 1520, 32, { weight: 600, color: MUTED }); write(solved ? (key === 'heading' ? `${Math.round(solved.heading) % 360}°` : signed(solved[key])) : '–', x, 1606, 88, { weight: 800, color: TEAL }); });
  const show = ease((s - 1.2) / 0.5); if (show) { write(TEXT.error(p95), 100, 1700, 52, { weight: 800, alpha: show }); write(TEXT.share, W - 100, 1698, 28, { weight: 500, color: MUTED, align: 'right', alpha: show, max: 500 }); }
  ctx.fillStyle = 'rgba(241,237,229,0.9)'; ctx.fillRect(0, 1842, W, 78); write(TEXT.town, 60, 1890, 24, { weight: 500, color: MUTED, max: W - 120 });
}

// ---------------------------------------------------------------- the platform
const gl = document.createElement('canvas'); const renderer = new THREE.WebGLRenderer({ canvas: gl, antialias: true, preserveDrawingBuffer: true }); renderer.setPixelRatio(1); renderer.setSize(W, H, false); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const world = new THREE.Scene(); world.background = new THREE.Color(0xe9e4d9); world.fog = new THREE.Fog(0xe9e4d9, 5, 14); world.add(new THREE.HemisphereLight(0xffffff, 0xcfc8bd, 1.6));
const sun = new THREE.DirectionalLight(0xfff1dc, 1.75); sun.position.set(-1.6, 4.8, 1.2); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096); Object.assign(sun.shadow.camera, { left: -1.6, right: 1.6, top: 1.6, bottom: -1.6, near: 1, far: 9 }); sun.shadow.bias = -0.0005; sun.shadow.normalBias = 0.004; world.add(sun, sun.target);
const solid = (color) => new THREE.MeshStandardMaterial({ color, roughness: 0.9 });
const add = (shape, material, to, [x, y, z] = [0, 0, 0]) => { const m = new THREE.Mesh(shape, material); m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; to.add(m); return m; };
const ground = add(new THREE.PlaneGeometry(60, 60), new THREE.MeshLambertMaterial({ color: 0xe9e4d9 }), world, [0, -0.62, 0]); ground.rotation.x = -Math.PI / 2;
const DIAL = 1400; const face = document.createElement('canvas'); face.width = DIAL; face.height = DIAL; const paper = new THREE.CanvasTexture(face); paper.colorSpace = 'srgb'; paper.anisotropy = 8;
add(new THREE.CylinderGeometry(0.98, 0.98, 0.03, 160), solid(0xfbfaf6), world, [0, -0.6, 0]); const dial = add(new THREE.CircleGeometry(0.96, 160), new THREE.MeshLambertMaterial({ map: paper }), world, [0, -0.582, 0]); dial.rotation.x = -Math.PI / 2; dial.castShadow = false;
add(new THREE.CylinderGeometry(0.035, 0.05, 0.48, 48), solid(0x2e3134), world, [0, -0.34, 0]); add(new THREE.CylinderGeometry(0.13, 0.13, 0.02, 64), solid(0xb9bec2), world, [0, -0.1, 0]);
const board = new THREE.Group(); board.matrixAutoUpdate = false; world.add(board);
const mid = [0.4388, -0.1575]; const wood = [0xcfa36c, 0xc6985f, 0xd3a974];
wood.forEach((color, i) => add(new THREE.BoxGeometry(1.02, 0.028, 0.148), solid(color), board, [0, -0.075, (i - 1) * 0.15])); for (const x of [-0.36, 0.36]) add(new THREE.BoxGeometry(0.06, 0.02, 0.44), solid(0xa97c48), board, [x, -0.098, 0]);
const hubs = TURN_SAMPLE.antennas.map(({ place: [x, y, z] }) => [x - mid[0], z, -(y - mid[1])]);
hubs.forEach(([x, y, z], i) => {
  const foot = y + 0.061; add(new THREE.CylinderGeometry(0.008, 0.008, foot, 24), solid(0xb9bec2), board, [x, y - foot / 2, z]); add(new THREE.CylinderGeometry(0.066, 0.066, 0.006, 64), solid(0xb9bec2), board, [x, y - 0.018, z]); add(new THREE.CylinderGeometry(0.052, 0.056, 0.014, 64), solid(ANTENNA_COLORS[i]), board, [x, y - 0.008, z]);
  add(new THREE.SphereGeometry(0.05, 48, 24, 0, 2 * Math.PI, 0, Math.PI / 2), solid(0xfbfaf6), board, [x, y - 0.001, z]).scale.set(1, 0.5, 1);
});
const camera = new THREE.PerspectiveCamera(34, W / H, 0.05, 60);
/** The attitude at `t`; `held`: no answer there, drawn between the two neighbours. */
function platform(t) { const state = attitudeAt(turn, t); if (state) return { ...state, held: false }; const [i, j, u] = between(turn.t, t); const [r, p, h] = ['roll', 'pitch', 'heading'].map((k) => mix(turn[k][i], turn[k][j], u)); return { R: rotation(r, p, h), heading: h, held: true }; }
const first = median(turn.heading.filter((_, i) => turn.t[i] <= turn.t[0] + STILL_S));
function drawDial(now) {
  const c = face.getContext('2d'); const m = DIAL / 2; c.setTransform(1, 0, 0, 1, 0, 0); c.fillStyle = '#fbfaf6'; c.fillRect(0, 0, DIAL, DIAL); c.translate(m, m); const at = (h) => ((h - 90) * Math.PI) / 180;
  const [inner, outer] = [m * 0.56, m * 0.83]; const wedge = (from, to, color) => { c.fillStyle = color; c.beginPath(); c.arc(0, 0, outer, at(from), at(to)); c.arc(0, 0, inner, at(to), at(from), true); c.fill(); };
  const end = platform(now).heading; if (end > first + 0.3) wedge(first, end, '#0f9c8c');
  for (let t = turn.t[0]; t < now; t += 0.1) { const [a, b] = [platform(t), platform(Math.min(now, t + 0.1))]; if (a.held && b.heading > a.heading) wedge(a.heading, b.heading, '#8f8c85'); }
  for (let h = 0; h < 360; h += 10) { c.strokeStyle = h % 90 ? '#8b8a86' : INK; c.lineWidth = h % 30 ? 3 : 6; const a = at(h); c.beginPath(); c.moveTo(m * 0.86 * Math.cos(a), m * 0.86 * Math.sin(a)); c.lineTo(m * 0.93 * Math.cos(a), m * 0.93 * Math.sin(a)); c.stroke(); }
  c.fillStyle = INK; c.font = `800 74px ${FONT}`; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(TEXT.north, 0, -m * 0.73);
  for (const [h, dash] of [[first, []], [end, []]]) { c.setLineDash(dash); c.strokeStyle = '#00695e'; c.lineWidth = 8; const a = at(h); c.beginPath(); c.moveTo(0, 0); c.lineTo(outer * Math.cos(a), outer * Math.sin(a)); c.stroke(); } paper.needsUpdate = true;
}
function drawTurn(s) {
  const now = turn.t[0] + clamp(TURN.from + Math.max(0, s - (TURN.begin - A_END)) * TURN.rate, 0, TURN.to), pose = platform(now), done = now >= turn.t[0] + TURN.to - 1e-6;
  placeDrone(board, pose.R, new THREE.Vector3(0, 0, 0)); drawDial(now);
  const [a, e, d] = [((146 - 4 * s) * Math.PI) / 180, (mix(33, 43, ease(s / 6)) * Math.PI) / 180, mix(5.0, 5.7, ease(s / 6))]; const look = new THREE.Vector3(0, -0.5, 0); camera.position.copy(look).add(new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(d)); camera.lookAt(look); renderer.render(world, camera); ctx.drawImage(gl, 0, 0);
  heading(TEXT.b, TEXT.bTag, TEAL);
  panel(50, 1330, W - 100, 440, 44, 'rgba(255,254,250,0.95)'); write(TEXT.turned, 100, 1404, 36, { weight: 600, color: MUTED });
  const angle = clamp(pose.heading - first, 0, 360); write(done ? `${turned.toFixed(1)}°` : `${angle.toFixed(0)}°`, 100, 1556, 150, { weight: 800, color: pose.held ? '#9c998f' : TEAL });
  TEXT.bNote.forEach((line, i) => write(line, 100, 1626 + 42 * i, 29, { weight: 500, color: MUTED, max: W - 200 })); write(TEXT.credit, 100, 1732, 21, { weight: 500, color: MUTED, max: W - 200 });
}

// ---------------------------------------------------------------- the page
function drawPage(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.c.forEach((line, i) => write(line, 70, 250 + 104 * i, 84, { weight: 800 })); TEXT.cSub.forEach((line, i) => write(line, 70, 430 + 50 * i, 36, { weight: 500, color: MUTED }));
  const [x, w, y, h] = [215, 650, 540, 1050], tall = (page.height * w) / page.width, rise = 60 * (1 - ease(s / 0.6)); const scroll = (tall - h) * ease((s - 1.1) / 3.2);
  panel(x - 18, y - 18 + rise, w + 36, h + 36, 62, '#25282c', 0.3); ctx.save(); ctx.beginPath(); ctx.roundRect(x, y + rise, w, h, 46); ctx.clip(); ctx.drawImage(page, x, y + rise - scroll, w, tall); ctx.restore();
  panel(70, 1650, W - 140, 134, 40, TEAL, 0.2); write('rsasaki0109.github.io', W / 2, 1708, 44, { color: '#fff', align: 'center' }); write('/gnssplusplus-library/app/drone.html', W / 2, 1760, 40, { color: '#fff', align: 'center', max: W - 200 });
}

/** The scenes; the next one pushes the last one out to the left. */
const SCENES = [[0, drawFlight], [A_END, drawTurn], [B_END, drawPage]];
window.frames = Math.round(20.4 * FPS);
window.frame = (n) => {
  const s = n / FPS, k = SCENES.findLastIndex(([from]) => s >= from - FADE / 2); const [from, draw] = SCENES[k]; const u = from ? ease((s - from + FADE / 2) / FADE) : 1;
  if (u >= 1) draw(Math.max(0, s - from));
  else {
    const both = [[SCENES[k - 1][1], s - SCENES[k - 1][0]], [draw, Math.max(0, s - from)]].map(([scene, at]) => { scene(at); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; });
    ctx.drawImage(both[0], -u * W, 0); ctx.drawImage(both[1], (1 - u) * W, 0);
  }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { p95, turned, worst: Math.max(...Array.from({ length: 200 }, (_, i) => { const t = truth.t[0] + FLIGHT_FROM + (i * A_END) / 200, [a, b] = [attitudeAt(truth, t), attitudeAt(flight, t)]; return b ? angleBetween(a.R, b.R) : 0; })) };
window.ready = true;
