// Vertical film about the antenna phase map (gnss multi-antenna --antenna-map-out, --antenna-map): signals reflected by the vehicle,
// the map growing from one simulated flight, and another flight solved without and with it.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. Every pattern, hit and number comes from make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { makeCityscape } from '../../../web/js/cityscape.js';
import { makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { makeBeam, stand, whirl } from '../antenna_layout/stage.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['機体で反射した電波が', '姿勢を狂わせる'], ['1回飛ぶと', '反射の模様が見える'], ['覚えて消すと', 'ずれが約 1/3']], tag: 'シミュレーション',
    direct: 'まっすぐ届く電波', bounced: '機体で反射した電波', face: '橙の面 ＝ 模擬の反射面', now: '計算した姿勢のずれ', alone: 'アンテナ4本だけ・IMUなし', recorded: (s) => `飛行の記録 ${s} 秒`, fast: '早回し',
    legend: 'アンテナごとに電波に足される距離', legend2: '4本の平均との差。凹凸は強調', shorter: '短い', longer: '長い', trail: '黒い点 ＝ 機体から見た衛星',
    town: '背景の街は計算と無関係。建物の形と高さ：国土交通省 PLATEAU（新宿区）を加工、CC BY 4.0。窓・道路・車・木と周囲の街は想像', without: '補正なし', with: '補正あり', split: '別の飛行・3倍速。計算した姿勢で50 m先の的を狙う', within: '姿勢のずれ（95 %がこれ以内）',
    end: ['機体の反射を', '覚えて、消す'], clean: '反射がない場合', bars: '姿勢のずれ（12機の模擬飛行、95 %）', real: '本物の電波では、効果はまだ小さい', reals: ['板に載せたアンテナの録音で、ロールの食い違い 2.2° → 1.4°', '本物のドローンではまだ試していない'],
    cmd: ['$ gnss multi-antenna … --antenna-map-out map.csv', '$ gnss multi-antenna-live … --antenna-map map.csv'], repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['Signals off the frame', 'spoil the attitude'], ['One flight', 'shows their pattern'], ['Take it out:', 'about 1/3 the error']], tag: 'Simulated',
    direct: 'straight there', bounced: 'off the vehicle', face: 'orange: reflecting faces, simulated', now: 'Error of the computed attitude', alone: 'four antennas, no IMU', recorded: (s) => `${s} s of flight recorded`, fast: 'sped up',
    legend: 'Distance added to the signal at each antenna', legend2: 'Against the mean of the four, relief exaggerated', shorter: 'shorter', longer: 'longer', trail: 'Dots: satellites',
    town: 'The town is only a background. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0. Windows, streets, cars, trees and the town around are made up', without: 'Without the map', with: 'With the map', split: 'Another flight, 3x speed. Aiming at a target 50 m away', within: 'Attitude error (95 % within)',
    end: ['Learn what the', 'vehicle adds'], clean: 'No reflections', bars: 'Attitude error (12 simulated vehicles, 95 %)', real: 'On real signals it helps less so far', reals: ['Antennas on a board: roll disagreement 2.2° to 1.4°', 'Not tried on a real drone yet'],
    cmd: ['$ gnss multi-antenna … --antenna-map-out map.csv', '$ gnss multi-antenna-live … --antenna-map map.csv'], repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;
// The vendored three.js does not name these two.
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor;
const D = await (await fetch('/data/map.json')).json();
const CUTS = [0, 3.7, 11.3], END = 16, LENGTH = 20.5, FADE = 0.5, FROM = [8, 0, 8], SPEED = 3, FAR = 50, BOARD = 3.4, FULL_MM = 6;

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140, to = ctx } = {}) { to.save(); to.globalAlpha *= alpha; to.textAlign = align; to.fillStyle = color; to.font = `${weight} ${size}px ${FONT}`; const w = to.measureText(words).width; if (w > max) to.font = `${weight} ${(size * max) / w}px ${FONT}`; to.fillText(words, x, y); to.restore(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; panel(x, y, w, 58, 29, color, 0); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }
function line(points, width, color) { ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); }
function dot([x, y], r, color) { ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(x, y, r + 3, 0, 7); ctx.fill(); ctx.fillStyle = color; ctx.beginPath(); ctx.arc(x, y, r, 0, 7); ctx.fill(); }
const credit = () => { ctx.fillStyle = 'rgba(241,237,229,0.9)'; ctx.fillRect(0, 1850, W, 70); write(TEXT.town, 60, 1893, 24, { weight: 500, color: MUTED, max: W - 120 }); };

// ---------------------------------------------------------------- scene: x east, y up, z south
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(38, W / H, 0.2, 3000);
const { buildings } = await (await fetch('/tests/fixtures/multi_antenna_city/scene.json')).json();
const ROOF = [132, -56, 86], RISE = 8.5; // the target stands on this roof (east, north, up): nothing is between it and the drone to its south
const HIGH_UP = new THREE.Vector3(49, 225, 327), AIM = new THREE.Vector3(ROOF[0], ROOF[2] + RISE, -ROOF[1]), HOME = AIM.clone().add(new THREE.Vector3(0, 0, FAR)); // the first two parts are above every roof
const face = document.createElement('canvas'); face.width = face.height = 1024; const draw = face.getContext('2d'), skin = new THREE.CanvasTexture(face); skin.colorSpace = 'srgb'; skin.anisotropy = 8;
const board = new THREE.Mesh(new THREE.CircleGeometry(BOARD, 96), new THREE.MeshBasicMaterial({ map: skin, color: '#e4e2dc', fog: false })); board.position.copy(AIM); scene.add(board); stand(scene, AIM, BOARD, RISE);
const town = makeCityscape(renderer, scene, buildings, Array.from({ length: 22 }, (_, i) => (i < 11 ? HOME : HIGH_UP)).map((p) => [p.x, -p.z, p.y]));
const fill = new THREE.DirectionalLight(0xffffff, 0.55); scene.add(fill, fill.target); // from the viewer, for the side in the shade
const drone = makeDetailedDrone(D.places, ANTENNA_COLORS), discs = whirl(drone); drone.group.traverse((o) => { o.receiveShadow = false; }); scene.add(drone.group); const shine = makeBeam(scene, camera);
const veil = new THREE.Mesh(new THREE.PlaneGeometry(60, 60), new THREE.MeshBasicMaterial({ color: '#efece4', transparent: true, fog: false, depthWrite: false })); veil.renderOrder = -1; scene.add(veil); // quiets the town behind the domes

// The plane that reflects below each antenna in the simulation, a piece of it.
const faces = D.places.map((p, k) => {
  const [n, h] = [D.normal[k], D.depth[k]], g = new THREE.Group(), up = new THREE.Vector3(n[0], n[2], -n[1]), flat = (shape, opacity) => { const m = new THREE.Mesh(shape, new THREE.MeshBasicMaterial({ color: '#f0641e', transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false })); m.renderOrder = 1; g.add(m); };
  flat(new THREE.CircleGeometry(0.125, 64), 0.42); { const rim = new THREE.CylinderGeometry(0.125, 0.125, 0.0022, 96, 1, true); rim.rotateX(Math.PI / 2); flat(rim, 0.95); } g.position.set(p[0], p[2], -p[1]).addScaledVector(up, -h); g.quaternion.copy(new Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), up)); drone.group.add(g); return g;
});
/** Flat lines in the scene, equally wide on the screen: `add(points, width in px, colour, opacity)`. What is behind the drone is hidden, but for a trace of it. */
const strokes = [[true, 1], [false, 0.16]].map(([depthTest, k]) => { const m = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, depthTest, side: THREE.DoubleSide, fog: false })); m.userData.k = k; m.frustumCulled = false; m.renderOrder = 3; scene.add(m); return m; });
function lines() {
  const [pos, col] = [[], []]; return {
    add(points, px, color, alpha) { const c = new THREE.Color(color); for (let i = 0; i + 1 < points.length; i += 1) { const ends = [points[i], points[i + 1]], d = ends[1].clone().sub(ends[0]).normalize(), [a, b, e, f] = ends.flatMap((p) => { const eye = camera.position.clone().sub(p), side = d.clone().cross(eye).normalize().multiplyScalar((px * eye.length() * Math.tan((camera.fov * Math.PI) / 360)) / H); return [p.clone().add(side), p.clone().sub(side)]; }); for (const v of [a, b, e, e, b, f]) { pos.push(v.x, v.y, v.z); col.push(c.r, c.g, c.b, alpha); } } },
    done() { for (const m of strokes) { m.geometry.dispose(); m.geometry = new THREE.BufferGeometry(); m.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); m.geometry.setAttribute('color', new THREE.Float32BufferAttribute(col.map((x, i) => (i % 4 === 3 ? x * m.userData.k : x)), 4)); m.visible = pos.length > 0; } },
  };
}

// ---------------------------------------------------------------- the domes: what the map says for every direction from each antenna
const [nA, nE] = [D.azimuths.length, D.elevations.length], RADIUS = 0.135, RELIEF = 0.035;
const LOW = [22, 92, 196], MIDDLE = [214, 212, 205], HIGH = [214, 78, 24]; // diverging, neutral in the middle
const ray = (a, e) => [Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e)], rad = (x) => (x * Math.PI) / 180, FINE = 4;
const cells = []; for (let e = 0; e < (nE - 1) * FINE; e += 1) for (let a = 0; a < nA * FINE; a += 1) cells.push([[e, a], [e, a + 1], [e + 1, a + 1], [e, a], [e + 1, a + 1], [e + 1, a]]);
const corners = cells.flat(), stepA = rad(D.azimuths[1]) / FINE, stepE = rad(D.elevations[1]) / FINE, dirs = corners.map(([e, a]) => ray(a * stepA, e * stepE));
const domes = D.places.map(() => { // the far side of a dome first, then the near one
  const g = new THREE.BufferGeometry(); for (const [name, size] of [['position', 3], ['color', 4], ['mm', 1]]) g.setAttribute(name, new THREE.BufferAttribute(new Float32Array(corners.length * size), size)); const both = new THREE.Group(); drone.group.add(both);
  for (const side of [THREE.BackSide, THREE.FrontSide]) { const m = new THREE.Mesh(g, new THREE.ShaderMaterial({ transparent: true, side, depthWrite: false, vertexShader: 'attribute vec4 color; attribute float mm; varying vec4 vC; varying float vM; void main(){ vC=color; vM=mm; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }',
    fragmentShader: 'varying vec4 vC; varying float vM; void main(){ float q=vM/2., w=fwidth(q), l=1.-smoothstep(.6*w,1.6*w,abs(fract(q+.5)-.5)); l*=1.-smoothstep(.15,.4,w); gl_FragColor=vec4(vC.rgb*(1.-.45*l),min(1.,vC.a+.25*l*vC.a)); }' })); m.frustumCulled = false; both.add(m); } // a line every 2 mm
  return both; });
/** mm at grid place (e, a), which may lie between the points of the grid. */
function value(grid, e, a) { const [i, j] = [Math.min(Math.floor(e), nE - 2), Math.floor(a) % nA], [u, v] = [e - i, a - Math.floor(a)], k = (j + 1) % nA; return mix(mix(grid[i * nA + j], grid[i * nA + k], v), mix(grid[(i + 1) * nA + j], grid[(i + 1) * nA + k], v), u); }
function gridAt(k, seconds) { const P = [0, ...D.parts], i = clamp(P.findIndex((p) => p >= seconds), 1, P.length - 1), u = ease((seconds - P[i - 1]) / (P[i] - P[i - 1])), zero = D.domes[0][k].map(() => 0), [a, b] = [i > 1 ? D.domes[i - 2][k] : zero, D.domes[i - 1][k]]; return a.map((x, n) => mix(x, b[n], u)); }
const swell = (mm) => RADIUS + (RELIEF * clamp(mm / FULL_MM, -1, 1));
const blend = (mm) => { const u = clamp(Math.abs(mm) / FULL_MM), end = mm < 0 ? LOW : HIGH, k = new THREE.Color().setRGB(...end.map((x, m) => mix(MIDDLE[m], x, u) / 255), 'srgb'); return [k.r, k.g, k.b]; }, LIGHT = [-0.35, -0.5, 0.79]; // forward, left, up
function shapeDomes(seconds, there) {
  return domes.map((both, k) => {
    const grid = gridAt(k, seconds), { position: pos, color: col, mm: height } = both.children[0].geometry.attributes, p = D.places[k]; both.visible = there > 0; const top = (nE - 1) * FINE, r = (e, a) => swell(value(grid, clamp(e, 0, top) / FINE, ((a + nA * FINE) % (nA * FINE)) / FINE));
    const spots = Array.from({ length: (top + 1) * nA * FINE }, (_, n) => { // each point once: place, colour and shade
      const [e, a] = [Math.floor(n / (nA * FINE)), n % (nA * FINE)], [A, E] = [a * stepA, e * stepE], mm = value(grid, e / FINE, a / FINE), out = swell(mm), d = ray(A, E), u = clamp(Math.abs(mm) / FULL_MM) ** 0.6;
      const de = (r(e + 1, a) - r(e - 1, a)) / (stepE * (e > 0 && e < top ? 2 : 1)), da = (r(e, a + 1) - r(e, a - 1)) / (2 * stepA * Math.max(0.08, Math.cos(E))), ve = [-Math.sin(E) * Math.cos(A), -Math.sin(E) * Math.sin(A), Math.cos(E)], va = [-Math.sin(A), Math.cos(A), 0];
      const normal = d.map((x, m) => out * x - de * ve[m] - da * va[m]), shade = 0.62 + 0.42 * Math.max(0, normal.reduce((sum, x, m) => sum + x * LIGHT[m], 0) / Math.hypot(...normal)); return [d.map((x, m) => p[m] + out * there * x), blend(mm).map((x) => x * shade), (0.5 + 0.46 * u) * there, mm];
    });
    corners.forEach(([e, a], n) => { const [at3, c, alpha, mm] = spots[e * nA * FINE + (a % (nA * FINE))]; pos.setXYZ(n, at3[0], at3[2], -at3[1]); col.setXYZW(n, ...c, alpha); height.setX(n, mm); });
    pos.needsUpdate = true; col.needsUpdate = true; height.needsUpdate = true; return grid;
  });
}
/** Domes nearer to the camera are drawn later. */
const sortDomes = (P) => D.places.map((p, k) => [P(p).distanceTo(camera.position), k]).sort((a, b) => b[0] - a[0]).forEach(([, k], n) => domes[k].children.forEach((m, i) => { m.renderOrder = 4 + 2 * n + i; }));

// ---------------------------------------------------------------- the flights and what was computed
const matrix = (R) => new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1), spin = (R) => new Quaternion().setFromRotationMatrix(matrix(R));
function at(series, t) { // attitude at t, or null where none was computed near it
  let [a, b] = [0, series.t.length - 1]; if (b < 0 || t < series.t[0] || t > series.t[b]) return null; while (b - a > 1) { const m = (a + b) >> 1; if (series.t[m] <= t) a = m; else b = m; }
  return series.t[b] - series.t[a] > 0.25 ? null : spin(series.R[a]).slerp(spin(series.R[b]), (t - series.t[a]) / (series.t[b] - series.t[a]));
}
const rows = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };
const north = new THREE.Vector3(0, 1, 0);
/** Where the beam meets the target (m, right and up of its middle). It is aimed with the computed attitude, and the vehicle has the true one. */
function hit(found, t) { const [real, q] = [at(D.flight, t), at(found, t)]; if (!q) return null; const d = north.clone().applyQuaternion(q.invert()).applyQuaternion(real); return [(FAR * d.x) / d.y, (FAR * d.z) / d.y]; }
const LAST = FROM[2] + SPEED * (END + FADE - CUTS[2]);
const HITS = D.found.map((found) => found.t.filter((t) => t >= FROM[2] && t <= LAST).map((t) => [t, hit(found, t)]).filter(([, p]) => p));
const OFF = D.found[0].t.map((t) => [t, (2 * Math.acos(clamp(Math.abs(at(D.found[0], t).dot(at(D.flight, t))))) * 180) / Math.PI]);

const screen = (v, w = W, h = H) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * w, ((1 - q.y) / 2) * h]; };
const worldOf = (p, q, place) => { const v = new THREE.Vector3(...p).applyQuaternion(q); return new THREE.Vector3(v.x, v.z, -v.y).add(place); };
/** Renders w x h pixels and draws them at (x, y). */
function look(w, h) { camera.aspect = w / h; camera.updateProjectionMatrix(); camera.updateMatrixWorld(); }
function shoot(w, h, x, y, s) { look(w, h); fill.position.copy(camera.position); fill.target.position.setFromMatrixPosition(drone.group.matrix); if (canvas.width !== w || canvas.height !== h) renderer.setSize(w, h, false); town.render(camera, s); ctx.drawImage(canvas, x, y); }
function setStage(part) { faces.forEach((f) => { f.visible = part === 1; }); domes.forEach((d) => { d.visible = part === 2; }); veil.visible = part === 2; strokes.forEach((m) => { m.visible = false; }); discs.forEach((m, i) => { m.visible = part !== 2; drone.rotors[i].userData.blades.visible = part === 2; drone.rotors[i].userData.blades.rotation.y = 0.7 + i; }); shine(HOME, null); }
function header(i, since, extra) {
  const paper = '241,237,229', g = ctx.createLinearGradient(0, 0, 0, 540); g.addColorStop(0, `rgba(${paper},1)`); g.addColorStop(0.75, `rgba(${paper},0.94)`); g.addColorStop(1, `rgba(${paper},0)`); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 540);
  const u = i ? ease(since / 0.25) : 1; TEXT.heads[i].forEach((words, n) => write(words, 70, 206 + 116 * n + 26 * (1 - u), 96, { weight: 800, alpha: u, color: n ? [RED, RED, TEAL][i] : INK, max: W - 120 }));
  const x = tag(TEXT.tag, 70, 364, RED); if (extra) tag(extra, x, 364, '#5b5f63');
}

// ---------------------------------------------------------------- 1: signals off the vehicle
const SHOWN = Object.entries(D.flight.sats).sort((a, b) => a[1][2] - b[1][2]).filter((_, i) => i > 2 && i % 2).slice(0, 3).map(([, u]) => u);
function drawBounce(s) {
  setStage(1); const t = FROM[0] + s, q = at(D.flight, t), place = HIGH_UP.clone().add(new THREE.Vector3(0.04 * Math.sin(1.3 * s), 0.03 * Math.sin(1.9 * s + 1), 0)); placeDrone(drone.group, rows(q), place);
  const way = 0.55 - 0.34 * s, far = mix(1.8, 2.1, ease(s / 3)); camera.fov = 38; camera.position.copy(place).add(new THREE.Vector3(far * Math.sin(way), 0.42, far * Math.cos(way))); camera.lookAt(place.x, place.y - 0.02, place.z); look(W, H);
  const [BLUE, WARM] = ['#0a50c8', '#d6340a'], inBody = q.clone().invert(), all = lines(), marks = [];
  SHOWN.forEach((sat, j) => { const d = new THREE.Vector3(...sat).applyQuaternion(inBody), dir = [d.x, d.y, d.z]; D.places.forEach((p, k) => {
    const n = D.normal[k], h = D.depth[k], dn = dir[0] * n[0] + dir[1] * n[1] + dir[2] * n[2]; if (dn < 0.05) return;
    const image = p.map((x, m) => x - 2 * h * n[m]), bounce = image.map((x, m) => x + (h / dn) * dir[m]), away = (from, r) => from.map((x, m) => x + r * dir[m]), P = (v) => worldOf(v, q, place), pulse = (s * 1.5 + 0.37 * j + 0.11 * k) % 1;
    const on = clamp((0.135 - Math.hypot(...bounce.map((x, m) => x - p[m] + h * n[m]))) / 0.02); if (!on) return; // only those on the drawn piece of the plane
    all.add([P(away(p, 1.1)), P(p)], 2.5, BLUE, 0.6 * on); all.add([P(away(bounce, 1.1)), P(bounce), P(p)], 2.5, WARM, 0.75 * on); if (on > 0.5) marks.push(P(bounce));
    all.add([P(away(p, 1.1 * (1 - pulse) + 0.13)), P(away(p, 1.1 * (1 - pulse)))], 8, BLUE, on);
    const reach = 1.1 * (1 - pulse) + 0.05, trip = (r) => (r >= 0 ? away(bounce, r) : bounce.map((x, m) => mix(x, p[m], clamp(-r / 0.12)))); all.add([P(trip(reach + 0.1)), ...(reach < 0.1 ? [P(bounce)] : []), P(trip(reach - 0.05))], 8, WARM, on);
  }); }); all.done(); shoot(W, H, 0, 0, s); marks.forEach((v) => dot(screen(v), 7, WARM)); header(0, s, TEXT.face); credit();
  panel(50, 1436, W - 100, 392, 44, 'rgba(255,254,250,0.97)'); [[TEXT.direct, '#0a50c8', 100], [TEXT.bounced, '#d6340a', 560]].forEach(([words, c, x]) => { ctx.fillStyle = c; ctx.beginPath(); ctx.roundRect(x, 1494, 58, 12, 6); ctx.fill(); write(words, x + 76, 1512, 34, { max: 370 }); });
  const value0 = OFF.filter(([when]) => when <= t).at(-1)[1]; write(TEXT.now, 100, 1590, 32, { weight: 600, color: MUTED, max: 400 }); write(`${value0.toFixed(1)}°`, 100, 1722, 124, { weight: 800, color: RED }); write(TEXT.alone, 100, 1784, 28, { weight: 500, color: MUTED, max: 400 });
  ctx.lineCap = 'round'; const X = (when) => 560 + (400 * (when - t + 4)) / 4, Y = (deg) => 1772 - (190 * deg) / 3; ctx.save(); ctx.lineJoin = 'round'; [0, 1, 2, 3].forEach((deg) => { line([[560, Y(deg)], [960, Y(deg)]], 2, '#e5e0d5'); write(`${deg}°`, 546, Y(deg) + 9, 26, { align: 'right', weight: 600, color: MUTED }); }); const past = OFF.filter(([when]) => when >= t - 4 && when <= t).map(([when, deg]) => [X(when), Y(Math.min(deg, 3.1))]); line(past, 5, RED); ctx.fillStyle = RED; ctx.beginPath(); ctx.arc(...past.at(-1), 11, 0, 7); ctx.fill(); ctx.restore();
}

// ---------------------------------------------------------------- 2: the map grows; the vehicle stands still and the sky turns around it
const recorded = (since) => D.parts.at(-1) * clamp(since / 6.4) ** 1.5;
function drawMap(s) {
  const since = Math.max(0, s - CUTS[1]), seconds = recorded(since), place = HIGH_UP; setStage(2); placeDrone(drone.group, [0, -1, 0, 1, 0, 0, 0, 0, 1], place); const there = ease(since / 0.7), grids = shapeDomes(seconds, there);
  const way = -0.72 + 0.24 * (since - 1), far = mix(1.95, 2.3, ease(since / 2)); camera.fov = 38; camera.position.copy(place).add(new THREE.Vector3(far * Math.sin(way) * 0.9, 0.86 * far * 0.62, far * Math.cos(way) * 0.9)); camera.lookAt(place.x, place.y + 0.02, place.z);
  const toward = place.clone().sub(camera.position).normalize(); veil.position.copy(place).addScaledVector(toward, 1.4); veil.quaternion.copy(camera.quaternion); veil.material.opacity = 0.55 * ease((since + 0.25) / 0.7);
  // body (forward, left, up) to the scene: the bow points north
  const P = (v) => new THREE.Vector3(-v[1], v[2], -v[0]).add(place), eye = camera.position; sortDomes(P); shoot(W, H, 0, 0, s); ctx.save(); ctx.lineCap = 'round';
  const LONG = mix(1.2, 5, ease(since / 3)), STEPS = 26, spins = []; for (let n = 0; n <= STEPS; n += 1) { const q = at(D.map_flight, clamp(seconds - (LONG * n) / STEPS, 0, D.map_flight.t.at(-1))); spins.push(q.invert()); }
  for (const sat of Object.values(D.map_flight.sats)) {
    const path = spins.map((q) => { const d = new THREE.Vector3(...sat).applyQuaternion(q); return [d.x, d.y, d.z]; }); if (path[0][2] < 0.03) continue;
    D.places.forEach((p, k) => {
      const spot = path.map((d) => { if (d[2] < 0) return null; const a = ((Math.atan2(d[1], d[0]) + 2 * Math.PI) % (2 * Math.PI)) / rad(D.azimuths[1]), e = Math.asin(clamp(d[2])) / rad(D.elevations[1]), r = (swell(value(grids[k], e, a)) + 0.003) * there, v = P(p.map((x, m) => x + r * d[m])), front = new THREE.Vector3(-d[1], d[2], -d[0]).dot(eye.clone().sub(v).normalize()); return [screen(v), clamp(0.16 + front * 2.4, 0.1, 1)]; });
      for (let n = 0; n < STEPS; n += 1) if (spot[n] && spot[n + 1]) line([spot[n][0], spot[n + 1][0]], 3 * (1 - n / STEPS) + 1, `rgba(28,34,42,${0.75 * (1 - n / STEPS) * spot[n][1]})`);
      if (spot[0]) { const far2 = P(p.map((x, m) => x + 1.6 * path[0][m])); ctx.globalAlpha = spot[0][1] * there; line([screen(far2), spot[0][0]], 2, 'rgba(40,48,58,0.16)'); dot(spot[0][0], 6, INK); ctx.globalAlpha = 1; }
    });
  }
  ctx.restore(); header(1, since, TEXT.fast); credit();
  panel(50, 1466, W - 100, 366, 44, 'rgba(255,254,250,0.97)'); write(TEXT.recorded(Math.round(seconds)), 100, 1558, 56, { weight: 800 }); ctx.fillStyle = '#e5e0d5'; ctx.beginPath(); ctx.roundRect(100, 1590, 880, 16, 8); ctx.fill(); ctx.fillStyle = TEAL; ctx.beginPath(); ctx.roundRect(100, 1590, Math.max(16, (880 * seconds) / D.parts.at(-1)), 16, 8); ctx.fill();
  write(TEXT.legend, 100, 1666, 34, { weight: 600, max: 880 }); const g = ctx.createLinearGradient(100, 0, 980, 0); for (let k = -8; k <= 8; k += 1) g.addColorStop((k + 8) / 16, `rgb(${(k < 0 ? LOW : HIGH).map((x, m) => Math.round(mix(MIDDLE[m], x, Math.abs(k / 8) ** 0.6)))})`); ctx.fillStyle = g; ctx.beginPath(); ctx.roundRect(100, 1690, 880, 26, 13); ctx.fill();
  const soft = MUTED; write(`−${FULL_MM} mm ${TEXT.shorter}`, 100, 1754, 28, { color: soft, weight: 600 }); write('0', 540, 1754, 28, { color: soft, align: 'center', weight: 600 }); write(`${TEXT.longer} +${FULL_MM} mm`, 980, 1754, 28, { color: soft, align: 'right', weight: 600 }); write(`${TEXT.legend2}。${TEXT.trail}`.replace('。', lang === 'ja' ? '。' : '. '), 100, 1802, 26, { color: soft, weight: 500, max: 880 });
}

// ---------------------------------------------------------------- 3: another flight, without and with the map
function paintBoard(i, t) {
  const k = 512 / BOARD, ring = (r, color) => { draw.fillStyle = color; draw.beginPath(); draw.arc(512, 512, r * k, 0, 7); draw.fill(); };
  ring(9, '#fffdf7'); [[3, '#f3d9cc'], [2, '#fffdf7'], [1, '#eaa58a'], [0.3, '#c2491d']].forEach(([r, c]) => ring(r, c)); draw.strokeStyle = 'rgba(70,50,40,0.35)'; draw.lineWidth = 3; [1, 2, 3].forEach((r) => { draw.beginPath(); draw.arc(512, 512, r * k, 0, 7); draw.stroke(); }); [1, 2, 3].forEach((r) => write(`${r} m`, 512, 512 + r * k - 16, 44, { to: draw, align: 'center', color: 'rgba(70,50,40,0.75)', weight: 800 }));
  HITS[i].forEach(([when, [x, y]]) => { if (when > t) return; draw.fillStyle = '#0b5bd3'; draw.strokeStyle = '#fff'; draw.lineWidth = 3; draw.beginPath(); draw.arc(512 + x * k, 512 - y * k, 15, 0, 7); draw.fill(); draw.stroke(); }); skin.needsUpdate = true;
}
function drawSplit(s) {
  const since = Math.max(0, s - CUTS[2]), t = FROM[2] + SPEED * since, q = at(D.flight, t), [w, h] = [W - 100, 610]; ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); header(2, since);
  setStage(3); const place = HOME.clone().add(new THREE.Vector3(0, 0.02 * Math.sin(1.9 * s), 0)); placeDrone(drone.group, rows(q), place);
  camera.fov = 11; camera.position.copy(place).add(new THREE.Vector3(0.83, 0.19, 5.6)); camera.lookAt(camera.position.x - 0.8, camera.position.y - 0.035, camera.position.z - 10);
  D.found.forEach((found, i) => {
    const [x, y] = [50, 450 + i * (h + 34)], u = ease((since - 0.12 * i) / 0.35); ctx.save(); ctx.globalAlpha = u; ctx.beginPath(); ctx.roundRect(x, y, w, h, 40); ctx.clip(); paintBoard(i, t); look(w, h);
    const point = hit(found, t); shine(worldOf([0.113, 0, -0.097], q, place), point && AIM.clone().add(new THREE.Vector3(point[0], point[1], 0.05)), 0.55); shoot(w, h, x, y, s);
    panel(x + 26, y + 26, 330, 214, 30, 'rgba(255,254,250,0.95)', 0); write([TEXT.without, TEXT.with][i], x + 54, y + 84, 42, { weight: 800, max: 276 }); write(`${D.p95[i ? 'alone with map' : 'alone without'].toFixed(1)}°`, x + 50, y + 204, 118, { weight: 800, color: i ? TEAL : RED }); ctx.restore();
  });
  write(TEXT.within, 70, 1766, 36, { weight: 700 }); write(TEXT.split, 70, 1822, 32, { weight: 500, color: MUTED }); write(TEXT.town, 70, 1872, 24, { weight: 500, color: MUTED });
}

// ---------------------------------------------------------------- 4: the end
function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 250 + 128 * i, 112, { weight: 800, color: i ? TEAL : INK })); panel(50, 460, W - 100, 560, 44, '#fffefa'); write(TEXT.bars, 100, 540, 36, { weight: 600, color: MUTED, max: 880 });
  [[TEXT.without, 'alone without', RED], [TEXT.with, 'alone with map', TEAL], [TEXT.clean, 'alone nothing to correct', '#8b877d']].forEach(([words, key, color], n) => { const y = 640 + 138 * n, u = ease((s - 0.1 - 0.15 * n) / 0.4), p = D.p95[key]; write(words, 100, y, 42, { weight: 700 }); ctx.fillStyle = '#ece7dc'; ctx.beginPath(); ctx.roundRect(100, y + 24, 640, 26, 13); ctx.fill(); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(100, y + 24, Math.max(26, (640 * p * u) / 2), 26, 13); ctx.fill(); write(`${p.toFixed(2)}°`, 980, y + 46, 82, { weight: 800, align: 'right' }); });
  panel(50, 1056, W - 100, 258, 44, '#fbe9e0', 0); write(TEXT.real, 100, 1138, 46, { weight: 800, max: 880 }); TEXT.reals.forEach((words, i) => write(words, 100, 1204 + 56 * i, 34, { weight: 500, max: 880 }));
  panel(50, 1350, W - 100, 210, 30, INK, 0.2); ctx.save(); ctx.font = '600 32px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; TEXT.cmd.forEach((words, i) => ctx.fillText(words, 90, 1438 + 66 * i, W - 180)); ctx.restore();
  panel(50, 1640, W - 100, 100, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1703, 38, { color: '#fff', align: 'center', max: W - 180 });
}

const SHOTS = [drawBounce, drawMap, drawSplit, (s) => drawEnd(Math.max(0, s - END))], STARTS = [...CUTS, END];
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, next = STARTS.findIndex((c, i) => i && Math.abs(s - c) < FADE / 2);
  if (next < 0) SHOTS[STARTS.findLastIndex((c) => s >= c)](s);
  else { // a push, so that headlines do not lie on each other
    const picture = (k) => { SHOTS[k](s); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; }, [a, b] = [picture(next - 1), picture(next)], u = ease((s - STARTS[next]) / FADE + 0.5);
    ctx.drawImage(a, -u * W, 0); ctx.drawImage(b, (1 - u) * W, 0);
  }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = HITS.map((h) => ({ hits: h.length, off: +h.map(([, p]) => Math.hypot(...p)).sort((a, b) => a - b)[Math.floor(0.95 * h.length)].toFixed(2), outside: h.filter(([, p]) => Math.hypot(...p) > BOARD).length }));
window.ready = true;
