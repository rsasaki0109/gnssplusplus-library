// Vertical film about trying real receivers (gnss antenna-field-test, docs/antenna_field_test.md): the board on its marks in four directions,
// in the hands, on the marks again, and the verdict.
// window.frame(n) draws frame n (30 per second) and gives it back as JPEG. The attitudes, satellites and numbers come from make_data.py.
import * as THREE from '../../../web/vendor/three/three.min.js';
import { buildVillage, placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';

const lang = new URLSearchParams(window.location.search).get('lang') === 'en' ? 'en' : 'ja';
const TEXT = {
  ja: {
    heads: [['その受信機で', '姿勢は合う？'], ['① 印に合わせて', '4方向に置く'], ['② 手で持って', '傾けながら回す'], ['③ もう一度', '4方向に置く'], ['④ コマンド1つで', '判定が出る']], tag: 'シミュレーション', fast: '早回し',
    hook: ['測定器なし、30分で確かめる'], roll: 'ロール', pitch: 'ピッチ', heading: '方位', now: 'アンテナ4本で計算した姿勢',
    right: '右へ90°', still: 'それぞれ60秒、動かさない', turned: '最初からの向き（計算）',
    seen: '3分で電波を受けた方向', cells: (k) => `${k} %`, hand: ['下から支えて、頭の上で', '20〜30°ずつ、全方向へ'], front: '前',
    without: '補正なし', with: '補正あり', ghost: '色の枠 ＝ 計算した姿勢（ずれを8倍に強調）', within: '95 %がこれ以内',
    checks: { 'Signal strength': '信号の強さ', 'Satellites used': '使えた衛星', 'Attitude while at rest': '置いた間に姿勢が出た割合', 'Attitude error': 'ロール・ピッチのずれ（補正なし）', 'Antenna map': '板の反射の補正' },
    found: { level: 'そろっている', sats: (n) => `${n} 機`, map: '効く' },
    end: ['30分で', '答えが出る'], need: '用意するもの', needs: ['受信機とアンテナ 3〜4組', '動かない板と、小さなPC', '地面に印を付けるテープ', '壁のない、空の開けた場所'],
    real: '本物の受信機では、まだ試していない', reals: ['この動画の板・電波・結果はすべて模擬', '方位だけが常に同じだけずれる誤差は見えない'], cmd: '$ gnss antenna-field-test --ubx ant1.ubx …', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
  en: {
    heads: [['Your receivers:', 'is it right?'], ['1  On the marks,', 'four directions'], ['2  In your hands,', 'tilt and turn'], ['3  Once more,', 'four directions'], ['4  One command', 'gives the verdict']], tag: 'Simulated', fast: 'sped up',
    hook: ['Half an hour, no reference needed'], roll: 'Roll', pitch: 'Pitch', heading: 'Heading', now: 'Attitude from four antennas',
    right: '90° right', still: '60 s each, do not touch', turned: 'Turned since the first (computed)',
    seen: 'Seen in 3 minutes', cells: (k) => `${k} %`, hand: ['Hold it above your head', '20 to 30° to every side'], front: 'front',
    without: 'Without a map', with: 'With the map', ghost: 'Coloured frame: computed attitude, error 8x', within: '95 % within',
    checks: { 'Signal strength': 'Signal strength', 'Satellites used': 'Satellites used', 'Attitude while at rest': 'Attitude while at rest', 'Attitude error': 'Roll and pitch error, no map', 'Antenna map': 'Map of the reflections' },
    found: { level: 'all alike', sats: (n) => `${n}`, map: 'helps' },
    end: ['Half an hour,', 'one answer'], need: 'What you need', needs: ['3 or 4 receivers with antennas', 'A stiff board and a small computer', 'Tape for marks on the ground', 'Open sky, no walls'],
    real: 'Not tried on real receivers yet', reals: ['Board, signals and results here are simulated', 'A heading error that is always the same stays unseen'], cmd: '$ gnss antenna-field-test --ubx ant1.ubx …', repo: 'github.com/rsasaki0109/gnssplusplus-library',
  },
}[lang];
const [W, H, FPS] = [1080, 1920, 30], [INK, MUTED, TEAL, RED, PAPER, BLUE] = ['#25282c', '#6a6862', '#00796c', '#c2491d', '#f1ede5', '#146eff'], FONT = 'Inter, "Noto Sans CJK JP", "Noto Sans JP", "IPAPGothic", sans-serif';
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u, rad = (x) => (x * Math.PI) / 180, V = (...p) => new THREE.Vector3(...p);
const Quaternion = new THREE.Group().quaternion.constructor, Matrix4 = new THREE.Group().matrix.constructor; // the vendored three.js does not name them
const D = await (await fetch('/data/field.json')).json();
const CUTS = [0, 3.4, 9.0, 13.0, 15.4], END = 19.6, LENGTH = 23.6, FADE = 0.4;

const out = document.querySelector('#out'); Object.assign(out, { width: W, height: H }); const ctx = out.getContext('2d');
function write(words, x, y, size, { color = INK, weight = 700, align = 'left', alpha = 1, max = W - 140 } = {}) { ctx.save(); ctx.globalAlpha *= alpha; ctx.textAlign = align; ctx.fillStyle = color; ctx.font = `${weight} ${size}px ${FONT}`; const w = ctx.measureText(words).width; if (w > max) ctx.font = `${weight} ${(size * max) / w}px ${FONT}`; ctx.fillText(words, x, y); ctx.restore(); }
function box(x, y, w, h, r, color) { ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x, y, w, h, r); ctx.fill(); }
function panel(x, y, w, h, r, color, shadow = 0.12) { ctx.save(); ctx.shadowColor = `rgba(40,36,28,${shadow})`; ctx.shadowBlur = 40; ctx.shadowOffsetY = 12; box(x, y, w, h, r, color); ctx.restore(); }
function tag(words, x, y, color) { ctx.font = `700 32px ${FONT}`; const w = ctx.measureText(words).width + 48; box(x, y, w, 58, 29, color); write(words, x + 24, y + 41, 32, { color: '#fff' }); return x + w + 14; }
function line(points, width, color) { ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath(); points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.stroke(); }
function check(x, y, r, u) { ctx.save(); ctx.translate(x, y); ctx.scale(u, u); ctx.fillStyle = TEAL; ctx.beginPath(); ctx.arc(0, 0, r, 0, 7); ctx.fill(); ctx.lineCap = ctx.lineJoin = 'round'; line([[-0.42 * r, 0.02 * r], [-0.1 * r, 0.34 * r], [0.44 * r, -0.3 * r]], 0.2 * r, '#fff'); ctx.restore(); }

// ---------------------------------------------------------------- scene: x east, y up, z south. A hill above the village; the board's first direction is north.
const canvas = document.querySelector('#scene'), renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene(); scene.background = new THREE.Color('#dfe6e6'); scene.fog = new THREE.Fog('#dfe6e6', 60, 300);
const camera = new THREE.PerspectiveCamera(38, W / H, 0.05, 500); scene.add(new THREE.HemisphereLight(0xffffff, 0xd8cfc2, 1.7));
const TOP = 9, SPOT = V(-26, TOP, 58), sun = new THREE.DirectionalLight(0xffeccf, 2.4); sun.position.copy(SPOT).add(V(7, 12, 8)); sun.target.position.copy(SPOT); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096);
Object.assign(sun.shadow.camera, { left: -6, right: 6, top: 6, bottom: -6, near: 1, far: 40 }); sun.shadow.bias = -0.0003; sun.shadow.normalBias = 0.01; scene.add(sun, sun.target);
buildVillage(scene);
const cloth = (color) => new THREE.MeshLambertMaterial({ color }), gloss = (color, roughness = 0.4) => new THREE.MeshPhysicalMaterial({ color, roughness, clearcoat: 0.5, clearcoatRoughness: 0.3 });
function add(shape, material, to, p = [0, 0, 0]) { const m = new THREE.Mesh(shape, material); m.position.set(...p); m.castShadow = m.receiveShadow = true; to.add(m); return m; }
const box3 = (x, y, z) => new THREE.BoxGeometry(x, y, z), rod = (r, h, r1 = r) => new THREE.CylinderGeometry(r1, r, h, 28);
const hill = add(rod(46, TOP, 17), cloth('#bccb9a'), scene, [SPOT.x, TOP / 2 - 0.02, SPOT.z]); hill.castShadow = false; add(rod(17, 0.02), cloth('#c6d3a4'), scene, [SPOT.x, TOP - 0.02, SPOT.z]);
add(box3(3.4, 0.05, 3.4), cloth('#d9d5cb'), scene, [SPOT.x, TOP, SPOT.z]); const FLOOR = TOP + 0.025;
for (const k of [-1, 1]) { const seam = new THREE.Mesh(box3(3.4, 0.002, 0.012), cloth('#bdb8ac')); seam.position.set(SPOT.x, FLOOR, SPOT.z + 0.85 * k); scene.add(seam); const other = seam.clone(); other.rotation.y = Math.PI / 2; other.position.set(SPOT.x + 0.85 * k, FLOOR, SPOT.z); scene.add(other); }
for (const turn of [0, Math.PI / 2]) { const tape = add(box3(1.5, 0.003, 0.035), cloth('#146eff'), scene, [SPOT.x, FLOOR + 0.002, SPOT.z]); tape.rotation.y = turn; tape.castShadow = false; }

/** The board: x forward, y up, z right, the antennas' phase centres at y = 0. */
const UNDER = 0.052;
function makeBoard() {
  const g = new THREE.Group(); g.matrixAutoUpdate = false; const wood = cloth('#d8b483'), dark = gloss('#2e3134', 0.5), metal = gloss('#b9bec2', 0.3), white = gloss('#fbfaf6', 0.35);
  add(box3(0.52, 0.014, 0.52), wood, g, [0, -0.043, 0]);
  const arrow = new THREE.Mesh(new THREE.CircleGeometry(0.055, 3), new THREE.MeshLambertMaterial({ color: RED, side: THREE.DoubleSide })); arrow.rotation.x = -Math.PI / 2; arrow.position.set(0.185, -0.035, 0); g.add(arrow); add(box3(0.09, 0.002, 0.03), cloth(RED), g, [0.125, -0.035, 0]).castShadow = false;
  add(box3(0.12, 0.026, 0.09), dark, g, [-0.005, -0.023, 0]); add(box3(0.05, 0.004, 0.03), gloss('#19a08f'), g, [0.01, -0.009, 0]);
  D.places.forEach(([x, y], i) => {
    const [px, pz] = [x * 0.57, -y * 0.57]; add(box3(0.055, 0.006, 0.045), gloss('#b03a2e', 0.5), g, [px, -0.032, pz]); add(box3(0.016, 0.005, 0.016), metal, g, [px, -0.027, pz]);
    for (const [a, b] of [[[px, -0.031, pz], [x, -0.031, -y]], [[0, -0.031, 0], [px, -0.031, pz]]]) { const d = V(...b).sub(V(...a)), c = add(rod(0.004, d.length()), dark, g); c.position.copy(V(...a).add(V(...b)).multiplyScalar(0.5)); c.quaternion.setFromUnitVectors(V(0, 1, 0), d.normalize()); }
    add(rod(0.007, 0.03), metal, g, [x, -0.024, -y]); add(rod(0.038, 0.004), metal, g, [x, -0.01, -y]); add(rod(0.032, 0.008, 0.03), gloss(ANTENNA_COLORS[i], 0.35), g, [x, -0.0045, -y]);
    const dome = add(new THREE.SphereGeometry(0.0295, 40, 20, 0, 2 * Math.PI, 0, Math.PI / 2), white, g, [x, -0.001, -y]); dome.scale.set(1, 0.6, 1);
  });
  scene.add(g); return g;
}
const board = makeBoard();

// Whoever does the test: a wooden figure.
const person = new THREE.Group(); scene.add(person); const skin = cloth('#e9c49f'), shirt = cloth('#3f7f8c'), trousers = cloth('#4a4f57'), shoe = cloth('#f4efe5');
for (const s of [-1, 1]) { const leg = add(rod(0.062, 0.82, 0.085), trousers, person, [0.1 * s, 0.47, 0]); leg.rotation.z = 0.05 * s; add(new THREE.SphereGeometry(0.085, 24, 16), shoe, person, [0.12 * s, 0.055, 0.05]).scale.set(0.8, 0.6, 1.5); }
add(rod(0.135, 0.5, 0.18), shirt, person, [0, 1.13, 0]).scale.set(1, 1, 0.68); add(new THREE.SphereGeometry(0.18, 32, 20), shirt, person, [0, 1.38, 0]).scale.set(1, 0.42, 0.68); add(new THREE.SphereGeometry(0.137, 32, 20), trousers, person, [0, 0.88, 0]).scale.set(1, 0.6, 0.7);
add(rod(0.05, 0.1), skin, person, [0, 1.48, 0]); add(new THREE.SphereGeometry(0.115, 40, 28), skin, person, [0, 1.62, 0]).scale.set(0.92, 1.08, 0.96);
for (const k of [-1, 1]) add(new THREE.SphereGeometry(0.0125, 16, 12), cloth('#2e3134'), person, [0.04 * k, 1.612, 0.106]).castShadow = false; add(new THREE.SphereGeometry(0.018, 16, 12), skin, person, [0, 1.585, 0.112]).castShadow = false;
const cap = add(new THREE.SphereGeometry(0.121, 40, 20, 0, 2 * Math.PI, 0, Math.PI / 2), cloth(RED), person, [0, 1.645, 0]); cap.scale.set(0.95, 0.95, 1); add(rod(0.085, 0.012), cloth(RED), person, [0, 1.65, 0.1]).scale.set(0.95, 1, 1);
const arms = [-1, 1].map((s) => ({ s, upper: add(rod(0.048, 1), shirt, person), lower: add(rod(0.036, 1), skin, person), elbow: add(new THREE.SphereGeometry(0.047, 20, 14), shirt, person), hand: add(new THREE.SphereGeometry(0.05, 24, 16), skin, person) }));
const between = (mesh, a, b) => { const d = b.clone().sub(a); mesh.position.copy(a).addScaledVector(d, 0.5); mesh.scale.set(1, d.length(), 1); mesh.quaternion.setFromUnitVectors(V(0, 1, 0), d.normalize()); };
/** Both hands to these places in the scene (left, right as the camera sees a person that faces it), or hanging. */
function reach(hands) {
  person.updateMatrixWorld();
  arms.forEach((a, i) => {
    const from = V(0.19 * a.s, 1.37, 0), to = hands ? person.worldToLocal(hands[i].clone()) : V(0.27 * a.s, 0.82, 0.05), LONG = 0.33, d = Math.min(from.distanceTo(to), 2 * LONG - 0.002), along = to.clone().sub(from).normalize(), end = from.clone().addScaledVector(along, d);
    const side = V(a.s, hands ? -0.25 : 0, hands ? 0.35 : -0.4).addScaledVector(along, -V(a.s, hands ? -0.25 : 0, hands ? 0.35 : -0.4).dot(along)).normalize(), elbow = from.clone().addScaledVector(along, d / 2).addScaledVector(side, Math.sqrt(LONG ** 2 - (d / 2) ** 2));
    between(a.upper, from, elbow); between(a.lower, elbow, end); a.elbow.position.copy(elbow); a.hand.position.copy(end);
  });
}

// ---------------------------------------------------------------- the session
const spin = (R) => new Quaternion().setFromRotationMatrix(new Matrix4().set(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0, 0, 0, 0, 1));
const start = Math.atan2(D.R[0][3], D.R[0][0]) - Math.PI / 2, HOME = new Quaternion().setFromAxisAngle(V(0, 0, 1), -start); // everything turned so that the board first points north
const attitude = (t) => { const x = clamp(t / 0.1, 0, D.t.length - 1.001), i = Math.floor(x); return HOME.clone().multiply(spin(D.R[i]).slerp(spin(D.R[i + 1]), x - i)); };
const rows = (q) => { const m = new Matrix4().makeRotationFromQuaternion(q).elements; return [m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]]; };
const SATS = Object.values(D.sats).map((v) => V(...v).applyQuaternion(HOME)), toScene = (v) => V(v.x, v.z, -v.y);
const HAND = [D.poses[3][1] + 5, D.poses[4][0] - 5];
const lying = (k) => (D.poses[k][0] + D.poses[k][1]) / 2;

const screen = (v, w = W, h = H) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * w, ((1 - q.y) / 2) * h]; };
const body = (p, q, place) => toScene(V(...p).applyQuaternion(q)).add(place);
function shoot(w, h, x, y) { camera.aspect = w / h; camera.updateProjectionMatrix(); camera.updateMatrixWorld(); renderer.setViewport(0, 0, w, h); renderer.render(scene, camera); ctx.drawImage(canvas, 0, H - h, w, h, x, y, w, h); }
function look(from, at, fov = 38) { camera.fov = fov; camera.position.copy(from); camera.lookAt(at.x, at.y, at.z); }
function header(i, since, extra) {
  const g = ctx.createLinearGradient(0, 0, 0, 560); g.addColorStop(0, 'rgba(241,237,229,1)'); g.addColorStop(0.75, 'rgba(241,237,229,0.92)'); g.addColorStop(1, 'rgba(241,237,229,0)'); ctx.fillStyle = g; ctx.fillRect(0, 0, W, 560);
  const u = i ? ease(since / 0.25) : 1; TEXT.heads[i].forEach((words, n) => write(words, 70, 206 + 122 * n + 26 * (1 - u), 104, { weight: 800, alpha: u, color: n ? [RED, TEAL, TEAL, TEAL, TEAL][i] : INK, max: W - 120 }));
  const x = tag(TEXT.tag, 70, 376, RED); if (extra) tag(extra, x, 376, '#5b5f63');
}
/** Signals coming down to the antennas. */
function rays(q, place, s, strength = 1) {
  ctx.save(); ctx.lineCap = 'round';
  SATS.forEach((sat, j) => { if (sat.z < 0.25) return; const d = toScene(sat); D.places.forEach((p, k) => {
    const foot = body(p, q, place), P = (r) => screen(foot.clone().addScaledVector(d, r)), u = (s * 1.1 + 0.37 * j + 0.13 * k) % 1, r = 2.4 * (1 - u);
    line([P(0.03), P(2.6)], 3, `rgba(20,110,255,${0.22 * strength})`); line([P(r + 0.03), P(r + 0.2)], 9, `rgba(20,110,255,${0.85 * strength * Math.min(1, 5 * u)})`);
  }); }); ctx.restore();
}

// ---------------------------------------------------------------- 1 and 3: in the hands
const HOLD = V(SPOT.x, FLOOR + 2.0, SPOT.z);
function hold(t, s) {
  const q = attitude(t), place = HOLD.clone().add(V(0.02 * Math.sin(1.7 * s), 0.02 * Math.sin(2.3 * s), 0)); placeDrone(board, rows(q), place); person.visible = true; person.position.set(SPOT.x, FLOOR, SPOT.z - 0.02);
  // The hands go round under the board as it turns, and slide back: here they stay at the person's sides.
  const up = toScene(V(0, 0, 1).applyQuaternion(q)), hands = [-1, 1].map((k) => { const flat = V(0.15 * k, 0, 0.02), y = -(up.x * flat.x + up.z * flat.z) / up.y; return place.clone().add(V(flat.x, y, flat.z)).addScaledVector(up, -UNDER - 0.035); });
  reach(hands); return [q, place];
}
function drawHook(s) {
  const t = HAND[0] + 21 + 3.0 * s, [q, place] = hold(t, s), way = 0.75 - 0.24 * s, far = mix(2.5, 3.0, ease(s / 3.4)); look(place.clone().add(V(far * Math.sin(way), 0.25 + 0.12 * s, far * Math.cos(way))), place.clone().add(V(0, -0.16, 0)), 36); shoot(W, H, 0, 0); rays(q, place, s); header(0, s);
  panel(50, 1500, W - 100, 330, 44, 'rgba(255,254,250,0.97)'); write(TEXT.hook[0], 100, 1580, 50, { weight: 800, max: 880 }); write(TEXT.now, 100, 1636, 30, { weight: 600, color: MUTED });
  const found = D.computed.deg[D.computed.t.findLastIndex((x) => x <= t)]; [TEXT.roll, TEXT.pitch, TEXT.heading].forEach((words, i) => { const x = 100 + 300 * i; write(words, x, 1700, 30, { weight: 600, color: MUTED }); write(`${found[i].toFixed(0).replace('-', '−')}°`, x, 1794, 92, { weight: 800, color: TEAL }); });
}
const RINGS = [24, 22, 19, 15, 9, 3], cellOf = (d) => { const e = Math.min(5, Math.floor(Math.asin(clamp(d.z)) / rad(15))), a = (Math.atan2(d.y, d.x) + 2 * Math.PI) % (2 * Math.PI); return [e, Math.min(RINGS[e] - 1, Math.floor((a / (2 * Math.PI)) * RINGS[e]))]; };
const FIRST = new Map(); for (let t = HAND[0]; t <= HAND[1]; t += 0.5) { const inv = attitude(t).invert(); for (const sat of SATS) { const d = sat.clone().applyQuaternion(inv); if (d.z > 0) { const key = cellOf(d).join(); if (!FIRST.has(key)) FIRST.set(key, t); } } }
function drawHands(s) {
  const since = Math.max(0, s - CUTS[2]), u = clamp(since / 3.7), t = mix(HAND[0], HAND[1], u ** 1.6), [q, place] = hold(HAND[0] + 30 + 7 * since, s), way = -0.55 + 0.1 * since; look(place.clone().add(V(3.7 * Math.sin(way), 0.75, 3.7 * Math.cos(way))), place.clone().add(V(0, -0.33, 0)), 38); shoot(W, H, 0, 0); rays(q, place, s, 0.8); header(2, since, TEXT.fast);
  panel(50, 1310, W - 100, 520, 44, 'rgba(255,254,250,0.97)'); const [cx, cy, r] = [330, 1570, 205];
  RINGS.forEach((count, ring) => { for (let k = 0; k < count; k += 1) { const [far, near] = [r * (1 - ring / 6), r * (1 - (ring + 1) / 6)], A = (x) => -Math.PI / 2 - (2 * Math.PI * x) / count, when = FIRST.get([ring, k].join()), on = when !== undefined ? ease((t - when) / 6) : 0; ctx.beginPath(); ctx.arc(cx, cy, far, A(k), A(k + 1), true); ctx.arc(cx, cy, near, A(k + 1), A(k)); ctx.closePath(); ctx.fillStyle = '#e9e4d9'; ctx.fill(); ctx.globalAlpha = on; ctx.fillStyle = '#2f9d8f'; ctx.fill(); ctx.globalAlpha = 1; ctx.strokeStyle = '#fffefa'; ctx.lineWidth = 3; ctx.stroke(); } });
  const inv = q.clone().invert(); for (const sat of SATS) { const d = sat.clone().applyQuaternion(inv); if (d.z < 0) continue; const f = 1 - Math.asin(d.z) / (Math.PI / 2), a = Math.atan2(d.y, d.x); ctx.fillStyle = BLUE; ctx.strokeStyle = '#fff'; ctx.lineWidth = 4; ctx.beginPath(); ctx.arc(cx - r * f * Math.sin(a), cy - r * f * Math.cos(a), 12, 0, 7); ctx.fill(); ctx.stroke(); }
  write(TEXT.front, cx, 1352, 28, { align: 'center', color: MUTED, weight: 600 }); const share = [...FIRST.values()].filter((when) => when <= t).length / 92;
  write(TEXT.seen, 600, 1420, 36, { weight: 700, max: 380 }); write(TEXT.cells(Math.round(100 * share)), 600, 1546, 120, { weight: 800, color: TEAL }); TEXT.hand.forEach((words, i) => write(words, 600, 1630 + 52 * i, 34, { weight: 600, max: 380 }));
}

// ---------------------------------------------------------------- 2 and 4: on the marks
const DOWN = V(SPOT.x, FLOOR + UNDER, SPOT.z);
/** The board in the round that begins with pose `first`, `each` seconds per direction. Gives back the direction it is in and how far it has turned to the next. */
function lay(x, first, each) {
  const k = Math.min(3, Math.floor(x / each)), move = 0.45, u = k < 3 ? clamp((x - k * each - (each - move)) / move) : 0, a = attitude(lying(first + k)), q = u > 0 ? a.slerp(attitude(lying(first + k + 1)), ease(u)) : a; // turned along the shortest way, which is to the right
  const place = DOWN.clone(); place.y += 0.16 * Math.sin(Math.PI * u) ** 1.3; placeDrone(board, rows(q), place); return [k, u, q, place];
}
function drawRound(index, first, each) {
  return (s) => {
    const since = Math.max(0, s - CUTS[index]), [k, u, q, place] = lay(since, first, each), way = 0.62 - 0.05 * since; person.visible = false;
    look(V(SPOT.x + 2.35 * Math.sin(way), FLOOR + 1.6, SPOT.z + 2.35 * Math.cos(way)), V(SPOT.x, FLOOR + 0.05, SPOT.z), 36); shoot(W, H, 0, 0);
    // the way to the next mark
    const ring = (a) => screen(V(SPOT.x + 0.44 * Math.sin(a), FLOOR + 0.02, SPOT.z - 0.44 * Math.cos(a)));
    if (k < 3 && since - k * each > 0.1) { const [a, b] = [k * Math.PI / 2 + 0.2, (k + 1) * Math.PI / 2 - 0.16], show = ease((since - k * each) / 0.35), end = mix(a, b, show), points = Array.from({ length: 24 }, (_, i) => ring(mix(a, end, i / 23))); ctx.save(); ctx.lineCap = ctx.lineJoin = 'round'; line(points, 22, '#fff'); line(points, 12, RED); const tip = points.at(-1), prev = points.at(-3), t = Math.atan2(tip[1] - prev[1], tip[0] - prev[0]); ctx.translate(...tip); ctx.rotate(t); ctx.fillStyle = RED; ctx.strokeStyle = '#fff'; ctx.lineWidth = 6; ctx.beginPath(); ctx.moveTo(34, 0); ctx.lineTo(-14, -26); ctx.lineTo(-14, 26); ctx.closePath(); ctx.stroke(); ctx.fill(); ctx.restore(); }
    header(index, since, TEXT.fast);
    panel(50, 1430, W - 100, 400, 44, 'rgba(255,254,250,0.97)'); write(TEXT.still, 100, 1510, 46, { weight: 800, max: 560 }); tag(TEXT.right, 980 - (lang === 'ja' ? 190 : 210), 1466, RED); write(TEXT.turned, 100, 1562, 30, { weight: 600, color: MUTED });
    for (let i = 0; i < 4; i += 1) {
      const x = 100 + 226 * i, on = i <= k, now = i === k, progress = now ? clamp((since - i * each) / (each - 0.45)) : on ? 1 : 0; box(x, 1596, 202, 190, 28, now ? '#dff0ec' : '#f2eee5'); write(`${i + 1}`, x + 24, 1646, 34, { color: MUTED, weight: 700 }); box(x + 24, 1750, 154, 12, 6, '#ddd7ca'); if (progress) box(x + 24, 1750, Math.max(12, 154 * progress), 12, 6, TEAL);
      if (on) write(`${((D.found[0].turned[first + i] + 5) % 360 - 5).toFixed(1).replace('-', '−')}°`, x + 101, 1722, 52, { align: 'center', weight: 800, color: now ? TEAL : INK, max: 174 });
    }
  };
}

// ---------------------------------------------------------------- 5: the verdict
const EIGHT = 8, SIDE = 0.2, LIFT = 0.16;
function ghost(q, place, e, color, w, h, x, y) { // the computed attitude, its error made eight times as large
  const v = V(...e).multiplyScalar(rad(EIGHT)), turned = q.clone().multiply(new Quaternion().setFromAxisAngle(v.clone().normalize(), v.length())), P = (p) => { const [a, b] = screen(body(p, turned, place.clone().add(V(0, LIFT, 0))), w, h); return [x + a, y + b]; }, c = [[SIDE, SIDE], [SIDE, -SIDE], [-SIDE, -SIDE], [-SIDE, SIDE]].map(([a, b]) => P([a, b, 0]));
  ctx.save(); ctx.lineJoin = ctx.lineCap = 'round'; [[1, 1], [1, -1], [-1, -1], [-1, 1]].forEach(([a, b], i) => { const [m, n] = screen(body([a * SIDE, b * SIDE, 0.015], q, place), w, h); line([[x + m, y + n], c[i]], 9, '#fff'); line([[x + m, y + n], c[i]], 4, color); });
  ctx.beginPath(); c.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.globalAlpha = 0.28; ctx.fillStyle = color; ctx.fill(); ctx.globalAlpha = 1; ctx.strokeStyle = '#fff'; ctx.lineWidth = 11; ctx.stroke(); ctx.strokeStyle = color; ctx.lineWidth = 6; ctx.stroke(); line([P([0.05, 0, 0]), P([SIDE, 0, 0])], 6, color); ctx.restore();
}
function drawVerdict(s) {
  const since = Math.max(0, s - CUTS[4]), [w, h] = [480, 560]; ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); header(4, since); person.visible = false; const each = 0.52, k = Math.min(7, Math.floor(since / each)), u = k < 7 ? clamp((since - k * each - 0.27) / 0.25) : 0;
  const q = attitude(lying(k)).slerp(attitude(lying(Math.min(7, k + 1))), ease(u)); placeDrone(board, rows(q), DOWN); look(V(SPOT.x + 0.62, FLOOR + 0.5, SPOT.z + 1.3), V(SPOT.x, FLOOR + 0.23, SPOT.z), 31);
  D.found.forEach((found, i) => {
    const [x, y] = [50 + i * (w + 20), 460], pop = ease((since - 0.1 * i) / 0.3), pick = (n) => { const o = found.off[n]; const f = (since * 9) % (o.length - 1), j = Math.floor(f); return o[j].map((a, m) => mix(a, o[j + 1][m], f - j)); }, [a, b] = [pick(k), pick(Math.min(7, k + 1))]; // epochs a second apart
    ctx.save(); ctx.globalAlpha = pop; ctx.beginPath(); ctx.roundRect(x, y, w, h, 40); ctx.clip(); shoot(w, h, x, y); ghost(q, DOWN, a.map((v, m) => mix(v, b[m], ease(u))), [RED, TEAL][i], w, h, x, y); box(x + 20, y + 20, 300, 184, 28, 'rgba(255,254,250,0.95)'); write([TEXT.without, TEXT.with][i], x + 46, y + 72, 38, { weight: 800, max: 250 }); write(`${found.p95.toFixed(1)}°`, x + 44, y + 178, 102, { weight: 800, color: [RED, TEAL][i] }); ctx.restore();
  });
  write(TEXT.ghost, 70, 1072, 30, { weight: 600, color: MUTED }); panel(50, 1110, W - 100, 720, 44, '#fffefa');
  D.checks.forEach((c, i) => {
    const y = 1210 + 134 * i, v = ease((since - 0.5 - 0.3 * i) / 0.22), number = c.found.match(/[\d.]+/)?.[0]; if (i) box(100, y - 76, 880, 2, 1, '#ece7dc'); if (v <= 0) return; if (c.level !== 'ok') throw new Error(`not good: ${c.name}`); check(136, y - 12, 34, v);
    const words = c.name === 'Signal strength' ? (c.found === 'all alike' ? TEXT.found.level : c.found) : c.name === 'Satellites used' ? TEXT.found.sats(number) : c.name === 'Attitude while at rest' ? `${number} %` : c.name === 'Attitude error' ? `${D.found[0].p95.toFixed(1)}°` : TEXT.found.map, last = c.name === 'Antenna map';
    write(TEXT.checks[c.name], 200, y + 4, 40, { weight: 600, alpha: v, max: 470 }); write(words, 980, y + 8, last ? 68 : 52, { weight: 800, align: 'right', alpha: v, color: last ? TEAL : INK, max: 300 });
  });
}

// ---------------------------------------------------------------- 6: the end
function drawEnd(s) {
  ctx.fillStyle = PAPER; ctx.fillRect(0, 0, W, H); TEXT.end.forEach((words, i) => write(words, 70, 250 + 132 * i, 120, { weight: 800, color: i ? TEAL : INK })); tag(TEXT.tag, 70, 430, RED); panel(50, 530, W - 100, 520, 44, '#fffefa'); write(TEXT.need, 100, 612, 38, { weight: 700, color: MUTED });
  TEXT.needs.forEach((words, i) => { const u = ease((s - 0.1 - 0.12 * i) / 0.25), y = 700 + 94 * i; check(130, y - 15, 28, u); write(words, 190, y, 46, { weight: 700, alpha: u, max: 800 }); });
  panel(50, 1096, W - 100, 236, 44, '#fbe9e0', 0); write(TEXT.real, 100, 1176, 46, { weight: 800, max: 880 }); TEXT.reals.forEach((words, i) => write(words, 100, 1236 + 52 * i, 34, { weight: 500, max: 880 }));
  panel(50, 1378, W - 100, 140, 30, INK, 0.2); ctx.save(); ctx.font = '600 34px "DejaVu Sans Mono", monospace'; ctx.fillStyle = '#fff'; ctx.fillText(TEXT.cmd, 90, 1460, W - 180); ctx.restore(); panel(50, 1600, W - 100, 100, 40, TEAL, 0.2); write(TEXT.repo, W / 2, 1663, 38, { color: '#fff', align: 'center', max: W - 180 });
}

const SHOTS = [drawHook, drawRound(1, 0, 1.38), drawHands, drawRound(3, 4, 0.58), drawVerdict, (s) => drawEnd(Math.max(0, s - END))], STARTS = [...CUTS, END];
window.frames = Math.round(LENGTH * FPS);
window.frame = (n) => {
  const s = n / FPS, next = STARTS.findIndex((c, i) => i && Math.abs(s - c) < FADE / 2);
  if (next < 0) SHOTS[STARTS.findLastIndex((c) => s >= c)](s);
  else { const picture = (k) => { SHOTS[k](s); const copy = document.createElement('canvas'); copy.width = W; copy.height = H; copy.getContext('2d').drawImage(out, 0, 0); return copy; }, [a, b] = [picture(next - 1), picture(next)], push = ease((s - STARTS[next]) / FADE + 0.5); ctx.drawImage(a, -push * W, 0); ctx.drawImage(b, (1 - push) * W, 0); }
  return out.toDataURL('image/jpeg', 0.95);
};
window.info = { p95: D.found.map((f) => f.p95), seen: FIRST.size / 92, hand: HAND };
window.ready = true;
