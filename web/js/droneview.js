// 3D view of antennas.html and drone.html: a drone above a made-up village, the wave fronts of the satellites at true spacing and the attitudes that fit.
import * as THREE from '../vendor/three/three.min.js';
import { apply, LAMBDA, SATELLITES } from './attitude_search.js';
import { buildVillage, geometry, isQuad, makeDrone, makeRig, placeDrone } from './dronemodel.js';

export const ANTENNA_COLORS = ['#c2491d', '#d99a1c', '#3a6fb0', '#8a4a9e', '#4f7d2f', '#b0457a', '#5b6470', '#8c5a2b'];
const TEAL = '#00897b', SKY = 0xe4e6e2, FONT = 'system-ui, "Hiragino Sans", "Noto Sans JP", sans-serif';
const MOST_GHOSTS = 400;
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const enu = (v) => new THREE.Vector3(v[0], v[2], -v[1]);
const rgb = (c) => { const k = new THREE.Color(c); return [k.r, k.g, k.b]; };

/** `label`: size of the name tags, `village`: see buildVillage; both only for the film of scripts/promo/drone_page. */
export function makeDroneView(canvas, { label = 1, frame = TEAL, village = { houses: 170, trees: 420, ball: [9, 6] } } = {}) {
  const gl = document.createElement('canvas');
  const renderer = new THREE.WebGLRenderer({ canvas: gl, antialias: true, preserveDrawingBuffer: true });
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
  const scene = new THREE.Scene(); scene.background = new THREE.Color(SKY); scene.fog = new THREE.Fog(SKY, 50, 330);
  const camera = new THREE.PerspectiveCamera(34, 1.6, 0.05, 500);
  scene.add(new THREE.HemisphereLight(0xffffff, 0xd8cfc2, 1.7));
  const at = new THREE.Vector3(-14, 34, 14); // where the drone hovers
  const sun = new THREE.DirectionalLight(0xffeccf, 2.4); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1, near: 5, far: 12 }); sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.004; // the drone's own shadow; the ground is too far down to matter
  sun.target.position.copy(at); sun.position.copy(at).add(new THREE.Vector3(3.8, 7.8, 3.3)); scene.add(sun, sun.target);
  buildVillage(scene, village);
  let drone = null; let places = []; let reach = 1; // how much larger than a 40 cm drone
  const glass = (more = {}) => new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, fog: false, side: THREE.DoubleSide, ...more });
  const layer = (material, order) => { const m = new THREE.Mesh(new THREE.BufferGeometry(), material); m.frustumCulled = false; m.renderOrder = order; scene.add(m); return m; };
  const waves = layer(glass(), 2), ghosts = layer(glass({ depthWrite: true }), 1), answer = layer(glass({ depthTest: false }), 4);
  const redo = (mesh, pos, col) => { mesh.geometry.dispose(); mesh.geometry = geometry(pos, col, true); mesh.visible = pos.length > 0; };
  const quad = (pos, col, a, b, c, d, k) => { for (const p of [a, b, c, c, b, d]) { pos.push(p.x, p.y, p.z); col.push(...k); } };
  const teal = rgb(TEAL), answered = rgb(frame), arm = rgb('#6f7779');

  /** Wave fronts of one satellite between `near` and `far` metres, `half` = half the width of a front. */
  function fronts(pos, col, u, shift, near, far, half, alpha, rim) {
    const a = new THREE.Vector3(0, 1, 0).cross(u).normalize(), b = u.clone().cross(a).normalize();
    const P = (r, x, y) => at.clone().addScaledVector(u, r).addScaledVector(a, x).addScaledVector(b, y); const h = half, l = Math.max(0.0022, half * 0.014);
    for (let n = Math.ceil((near + shift) / LAMBDA); n * LAMBDA - shift < far; n += 1) {
      const r = n * LAMBDA - shift, e = clamp((r - near) / 0.25, 0, 1) * clamp((far - r) / (0.35 * (far - near)), 0, 1); if (e <= 0) continue;
      const [k, w] = [[...teal, alpha * e], [...teal, rim * e]]; quad(pos, col, P(r, -h, -h), P(r, h, -h), P(r, -h, h), P(r, h, h), k);
      for (const s of [-1, 1]) { quad(pos, col, P(r, -h, s * h - l), P(r, h, s * h - l), P(r, -h, s * h + l), P(r, h, s * h + l), w); quad(pos, col, P(r, s * h - l, -h), P(r, s * h - l, h), P(r, s * h + l, -h), P(r, s * h + l, h), w); }
    }
  }
  // the attitudes that fit, as four thin arms with the caps of the antennas
  let part = [];
  function shape() {
    part = []; const add = (g, m, color) => { const q = (g.index ? g.toNonIndexed() : g).attributes; for (let i = 0; i < q.position.count; i += 1) part.push([m(q.position.getX(i), q.position.getY(i), q.position.getZ(i)), color]); };
    places.forEach((p, n) => {
      const r = Math.hypot(p[0], p[1]), [c, s] = [p[0] / r, p[1] / r]; add(new THREE.BoxGeometry(r, 0.004, 0.006), (x, y, z) => [c * (x + r / 2) - s * z, s * (x + r / 2) + c * z, y], [...arm, 0.5]);
      add(new THREE.CylinderGeometry(0.02, 0.02, 0.008, 12), (x, y, z) => [p[0] + x, p[1] + z, y], [...rgb(ANTENNA_COLORS[n]), 0.95]);
    });
  }
  function setPlaces(next, scale = 1) {
    places = next; reach = scale; const box = reach; Object.assign(sun.shadow.camera, { left: -box, right: box, top: box, bottom: -box }); sun.shadow.camera.updateProjectionMatrix();
    if (drone) { scene.remove(drone.group); drone.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); }); }
    drone = isQuad(places) ? makeDrone(places, ANTENNA_COLORS) : makeRig(places, ANTENNA_COLORS); scene.add(drone.group); shape();
  }
  /** fits: [{ R }]; `known`: one answer is left, drawn as a green frame. */
  function setFits(fits, known) {
    const [pos, col] = [[], []]; const step = Math.max(1, fits.length / MOST_GHOSTS);
    if (!known) for (let i = 0; i < fits.length; i += step) for (const [p, k] of part) { const v = enu(apply(fits[Math.floor(i)].R, p)); pos.push(at.x + v.x, at.y + v.y, at.z + v.z); col.push(...k); }
    redo(ghosts, pos, col); frameR = known ? fits[0].R : null;
  }
  let frameR = null;
  function drawAnswer() {
    const [pos, col] = [[], []];
    if (frameR) {
      const P = (p) => at.clone().add(enu(apply(frameR, p))), k = [...answered, 1], half = Math.max(...places.map((p) => Math.hypot(p[0], p[1]))) / Math.SQRT2, tip = 1.8 * half;
      const line = (p, q) => { const d = q.clone().sub(p), side = d.clone().cross(camera.position.clone().sub(p)).normalize().multiplyScalar(0.0035 * reach); quad(pos, col, p.clone().add(side), q.clone().add(side), p.clone().sub(side), q.clone().sub(side), k); };
      places.forEach((p, i) => line(P(p), P(places[(i + 1) % places.length]))); line(P([0, 0, 0]), P([tip, 0, 0])); for (const s of [-1, 1]) line(P([tip, 0, 0]), P([tip - 0.04 * reach, 0.025 * s * reach, 0])); line(P([0, 0, 0]), P([0, 0, 1.3 * half]));
    }
    redo(answer, pos, col);
  }

  const view = { az: 200, el: 14, dist: 2.45 };
  const spot = (v, W, H) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
  /** state: { R (null: no vehicle to show), used: [indices], wave: index or null, shift: metres the waves have moved, spin: radians, off: [indices of antennas without data] } */
  function draw({ R, used, wave, shift, spin, off = [] }) {
    const scale = Math.min(2, window.devicePixelRatio || 1), W = Math.round(canvas.clientWidth * scale), H = Math.round(canvas.clientHeight * scale); if (!W || !H) return;
    if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; renderer.setSize(W, H, false); }
    drone.group.visible = Boolean(R); if (R) placeDrone(drone.group, R, at); drone.rotors.forEach((r, i) => { r.rotation.y = (i % 2 ? -1 : 1) * (spin + i); });
    const [a, e] = [(view.az * Math.PI) / 180, (view.el * Math.PI) / 180]; const look = at.clone().add(new THREE.Vector3(0, 0.05, 0));
    camera.aspect = W / H; camera.fov = W / H < 1.2 ? 42 : 34; camera.updateProjectionMatrix();
    camera.position.copy(look).add(new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), -Math.cos(a) * Math.cos(e)).multiplyScalar(view.dist * reach)); camera.lookAt(look); camera.updateMatrixWorld();
    const [pos, col] = [[], []];
    for (const n of used) if (n !== wave) { const u = enu(SATELLITES[n].dir); const facing = clamp((0.75 - camera.position.clone().sub(at).normalize().dot(u)) / 0.3, 0, 1); if (facing) fronts(pos, col, u, shift, 0.35, 2.6, 0.085, 0.16 * facing, 0.85 * facing); }
    if (wave !== null) fronts(pos, col, enu(SATELLITES[wave].dir), shift, -0.6, 1.7, 0.42, 0.09, 0.9);
    redo(waves, pos, col); drawAnswer(); renderer.render(scene, camera);
    const ctx = canvas.getContext('2d'); ctx.drawImage(gl, 0, 0); const q = label * scale * clamp(canvas.clientWidth / 760, 0.72, 1.1);
    const pill = (text, x, y, color, r) => { ctx.font = `700 ${14 * q}px ${FONT}`; const w = Math.max(2 * r, ctx.measureText(text).width + 16 * q); ctx.fillStyle = color; ctx.beginPath(); ctx.roundRect(x - w / 2, y - r, w, 2 * r, r); ctx.fill(); ctx.fillStyle = '#fff'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillText(text, x, y + q); };
    const placed = [];
    for (const n of used) {
      let [x, y] = spot(at.clone().addScaledVector(enu(SATELLITES[n].dir), n === wave ? 0.8 : 0.62), W, H); if (x < 26 * q || x > W - 26 * q || y < 14 * q || y > H - 14 * q) continue;
      while (placed.some(([u, v]) => Math.abs(u - x) < 48 * q && Math.abs(v - y) < 24 * q)) y -= 3 * q; placed.push([x, y]); pill(SATELLITES[n].name, x, y, TEAL, 11 * q);
    }
    if (R) places.forEach((p, k) => {
      const [x, y] = spot(at.clone().add(enu(apply(R, p))), W, H); pill(off.includes(k) ? `${k + 1} ✕` : String(k + 1), x, y - 30 * q, off.includes(k) ? '#8b8a86' : ANTENNA_COLORS[k], 11 * q); if (wave === null) return;
      const turn = phaseTurn(R, p, wave, shift), flash = Math.exp(-turn / 0.16); ctx.strokeStyle = ANTENNA_COLORS[k]; ctx.globalAlpha = 0.35 + 0.65 * flash; ctx.lineWidth = (2 + 3 * flash) * q; ctx.beginPath(); ctx.arc(x, y, (14 + (turn < 0.5 ? 20 * (1 - flash) : 0)) * q, 0, 7); ctx.stroke(); ctx.globalAlpha = 1;
    });
  }
  return {
    draw, setPlaces, setFits, view,
    turn(dx, dy) { view.az = (view.az + dx * 0.4 + 360) % 360; view.el = clamp(view.el + dy * 0.3, -12, 85); },
    zoom(k) { view.dist = clamp(view.dist * k, 1, 6); },
  };
}

/** Drag to turn, wheel or two fingers to zoom. */
export function wireView(canvas, view, redraw) {
  const fingers = new Map(); const spread = () => { const [a, b] = [...fingers.values()]; return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); fingers.set(e.pointerId, [e.clientX, e.clientY]); });
  canvas.addEventListener('pointermove', (e) => {
    const from = fingers.get(e.pointerId); if (!from) return; const before = fingers.size === 2 ? spread() : 0; fingers.set(e.pointerId, [e.clientX, e.clientY]);
    if (fingers.size === 1) view.turn(e.clientX - from[0], e.clientY - from[1]); else if (fingers.size === 2) view.zoom(before / Math.max(1, spread())); redraw();
  });
  for (const type of ['pointerup', 'pointercancel']) canvas.addEventListener(type, (e) => fingers.delete(e.pointerId));
  canvas.addEventListener('wheel', (e) => { e.preventDefault(); view.zoom(Math.exp(Math.sign(e.deltaY) * 0.12)); redraw(); }, { passive: false });
}

/** Where in the wave the antenna is, 0 to 1, as a front passes at 0. */
export function phaseTurn(R, place, sat, shift) {
  const v = apply(R, place), d = SATELLITES[sat].dir; const x = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2] + shift) / LAMBDA; return x - Math.floor(x);
}
