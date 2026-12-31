// The workbench with the drone on its stand, the cables and the receivers, drawn for film.js and for the film of ../overview.
// x forward of the drone (left in the picture), y up, z to its right (away from the camera).
import * as THREE from '../../../web/vendor/three/three.min.js';
import { apply } from '../../../web/js/attitude_search.js';
import { makeArmAntenna, makeDetailedDrone } from '../../../web/js/dronedetail.js';
import { placeDrone } from '../../../web/js/dronemodel.js';
import { ANTENNA_COLORS } from '../../../web/js/droneview.js';
import { makeBench, makeClamp, makePlug, ROW, SLOTS, SOCKET_Y } from './bench.js';

const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), ease = (x) => { const u = clamp(x); return u * u * (3 - 2 * u); }, mix = (a, b, u) => a + (b - a) * u;

/** A round cable through the points (Catmull-Rom). */
function tube(points, radius, each = 18, sides = 12) {
  const all = [points[0].clone().multiplyScalar(2).sub(points[1]), ...points, points.at(-1).clone().multiplyScalar(2).sub(points.at(-2))], line = [];
  for (let i = 1; i < all.length - 2; i += 1) for (let k = 0; k < each || (i === all.length - 3 && k === each); k += 1) {
    const u = k / each, [a, b, c, d] = all.slice(i - 1, i + 3), at = (x) => 0.5 * (2 * b[x] + (c[x] - a[x]) * u + (2 * a[x] - 5 * b[x] + 4 * c[x] - d[x]) * u * u + (3 * b[x] - a[x] - 3 * c[x] + d[x]) * u ** 3); const z = at('z'); line.push(new THREE.Vector3(at('x'), Math.max(at('y'), radius + 0.0004 + 0.003 * ease((-0.185 - z) / 0.012)), z)); // on the table or on the mat, never in it
  }
  const rings = []; let side = new THREE.Vector3(1, 0.3, 0.2);
  line.forEach((p, i) => { const along = line[Math.min(i + 1, line.length - 1)].clone().sub(line[Math.max(0, i - 1)]).normalize(); side = side.clone().addScaledVector(along, -side.dot(along)).normalize(); const other = along.clone().cross(side); rings.push(Array.from({ length: sides + 1 }, (_, k) => { const a = (2 * Math.PI * k) / sides, n = side.clone().multiplyScalar(Math.cos(a)).addScaledVector(other, Math.sin(a)); return [p.clone().addScaledVector(n, radius), n]; })); });
  const [pos, nor] = [[], []]; for (let i = 0; i + 1 < rings.length; i += 1) for (let k = 0; k < sides; k += 1) for (const [p, n] of [rings[i][k], rings[i][k + 1], rings[i + 1][k], rings[i + 1][k], rings[i][k + 1], rings[i + 1][k + 1]]) { pos.push(p.x, p.y, p.z); nor.push(n.x, n.y, n.z); }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); return g;
}

const PLUG_Z = ROW + 0.076;
/** Where the plug of cable k is, `u` from swapped (0) to right (1): out of the socket, over, and in. */
export function plugAt(k, u) {
  if (k > 1) return new THREE.Vector3(SLOTS[k], SOCKET_Y, PLUG_Z);
  const [from, to] = [SLOTS[1 - k], SLOTS[k]], pull = ease(u / 0.22) * ease((1 - u) / 0.22), over = ease((u - 0.2) / 0.6);
  return new THREE.Vector3(mix(from, to, over), SOCKET_Y + pull * (k ? 0.15 : 0.06), PLUG_Z + pull * (k ? 0.03 : 0.09));
}

/** The scene in `canvas`, W x H pixels, with the antennas of the drone at PLACES. */
export function makeStage(canvas, W, H, PLACES) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true }); renderer.setSize(W, H, false);
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap; renderer.toneMapping = 7; renderer.toneMappingExposure = 0.92; // 7: Khronos neutral, which the vendored three.js does not name
  const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(38, W / H, 0.05, 40);
  { // the sky, drawn once, for the light from all sides
    const c = document.createElement('canvas'); c.width = 512; c.height = 256; const x = c.getContext('2d'), g = x.createLinearGradient(0, 0, 0, 256); for (const [at, color] of [[0, '#8fb0d6'], [0.38, '#c6d5e4'], [0.5, '#e6e5df'], [0.52, '#8f8a7e'], [1, '#77726a']]) g.addColorStop(at, color); x.fillStyle = g; x.fillRect(0, 0, 512, 256); x.filter = 'blur(9px)'; for (let k = 0; k < 9; k += 1) { x.fillStyle = 'rgba(255,255,255,0.5)'; x.beginPath(); x.ellipse(60 * k + 20, 60 + 22 * Math.sin(5 * k), 44, 12, 0, 0, 7); x.fill(); }
    const sky = new THREE.CanvasTexture(c); sky.colorSpace = 'srgb'; sky.mapping = THREE.EquirectangularReflectionMapping; const lit = new THREE.PMREMGenerator(renderer); scene.environment = lit.fromEquirectangular(sky).texture; scene.environmentIntensity = 0.95; scene.background = new THREE.Color('#b9b8b0');
  }
  const sun = new THREE.DirectionalLight(0xfff0dc, 3.1); sun.position.set(1.5, 2.7, -0.9); sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096); Object.assign(sun.shadow.camera, { left: -1.25, right: 1.25, top: 1.25, bottom: -1.25, near: 0.5, far: 6 }); sun.shadow.bias = -0.0003; sun.shadow.normalBias = 0.0012; sun.shadow.radius = 2.5; scene.add(sun);
  const { lamps, BALL } = makeBench(scene), DROP = 0.112, cloth = ANTENNA_COLORS.map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.75 }));
  const drone = makeDetailedDrone(PLACES, ANTENNA_COLORS, { bare: true }); PLACES.forEach((p, k) => drone.group.add(makeArmAntenna(p, ANTENNA_COLORS[k], false))); drone.group.add(makeClamp(DROP)); drone.rotors.forEach((r, i) => { r.userData.blades.rotation.y = [0.5, -0.4, 0.9, -0.7][i]; }); scene.add(drone.group);
  const cables = PLACES.map((_, k) => { const line = new THREE.Mesh(new THREE.BufferGeometry(), cloth[k]), plug = makePlug(ANTENNA_COLORS[k]); line.castShadow = line.receiveShadow = true; line.frustumCulled = false; scene.add(line, plug); return { line, plug }; });
  let middle = new THREE.Vector3(); // of the drone, which leans about the ball of the stand
  const world = (R, p) => { const [e, n, u] = apply(R, p); return new THREE.Vector3(e, u, -n).add(middle); };
  const spot = (v) => { const q = v.clone().project(camera); return [((q.x + 1) / 2) * W, ((1 - q.y) / 2) * H]; };
  /** The drone turned by R and the cables, `plugged` from swapped (0) to right (1), seen from `turn`, `el` (radians) and `dist` of `look`, the picture moved up by `shift` pixels. */
  function draw(R, plugged, { turn, el, dist, look, shift }) {
    middle = BALL.clone(); middle = world(R, [0.022, 0, DROP]); placeDrone(drone.group, R, middle);
    camera.setViewOffset(W, H, 0, shift, W, H);
    camera.position.copy(look).add(new THREE.Vector3(Math.sin(turn) * Math.cos(el), Math.sin(el), -Math.cos(turn) * Math.cos(el)).multiplyScalar(dist)); camera.lookAt(look); camera.updateMatrixWorld();
    cables.forEach((c, i) => {
      const p = PLACES[i], plug = plugAt(i, plugged), far = p[1] < 0, long = Math.hypot(p[0], p[1]), [a, b] = [p[0] / long, p[1] / long], side = p[0] * p[1] > 0 ? 1 : -1, on = (r, z, w = 0) => world(R, [a * r - side * b * w, b * r + side * a * w, z]);
      const leave = on(long - 0.085, -0.075, 0.022), lift = plug.y - SOCKET_Y, rest = 0.0042, tip = 0.5 * Math.min(1, lift / 0.06) * (i ? 0.4 : 1), tail = (at) => plug.clone().add(new THREE.Vector3(0, -at * Math.sin(tip), at * Math.cos(tip)));
      const path = [on(long - 0.020, -0.017), on(long - 0.024, -0.0225, 0.002), on(long - 0.045, -0.026, 0.012), on(long - 0.066, -0.044, 0.021), leave, new THREE.Vector3(mix(leave.x, plug.x, 0.42), far ? 0.115 : 0.14, far ? 0.0 : -0.145), new THREE.Vector3(mix(leave.x, plug.x, 0.80), rest + 0.30 * lift + (i === 1 ? 0.009 : 0) + (far ? 0.004 : 0), PLUG_Z + 0.140 + (far ? 0.03 : 0)), new THREE.Vector3(mix(leave.x, plug.x, 0.985), rest + 0.72 * lift + (i === 1 ? 0.008 : 0.001), PLUG_Z + 0.088), tail(0.052).add(new THREE.Vector3(0, -0.002, 0)), tail(0.040), tail(0.030)];
      c.line.geometry.dispose(); c.line.geometry = tube(path, 0.0035, 14, 14); c.plug.position.copy(plug); c.plug.rotation.x = tip;
    });
    renderer.render(scene, camera);
  }
  /** The computed attitude as a green frame. */
  function drawFrame(ctx, solved) {
    const path = (...points) => { ctx.beginPath(); points.map((p) => spot(world(solved, p))).forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.stroke(); };
    ctx.save(); ctx.lineJoin = 'round'; ctx.lineCap = 'round'; for (const [color, width] of [['rgba(255,255,255,0.85)', 11], ['#00a08c', 7]]) { ctx.strokeStyle = color; ctx.lineWidth = width; path(...PLACES, PLACES[0]); path([0, 0, 0], [0.36, 0, 0]); path([0.32, 0.025, 0], [0.36, 0, 0], [0.32, -0.025, 0]); path([0, 0, 0], [0, 0, 0.17]); } ctx.restore();
  }
  return { lamps, world, spot, draw, drawFrame, at: (x, y, z) => new THREE.Vector3(x, y, z) };
}
