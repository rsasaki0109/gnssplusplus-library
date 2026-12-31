// Things of the films of antenna_layout and antenna_map: the stand of the target, the blur of the propellers and the beam.
import * as THREE from '../../../web/vendor/three/three.min.js';

/** The steel frame behind a round target of radius BOARD about AIM, whose feet are RISE below it. */
export function stand(scene, AIM, BOARD, RISE) {
  const steel = new THREE.MeshStandardMaterial({ color: '#8d9296', roughness: 0.7 }), dark = new THREE.MeshStandardMaterial({ color: '#4c5055', roughness: 0.8 }), up = new THREE.Vector3(0, 1, 0), solid = (g, m) => { const o = new THREE.Mesh(g, m); o.castShadow = o.receiveShadow = true; scene.add(o); return o; };
  const bar = (a, b, r = 0.11) => { const [p, q] = [a, b].map((v) => new THREE.Vector3(...v).add(AIM)), d = q.clone().sub(p), o = solid(new THREE.CylinderGeometry(r, r, d.length(), 12), steel); o.position.copy(p).addScaledVector(d, 0.5); o.quaternion.setFromUnitVectors(up, d.normalize()); };
  const back = solid(new THREE.CylinderGeometry(BOARD + 0.1, BOARD + 0.1, 0.24, 96), dark); back.rotation.x = Math.PI / 2; back.position.copy(AIM).add(new THREE.Vector3(0, 0, -0.17));
  for (const x of [-3, 3]) { bar([x, 3.2, -0.45], [x, -RISE, -0.45], 0.14); bar([x, 1.5, -0.45], [x, -RISE, -4.6]); bar([x, -RISE + 0.1, -0.45], [x, -RISE + 0.1, -4.6]); for (const z of [-0.45, -4.6]) { const foot = solid(new THREE.BoxGeometry(0.9, 0.35, 0.9), dark); foot.position.copy(AIM).add(new THREE.Vector3(x, -RISE + 0.17, z)); } }
  for (const y of [-2.6, 0, 2.6]) bar([-3.4, y, -0.45], [3.4, y, -0.45], 0.09); bar([-3, -4.6, -0.45], [3, -RISE + 0.3, -0.45], 0.08); bar([3, -4.6, -0.45], [-3, -RISE + 0.3, -0.45], 0.08);
}

/** Discs in place of the blades, which are too quick to see; given back. */
export const whirl = (drone) => drone.rotors.map((rotor) => {
  const c = document.createElement('canvas'); c.width = c.height = 256; const x = c.getContext('2d'), g = x.createRadialGradient(128, 128, 12, 128, 128, 126); for (const [r, a] of [[0, 0.5], [0.5, 0.36], [0.9, 0.32], [0.97, 0.5], [1, 0]]) g.addColorStop(r, `rgba(28,30,34,${a})`); x.fillStyle = g; x.fillRect(0, 0, 256, 256);
  const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false, side: THREE.DoubleSide })); rotor.userData.blades.visible = false;
  m.rotation.x = -Math.PI / 2; m.scale.setScalar(0.238 * rotor.userData.blades.scale.x); m.position.copy(rotor.position); m.position.y += 0.002; m.renderOrder = 1; drone.group.add(m); return m;
});

/** The beam from the camera under the nose, equally wide on the screen all along, and its spot: call with both ends, or without the second for none; `size` makes both smaller. */
export function makeBeam(scene, camera) {
  const beam = [['#0b5bd3', 0.0052, 0.8], ['#a9cbff', 0.0015, 1]].map(([color, width, opacity], n) => { const m = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false, fog: false, toneMapped: false })); m.frustumCulled = false; m.renderOrder = 3 + n; m.userData.width = width; scene.add(m); return m; });
  const mark = [['#ffffff', 0.36], ['#0b5bd3', 0.26]].map(([color, r], n) => { const m = new THREE.Mesh(new THREE.CircleGeometry(r, 40), new THREE.MeshBasicMaterial({ color, fog: false, toneMapped: false })); m.userData.off = 0.06 + 0.02 * n; scene.add(m); return m; });
  return (from, to, size = 1) => {
    [...beam, ...mark].forEach((m) => { m.visible = Boolean(to); }); if (!to) return; const d = to.clone().sub(from).normalize();
    for (const m of beam) { const pos = []; for (const p of [from, to]) { const eye = camera.position.clone().sub(p), side = d.clone().cross(eye).normalize().multiplyScalar((size * m.userData.width * eye.length()) / 2.2); for (const s of [-1, 1]) pos.push(...p.clone().addScaledVector(side, s).toArray()); } m.geometry.dispose(); m.geometry = new THREE.BufferGeometry(); m.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); m.geometry.setIndex([0, 1, 2, 2, 1, 3]); }
    for (const m of mark) m.scale.setScalar(size), m.position.copy(to).add(new THREE.Vector3(0, 0, m.userData.off));
  };
}
