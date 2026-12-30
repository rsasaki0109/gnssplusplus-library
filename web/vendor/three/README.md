# three.js for `attitude.html`, `antennas.html` and `drone.html`

`three.min.js`: the parts of [three.js](https://github.com/mrdoob/three.js) 0.188.0 (npm package `three`, MIT, see `LICENSE`)
that `web/js/attitudeview.js`, `droneview.js` and `dronemodel.js` use, bundled without other changes:

```bash
npm install --ignore-scripts three@0.188.0 esbuild@0.28.2
npx esbuild entry.js --bundle --minify --format=esm --legal-comments=inline --outfile=three.min.js
```

`entry.js` re-exports exactly these names; add to it when the page needs more:

```js
export {
  BoxGeometry, BufferGeometry, CanvasTexture, CircleGeometry, Color, CylinderGeometry, DirectionalLight, DoubleSide, Float32BufferAttribute, Fog, Group,
  HemisphereLight, Mesh, MeshBasicMaterial, MeshLambertMaterial, MeshPhysicalMaterial, PCFShadowMap, PerspectiveCamera, PlaneGeometry,
  Scene, SphereGeometry, Vector3, WebGLRenderer,
} from 'three';
```
