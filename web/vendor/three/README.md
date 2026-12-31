# three.js for `attitude.html`, `antennas.html`, `drone.html` and `echo.html`

`three.min.js`: the parts of [three.js](https://github.com/mrdoob/three.js) 0.188.0 (npm package `three`, MIT, see `LICENSE`)
that `web/js/attitudeview.js`, `droneview.js`, `dronemodel.js`, `dronedetail.js`, `shapes3d.js`, `cityparts.js`, `cityview.js` and `cityscape.js` use, bundled without other changes:

```bash
npm install --ignore-scripts three@0.188.0 esbuild@0.28.2
npx esbuild entry.js --bundle --minify --format=esm --legal-comments=inline --outfile=three.min.js
```

`entry.js` re-exports exactly these names; add to it when the page needs more:

```js
export {
  AdditiveBlending, BackSide, BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, CircleGeometry, Color, CylinderGeometry, DepthTexture, DirectionalLight, DoubleSide, EquirectangularReflectionMapping,
  Float32BufferAttribute, Fog, Group, HalfFloatType, HemisphereLight, IcosahedronGeometry, InstancedBufferAttribute, InstancedMesh, LinearFilter, Matrix4, Mesh, MeshBasicMaterial, MeshLambertMaterial,
  MeshPhysicalMaterial, MeshStandardMaterial, OrthographicCamera, PCFShadowMap, PMREMGenerator, PerspectiveCamera, PlaneGeometry, Points, Quaternion, RepeatWrapping, SRGBColorSpace, Scene,
  ShaderMaterial, SphereGeometry, Vector2, Vector3, WebGLRenderTarget, WebGLRenderer,
} from 'three';
```
