// WebGL city layer for the propagation and spoofing views. ENU metres, z up.
const renderers = new WeakMap();

/**
 * Fill a footprint in horizontal strips. Between consecutive vertex heights
 * the sorted edge pairs bound trapezoids, even for concave or reversed rings.
 * Horizontal edges and repeated vertices need no special treatment.
 */
export function roofTriangles(ring) {
  const levels = [...new Set(ring.map((p) => p[1]))].sort((a, b) => a - b);
  const triangles = [];
  for (let k = 1; k < levels.length; k += 1) {
    const lo = levels[k - 1];
    const hi = levels[k];
    const edges = [];
    for (let i = 0; i < ring.length; i += 1) {
      const [x, y] = ring[i];
      const [u, v] = ring[(i + 1) % ring.length];
      if (Math.min(y, v) > lo || Math.max(y, v) < hi) continue;
      const slope = (u - x) / (v - y);
      edges.push([x + (lo - y) * slope, x + (hi - y) * slope]);
    }
    edges.sort((a, b) => a[0] + a[1] - b[0] - b[1]);
    for (let i = 1; i < edges.length; i += 2) {
      const [a, b] = edges[i - 1];
      const [c, d] = edges[i];
      if (c > a) triangles.push([a, lo], [c, lo], [b, hi]);
      if (d > b) triangles.push([b, hi], [c, lo], [d, hi]);
    }
  }
  return triangles;
}

// Interleave position, face-local coordinates, dimensions and material.
// Material fields are the type (ground, kerb, wall, roof, rim), sun and seed.
// Keep the ground, building triangles and rim lines in contiguous batches.
const STRIDE = 10;

function mesh({ buildings, ground, radius }) {
  const vertices = [];
  const rims = [];
  const quad = (out, a, b, c, d) => out.push(...a, ...b, ...c, ...a, ...c, ...d);
  const base = (x, y) => [x, y, ground, 0, 0, 0, 0, 0, 0, 0];
  const r = radius * 1.4;
  quad(vertices, base(-r, -r), base(r, -r), base(r, r), base(-r, r));

  const walls = [];
  // OSM building parts often share a whole facade. Keep the tallest copy
  // of each directed edge with the same base to avoid depth flicker.
  const seen = new Set();
  for (const { ring, top, bottom } of buildings.slice().sort((a, b) => b.top - a.top)) {
    const area = ring.reduce((sum, [x, y], i) => {
      const [u, v] = ring[(i + 1) % ring.length];
      return sum + x * v - y * u;
    }, 0);
    if (!area || top <= bottom) continue;
    // Counterclockwise footprints give outward-facing walls.
    const outline = area > 0 ? ring : ring.slice().reverse();
    const seed = Math.abs(Math.sin(Math.abs(area) * 0.137 + top) * 43758.5) % 1;
    const height = top - bottom;
    for (let i = 0; i < outline.length; i += 1) {
      const [x, y] = outline[i];
      const [u, v] = outline[(i + 1) % outline.length];
      const length = Math.hypot(u - x, v - y);
      if (!length) continue;
      const key = [x, y, u, v, Math.round(bottom * 1000)].join(',');
      if (seen.has(key)) continue;
      seen.add(key);
      const nx = (v - y) / length;
      const ny = (x - u) / length;
      const sun = Math.max(0, 0.8 * nx - 0.6 * ny);
      // Pavement follows actual walls, leaving the gaps between blocks dark.
      const kerb = (a, b, s, t) => [a + t * nx, b + t * ny, ground, s, t, length, 0, 1, sun, seed];
      quad(vertices, kerb(x, y, 0, 4), kerb(u, v, length, 4), kerb(u, v, length, 0), kerb(x, y, 0, 0));
      const wall = (a, b, s, t) => [a, b, bottom + t, s, t, length, height, 2, sun, seed];
      quad(walls, wall(x, y, 0, 0), wall(u, v, length, 0), wall(u, v, length, height), wall(x, y, 0, height));
      rims.push(x, y, top, 0, 0, 0, 0, 4, sun, seed, u, v, top, 0, 0, 0, 0, 4, sun, seed);
    }
    for (const [x, y] of roofTriangles(ring)) walls.push(x, y, top, 0, 0, 0, 0, 3, 1, seed);
  }
  return {
    data: new Float32Array(vertices.concat(walls, rims)),
    street: vertices.length / STRIDE,
    solid: walls.length / STRIDE,
    lines: rims.length / STRIDE,
  };
}

const VERTEX = `#version 300 es
layout(location=0) in vec3 position;
layout(location=1) in vec4 face;
layout(location=2) in vec3 material;
uniform mat4 projection;
out vec3 world;
out vec2 uv;
flat out vec2 size;
flat out vec3 surface;

void main() {
  world = position;
  uv = face.xy;
  size = face.zw;
  surface = material;
  gl_Position = projection * vec4(position, 1.);
  // Bias coplanar pavements, overlapping building parts and roof trim.
  float bias = material.x == 4. ? 6. : material.x == 1. ? 1. : 3. * material.z;
  gl_Position.z -= bias * 1e-6 * gl_Position.w;
}`;

const FRAGMENT = `#version 300 es
precision highp float;
in vec3 world;
in vec2 uv;
flat in vec2 size;
flat in vec3 surface;
uniform float radius;
uniform float antenna;
uniform int pass;
out vec4 color;

float noise2d(vec2 p) {
  vec3 q = fract(p.xyx * vec3(.1031, .1030, .0973));
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}

vec3 facade(float sun, float seed, vec2 footprint) {
  // Fit whole window bays to each wall and filter them at oblique angles.
  vec2 bays = max(vec2(1.), round(size / vec2(2.7 + seed, 3.6)));
  vec2 p = uv / size * bays;
  vec2 pixel = max(footprint / size * bays, vec2(.001));
  vec2 cell = floor(p) + 81. * seed;
  vec2 edge = abs(fract(p) - .5);
  vec2 opening = vec2(.28 + seed * .13, .275);
  vec2 pane = 1. - smoothstep(opening - .5 * pixel, opening + .5 * pixel, edge);
  float night = noise2d(cell);
  // Few, dim, soft-coloured lit rooms: bright speckle reads as glare and shimmers as the view turns.
  float lit = .55 * smoothstep(.78, .9, night + .14 * noise2d(floor(cell / vec2(4., 1.))));
  vec3 glow = mix(vec3(.5, .72, .86), vec3(.92, .76, .55), step(.36, noise2d(cell.yx)));
  // Windows only where a bay spans several pixels; farther walls get their average tone.
  float detail = 1. - smoothstep(.05, .14, max(pixel.x, pixel.y));
  float level = uv.y / size.y;
  vec3 wall = mix(vec3(.067, .105, .21), vec3(.15, .26, .39), seed);
  wall += vec3(.2, .14, .13) * sun + vec3(.06, .1, .16) * level;
  wall += vec3(.06, .09, .13) * smoothstep(.7, .95, seed) * sin(uv.x * .3 + seed);
  wall *= .56 + .44 * smoothstep(0., min(26., size.y), uv.y);
  // A recessed sill and a faint spill from lit rooms soften the grid up close.
  float shade = smoothstep(.2, .8, fract(p.y));
  vec3 glass = wall * (.34 + .38 * shade) + glow * lit * (.29 + .5 * night + .13 * shade);
  wall += glow * lit * .075 * detail * (1. - smoothstep(.28, .5, max(edge.x, edge.y)));
  vec3 average = wall * .82 + glow * .03;
  wall = mix(average, mix(wall, glass, pane.x * pane.y * smoothstep(1., 3., size.x)), detail);
  vec2 border = min(uv, size - uv) / max(footprint, vec2(.001));
  wall += vec3(.085, .14, .2) * (1. - smoothstep(0., 1.35, min(border.x, border.y)));
  return wall;
}

void main() {
  if (pass == 1) return;
  float depth = 1. / gl_FragCoord.w;
  float front = antenna - depth;
  float range = length(world.xy) / radius;
  float kind = surface.x;
  float sun = surface.y;
  float seed = surface.z;
  vec3 rgb;
  float alpha = 1.;
  if (kind < 2.) {
    vec2 grid = abs(fract(world.xy / 25. + .5) - .5) * 25. / max(fwidth(world.xy), vec2(.001));
    rgb = vec3(.062, .1, .18) + vec3(.06, .16, .2) * exp(-range * 3.);
    rgb += vec3(.064, .1, .15) * (1. - smoothstep(.0, .85, min(grid.x, grid.y)));
    if (kind == 1.) {
      rgb += vec3(.115, .15, .215) * (1. - smoothstep(1.6, 2.6, uv.y));
      float lamp = length(vec2(mod(uv.x, 15.) - 7.5, uv.y - 1.7));
      rgb += vec3(1., .54, .18) * exp(-lamp * 1.12);
    }
    alpha = 1. - smoothstep(.78, 1.32, range);
  } else {
    // Draw the opaque city first, then just the nearest foreground surface.
    vec2 footprint = fwidth(uv);
    if ((pass == 0 && front > 0.) || (pass == 2 && front <= 0.)) discard;
    if (kind == 2.) {
      rgb = facade(sun, seed, footprint);
    } else if (kind == 3.) {
      rgb = mix(vec3(.26, .36, .52), vec3(.41, .53, .66), seed);
      rgb += .025 * noise2d(floor(world.xy / 6.));
    } else {
      rgb = vec3(.55, .78, .92);
    }
    float fog = .42 * smoothstep(20., 185., -front);
    rgb = mix(rgb, vec3(.24, .26, .49), fog);
    alpha *= 1. - smoothstep(.97, 1.54, range);
    // Perpendicular distance from the sightline through the antenna.
    float lateral = sqrt(max(0., dot(world, world) - front * front));
    float cutaway = 1. - smoothstep(14., 80., lateral);
    alpha *= 1. - (.065 + .815 * cutaway) * smoothstep(0., 12., front);
    alpha *= smoothstep(.08, .52, depth / antenna);
  }
  color = vec4(rgb * alpha, alpha);
}`;

/** One private context per visible canvas. Reuse its buffer until the street changes. */
function createRenderer(canvas) {
  const layer = document.createElement('canvas');
  const gl = layer.getContext('webgl2', { antialias: true, depth: true });
  if (!gl) return null;
  layer.addEventListener('webglcontextlost', (event) => event.preventDefault());
  layer.addEventListener('webglcontextrestored', () => renderers.delete(canvas));

  const program = gl.createProgram();
  if (!program) return null;
  for (const [type, source] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, FRAGMENT]]) {
    const shader = gl.createShader(type);
    if (!shader) return null;
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    gl.attachShader(program, shader);
    gl.deleteShader(shader);
  }
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
    gl.deleteProgram(program);
    return null;
  }
  gl.useProgram(program);
  const uniform = (name) => gl.getUniformLocation(program, name);
  const projection = uniform('projection');
  const antenna = uniform('antenna');
  const radius = uniform('radius');
  const pass = uniform('pass');
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  for (const [index, size, offset] of [[0, 3, 0], [1, 4, 3], [2, 3, 7]]) {
    gl.enableVertexAttribArray(index);
    gl.vertexAttribPointer(index, size, gl.FLOAT, false, STRIDE * 4, offset * 4);
  }
  gl.enable(gl.DEPTH_TEST);
  gl.enable(gl.CULL_FACE);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

  let current;
  let street;
  let solid;
  let lines;
  return (scene, cam) => {
    if (gl.isContextLost()) return null;
    if (current !== scene) {
      const geometry = mesh(scene);
      gl.bufferData(gl.ARRAY_BUFFER, geometry.data, gl.STATIC_DRAW);
      ({ street, solid, lines } = geometry);
      current = scene;
    }
    if (layer.width !== canvas.width) layer.width = canvas.width;
    if (layer.height !== canvas.height) layer.height = canvas.height;
    gl.viewport(0, 0, layer.width, layer.height);
    gl.uniformMatrix4fv(projection, false, cam.projection);
    gl.uniform1f(antenna, cam.toCam([0, 0, 0])[2]);
    gl.uniform1f(radius, scene.radius);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.depthFunc(gl.LEQUAL);
    gl.uniform1i(pass, 0);
    gl.drawArrays(gl.TRIANGLES, 0, street + solid);
    gl.drawArrays(gl.LINES, street + solid, lines);

    // Depth prepass keeps overlapping foreground towers from piling up opacity.
    gl.colorMask(false, false, false, false);
    gl.uniform1i(pass, 1);
    gl.drawArrays(gl.TRIANGLES, street, solid);
    gl.colorMask(true, true, true, true);
    gl.depthFunc(gl.EQUAL);
    gl.uniform1i(pass, 2);
    gl.drawArrays(gl.TRIANGLES, street, solid);
    gl.depthFunc(gl.LEQUAL);
    gl.drawArrays(gl.LINES, street + solid, lines);
    return layer;
  };
}

/** Composite immediately so the 2D canvas also contains the city on export. */
export function drawCity(ctx, scene, cam, width, height) {
  if (typeof document === 'undefined') return false;
  const canvas = ctx.canvas;
  if (!renderers.has(canvas)) renderers.set(canvas, createRenderer(canvas));
  const layer = renderers.get(canvas)?.(scene, cam);
  if (!layer) return false;
  ctx.drawImage(layer, 0, 0, width, height);
  return true;
}
