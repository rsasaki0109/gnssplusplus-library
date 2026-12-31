// The town of echo.html at dusk, around the real outlines and heights of the buildings: windows with rooms behind them, streets with traffic, trees, roof gear, sky and glow.
// Only the outlines and heights of `buildings` are data (PLATEAU).  Everything else is made up here for looks and has no part in the signals:
// what is added stays below the ways of the signals from the flight.
import * as THREE from '../vendor/three/three.min.js';
import { roofTriangles } from './prop_city.js';

const TURN = (12 * Math.PI) / 180, [C, S] = [Math.cos(TURN), Math.sin(TURN)]; // the blocks stand turned by 12 degrees
export const STREET = 6; // height of the streets in the data (m)
/** Made-up streets in the gaps between the blocks and beyond them: where they are across, half the width, and from where to where along. */
const FAR = 1500, [RUN_V, RUN_U] = [
  [[-30, 9], [91.5, 7], [-285, 8], [-165, 6.5, 84, FAR], [315, 9], [-400, 7], [-520, 9], [-650, 7], [-800, 9], [425, 7], [540, 9], [660, 7], [800, 9]],
  [[84, 11], [-104, 8, -190, 91], [-290, 9], [285, 9], [-395, 7], [-510, 9], [-640, 7], [-790, 9], [390, 7], [505, 9], [640, 7], [790, 9]],
].map((list) => list.map(([at, half, from = -FAR, to = FAR]) => ({ at, half, from, to })));
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), toUV = (x, y) => [x * C + y * S, -x * S + y * C], toXY = (u, v) => [u * C - v * S, u * S + v * C];

const NOISE = `
float h1(vec2 p){ vec3 q=fract(vec3(p.xyx)*.1031); q+=dot(q,q.yzx+33.33); return fract((q.x+q.y)*q.z); }
float vn(vec2 p){ vec2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f); return mix(mix(h1(i),h1(i+vec2(1,0)),f.x),mix(h1(i+vec2(0,1)),h1(i+vec2(1,1)),f.x),f.y); }
float fbm(vec2 p){ float a=.5,s=0.; for(int i=0;i<5;i++){ s+=a*vn(p); p=mat2(1.6,1.2,-1.2,1.6)*p; a*=.5; } return s; }`;
// The sun has just gone down where it does in July, north of west.
const SUN = new THREE.Vector3(-0.86, 0.115, -0.5).normalize();
const SKY = `
const vec3 SUN=vec3(${SUN.x.toFixed(4)},${SUN.y.toFixed(4)},${SUN.z.toFixed(4)});
vec3 air(vec3 d){ float y=max(d.y,0.),near=.5+.5*dot(normalize(vec3(d.x,0.,d.z)+1e-5),normalize(vec3(SUN.x,0.,SUN.z)));
  vec3 low=mix(vec3(.115,.125,.235),vec3(.92,.36,.15),pow(near,3.4)), mid=mix(vec3(.050,.080,.205),vec3(.25,.17,.27),pow(near,2.2)), top=vec3(.010,.022,.080);
  vec3 c=mix(low,mid,smoothstep(.0,.2,y)); c=mix(c,top,smoothstep(.12,.75,y)); float s=max(dot(d,SUN),0.); return c+vec3(1.3,.5,.16)*(.35*pow(s,18.)+.9*pow(s,120.)); }
vec3 haze(vec3 d){ return air(normalize(vec3(d.x,.05,d.z)))*.78; }`;
const HAZE = `
vec3 far_=vWorld-cameraPosition; float len_=length(far_); vec3 dir_=far_/len_; float thick_=1.-exp(-len_*.00085*mix(1.25,.35,clamp((vWorld.y+cameraPosition.y)/260.,0.,1.)));
gl_FragColor.rgb=mix(gl_FragColor.rgb,haze(dir_),clamp(thick_,0.,1.));`;

/** A lit standard material with places in the world, haze, and code of our own at the usual spots. */
function lit(options, { vertexHead = '', vertex = '', head = '', surface = '', bump = '', glow = '', uniforms = {} } = {}) {
  const m = new THREE.MeshStandardMaterial(options);
  m.onBeforeCompile = (s) => {
    Object.assign(s.uniforms, uniforms);
    s.vertexShader = s.vertexShader.replace('#include <common>', `#include <common>\nvarying vec3 vWorld; varying vec3 vFace; uniform float uTime;\n${vertexHead}`)
      .replace('#include <begin_vertex>', `#include <begin_vertex>\n${vertex}`)
      .replace('#include <fog_vertex>', '#include <fog_vertex>\nvec4 at_=vec4(transformed,1.); vec3 up_=objectNormal;\n#ifdef USE_INSTANCING\nat_=instanceMatrix*at_; up_=mat3(instanceMatrix)*up_;\n#endif\nvWorld=(modelMatrix*at_).xyz; vFace=normalize(mat3(modelMatrix)*up_);');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>\nvarying vec3 vWorld; varying vec3 vFace; uniform float uTime;\n${NOISE}\n${SKY}\n${head}`)
      .replace('#include <color_fragment>', `#include <color_fragment>\nfloat rough_=roughness, metal_=metalness; vec3 glow_=vec3(0.);\n${surface}`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor=rough_;').replace('#include <metalnessmap_fragment>', 'float metalnessFactor=metal_;')
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>\n${bump}`)
      .replace('#include <emissivemap_fragment>', `${glow}\ntotalEmissiveRadiance+=glow_;`)
      .replace('#include <fog_fragment>', HAZE);
  };
  m.customProgramCacheKey = () => vertex + surface + bump; return m;
}

// ---------------------------------------------------------------- walls
const WALL_HEAD = `varying vec2 vWall; flat varying vec4 vKind;
/* the share of a pixel \`w\` wide at x that lies between a and b of every unit */
float within(float x,float a,float b,float w){ w=max(w,1e-4); vec2 e=vec2(x-.5*w,x+.5*w), i=floor(e)*(b-a)+clamp(fract(e)-a,0.,b-a); return clamp((i.y-i.x)/w,0.,1.); }`;
const WALL = `
float W=vKind.z, H=vKind.w, u=vWall.x, v=vWall.y, seed=vKind.x, kind=vKind.y; float cw=1.6, fh=3.9, fx=.045, fy=.2, share=.42; vec3 stone=vec3(.30,.29,.30), pane=vec3(.17,.22,.28); float sheen=.8;
if(kind<.5){ stone=mix(vec3(.10,.115,.14),vec3(.17,.17,.18),h1(vec2(seed,1.))); sheen=.95; }                                       /* curtain wall */
else if(kind<1.5){ cw=3.3; fh=3.8; fx=.17; fy=.36; stone=mix(vec3(.42,.39,.36),vec3(.33,.35,.38),h1(vec2(seed,2.))); share=.36; } /* stone with windows */
else if(kind<2.5){ cw=2.4; fh=3.7; fx=.02; fy=.45; stone=mix(vec3(.46,.44,.42),vec3(.30,.27,.26),h1(vec2(seed,3.))); share=.4; }  /* bands */
else { cw=2.9; fh=3.1; fx=.24; fy=.42; stone=mix(vec3(.47,.42,.36),vec3(.36,.27,.23),h1(vec2(seed,4.))); share=.33; }              /* flats */
float n=max(1.,floor(W/cw+.5)); cw=W/n; vec2 g=vec2(u/cw,v/fh), w=fwidth(vec2(u/cw,v/fh)), id=floor(g), f=fract(g);
bool top=v>H-1.3, foot=v<5.2; float m=within(g.x,fx,1.-fx,w.x)*within(g.y,fy*.75,1.-fy*.25,w.y); if(top||W<1.1) m=0.;
vec3 N=vFace, V=normalize(vWorld-cameraPosition), T=normalize(cross(vec3(0.,1.,0.),N)); if(dot(N,V)>0.) m=0.;
float wide=kind<.5?4.:kind<2.5?3.:2.; vec2 room=vec2(floor(id.x/wide),id.y); float r=h1(room+seed*7.3), rf=h1(vec2(id.y,seed*3.1));
float onShare=share*(rf<.2?1.9:rf>.72?.45:1.), on=step(r,onShare), tone=h1(room.yx+seed*1.7); vec3 lamp=mix(mix(vec3(1.,.72,.42),vec3(1.,.86,.66),tone),vec3(.80,.92,1.),step(.74,tone)); if(kind>2.5) lamp=mix(vec3(1.,.62,.30),vec3(1.,.82,.58),tone);
float detail=1.-smoothstep(.10,.34,max(w.x/wide*2.,w.y)); vec3 in_=vec3(.42);
if(detail>0.&&m>0.){ /* the room behind the glass */
  vec3 D=vec3(dot(V,T),V.y,dot(V,-N)), R=vec3(wide*cw,fh,kind>2.5?4.5:7.), P=vec3(u-room.x*wide*cw,f.y*fh,0.); D.z=max(D.z,.02);
  float tx=D.x>0.?(R.x-P.x)/D.x:-P.x/min(D.x,-1e-4), ty=D.y>0.?(R.y-P.y)/D.y:-P.y/min(D.y,-1e-4), tz=R.z/D.z, t=min(tx,min(ty,tz)); vec3 q=P+D*t; vec3 c; float fall=1./(1.+.045*q.z*q.z);
  if(t==ty&&D.y>0.) c=vec3(.5)+3.6*step(abs(fract(q.x/2.4)-.5),.11)*step(abs(fract(q.z/1.9)-.5),.36)*step(kind,2.5);
  else if(t==ty) c=vec3(.15,.13,.12); else if(t==tz){ c=vec3(.52)*(.75+.5*h1(room+4.)); float k=h1(vec2(floor(q.x/1.1),id.y+seed)), j=h1(vec2(floor(q.x/2.3),id.y*3.+seed)); if(q.y<.7+1.3*k) c*=.22+.4*k; else if(j>.62&&q.y>1.2&&q.y<2.3&&abs(fract(q.x/2.3)-.5)<.33) c=mix(vec3(.10,.16,.24),vec3(.5,.28,.16),h1(vec2(j,3.)))*1.3; } else c=vec3(.42)*(.8+.4*h1(room+9.));
  if(q.y<1.15&&t!=ty) c*=.45; float desk=h1(floor(q.xz/vec2(1.5,1.8))+room*3.); if(t==ty&&D.y<0.&&desk>.4) c=vec3(.32,.26,.2)*(.6+.6*desk); float person=h1(vec2(floor(q.x/1.6),room.y+seed*5.)); vec2 pq=vec2(fract(q.x/1.6)-.5,q.y); if(person>.86&&t==tz&&abs(pq.x)<.16&&pq.y<1.7) c*=.12;
  in_=mix(in_,c*fall*1.35*mix(vec3(1.),vec3(1.08,.96,.86),h1(room+6.)),detail); }
float blind=h1(id+seed*2.1); if(blind<.4) { float drop=1.-blind*2.1; in_=mix(in_,vec3(.30)*(.92+.16*step(.5,fract(f.y*18.))*detail),smoothstep(drop-.02,drop+.02,f.y)); }
float blur=smoothstep(.5,1.6,max(w.x/wide,w.y)); on=mix(on,share*.95,blur); lamp=mix(lamp,vec3(1.,.82,.6),blur);
float F=.06+.94*pow(1.-abs(dot(N,V)),4.); glow_=m*(1.-F)*(on*lamp*in_*(.62+.75*h1(room+2.))+(1.-on)*vec3(.006,.008,.014));
float stain=.82+.3*fbm(vec2(u*.35,v*.09)+seed); vec3 wall=stone*stain; float joint=within(g.x*.5,.0,.02,w.x*.5); wall*=1.-.25*joint;
if(foot&&W>4.&&dot(N,V)<0.){ /* shops */
  float cs=W/max(1.,floor(W/6.5+.5)), k=floor(u/cs), fs=fract(u/cs), wx=fwidth(u/cs); float shop=h1(vec2(k,seed*9.)), open=step(.3,shop); m=within(u/cs,.05,.95,wx)*smoothstep(.3,.5,v)*(1.-smoothstep(3.5,3.7,v));
  vec3 tint=mix(vec3(1.,.78,.5),vec3(.85,.95,1.),step(.6,fract(shop*7.))); float shelf=.6+.6*h1(vec2(floor(u/.55),floor(v/.6)+k)); float people=step(.78,h1(vec2(floor(u/.8),seed)))*step(v,1.9); glow_=m*open*tint*(.55+.6*smoothstep(1.,3.4,v))*shelf*(1.-.75*people);
  float sign=within(u/cs,.12,.88,wx)*smoothstep(3.95,4.05,v)*(1.-smoothstep(4.75,4.85,v)); vec3 hue=.5+.5*cos(6.283*(fract(shop*13.)+vec3(0.,.33,.67))); glow_+=sign*open*mix(vec3(1.,.9,.75),hue,.65)*2.2*step(.35,fract(shop*3.)); }
if(H>95.&&top){ glow_+=vec3(1.,.78,.5)*.35*smoothstep(H-1.3,H-1.,v)*(1.-smoothstep(H-.9,H-.6,v)); }
diffuseColor.rgb=mix(wall,pane*(.8+.4*h1(id+seed)),m); rough_=mix(.86,.07,m); metal_=mix(0.,sheen,m);
float shade=.45+.55*smoothstep(0.,38.,v); diffuseColor.rgb*=shade;`;
const WALL_BUMP = 'if(m>.01){ vec2 tilt=vec2(h1(id+seed*5.),h1(id.yx+seed*6.))-.5; normal=normalize(normal+.022*(1.-blur)*m*mat3(viewMatrix)*(T*tilt.x+vec3(0.,1.,0.)*tilt.y)); }';

function wallGeometry(list) { // [ring, base, top, seed, kind]
  const [pos, nor, wall, sort] = [[], [], [], []];
  for (const [ring, base, top, seed, kind] of list) {
    let area = 0; ring.forEach((a, i) => { const b = ring[(i + 1) % ring.length]; area += a[0] * b[1] - b[0] * a[1]; }); const round = area > 0 ? ring : [...ring].reverse(), high = top + 1.3; // with a parapet
    round.forEach((a, i) => {
      const b = round[(i + 1) % round.length], long = Math.hypot(b[0] - a[0], b[1] - a[1]); if (long < 0.02) return; const n = [(b[1] - a[1]) / long, 0, (b[0] - a[0]) / long], P = (q, z) => [q[0], z, -q[1]];
      for (const [q, u, z] of [[a, 0, base], [b, long, base], [b, long, high], [a, 0, base], [b, long, high], [a, 0, high]]) { pos.push(...P(q, z)); nor.push(...n); wall.push(u, z - base, long, high - base); sort.push(seed, kind); }
    });
  }
  const g = new THREE.BufferGeometry(); for (const [name, data, size] of [['position', pos, 3], ['normal', nor, 3], ['aWall', wall, 4], ['aKind', sort, 2]]) g.setAttribute(name, new THREE.Float32BufferAttribute(data, size)); return g;
}
function roofGeometry(list) { const pos = [], nor = []; for (const [ring, , top] of list) roofTriangles(ring).forEach(([x, y]) => { pos.push(x, top, -y); nor.push(0, 1, 0); }); const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); return g; }

// ---------------------------------------------------------------- streets
const roadsGlsl = (list) => list.map(({ at, half, from, to }) => `road(p,q,vec4(${[at, half, from, to].map((v) => v.toFixed(1)).join(',')}),best);`).join(' ');
const GROUND_HEAD = `uniform sampler2D uSpill;
/* nearest street of one direction: metres across, half width, along; w: how far outside */
void road(float p,float q,vec4 r,inout vec4 best){ float out_=max(abs(p-r.x)-r.y,max(r.z-q,q-r.w)); if(out_<best.w) best=vec4(p-r.x,r.y,q,out_); }
vec4 alongV(vec2 a){ vec4 best=vec4(0.,1.,0.,1e4); float p=a.x,q=a.y; ${roadsGlsl(RUN_V)} return best; }
vec4 alongU(vec2 a){ vec4 best=vec4(0.,1.,0.,1e4); float p=a.y,q=a.x; ${roadsGlsl(RUN_U)} return best; }
float line(float x,float at,float half_,float w){ return clamp((half_+.5*w-abs(x-at))/max(w,1e-3),0.,1.)*min(1.,2.*half_/max(w,1e-3)); }
float paint(vec4 r,float cross_,float w){ if(r.w>0.) return 0.; float x=abs(r.x), h=r.y, s=0.; float clear_=smoothstep(8.,8.4,cross_);
  s+=clear_*(line(x,.18,.07,w)+line(x,h-.5,.08,w)); if(h>8.) s+=clear_*line(x,h*.5,.07,w)*step(.45,fract(r.z/10.));
  s+=step(2.,cross_)*step(cross_,6.)*step(.5,fract(r.x/.95))*step(x,h-.6)*(1.-smoothstep(.25,.9,w)); s+=step(7.,cross_)*step(cross_,7.5)*step(x,h-.4); return clamp(s,0.,1.); }
float pools(vec4 r){ float side=r.w-1.2, s=(fract(r.z/28.)-.5)*28.; return exp(-(side*side+s*s)/62.)*step(-20.,r.w)+.22*exp(-(side*side)/160.); }`;
const GROUND = `
vec2 a=vec2(vWorld.x*${C.toFixed(6)}-vWorld.z*${S.toFixed(6)}, -vWorld.x*${S.toFixed(6)}-vWorld.z*${C.toFixed(6)}); vec4 rv=alongV(a), ru=alongU(a); float w=length(fwidth(a))*.7, off=min(rv.w,ru.w);
float grain=vn(a*6.)*.5+vn(a*1.3)*.5, patchy=fbm(a*.045); vec3 tar=vec3(.040,.042,.048)*(.75+.5*grain)*(.8+.5*patchy);
float marks=max(paint(rv,ru.w,w),paint(ru,rv.w,w)); tar=mix(tar,vec3(.62),marks*(.55+.35*grain));
vec2 tile=a/1.2; float seam=max(line(fract(tile.x),.5,.03,w/1.2),line(fract(tile.y),.5,.03,w/1.2)); vec3 walk=vec3(.20,.19,.185)*(.8+.3*h1(floor(tile))*(1.-smoothstep(.3,1.2,w)))*(1.-.35*seam);
vec3 plaza=mix(vec3(.13,.125,.13),vec3(.17,.16,.155),h1(floor(a/3.6)))*(.75+.5*patchy), grass=vec3(.028,.052,.024)*(.6+.9*grain)*(.6+.9*vn(a*.4)); float green=smoothstep(.52,.55,fbm(a*.022+7.)), path=abs(fract(a.x/46.+.12*sin(a.y*.045))-.5)*46.; green*=smoothstep(1.5,1.8,path);
vec3 ground=mix(plaza,grass,green*smoothstep(7.,8.,off)); ground=mix(walk,ground,smoothstep(5.4,5.6,off)); ground=mix(vec3(.34),ground,smoothstep(.12,.22,off)); ground=mix(tar,ground,smoothstep(-.04,.04,off));
diffuseColor.rgb=ground; rough_=mix(mix(.42,.2,smoothstep(.5,.62,patchy)),.88,smoothstep(-.05,.05,off));
float light=max(pools(rv)*smoothstep(-2.,0.,24.-rv.w),pools(ru)*smoothstep(-2.,0.,24.-ru.w)); vec2 at=vec2(vWorld.x,-vWorld.z)/760.+.5; vec3 spill=texture2D(uSpill,at).rgb*step(abs(at.x-.5),.5)*step(abs(at.y-.5),.5);
glow_=ground*(vec3(1.,.70,.38)*light*1.7+spill*2.2);`;

function spillMap(rings) { // light from the shops on the pavement
  const c = document.createElement('canvas'); c.width = c.height = 1024; const x = c.getContext('2d'); x.fillStyle = '#000'; x.fillRect(0, 0, 1024, 1024); const P = ([a, b]) => [(a / 760 + 0.5) * 1024, (0.5 - b / 760) * 1024];
  for (const [wide, tone] of [[20, 20], [13, 34], [7, 70], [3, 130]]) { x.globalCompositeOperation = 'lighter'; x.strokeStyle = `rgb(${tone},${tone * 0.74},${tone * 0.46})`; x.lineWidth = wide; x.lineJoin = 'round'; for (const ring of rings) { x.beginPath(); ring.forEach((p, i) => (i ? x.lineTo(...P(p)) : x.moveTo(...P(p)))); x.closePath(); x.stroke(); } }
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}
const inside = (ring, x, y) => { let odd = false; for (let i = 0, j = ring.length - 1; i < ring.length; j = i, i += 1) { const [a, b, c, d] = [...ring[i], ...ring[j]]; if ((b > y) !== (d > y) && x < ((c - a) * (y - b)) / (d - b) + a) odd = !odd; } return odd; };
const gap = (ring, x, y) => { let best = Infinity; for (let i = 0; i < ring.length; i += 1) { const [a, b] = [ring[i], ring[(i + 1) % ring.length]], [dx, dy] = [b[0] - a[0], b[1] - a[1]], s = clamp(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1)); best = Math.min(best, Math.hypot(x - a[0] - s * dx, y - a[1] - s * dy)); } return best; };

// Green for the streets that go north until 16 s, for the others from 17.5 to 29 s, then north again: seconds of driving since the start.
const GREEN = [[[-60, 16], [30.5, 90]], [[17.5, 29]]];
const driven = (t, k) => GREEN[k].reduce((sum, [a, b]) => { const x = clamp(t, a, b + 1.5) - a, whole = b + 1.5 - a, up = Math.min(x, 1.5), stop = Math.max(0, x - (whole - 1.5)); return sum + x - 1.5 * (up / 1.5) + (up * up) / 3 - (stop * stop) / 3; }, 0);

// ---------------------------------------------------------------- glow, tone and grain after the drawing
const QUAD = 'varying vec2 vUv; void main(){ vUv=uv; gl_Position=vec4(position.xy,0.,1.); }';
function makeFinish(renderer, samples) {
  const flat = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1), stage = new THREE.Scene(), quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2)); quad.frustumCulled = false; stage.add(quad);
  const make = (uniforms, fragmentShader, more = {}) => new THREE.ShaderMaterial({ uniforms, vertexShader: QUAD, fragmentShader: `varying vec2 vUv; ${fragmentShader}`, depthTest: false, depthWrite: false, toneMapped: false, ...more });
  const target = (s = 0) => new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples: s, depthBuffer: s >= 0 && s !== 0 }); const main = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples }), steps = Array.from({ length: 5 }, () => target());
  const down = make({ tex: { value: null }, px: { value: new THREE.Vector2() }, first: { value: 0 } }, `uniform sampler2D tex; uniform vec2 px; uniform float first; vec3 s(vec2 o){ vec3 c=min(texture2D(tex,vUv+o*px).rgb,vec3(12.)); if(first>.5){ float l=max(c.r,max(c.g,c.b)); c*=smoothstep(.85,1.9,l); } return c; }
    void main(){ gl_FragColor=vec4(s(vec2(0.))*.25+(s(vec2(1.,1.))+s(vec2(-1.,1.))+s(vec2(1.,-1.))+s(vec2(-1.,-1.)))*.125+(s(vec2(2.,0.))+s(vec2(-2.,0.))+s(vec2(0.,2.))+s(vec2(0.,-2.)))*.0625,1.); }`);
  const up = make({ tex: { value: null }, px: { value: new THREE.Vector2() } }, `uniform sampler2D tex; uniform vec2 px; vec3 s(vec2 o){ return texture2D(tex,vUv+o*px).rgb; }
    void main(){ gl_FragColor=vec4((s(vec2(0.))*4.+(s(vec2(1.,0.))+s(vec2(-1.,0.))+s(vec2(0.,1.))+s(vec2(0.,-1.)))*2.+s(vec2(1.,1.))+s(vec2(-1.,1.))+s(vec2(1.,-1.))+s(vec2(-1.,-1.)))/16.,1.); }`, { transparent: true, blending: THREE.AdditiveBlending });
  const last = make({ tex: { value: null }, soft: { value: null }, seed: { value: 0 } }, `uniform sampler2D tex,soft; uniform float seed; ${NOISE}
    vec3 film(vec3 x){ x*=.92; return clamp((x*(2.51*x+.03))/(x*(2.43*x+.59)+.14),0.,1.); }
    void main(){ vec3 c=texture2D(tex,vUv).rgb+texture2D(soft,vUv).rgb*.20; vec2 e=vUv-.5; c*=1.-.62*dot(e,e); c=film(c); c=mix(c,c*c*(3.-2.*c),.18); c=mix(12.92*c,1.055*pow(max(c,1e-4),vec3(1./2.4))-.055,step(.0031308,c)); c+=(h1(vUv*vec2(1913.,1071.)+seed)-.5)*.014; gl_FragColor=vec4(c,1.); }`);
  const pass = (material, to, clear = true) => { quad.material = material; renderer.autoClear = clear; renderer.setRenderTarget(to); renderer.render(stage, flat); renderer.autoClear = true; };
  return {
    main,
    size(w, h) { if (main.width === w && main.height === h) return; main.setSize(w, h); steps.forEach((t, i) => t.setSize(Math.max(2, w >> (i + 1)), Math.max(2, h >> (i + 1)))); },
    draw(seed) {
      let from = main; steps.forEach((t, i) => { down.uniforms.tex.value = from.texture; down.uniforms.px.value.set(1 / from.width, 1 / from.height); down.uniforms.first.value = i ? 0 : 1; pass(down, t); from = t; });
      for (let i = steps.length - 1; i > 0; i -= 1) { up.uniforms.tex.value = steps[i].texture; up.uniforms.px.value.set(1 / steps[i].width, 1 / steps[i].height); pass(up, steps[i - 1], false); }
      last.uniforms.tex.value = main.texture; last.uniforms.soft.value = steps[0].texture; last.uniforms.seed.value = seed; pass(last, null);
    },
  };
}

/** Builds the town into `scene`. `route`: places of the flight (east, north, up) to keep clear of. Returns { update(seconds), render(camera) }. */
export function makeCityscape(renderer, scene, buildings, route, { light = false } = {}) {
  let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }, pick = (list) => list[Math.floor(rnd() * list.length)]; const time = { value: 0 }, go = { value: new THREE.Vector2() }, uniforms = { uTime: time, uGo: go };
  // Sky, drawn once into a picture that also lights the town and shows in the glass.
  const canvasSky = new THREE.WebGLRenderTarget(light ? 1024 : 2048, light ? 512 : 1024, { type: THREE.HalfFloatType, depthBuffer: false }); { // clouds lit from below, a few stars, far hills
    const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({ vertexShader: QUAD, depthTest: false, toneMapped: false, fragmentShader: `varying vec2 vUv; ${NOISE} ${SKY}
      void main(){ float az=(vUv.x-.5)*6.2831853, el=(vUv.y-.5)*3.14159265; vec3 d=vec3(cos(el)*cos(az),sin(el),cos(el)*sin(az)); vec3 c=air(d);
        if(d.y>0.){ float star=step(.9985,h1(floor(vec2(az*260.,el*260.))))*smoothstep(.35,.8,d.y); c+=star*.5*h1(floor(vec2(az*260.,el*260.))+3.);
          vec2 p=d.xz/(d.y+.09); float a=fbm(p*vec2(.55,.95)+3.), b=fbm(p*vec2(1.7,2.6)+a*2.2+9.), cover=smoothstep(.47,.74,a*.62+b*.42)*smoothstep(.015,.12,d.y); float s=.5+.5*dot(normalize(vec3(d.x,0.,d.z)),normalize(vec3(SUN.x,0.,SUN.z)));
          vec3 under=mix(vec3(.10,.09,.17),vec3(1.35,.42,.20),pow(s,3.4)), over=mix(vec3(.025,.035,.09),vec3(.22,.13,.20),pow(s,2.6)); vec3 cl=mix(under,over,smoothstep(.45,.85,b+.25*(cover-.5))); cl=mix(cl,over*.8,smoothstep(.25,.9,d.y)); c=mix(c,cl,cover*.82);
          float hill=.018+.028*fbm(vec2(az*3.,1.))+.012*vn(vec2(az*14.,2.)); float fuji=.062-.30*abs(az-2.72); fuji=min(fuji,.050); hill=max(hill*smoothstep(-.2,.5,s-.25),fuji); c=mix(c,mix(air(normalize(vec3(d.x,.03,d.z)))*.8,vec3(.06,.055,.11),.35),1.-smoothstep(hill-.0015,hill+.0015,d.y)); }
        else c=haze(d)*mix(1.,.35,smoothstep(0.,-.35,d.y)); gl_FragColor=vec4(c,1.); }` })); quad.frustumCulled = false; const stage = new THREE.Scene(); stage.add(quad); renderer.setRenderTarget(canvasSky); renderer.render(stage, new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)); renderer.setRenderTarget(null);
  }
  canvasSky.texture.mapping = THREE.EquirectangularReflectionMapping; canvasSky.texture.wrapS = THREE.RepeatWrapping; scene.background = canvasSky.texture; const pmrem = new THREE.PMREMGenerator(renderer); scene.environment = pmrem.fromEquirectangular(canvasSky.texture).texture; scene.environmentIntensity = 0.85; pmrem.dispose();
  const sun = new THREE.DirectionalLight(0xff8f55, 1.7); sun.position.copy(SUN).multiplyScalar(900); sun.castShadow = true; sun.shadow.mapSize.set(light ? 2048 : 4096, light ? 2048 : 4096); Object.assign(sun.shadow.camera, { left: -430, right: 430, top: 260, bottom: -260, near: 100, far: 1700 }); sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.6; scene.add(sun, new THREE.HemisphereLight(0x7a90d8, 0x33291f, 0.5));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap; renderer.shadowMap.autoUpdate = false; renderer.shadowMap.needsUpdate = true;

  // Buildings: the data first, then made-up neighbours outside them.
  const real = buildings.map(([ring, bottom, top], i) => { const wide = Math.hypot(Math.max(...ring.map((p) => p[0])) - Math.min(...ring.map((p) => p[0])), Math.max(...ring.map((p) => p[1])) - Math.min(...ring.map((p) => p[1]))); return [ring, Math.min(STREET, bottom) - 1, top, 1 + (i * 7) % 41, wide < 14 ? 1 : top > 190 ? 1 : top > 100 ? [0, 2, 0, 1][i % 4] : [1, 2, 0, 2][i % 4]]; });
  const boxes = real.map(([ring]) => [Math.min(...ring.map((p) => p[0])) - 12, Math.max(...ring.map((p) => p[0])) + 12, Math.min(...ring.map((p) => p[1])) - 12, Math.max(...ring.map((p) => p[1])) + 12, ring]);
  const taken = (x, y, r) => boxes.some(([a, b, c, d, ring]) => x > a && x < b && y > c && y < d && (inside(ring, x, y) || gap(ring, x, y) < r)), inData = (x, y, r = 0) => Math.max(Math.abs(x), Math.abs(y)) < 292 - r && Math.hypot(x, y) < 330 - r;
  const flightGap = (x, y) => Math.min(...route.filter((_, i) => i % 10 === 0).map((p) => Math.hypot(p[0] - x, p[1] - y))), onRoad = (u, v, r) => RUN_V.some((k) => Math.abs(u - k.at) < k.half + r && v > k.from && v < k.to) || RUN_U.some((k) => Math.abs(v - k.at) < k.half + r && u > k.from && u < k.to);
  const made = [], reach = light ? 760 : 1150;
  const [us, vs] = [RUN_V.filter((r) => r.from === -FAR), RUN_U.filter((r) => r.from === -FAR)].map((list) => [{ at: -FAR, half: 0 }, ...list, { at: FAR, half: 0 }].sort((a, b) => a.at - b.at));
  for (let i = 0; i + 1 < us.length; i += 1) for (let j = 0; j + 1 < vs.length; j += 1) { // each block cut into lots
    const [u0, u1, v0, v1] = [us[i].at + us[i].half + 5.5, us[i + 1].at - us[i + 1].half - 5.5, vs[j].at + vs[j].half + 5.5, vs[j + 1].at - vs[j + 1].half - 5.5];
    const cut = (a, b, c, d) => {
      const [w, h] = [b - a, d - c], limit = 34 + 34 * rnd(); if (w > limit && w >= h) { const m = a + w * (0.35 + 0.3 * rnd()); cut(a, m - 1.2, c, d); cut(m + 1.2, b, c, d); return; } if (h > limit) { const m = c + h * (0.35 + 0.3 * rnd()); cut(a, b, c, m - 1.2); cut(a, b, m + 1.2, d); return; } if (w < 9 || h < 9) return;
      const [x, y] = toXY((a + b) / 2, (c + d) / 2), far = Math.hypot(x, y), half = Math.hypot(w, h) / 2; if (far > reach || inData(x, y, -half) || rnd() < 0.07) return; const near = flightGap(x, y) - half; if (near < 16) return;
      const most = 30 + 0.155 * Math.max(0, near), tall = Math.min(most, rnd() < 0.16 ? 60 + 120 * rnd() : 14 + 34 * rnd() * rnd() + 10 * rnd()), top = STREET + tall, tone = 1 + Math.floor(rnd() * 60), kind = tall > 60 ? pick([0, 0, 1, 2]) : pick([1, 2, 3, 3, 0]), ring = (k0, k1) => [[a + w * k0, c + h * k0], [b - w * k0, c + h * k0], [b - w * k0, d - h * k1], [a + w * k0, d - h * k1]].map((p) => toXY(...p));
      if (tall > 34 && rnd() < 0.45) { made.push([ring(0, 0), STREET - 1, STREET + 8 + 6 * rnd(), tone, kind]); made.push([ring(0.1 + 0.08 * rnd(), 0.1 + 0.1 * rnd()), STREET - 1, top, tone, kind]); } else made.push([ring(0, 0), STREET - 1, top, tone, kind]);
    }; cut(u0, u1, v0, v1);
  }
  const everything = [...real, ...made], walls = lit({ roughness: 0.8, side: THREE.DoubleSide }, { uniforms, vertexHead: 'attribute vec4 aWall; attribute vec2 aKind; varying vec2 vWall; flat varying vec4 vKind;', vertex: 'vWall=aWall.xy; vKind=vec4(aKind,aWall.zw);', head: WALL_HEAD, surface: WALL, bump: WALL_BUMP });
  const put = (geometry, material, cast = true) => { const m = new THREE.Mesh(geometry, material); m.castShadow = cast; m.receiveShadow = true; scene.add(m); return m; };
  put(wallGeometry(real), walls); put(wallGeometry(made), walls); const roofing = lit({ color: '#3c3e44', roughness: 0.92 }, { uniforms, surface: 'vec2 a=vWorld.xz; float w=length(fwidth(a)); diffuseColor.rgb*=.65+.5*fbm(a*.22)+.25*(vn(a*3.)-.5)*(1.-smoothstep(.2,1.,w)); vec2 k=abs(fract(a/5.)-.5); diffuseColor.rgb*=1.-.22*step(.488,max(k.x,k.y))*(1.-smoothstep(.1,.5,w)); if(vn(a*.05+3.)>.7) rough_=.25;' }); put(roofGeometry(everything), roofing);

  // Copies of small things. Each: [x, y (north), height, turn, size along, size up, size across, colour].
  const copies = (geometry, material, list, cast = true) => { const m = new THREE.InstancedMesh(geometry, material, Math.max(1, list.length)), M = new THREE.Matrix4(), Q = new THREE.Quaternion(), UP = new THREE.Vector3(0, 1, 0), c = new THREE.Color(); m.count = list.length; list.forEach(([x, y, z, a, sx, sy, sz, color], i) => { M.compose(new THREE.Vector3(x, z, -y), Q.setFromAxisAngle(UP, a), new THREE.Vector3(sx, sy, sz)); m.setMatrixAt(i, M); m.setColorAt(i, c.set(color || '#ffffff')); }); m.castShadow = cast; m.receiveShadow = true; m.frustumCulled = false; scene.add(m); return m; };
  const metal = lit({ color: '#ffffff', roughness: 0.6, metalness: 0.15 }, { uniforms, surface: 'vec3 k=abs(fract(vWorld*vec3(3.))-.5); if(vFace.y<.5&&length(fwidth(vWorld))<.16) diffuseColor.rgb*=.8+.2*step(.12,k.y);' }), cube = new THREE.BoxGeometry(1, 1, 1); cube.translate(0, 0.5, 0); const drum = new THREE.CylinderGeometry(0.5, 0.5, 1, 18); drum.translate(0, 0.5, 0);
  const [units, tanks, fans, pads, beacons] = [[], [], [], [], []];
  for (const [ring, , top] of everything) {
    const xs = ring.map((p) => p[0]), ys = ring.map((p) => p[1]), [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)], area = (x1 - x0) * (y1 - y0); if (area < 130 || Math.hypot((x0 + x1) / 2, (y0 + y1) / 2) > 620) continue;
    const clearOf = (x, y, r) => inside(ring, x, y) && gap(ring, x, y) > r, done = []; const put1 = (r, act, tries = 14) => { for (let k = 0; k < tries; k += 1) { const [x, y] = [x0 + (x1 - x0) * rnd(), y0 + (y1 - y0) * rnd()]; if (clearOf(x, y, r) && done.every(([a, b, c]) => Math.hypot(a - x, b - y) > c + r)) { done.push([x, y, r]); act(x, y); return; } } };
    if (area > 1500 && top > 110) put1(11, (x, y) => pads.push([x, y, top + 0.9]), 40); const size = clamp(Math.sqrt(area) * 0.16, 2.5, 9); put1(size * 0.75, (x, y) => { units.push([x, y, top, TURN, size * 1.4, 3.2 + size * 0.3, size, '#5b5d63']); units.push([x, y, top + 3.2 + size * 0.3, TURN, size * 1.5, 0.25, size * 1.1, '#46484d']); });
    for (let k = 0; k < clamp(area / 170, 2, 26); k += 1) put1(2, (x, y) => { const [a, b, h] = [1.6 + 1.8 * rnd(), 1.3 + 0.9 * rnd(), 1.2 + 0.9 * rnd()], many = rnd() < 0.5 ? 3 : 1; for (let q = 0; q < many; q += 1) { const [px, py] = [x + C * (q - 1) * (a + 0.4) * (many > 1 ? 1 : 0), y + S * (q - 1) * (a + 0.4) * (many > 1 ? 1 : 0)]; if (!clearOf(px, py, 1)) continue; units.push([px, py, top, TURN, a, h, b, pick(['#8f9298', '#a9aaa9', '#73767c'])]); fans.push([px, py, top + h, 0, Math.min(a, b) * 0.78, 0.1, Math.min(a, b) * 0.78, '#1b1c20']); } });
    if (rnd() < 0.5) put1(2.2, (x, y) => { tanks.push([x, y, top + 1.2, 0, 2.6, 2.8, 2.6, pick(['#b9b4a6', '#8d9aa5'])]); units.push([x, y, top, TURN, 2, 1.2, 2, '#4a4c50']); });
    if (top > 85) { const step = Math.ceil(ring.length / 4); ring.forEach((p, i) => { if (i % step === 0) beacons.push([p[0], top + 2.2, -p[1], 26, 1, 0.09, 0.05, 1.6 + rnd()]); }); put1(1.5, (x, y) => units.push([x, y, top, 0, 0.35, 14 + 10 * rnd(), 0.35, '#9a5148'])); }
  }
  copies(cube, metal, units); copies(drum, metal, tanks); copies(drum, metal, fans, false);
  { const c = document.createElement('canvas'); c.width = c.height = 256; const x = c.getContext('2d'); x.fillStyle = '#4c5057'; x.fillRect(0, 0, 256, 256); x.strokeStyle = '#e8c33c'; x.lineWidth = 9; x.beginPath(); x.arc(128, 128, 104, 0, 7); x.stroke(); x.strokeStyle = '#eee'; x.lineWidth = 17; x.beginPath(); for (const [a, b, d, e] of [[92, 76, 92, 180], [164, 76, 164, 180], [92, 128, 164, 128]]) { x.moveTo(a, b); x.lineTo(d, e); } x.stroke(); const map = new THREE.CanvasTexture(c); map.colorSpace = THREE.SRGBColorSpace; const g = new THREE.CylinderGeometry(9.5, 9.5, 0.5, 40); copies(g, lit({ map, roughness: 0.8 }, { uniforms }), pads.map(([x1, y1, z1]) => [x1, y1, z1, TURN, 1, 1, 1])); }

  const plain = new THREE.Mesh(new THREE.PlaneGeometry(3200, 3200), lit({ roughness: 0.8 }, { uniforms: { ...uniforms, uSpill: { value: spillMap(everything.filter(([r]) => Math.abs(r[0][0]) < 380 && Math.abs(r[0][1]) < 380).map(([r]) => r)) } }, head: GROUND_HEAD, surface: GROUND })); plain.rotation.x = -Math.PI / 2; plain.position.y = STREET; plain.receiveShadow = true; scene.add(plain);

  // Trees and lamps along the streets, trees on the green between them.
  const [trees, trunks, poles, lamps] = [[], [], [], []], within = light ? 330 : 470; const plant = (x, y, r) => { const tint = pick(['#2f4a2c', '#37532f', '#2a4430', '#42572f']); trees.push([x, y, STREET + 1.6 + r * 1.1, rnd() * 6.3, r, r * (1.05 + 0.3 * rnd()), r, tint]); trunks.push([x, y, STREET, 0, 0.32, 2.6 + r, 0.32, '#3a2f28']); };
  const along = (list, place) => list.forEach((k) => { for (const side of [-1, 1]) for (let q = Math.max(k.from, -within * 1.2); q < Math.min(k.to, within * 1.2); q += 9.3) { const p = k.at + side * (k.half + 2.1), [u, v] = place(p, q + 2 * rnd()), [x, y] = toXY(u, v); if (Math.hypot(x, y + 40) > within || onRoad(u, v, 1.5) || taken(x, y, 2.6)) continue; if (rnd() < 0.8) plant(x, y, 1.9 + 1.3 * rnd()); } for (const side of [-1, 1]) for (let q = Math.ceil(Math.max(k.from, -700) / 28) * 28 + 14; q < Math.min(k.to, 700); q += 28) { const [u, v] = place(k.at + side * (k.half + 1.2), q), [x, y] = toXY(u, v); if (onRoad(u, v, 0.8) || taken(x, y, 0.6)) continue; poles.push([x, y, STREET, 0, 0.16, 8, 0.16, '#5d6168']); lamps.push([x, STREET + 8.1, -y, 17, 1, 0.72, 0.4, 0]); } });
  along(RUN_V, (p, q) => [p, q]); along(RUN_U, (p, q) => [q, p]);
  for (let k = 0; k < (light ? 500 : 1500); k += 1) { const [x, y] = [-330 + 660 * rnd(), -400 + 740 * rnd()], [u, v] = toUV(x, y); if (Math.sin(x / 31 + 1) + Math.sin(y / 27) + Math.sin((x + y) / 43) > 0.75 && !onRoad(u, v, 7) && !taken(x, y, 4) && (inData(x, y) ? true : made.every(([r]) => !inside(r, x, y) && gap(r, x, y) > 3))) plant(x, y, 2.2 + 2.2 * rnd()); }
  { // a crown of a few lumps
const pos = [], nor = [], lumps = [[0, 0, 0, 0.74], [0.42, 0.16, 0.2, 0.48], [-0.4, 0.08, 0.3, 0.5], [0.05, 0.46, -0.24, 0.5], [-0.1, -0.24, -0.42, 0.46], [0.3, -0.2, 0.42, 0.4]];
    for (const [cx, cy, cz, r] of lumps) for (let k = 0; k < (light ? 34 : 78); k += 1) { // leaves stand in small bunches around each lump
      const a = 6.283 * rnd(), h = 2 * rnd() - 1, d = Math.sqrt(1 - h * h), n = new THREE.Vector3(d * Math.cos(a), h, d * Math.sin(a)), at = new THREE.Vector3(cx, cy, cz).addScaledVector(n, r * (0.72 + 0.34 * rnd())), wide = (light ? 0.2 : 0.135) * (0.7 + 0.6 * rnd());
      const e = new THREE.Vector3(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5).cross(n).normalize(), f = e.clone().cross(n).addScaledVector(n, rnd() - 0.5).normalize(), out = n.clone().multiplyScalar(0.8).add(new THREE.Vector3(cx, cy + 0.3, cz)).normalize();
      const P = (p, q) => at.clone().addScaledVector(e, p * wide).addScaledVector(f, q * wide).toArray(); pos.push(...P(-1, 0), ...P(0, -0.62), ...P(1, 0), ...P(-1, 0), ...P(1, 0), ...P(0, 0.62)); for (let q = 0; q < 6; q += 1) nor.push(...out.toArray());
    }
    { const g = new THREE.IcosahedronGeometry(0.72, 2), p = g.attributes.position; for (let i = 0; i < p.count; i += 1) { pos.push(p.getX(i), p.getY(i) * 0.95, p.getZ(i)); const q = Math.hypot(p.getX(i), p.getY(i), p.getZ(i)); nor.push(p.getX(i) / q, p.getY(i) / q, p.getZ(i) / q); } } // dark inside
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); copies(g, lit({ roughness: 0.8, side: THREE.DoubleSide }, { uniforms, bump: 'normal=normalize(mat3(viewMatrix)*vFace);', surface: 'vec3 a=vWorld*2.6; diffuseColor.rgb*=(.45+1.1*vn(a.xy+a.z*1.7))*(.55+.75*smoothstep(-.5,.9,vFace.y)); float low_=smoothstep(12.,7.5,vWorld.y); glow_=diffuseColor.rgb*vec3(1.,.66,.34)*.55*low_;' }), trees); copies(drum, metal, trunks); copies(drum, metal, poles, false);
  }

  // Traffic: every lane at its own speed; where a car is follows from the time alone. Cars that would stand on a crossing at red are left out.
  const cars = [], halts = [[driven(17, 0)], [driven(0, 1), driven(31, 1)]], [crossU, crossV] = [RUN_U, RUN_V]; const lane = (k, upright) => { const lanes = k.half > 8 ? [0.27, 0.74] : [0.48], [from, to] = [Math.max(k.from, -800), Math.min(k.to, 800)]; for (const way of [-1, 1]) for (const share of lanes) { const speed = 7 + 7 * rnd(), long = to - from, many = Math.floor(long / (light ? 34 : 21)); let q = 0; for (let i = 0; i < many; i += 1) { q += (long / many) * (0.55 + 0.9 * rnd()); if (rnd() < 0.2) continue; const size = rnd() < 0.09 ? [8.8, 3.1, 2.4] : [4.4, 1.5, 1.8], stands = halts[upright ? 0 : 1].map((s) => from + ((((q % long) + way * speed * s) % long) + long) % long); if (stands.some((p) => (upright ? crossU : crossV).some((c) => Math.abs(p - c.at) < c.half + 4 + size[0] / 2))) continue; cars.push({ size, upright, at: k.at - way * (upright ? -1 : 1) * share * k.half, from, long, start: q % long, speed, way, color: pick(['#d9dadc', '#1b1d22', '#8d9299', '#f2f2f0', '#23314d', '#6d1f1f', '#3b3e44'])}); } } };
  RUN_V.forEach((k) => lane(k, true)); RUN_U.forEach((k) => lane(k, false));
  { const n = cars.length, body = (shape) => { const g = shape.clone(); g.setAttribute('aLane', new THREE.InstancedBufferAttribute(new Float32Array(cars.flatMap((c) => [c.at, c.from, c.long, c.start])), 4)); g.setAttribute('aRun', new THREE.InstancedBufferAttribute(new Float32Array(cars.flatMap((c) => [c.speed, c.way, c.upright ? 1 : 0, c.size[0]])), 4)); g.setAttribute('aSize', new THREE.InstancedBufferAttribute(new Float32Array(cars.flatMap((c) => c.size)), 3)); g.setAttribute('aTint', new THREE.InstancedBufferAttribute(new Float32Array(cars.flatMap((c) => new THREE.Color(c.color).toArray())), 3)); return g; };
    const DRIVE = `uniform vec2 uGo; attribute vec4 aLane,aRun; attribute vec3 aSize,aTint; varying vec3 vTint,vOn; vec3 drive(vec3 p,out vec3 nose){ float q=aLane.y+mod(aLane.w+aRun.y*aRun.x*(aRun.z>.5?uGo.x:uGo.y),aLane.z); vec2 a=aRun.z>.5?vec2(aLane.x,q):vec2(q,aLane.x), d=aRun.z>.5?vec2(0.,aRun.y):vec2(aRun.y,0.); vec2 e=vec2(a.x*${C.toFixed(6)}-a.y*${S.toFixed(6)},a.x*${S.toFixed(6)}+a.y*${C.toFixed(6)}), f=vec2(d.x*${C.toFixed(6)}-d.y*${S.toFixed(6)},d.x*${S.toFixed(6)}+d.y*${C.toFixed(6)}); nose=vec3(f.x,0.,-f.y); vec3 side=vec3(-nose.z,0.,nose.x); return vec3(e.x,${STREET.toFixed(1)},-e.y)+nose*p.x+vec3(0.,p.y,0.)+side*p.z; }`;
    const shell = new THREE.BoxGeometry(1, 1, 1, 6, 4, 2), p = shell.attributes.position; for (let i = 0; i < p.count; i += 1) { const [x, y] = [p.getX(i), p.getY(i) + 0.5]; p.setY(i, 0.14 + 0.86 * y); p.setX(i, x); }
    const m = new THREE.InstancedMesh(body(shell), lit({ roughness: 0.28, metalness: 0.35 }, { uniforms, vertexHead: DRIVE, vertex: 'vec3 nose_; vec3 p_=position; if(aSize.x<6.&&p_.y>.6){ p_.x=p_.x*(.52+.5*(1.-p_.y))-.05; p_.z*=.84; } p_*=aSize.xyz; vTint=aTint; vOn=position; transformed=drive(p_,nose_);', head: 'varying vec3 vTint,vOn;', surface: 'diffuseColor.rgb=vTint; if(vOn.y>.56&&vOn.y<.93){ diffuseColor.rgb=vec3(.02,.025,.03); rough_=.08; } if(vOn.y<.5&&vOn.y>.3&&abs(vOn.z)>.26){ if(vOn.x>.485) glow_=vec3(1.,.93,.8)*5.; if(vOn.x<-.485) glow_=vec3(1.,.05,.03)*3.5; }' }), n); const M = new THREE.Matrix4(); for (let i = 0; i < n; i += 1) m.setMatrixAt(i, M); m.frustumCulled = false; scene.add(m);
    const pool = new THREE.PlaneGeometry(1, 1); pool.rotateX(-Math.PI / 2); const beam = new THREE.InstancedMesh(body(pool), new THREE.ShaderMaterial({ uniforms, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, vertexShader: `uniform float uTime; varying vec2 vP; ${DRIVE} void main(){ vec3 n_; vP=vec2(position.x,position.z); vec3 w=drive(vec3(position.x*22.+4.,.12,position.z*6.),n_); gl_Position=projectionMatrix*viewMatrix*vec4(w,1.); }`,
      fragmentShader: 'varying vec2 vP; void main(){ float x=vP.x*22.+4., front=x-2.2, back=-x-2.; float a=front>0.?exp(-front*.23)*exp(-pow(vP.y*6./(.9+.13*front),2.)):0.; float b=back>0.?exp(-back*1.1)*exp(-pow(vP.y*4.,2.)):0.; gl_FragColor=vec4(vec3(1.,.88,.68)*a*.34+vec3(1.,.06,.03)*b*.4,1.); }' }), n); for (let i = 0; i < n; i += 1) beam.setMatrixAt(i, M); beam.frustumCulled = false; scene.add(beam); }

  const dots = [...lamps, ...beacons], sparks = new THREE.BufferGeometry(); sparks.setAttribute('position', new THREE.Float32BufferAttribute(dots.flatMap((d) => d.slice(0, 3)), 3)); sparks.setAttribute('aColor', new THREE.Float32BufferAttribute(dots.flatMap((d) => d.slice(4, 7)), 3)); sparks.setAttribute('aSize', new THREE.Float32BufferAttribute(dots.map((d) => d[3]), 1)); sparks.setAttribute('aBlink', new THREE.Float32BufferAttribute(dots.map((d) => d[7]), 1));
  const size = { value: 500 }, points = new THREE.Points(sparks, new THREE.ShaderMaterial({ uniforms: { ...uniforms, uFocal: size }, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, vertexShader: 'uniform float uTime,uFocal; attribute vec3 aColor; attribute float aSize,aBlink; varying vec3 vC; void main(){ vec4 p=modelViewMatrix*vec4(position,1.); gl_Position=projectionMatrix*p; float on=aBlink>0.?.25+1.2*smoothstep(.2,.9,sin(uTime*aBlink)):1.; vC=aColor*on; float px=uFocal*aSize*.075/-p.z; gl_PointSize=max(px,2.); vC*=min(1.,px/2.+.15); }',
    fragmentShader: 'varying vec3 vC; void main(){ float r=length(gl_PointCoord-.5)*2.; gl_FragColor=vec4(vC*(3.2*exp(-r*r*22.)+.35*exp(-r*r*5.))*step(r,1.),1.); }' })); points.frustumCulled = false; scene.add(points);

  const finish = makeFinish(renderer, light ? 2 : 4);
  return {
    counts: { real: real.length, made: made.length, trees: trees.length, cars: cars.length },
    render(camera, seconds, focal) { time.value = seconds; go.value.set(driven(seconds, 0), driven(seconds, 1)); const v = renderer.getDrawingBufferSize(new THREE.Vector2()); size.value = (focal * v.y) / Math.max(1, renderer.domElement.clientHeight); finish.size(v.x, v.y); renderer.setRenderTarget(finish.main); renderer.render(scene, camera); finish.draw(seconds % 7); },
  };
}
