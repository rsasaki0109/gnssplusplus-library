// The town of echo.html and drone.html by day, around the real outlines and heights of the buildings: windows with rooms behind them, streets with traffic, trees, roof gear and sky.  Matte on purpose: no glare, no neon.
// Only the outlines and heights of `buildings` are data (PLATEAU).  Everything else is made up here for looks and has no part in the signals:
// what is added stays below the ways of the signals from the flight.
import * as THREE from '../vendor/three/three.min.js';
import { balcony, person, plainCar, roofThings, signPicture, streetThings, vehicles } from './cityparts.js';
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
// A high sun in the south-south-east, which reaches into the streets.
export const SUN = new THREE.Vector3(0.42, 0.86, 0.62).normalize();
const SKY = `
const vec3 SUN=vec3(${SUN.x.toFixed(4)},${SUN.y.toFixed(4)},${SUN.z.toFixed(4)});
vec3 air(vec3 d){ float y=max(d.y,0.),near=.5+.5*dot(normalize(vec3(d.x,0.,d.z)+1e-5),normalize(vec3(SUN.x,0.,SUN.z)));
  vec3 low=mix(vec3(.50,.58,.66),vec3(.62,.64,.65),near), mid=vec3(.27,.40,.58), top=vec3(.095,.19,.38);
  vec3 c=mix(low,mid,smoothstep(.0,.28,y)); c=mix(c,top,smoothstep(.2,.95,y)); float s=max(dot(d,SUN),0.); return c+vec3(.5,.46,.38)*.35*pow(s,24.); }
vec3 haze(vec3 d){ return air(normalize(vec3(d.x,.03,d.z)))*.92; }`;
const HAZE = `
vec3 far_=vWorld-cameraPosition; float len_=length(far_); vec3 dir_=far_/len_; float thick_=1.-exp(-len_*.00075*mix(1.25,.35,clamp((vWorld.y+cameraPosition.y)/260.,0.,1.)));
gl_FragColor.rgb=mix(gl_FragColor.rgb,haze(dir_),clamp(thick_,0.,1.));`;

/** A lit standard material with places in the world, haze, and code of our own at the usual spots. */
function lit(options, { vertexHead = '', normal = '', vertex = '', head = '', surface = '', bump = '', glow = '', uniforms = {} } = {}) {
  const m = new THREE.MeshStandardMaterial(options);
  m.onBeforeCompile = (s) => {
    Object.assign(s.uniforms, uniforms);
    s.vertexShader = s.vertexShader.replace('#include <common>', `#include <common>\nvarying vec3 vWorld; varying vec3 vFace; uniform float uTime;\n${vertexHead}`)
      .replace('#include <beginnormal_vertex>', `#include <beginnormal_vertex>\n${normal}`).replace('#include <begin_vertex>', `#include <begin_vertex>\n${vertex}`)
      .replace('#include <fog_vertex>', '#include <fog_vertex>\nvec4 at_=vec4(transformed,1.); vec3 up_=objectNormal;\n#ifdef USE_INSTANCING\nat_=instanceMatrix*at_; up_=mat3(instanceMatrix)*up_;\n#endif\nvWorld=(modelMatrix*at_).xyz; vFace=normalize(mat3(modelMatrix)*up_);');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>\nvarying vec3 vWorld; varying vec3 vFace; uniform float uTime;\n${NOISE}\n${SKY}\n${head}`)
      .replace('#include <color_fragment>', `#include <color_fragment>\nfloat rough_=roughness, metal_=metalness; vec3 glow_=vec3(0.);\n${surface}`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor=rough_;').replace('#include <metalnessmap_fragment>', 'float metalnessFactor=metal_;')
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>\n${bump}`)
      .replace('#include <emissivemap_fragment>', `${glow}\ntotalEmissiveRadiance+=glow_;`)
      .replace('#include <fog_fragment>', HAZE);
  };
  m.customProgramCacheKey = () => normal + vertex + surface + bump; return m;
}

// ---------------------------------------------------------------- walls
const WALL_HEAD = `varying vec2 vWall; flat varying vec4 vKind;
/* the share of a pixel \`w\` wide at x that lies between a and b of every unit */
float within(float x,float a,float b,float w){ w=max(w,1e-4); vec2 e=vec2(x-.5*w,x+.5*w), i=floor(e)*(b-a)+clamp(fract(e)-a,0.,b-a); return clamp((i.y-i.x)/w,0.,1.); }`;
const WALL = `
float W=vKind.z, H=vKind.w, u=vWall.x, v=vWall.y, seed=vKind.x, kind=vKind.y; float cw=1.6, fh=3.9, fx=.045, fy=.2, share=.42; vec3 stone=vec3(.30,.29,.30), pane=vec3(.075,.095,.115);
if(kind<.5){ stone=mix(vec3(.24,.26,.28),vec3(.36,.36,.35),h1(vec2(seed,1.))); }                                       /* curtain wall */
else if(kind<1.5){ cw=3.3; fh=3.8; fx=.17; fy=.36; stone=mix(vec3(.55,.51,.45),vec3(.42,.44,.46),h1(vec2(seed,2.))); share=.36; } /* stone with windows */
else if(kind<2.5){ cw=2.4; fh=3.7; fx=.02; fy=.45; stone=mix(vec3(.58,.56,.52),vec3(.42,.36,.32),h1(vec2(seed,3.))); share=.4; }  /* bands */
else { cw=2.9; fh=3.1; fx=.24; fy=.42; stone=mix(vec3(.60,.54,.45),vec3(.46,.33,.27),h1(vec2(seed,4.))); share=.33; }              /* flats */
float n=max(1.,floor(W/cw+.5)); cw=W/n; vec2 g=vec2(u/cw,v/fh), w=fwidth(vec2(u/cw,v/fh)), id=floor(g), f=fract(g);
bool top=v>H-1.3, foot=v<5.2; float m=within(g.x,fx,1.-fx,w.x)*within(g.y,fy*.75,1.-fy*.25,w.y); if(top||W<1.1) m=0.;
vec3 N=vFace, V=normalize(vWorld-cameraPosition), T=normalize(cross(vec3(0.,1.,0.),N)); if(dot(N,V)>0.) m=0.;
float wide=kind<.5?4.:kind<2.5?3.:2.; vec2 room=vec2(floor(id.x/wide),id.y); float r=h1(room+seed*7.3), rf=h1(vec2(id.y,seed*3.1));
float onShare=share*(rf<.2?1.9:rf>.72?.45:1.), on=step(r,onShare), tone=h1(room.yx+seed*1.7); vec3 lamp=mix(mix(vec3(1.,.72,.42),vec3(1.,.86,.66),tone),vec3(.80,.92,1.),step(.74,tone)); if(kind>2.5) lamp=mix(vec3(1.,.62,.30),vec3(1.,.82,.58),tone);
float detail=1.-smoothstep(.10,.34,max(w.x/wide*2.,w.y)); vec3 in_=vec3(.42); vec3 L=vec3(dot(SUN,T),SUN.y,dot(SUN,N)); float deep=kind<.5?.10:.30, side_=0., sunny=step(.02,L.z); vec2 lo=vec2(fx,fy*.75), hi=vec2(1.-fx,1.-fy*.25), size_=vec2(cw,fh);
if(detail>0.&&m>0.){ /* the glass sits back in the wall: the reveal, the frame and the shade of the lintel */
  vec3 D=vec3(dot(V,T),V.y,max(dot(V,-N),.05)); vec2 back=f+D.xy/D.z*deep/size_, sh=back+L.xy/max(L.z,.05)*deep/size_; vec2 out_=step(back,lo)+step(hi,back); side_=min(1.,out_.x+out_.y)*detail; sunny*=1.-min(1.,dot(step(sh,lo)+step(hi,sh),vec2(1.)));
  vec2 rim=min(back-lo,hi-back)*size_; float bar=kind>.5?abs(back.x-.5)*cw:9.; float frame_=max(1.-smoothstep(.05,.07,min(rim.x,rim.y)),1.-smoothstep(.025,.04,bar))*(1.-side_)*detail; stone=mix(stone,vec3(.16,.165,.17),frame_); stone*=mix(1.,back.y>hi.y?.42:back.y<lo.y?1.05:.68,side_); m*=1.-max(side_,frame_); }
if(detail>0.&&m>0.){ /* the room behind the glass */
  vec3 D=vec3(dot(V,T),V.y,dot(V,-N)), R=vec3(wide*cw,fh,kind>2.5?4.5:7.), P=vec3(u-room.x*wide*cw,f.y*fh,0.); D.z=max(D.z,.02);
  float tx=D.x>0.?(R.x-P.x)/D.x:-P.x/min(D.x,-1e-4), ty=D.y>0.?(R.y-P.y)/D.y:-P.y/min(D.y,-1e-4), tz=R.z/D.z, t=min(tx,min(ty,tz)); vec3 q=P+D*t; vec3 c; float fall=1./(1.+.045*q.z*q.z);
  if(t==ty&&D.y>0.) c=vec3(.5)+3.6*step(abs(fract(q.x/2.4)-.5),.11)*step(abs(fract(q.z/1.9)-.5),.36)*step(kind,2.5);
  else if(t==ty) c=vec3(.15,.13,.12); else if(t==tz){ c=vec3(.52)*(.75+.5*h1(room+4.)); float k=h1(vec2(floor(q.x/1.1),id.y+seed)), j=h1(vec2(floor(q.x/2.3),id.y*3.+seed)); if(q.y<.7+1.3*k) c*=.22+.4*k; else if(j>.62&&q.y>1.2&&q.y<2.3&&abs(fract(q.x/2.3)-.5)<.33) c=mix(vec3(.10,.16,.24),vec3(.5,.28,.16),h1(vec2(j,3.)))*1.3; } else c=vec3(.42)*(.8+.4*h1(room+9.));
  if(q.y<1.15&&t!=ty) c*=.45; float desk=h1(floor(q.xz/vec2(1.5,1.8))+room*3.); if(t==ty&&D.y<0.&&desk>.4) c=vec3(.32,.26,.2)*(.6+.6*desk); float person=h1(vec2(floor(q.x/1.6),room.y+seed*5.)); vec2 pq=vec2(fract(q.x/1.6)-.5,q.y); if(person>.86&&t==tz&&abs(pq.x)<.16&&pq.y<1.7) c*=.12;
  in_=mix(in_,c*fall*1.35*mix(vec3(1.),vec3(1.08,.96,.86),h1(room+6.)),detail); }
float blind=h1(id+seed*2.1); if(blind<.4) { float drop=1.-blind*2.1; in_=mix(in_,vec3(.30)*(.75+.75*sunny*detail)*(.92+.16*step(.5,fract(f.y*18.))*detail),smoothstep(drop-.02,drop+.02,f.y)); }
float blur=smoothstep(.5,1.6,max(w.x/wide,w.y)); on=mix(on,share*.95,blur); lamp=mix(lamp,vec3(1.,.82,.6),blur);
float F=.06+.94*pow(1.-abs(dot(N,V)),4.); glow_=m*(1.-F)*in_*mix(vec3(.10,.105,.11),lamp*.26,on);
float stain=.82+.3*fbm(vec2(u*.35,v*.09)+seed); vec3 wall=stone*stain; wall*=1.-.20*smoothstep(.5,.85,vn(vec2(u*2.7+seed,v*.16)))-.12*(1.-smoothstep(0.,1.6,H-v))-.16*(1.-smoothstep(0.,2.2,v)); float joint=within(g.x*.5,.0,.02,w.x*.5); wall*=1.-.25*joint;
if(foot&&W>4.&&dot(N,V)<0.){ /* shops */
  float cs=W/max(1.,floor(W/6.5+.5)), k=floor(u/cs), fs=fract(u/cs), wx=fwidth(u/cs); float shop=h1(vec2(k,seed*9.)), open=step(.3,shop); m=within(u/cs,.05,.95,wx)*smoothstep(.3,.5,v)*(1.-smoothstep(3.5,3.7,v));
  vec3 tint=mix(vec3(1.,.78,.5),vec3(.85,.95,1.),step(.6,fract(shop*7.))); float shelf=.6+.6*h1(vec2(floor(u/.55),floor(v/.6)+k)); float people=step(.78,h1(vec2(floor(u/.8),seed)))*step(v,1.9); glow_=m*open*tint*.22*shelf*(1.-.75*people);
  float sign=within(u/cs,.12,.88,wx)*smoothstep(3.95,4.05,v)*(1.-smoothstep(4.75,4.85,v)); vec3 hue=.5+.5*cos(6.283*(fract(shop*13.)+vec3(0.,.33,.67))); wall=mix(wall,mix(vec3(.62),hue*.5,.6),sign*open*step(.35,fract(shop*3.))); }
diffuseColor.rgb=mix(wall,pane*(.8+.4*h1(id+seed)),m); rough_=mix(.95,.42,m);
float shade=.85+.15*smoothstep(0.,30.,v); diffuseColor.rgb*=shade;`;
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
/** The walls one by one, seen from outside with a to the left: { a, dir, out, long, base, top, seed, kind }. */
function facesOf(list) {
  const out = []; for (const [ring, base, top, seed, kind] of list) { let area = 0; ring.forEach((a, i) => { const b = ring[(i + 1) % ring.length]; area += a[0] * b[1] - b[0] * a[1]; }); const round = area > 0 ? ring : [...ring].reverse(); round.forEach((a, i) => { const b = round[(i + 1) % round.length], long = Math.hypot(b[0] - a[0], b[1] - a[1]); if (long > 0.5) { const d = [(b[0] - a[0]) / long, (b[1] - a[1]) / long]; out.push({ a, dir: d, out: [d[1], -d[0]], long, base, top, seed, kind }); } }); } return out;
}
function roofGeometry(list) { const pos = [], nor = []; for (const [ring, , top] of list) roofTriangles(ring).forEach(([x, y]) => { pos.push(x, top, -y); nor.push(0, 1, 0); }); const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); return g; }

// ---------------------------------------------------------------- streets
const roadsGlsl = (list) => list.map(({ at, half, from, to }) => `road(p,q,vec4(${[at, half, from, to].map((v) => v.toFixed(1)).join(',')}),best);`).join(' ');
const GROUND_HEAD = `/* nearest street of one direction: metres across, half width, along; w: how far outside */
void road(float p,float q,vec4 r,inout vec4 best){ float out_=max(abs(p-r.x)-r.y,max(r.z-q,q-r.w)); if(out_<best.w) best=vec4(p-r.x,r.y,q,out_); }
vec4 alongV(vec2 a){ vec4 best=vec4(0.,1.,0.,1e4); float p=a.x,q=a.y; ${roadsGlsl(RUN_V)} return best; }
vec4 alongU(vec2 a){ vec4 best=vec4(0.,1.,0.,1e4); float p=a.y,q=a.x; ${roadsGlsl(RUN_U)} return best; }
float line(float x,float at,float half_,float w){ return clamp((half_+.5*w-abs(x-at))/max(w,1e-3),0.,1.)*min(1.,2.*half_/max(w,1e-3)); }
float paint(vec4 r,float cross_,float w){ if(r.w>0.) return 0.; float x=abs(r.x), h=r.y, s=0.; float clear_=smoothstep(8.,8.4,cross_);
  s+=clear_*(line(x,.18,.07,w)+line(x,h-.5,.08,w)); if(h>8.) s+=clear_*line(x,h*.5,.07,w)*step(.45,fract(r.z/10.));
  s+=step(2.,cross_)*step(cross_,6.)*step(.5,fract(r.x/.95))*step(x,h-.6)*(1.-smoothstep(.25,.9,w)); s+=step(7.,cross_)*step(cross_,7.5)*step(x,h-.4); return clamp(s,0.,1.); }
`;
const GROUND = `
vec2 a=vec2(vWorld.x*${C.toFixed(6)}-vWorld.z*${S.toFixed(6)}, -vWorld.x*${S.toFixed(6)}-vWorld.z*${C.toFixed(6)}); vec4 rv=alongV(a), ru=alongU(a); float w=length(fwidth(a))*.7, off=min(rv.w,ru.w);
float grain=vn(a*6.)*.5+vn(a*1.3)*.5, patchy=fbm(a*.045); vec3 tar=vec3(.105,.107,.112)*(.75+.5*grain)*(.8+.5*patchy);
float marks=max(paint(rv,ru.w,w),paint(ru,rv.w,w)); tar=mix(tar,vec3(.62),marks*(.55+.35*grain));
vec2 tile=a/1.2; float seam=max(line(fract(tile.x),.5,.03,w/1.2),line(fract(tile.y),.5,.03,w/1.2)); vec3 walk=vec3(.36,.35,.33)*(.8+.3*h1(floor(tile))*(1.-smoothstep(.3,1.2,w)))*(1.-.35*seam);
vec2 slab=a/vec2(1.2,.6)+vec2(.5*mod(floor(a.y/.6),2.),0.), s0=fract(slab); float close_=1.-smoothstep(.10,.5,w), jn=max(line(s0.x,.0,.008,w/1.2),line(s0.y,.0,.016,w/.6)), band=step(.86,fract(a.x/9.6)); vec3 plaza=mix(mix(vec3(.30,.285,.26),vec3(.36,.345,.32),h1(floor(slab))*close_+.5*(1.-close_)),vec3(.17,.165,.16),band*.8)*(.72+.5*patchy)*(1.-.5*jn*close_)*(1.-.28*smoothstep(.58,.8,fbm(a*.9+3.))*close_)*(.9+.2*vn(a*37.)*close_), grass=vec3(.075,.115,.045)*(.6+.9*grain)*(.6+.9*vn(a*.4)); float green=smoothstep(.52,.55,fbm(a*.022+7.)), path=abs(fract(a.x/46.+.12*sin(a.y*.045))-.5)*46.; green*=smoothstep(1.5,1.8,path);
vec3 ground=mix(plaza,grass,green*smoothstep(7.,8.,off)); ground=mix(walk,ground,smoothstep(5.4,5.6,off)); ground=mix(vec3(.45),ground,smoothstep(.12,.22,off)); ground=mix(tar,ground,smoothstep(-.04,.04,off));
diffuseColor.rgb=ground; rough_=.96;`;

const inside = (ring, x, y) => { let odd = false; for (let i = 0, j = ring.length - 1; i < ring.length; j = i, i += 1) { const [a, b, c, d] = [...ring[i], ...ring[j]]; if ((b > y) !== (d > y) && x < ((c - a) * (y - b)) / (d - b) + a) odd = !odd; } return odd; };
const gap = (ring, x, y) => { let best = Infinity; for (let i = 0; i < ring.length; i += 1) { const [a, b] = [ring[i], ring[(i + 1) % ring.length]], [dx, dy] = [b[0] - a[0], b[1] - a[1]], s = clamp(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1)); best = Math.min(best, Math.hypot(x - a[0] - s * dx, y - a[1] - s * dy)); } return best; };

// Green for the streets that go north until 16 s, for the others from 17.5 to 29 s, then north again: seconds of driving since the start.
const GREEN = [[[-60, 16], [30.5, 1e5]], [[17.5, 29]]];
const driven = (t, k) => GREEN[k].reduce((sum, [a, b]) => { const x = clamp(t, a, b + 1.5) - a, whole = b + 1.5 - a, up = Math.min(x, 1.5), stop = Math.max(0, x - (whole - 1.5)); return sum + x - 1.5 * (up / 1.5) + (up * up) / 3 - (stop * stop) / 3; }, 0);

// ---------------------------------------------------------------- tone after the drawing, with a trace of softness
const QUAD = 'varying vec2 vUv; void main(){ vUv=uv; gl_Position=vec4(position.xy,0.,1.); }';
function makeFinish(renderer, samples, corners) {
  const flat = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1), stage = new THREE.Scene(), quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2)); quad.frustumCulled = false; stage.add(quad);
  const make = (uniforms, fragmentShader, more = {}) => new THREE.ShaderMaterial({ uniforms, vertexShader: QUAD, fragmentShader: `varying vec2 vUv; ${fragmentShader}`, depthTest: false, depthWrite: false, toneMapped: false, ...more });
  const target = (s = 0) => new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples: s, depthBuffer: s >= 0 && s !== 0 }); const main = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType, samples }), steps = Array.from({ length: 5 }, () => target()), shade = new THREE.WebGLRenderTarget(4, 4, { depthBuffer: false }); if (corners) main.depthTexture = new THREE.DepthTexture(4, 4);
  const down = make({ tex: { value: null }, px: { value: new THREE.Vector2() }, first: { value: 0 } }, `uniform sampler2D tex; uniform vec2 px; uniform float first; vec3 s(vec2 o){ vec3 c=min(texture2D(tex,vUv+o*px).rgb,vec3(12.)); if(first>.5){ float l=max(c.r,max(c.g,c.b)); c*=smoothstep(.85,1.9,l); } return c; }
    void main(){ gl_FragColor=vec4(s(vec2(0.))*.25+(s(vec2(1.,1.))+s(vec2(-1.,1.))+s(vec2(1.,-1.))+s(vec2(-1.,-1.)))*.125+(s(vec2(2.,0.))+s(vec2(-2.,0.))+s(vec2(0.,2.))+s(vec2(0.,-2.)))*.0625,1.); }`);
  const up = make({ tex: { value: null }, px: { value: new THREE.Vector2() } }, `uniform sampler2D tex; uniform vec2 px; vec3 s(vec2 o){ return texture2D(tex,vUv+o*px).rgb; }
    void main(){ gl_FragColor=vec4((s(vec2(0.))*4.+(s(vec2(1.,0.))+s(vec2(-1.,0.))+s(vec2(0.,1.))+s(vec2(0.,-1.)))*2.+s(vec2(1.,1.))+s(vec2(-1.,1.))+s(vec2(1.,-1.))+s(vec2(-1.,-1.)))/16.,1.); }`, { transparent: true, blending: THREE.AdditiveBlending });
  // How much of the sky the things close by hide, from the depth alone.
  const nook = make({ depth: { value: null }, px: { value: new THREE.Vector2() }, lens: { value: new THREE.Vector2() }, range: { value: new THREE.Vector2() } }, `uniform sampler2D depth; uniform vec2 px,lens,range; ${NOISE}
    float away(vec2 q){ float d=texture2D(depth,q).r; return range.x*range.y/(range.y-d*(range.y-range.x)); } vec3 spot(vec2 q){ float z=away(q); return vec3((q*2.-1.)*lens*z,-z); }
    void main(){ vec3 p=spot(vUv); float z=-p.z; if(z>650.){ gl_FragColor=vec4(1.); return; } vec3 r=spot(vUv+vec2(px.x,0.))-p, l=p-spot(vUv-vec2(px.x,0.)), u=spot(vUv+vec2(0.,px.y))-p, d=p-spot(vUv-vec2(0.,px.y)); vec3 n=normalize(cross(abs(r.z)<abs(l.z)?r:l,abs(u.z)<abs(d.z)?u:d));
      float R=clamp(z*.045,.02,4.5), turn=6.283*h1(gl_FragCoord.xy), sum=0.; for(int i=0;i<14;i++){ float a=turn+2.4*float(i), k=sqrt((float(i)+.5)/14.); vec2 q=vUv+vec2(cos(a),sin(a))*k*R/(z*lens); vec3 v=spot(q)-p; float m=length(v); sum+=max(0.,dot(v,n)/m-.12)*smoothstep(2.2*R,.5*R,m); }
      gl_FragColor=vec4(vec3(mix(clamp(1.-1.9*sum/14.,0.,1.),1.,smoothstep(350.,650.,z))),1.); }`);
  const last = make({ shade: { value: null }, px: { value: new THREE.Vector2() }, corners: { value: corners ? 1 : 0 }, tex: { value: null }, soft: { value: null }, seed: { value: 0 } }, `uniform sampler2D tex,soft,shade; uniform vec2 px; uniform float seed,corners; ${NOISE}
    vec3 film(vec3 x){ x*=.92; return clamp((x*(2.51*x+.03))/(x*(2.43*x+.59)+.14),0.,1.); }
    void main(){ vec3 c=texture2D(tex,vUv).rgb; if(corners>.5){ float a=0.; for(int i=-1;i<=2;i++) for(int j=-1;j<=2;j++) a+=texture2D(shade,vUv+(vec2(i,j)-.5)*px).r; c*=mix(vec3(.10,.12,.16),vec3(1.),a/16.); } c+=texture2D(soft,vUv).rgb*.02; vec2 e=vUv-.5; c*=1.-.22*dot(e,e); c=film(c); c=mix(12.92*c,1.055*pow(max(c,1e-4),vec3(1./2.4))-.055,step(.0031308,c)); c+=(h1(vUv*vec2(1913.,1071.)+seed)-.5)*.006; gl_FragColor=vec4(c,1.); }`);
  const pass = (material, to, clear = true) => { quad.material = material; renderer.autoClear = clear; renderer.setRenderTarget(to); renderer.render(stage, flat); renderer.autoClear = true; };
  return {
    main,
    size(w, h) { if (main.width === w && main.height === h) return; main.setSize(w, h); shade.setSize(Math.max(2, w >> 1), Math.max(2, h >> 1)); steps.forEach((t, i) => t.setSize(Math.max(2, w >> (i + 1)), Math.max(2, h >> (i + 1)))); },
    draw(seed, camera) {
      if (corners) { const q = nook.uniforms; q.depth.value = main.depthTexture; q.px.value.set(1 / main.width, 1 / main.height); const t = Math.tan((camera.fov * Math.PI) / 360); q.lens.value.set(t * camera.aspect, t); q.range.value.set(camera.near, camera.far); pass(nook, shade); last.uniforms.shade.value = shade.texture; last.uniforms.px.value.set(1 / shade.width, 1 / shade.height); }
      let from = main; steps.forEach((t, i) => { down.uniforms.tex.value = from.texture; down.uniforms.px.value.set(1 / from.width, 1 / from.height); down.uniforms.first.value = i ? 0 : 1; pass(down, t); from = t; });
      for (let i = steps.length - 1; i > 0; i -= 1) { up.uniforms.tex.value = steps[i].texture; up.uniforms.px.value.set(1 / steps[i].width, 1 / steps[i].height); pass(up, steps[i - 1], false); }
      last.uniforms.tex.value = main.texture; last.uniforms.soft.value = steps[0].texture; last.uniforms.seed.value = seed; pass(last, null);
    },
  };
}

const wantsAll = () => new URLSearchParams(window.location.search).has('full'); // ?full in the address

/** For a slow machine: call the result with the time of every frame (ms) while the picture moves; after some long ones in a row it calls `easier(crawling)`. */
export function makePace(easier) { let slow = 0; if (wantsAll()) return () => {}; return (took) => { slow = took > 300 ? slow + 5 : took > 45 ? slow + 1 : Math.max(0, slow - 1); if (slow > 12) { slow = 0; easier(took > 300); } }; }

/** How plain the town of a page should be: false (all of it), true (a phone) or 'least' (no graphics card: the first picture alone would take seconds). `?full` in the address asks for all of it. */
export function townDetail() {
  if (wantsAll()) return false;
  const gl = document.createElement('canvas').getContext('webgl2'), info = gl && gl.getExtension('WEBGL_debug_renderer_info'), name = gl ? String(gl.getParameter(info ? info.UNMASKED_RENDERER_WEBGL : gl.RENDERER)) : ''; gl?.getExtension('WEBGL_lose_context')?.loseContext();
  return /swiftshader|llvmpipe|softpipe|basic render/i.test(name) ? 'least' : window.matchMedia('(pointer: coarse)').matches;
}

/** Builds the town into `scene`. `light`: see townDetail. `route`: places of the flight (east, north, up) to keep clear of. Returns { update(seconds), render(camera) }. */
export function makeCityscape(renderer, scene, buildings, route, { light = false } = {}) {
  let seed = 7; const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }, pick = (list) => list[Math.floor(rnd() * list.length)]; const time = { value: 0 }, go = { value: new THREE.Vector2() }, uniforms = { uTime: time, uGo: go };
  // Sky, drawn once into a picture that also lights the town and shows in the glass.
  const canvasSky = new THREE.WebGLRenderTarget(light ? 1024 : 2048, light ? 512 : 1024, { type: THREE.HalfFloatType, depthBuffer: false }); { // clouds and far hills
    const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.ShaderMaterial({ vertexShader: QUAD, depthTest: false, toneMapped: false, fragmentShader: `varying vec2 vUv; ${NOISE} ${SKY}
      void main(){ float az=(vUv.x-.5)*6.2831853, el=(vUv.y-.5)*3.14159265; vec3 d=vec3(cos(el)*cos(az),sin(el),cos(el)*sin(az)); vec3 c=air(d);
        if(d.y>0.){ vec2 p=d.xz/(d.y+.09); float a=fbm(p*vec2(.55,.95)+3.), b=fbm(p*vec2(1.7,2.6)+a*2.2+9.), cover=smoothstep(.47,.74,a*.62+b*.42)*smoothstep(.015,.12,d.y); float s=.5+.5*dot(normalize(vec3(d.x,0.,d.z)),normalize(vec3(SUN.x,0.,SUN.z)));
          vec3 under=mix(vec3(.52,.56,.62),vec3(.60,.61,.62),s), over=vec3(.86,.87,.88); vec3 cl=mix(under,over,smoothstep(.45,.85,b+.25*(cover-.5))); c=mix(c,cl,cover*.7);
          float hill=.018+.028*fbm(vec2(az*3.,1.))+.012*vn(vec2(az*14.,2.)); float fuji=.062-.30*abs(az-2.72); fuji=min(fuji,.050); hill=max(hill*smoothstep(-.2,.5,s-.25),fuji); c=mix(c,mix(air(normalize(vec3(d.x,.03,d.z)))*.9,vec3(.24,.31,.38),.5),1.-smoothstep(hill-.0015,hill+.0015,d.y)); }
        else c=haze(d)*mix(1.,.35,smoothstep(0.,-.35,d.y)); gl_FragColor=vec4(c,1.); }` })); quad.frustumCulled = false; const stage = new THREE.Scene(); stage.add(quad); renderer.setRenderTarget(canvasSky); renderer.render(stage, new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)); renderer.setRenderTarget(null);
  }
  canvasSky.texture.mapping = THREE.EquirectangularReflectionMapping; canvasSky.texture.wrapS = THREE.RepeatWrapping; scene.background = canvasSky.texture; const pmrem = new THREE.PMREMGenerator(renderer); scene.environment = pmrem.fromEquirectangular(canvasSky.texture).texture; scene.environmentIntensity = 0.8; pmrem.dispose();
  const sun = new THREE.DirectionalLight(0xffefd6, 4.2); sun.position.copy(SUN).multiplyScalar(900); sun.castShadow = true; sun.shadow.mapSize.set(light ? 2048 : 4096, light ? 2048 : 4096); Object.assign(sun.shadow.camera, { left: -420, right: 420, top: 420, bottom: -420, near: 100, far: 1700 }); sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.6; scene.add(sun, new THREE.HemisphereLight(0xc4d2e6, 0x8f8778, 0.35));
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
  put(wallGeometry(real), walls); put(wallGeometry(made), walls); const roofing = lit({ color: '#77777a', roughness: 0.96 }, { uniforms, surface: 'vec2 a=vWorld.xz; float w=length(fwidth(a)); diffuseColor.rgb*=.65+.5*fbm(a*.22)+.25*(vn(a*3.)-.5)*(1.-smoothstep(.2,1.,w)); vec2 k=abs(fract(a/5.)-.5); diffuseColor.rgb*=1.-.22*step(.488,max(k.x,k.y))*(1.-smoothstep(.1,.5,w));' }); put(roofGeometry(everything), roofing);

  // Copies of small things. Each: [x, y (north), height, turn, size along, size up, size across, colour].
  const copies = (geometry, material, list, cast = true) => { const m = new THREE.InstancedMesh(geometry, material, Math.max(1, list.length)), M = new THREE.Matrix4(), Q = new THREE.Quaternion(), UP = new THREE.Vector3(0, 1, 0), c = new THREE.Color(); m.count = list.length; list.forEach(([x, y, z, a, sx, sy, sz, color], i) => { M.compose(new THREE.Vector3(x, z, -y), Q.setFromAxisAngle(UP, a), new THREE.Vector3(sx, sy, sz)); m.setMatrixAt(i, M); m.setColorAt(i, c.set(color || '#ffffff')); }); m.castShadow = cast; m.receiveShadow = true; m.frustumCulled = false; scene.add(m); return m; };
  const metal = lit({ color: '#ffffff', roughness: 0.9 }, { uniforms, surface: 'vec3 k=abs(fract(vWorld*vec3(3.))-.5); if(vFace.y<.5&&length(fwidth(vWorld))<.16) diffuseColor.rgb*=.8+.2*step(.12,k.y);' }), cube = new THREE.BoxGeometry(1, 1, 1); cube.translate(0, 0.5, 0); const drum = new THREE.CylinderGeometry(0.5, 0.5, 1, 18); drum.translate(0, 0.5, 0);
  const things = lit({ color: '#ffffff', roughness: 0.88 }, { uniforms, vertexHead: 'attribute vec4 aPaint; varying vec4 vPaint;', vertex: 'vPaint=aPaint;', head: 'varying vec4 vPaint;', surface: 'diffuseColor.rgb=mix(vPaint.rgb,diffuseColor.rgb,vPaint.a); float fine=1.-smoothstep(.03,.2,length(fwidth(vWorld))); diffuseColor.rgb*=.86+.26*(vn(vWorld.xz*2.3+vWorld.y*1.9)-.3)*fine; if(vPaint.a<.5&&vPaint.g>vPaint.r*1.3&&vPaint.g>vPaint.b*1.8&&vPaint.r>.03) diffuseColor.rgb*=mix(1.,(.35+1.3*vn((vWorld.xz+vWorld.y)*14.))*(.6+.8*vn(vWorld.zy*23.+vWorld.x*9.)),fine);' });
  const pads = [], box = [], roof = { cooler: [], far: [], tower: [], tank: [], hut: [], solar: [], pipes: [], dish: [], mast: [], fence: [] };
  for (const [ring, , top] of everything) {
    const xs = ring.map((p) => p[0]), ys = ring.map((p) => p[1]), [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)], area = (x1 - x0) * (y1 - y0), far = Math.hypot((x0 + x1) / 2, (y0 + y1) / 2); if (area < 130 || far > (light ? 380 : 620)) continue;
    const close = flightGap((x0 + x1) / 2, (y0 + y1) / 2) < (light ? 90 : 190), clearOf = (x, y, r) => inside(ring, x, y) && gap(ring, x, y) > r, done = []; const put1 = (r, act, tries = 14) => { for (let k = 0; k < tries; k += 1) { const [x, y] = [x0 + (x1 - x0) * rnd(), y0 + (y1 - y0) * rnd()]; if (clearOf(x, y, r) && done.every(([a, b, c]) => Math.hypot(a - x, b - y) > c + r)) { done.push([x, y, r]); act(x, y); return; } } };
    const at = (kind, x, y, turn = 0, size = 1, color = '#d5d5cf') => roof[kind].push([x, y, top, TURN + turn, size, size, size, color]), half = Math.PI / 2;
    if (area > 1500 && top > 110) put1(11, (x, y) => pads.push([x, y, top + 0.9]), 40); put1(3.2, (x, y) => at('hut', x, y, half * Math.floor(4 * rnd()), 1, pick(['#b9b6ac', '#a5a7a6', '#c3b9a6'])));
    for (let k = 0; k < clamp(area / 260, 1, 16); k += 1) { // coolers stand in rows on a steel frame
      const many = 2 + Math.floor(4 * rnd()), two = rnd() < 0.4 ? 2 : 1; put1(1.3 * many, (x, y) => { for (let r = 0; r < two; r += 1) for (let q = 0; q < many; q += 1) { const [a, b] = [(q - (many - 1) / 2) * 2.25, r * 1.9], [px, py] = [x + C * a - S * b, y + S * a + C * b]; if (clearOf(px, py, 1.4)) at(close ? 'cooler' : 'far', px, py, 0, 1, pick(['#cfcfc8', '#bfc1bf', '#d8d6cc'])); } }); }
    if (area > 420) for (let k = 0; k < clamp(area / 1300, 1, 4); k += 1) put1(2.4, (x, y) => at('tower', x, y, 0, 0.9 + 0.5 * rnd())); if (rnd() < 0.6) put1(2, (x, y) => at('tank', x, y, half * Math.floor(2 * rnd()), 1, pick(['#d9d7cc', '#c4cfd3']))); if (area > 300) put1(4.4, (x, y) => at('pipes', x, y, half * Math.floor(2 * rnd()))); if (rnd() < 0.35) for (let k = 0; k < 3; k += 1) put1(3.2, (x, y) => at('solar', x, y)); if (rnd() < 0.5) put1(1, (x, y) => at('dish', x, y, 2 + rnd())); if (top > 70 && rnd() < 0.55) put1(1.6, (x, y) => at('mast', x, y));
  }
  const things3 = (shapes, lists, cast) => Object.entries(lists).forEach(([k, list]) => { if (list.length) copies(shapes[k], things, list, cast); });

  // Relief on the walls: fins, piers, sills, balconies, copings, and awnings and signs along the streets.
  const balconies = [], signs = [], nearWalls = light ? 260 : 470; let words = 0;
  for (const f of facesOf(everything)) {
    const mid = [f.a[0] + (f.dir[0] * f.long) / 2, f.a[1] + (f.dir[1] * f.long) / 2]; if (Math.hypot(...mid) > nearWalls) continue; const turn = Math.atan2(f.dir[1], f.dir[0]), H = f.top + 1.3 - f.base, street = f.base < STREET ? STREET - f.base : 0;
    const on = (u, v, out, list, sx, sy, sz, color, extra) => list.push([f.a[0] + f.dir[0] * u + f.out[0] * out, f.a[1] + f.dir[1] * u + f.out[1] * out, f.base + v, turn, sx, sy, sz, color, extra]); const tone = ['#7f8386', '#a09a8d', '#a29d93', '#a3917a'][f.kind];
    on(f.long / 2, H - 0.12, 0, box, f.long + 0.35, 0.22, 0.55, '#8d8d88'); if (f.long < 2.5) continue;
    if (f.kind === 0) { const n = Math.max(1, Math.floor(f.long / 1.6 + 0.5)); for (let k = 0; k <= n; k += 2) on((k * f.long) / n, 5.4, 0.08, box, 0.11, H - 6.6, 0.3, tone); }
    if (f.kind === 1) { const n = Math.max(1, Math.floor(f.long / 3.3 + 0.5)); for (let k = 0; k <= n; k += 1) on((k * f.long) / n, 5.4, 0.05, box, 0.5, H - 6.6, 0.45, tone); }
    if (f.kind === 2) for (let v = 3.7 * 2 - 0.1; v < H - 2.5; v += 3.7) on(f.long / 2, v, 0.08, box, f.long + 0.1, 0.42, 0.5, tone);
    if (f.kind === 3 && f.long > 8) { const n = Math.floor(f.long / 5.6), wide = f.long / n; for (let k = 0; k < n; k += 1) for (let v = 3.1 * 2; v < H - 3; v += 3.1) on((k + 0.5) * wide, v, 0, balconies, wide * 0.97, 1, 1, ['#c9c0ae', '#b7b3aa', '#a8988a'][f.seed % 3]); }
    const faces_ = toUV(mid[0] + f.out[0] * 9, mid[1] + f.out[1] * 9); if (!onRoad(...faces_, 3.5) || f.top - STREET > 150) continue; on(f.long / 2, street + 4.95, 0.15, box, f.long, 0.24, 0.75, '#77777a');
    const n = Math.max(1, Math.floor(f.long / 6.5 + 0.5)); for (let k = 0; k < n; k += 1) { const u = ((k + 0.5) * f.long) / n; if (rnd() < 0.5) on(u, street + 3.35, 0.65, box, (0.72 * f.long) / n, 0.1, 1.3, pick(['#7a2f28', '#2e4b3c', '#a09681', '#33415a', '#8b8d8c', '#b08a3e'])); }
    if (f.top - STREET > 13) for (let k = 0; k < Math.max(1, f.long / 16); k += 1) if (rnd() < 0.62) { const h = Math.min(f.top - STREET - 7, 3.6 + 3.4 * rnd()); on(1 + (f.long - 2) * rnd(), street + 5.6 + 1.5 * rnd(), 0.75, signs, 0.22, h, h / 5, '#ffffff', words); words = (words + 5) % 16; }
  }
  copies(cube, lit({ color: '#ffffff', roughness: 0.94 }, { uniforms, surface: 'diffuseColor.rgb*=.80+.34*fbm(vWorld.xy*.7+vWorld.z);' }), box); if (balconies.length) copies(balcony(), things, balconies);
  { // signs that stand out from the wall
    const g = new THREE.BoxGeometry(1, 1, 1); g.translate(0, 0.5, 0); g.setAttribute('aWord', new THREE.InstancedBufferAttribute(new Float32Array(signs.map((q) => q[8])), 1)); const pic = { value: signPicture() };
    if (signs.length) copies(g, lit({ roughness: 0.75 }, { uniforms: { ...uniforms, uWords: pic }, vertexHead: 'attribute float aWord; varying vec3 vSign; varying float vEdge;', vertex: 'vSign=vec3(uv,aWord); vEdge=abs(normal.x);', head: 'varying vec3 vSign; varying float vEdge; uniform sampler2D uWords;', surface: 'vec2 at_=vec2((vSign.z+clamp(vSign.x,.01,.99))/16.,vSign.y); diffuseColor.rgb=vEdge>.5?texture2D(uWords,at_).rgb*.82:vec3(.30);' }), signs);
  }
  { const c = document.createElement('canvas'); c.width = c.height = 256; const x = c.getContext('2d'); x.fillStyle = '#4c5057'; x.fillRect(0, 0, 256, 256); x.strokeStyle = '#e8c33c'; x.lineWidth = 9; x.beginPath(); x.arc(128, 128, 104, 0, 7); x.stroke(); x.strokeStyle = '#eee'; x.lineWidth = 17; x.beginPath(); for (const [a, b, d, e] of [[92, 76, 92, 180], [164, 76, 164, 180], [92, 128, 164, 128]]) { x.moveTo(a, b); x.lineTo(d, e); } x.stroke(); const map = new THREE.CanvasTexture(c); map.colorSpace = THREE.SRGBColorSpace; const g = new THREE.CylinderGeometry(9.5, 9.5, 0.5, 40); copies(g, lit({ map, roughness: 0.8 }, { uniforms }), pads.map(([x1, y1, z1]) => [x1, y1, z1, TURN, 1, 1, 1])); things3(roofThings(), roof); }

  const plain = new THREE.Mesh(new THREE.PlaneGeometry(3200, 3200, 80, 80), lit({ roughness: 0.8 }, { uniforms, head: GROUND_HEAD, surface: GROUND })); plain.rotation.x = -Math.PI / 2; plain.position.y = STREET; plain.receiveShadow = true; scene.add(plain);

  // Trees and lamps along the streets, trees on the green between them.
  const [trees, trunks] = [[], []], street = { lights: [], rail: [], hedge: [], lamp: [], sign: [], seat: [], stop: [], vending: [], bike: [] }, walkers = [], facing = (place, side) => { const [u, v] = place(-side, 0), [x, y] = toXY(u, v); return Math.atan2(-x, y); }, within = light ? 330 : 470; const plant = (x, y, r) => { const tint = pick(['#4f6b3c', '#5a7443', '#48643f', '#66784a']); trees.push([x, y, STREET + 1.6 + r * 1.1, rnd() * 6.3, r, r * (1.05 + 0.3 * rnd()), r, tint]); trunks.push([x, y, STREET, 0, 0.32, 2.6 + r, 0.32, '#3a2f28']); };
  const along = (list, place) => list.forEach((k) => { for (const side of [-1, 1]) for (let q = Math.max(k.from, -within * 1.2); q < Math.min(k.to, within * 1.2); q += 9.3) { const p = k.at + side * (k.half + 2.1), [u, v] = place(p, q + 2 * rnd()), [x, y] = toXY(u, v); if (Math.hypot(x, y + 40) > within || onRoad(u, v, 1.5) || taken(x, y, 2.6)) continue; if (rnd() < 0.8) plant(x, y, 1.9 + 1.3 * rnd()); } for (const side of [-1, 1]) for (let q = Math.ceil(Math.max(k.from, -700) / 28) * 28 + 14; q < Math.min(k.to, 700); q += 28) { const [u, v] = place(k.at + side * (k.half + 1.2), q), [x, y] = toXY(u, v); if (onRoad(u, v, 0.8) || taken(x, y, 0.6)) continue; street.lamp.push([x, y, STREET, facing(place, side), 1, 1, 1]); } });
  along(RUN_V, (p, q) => [p, q]); along(RUN_U, (p, q) => [q, p]);
  // Each pavement from crossing to crossing: rails and hedges at the kerb, things that stand about, and people walking to and fro.
  const walk = (list, across, place, upright) => list.forEach((k) => { const cuts = across.filter((c) => k.at > c.from && k.at < c.to).sort((a, b) => a.at - b.at), all = light ? 260 : 430; for (let i = 0; i + 1 < cuts.length; i += 1) for (const side of [-1, 1]) {
    const [from, to] = [Math.max(k.from, cuts[i].at + cuts[i].half + 2), Math.min(k.to, cuts[i + 1].at - cuts[i + 1].half - 2)]; if (to - from < 14) continue; const kerb = k.at + side * (k.half + 0.55), turn = facing(place, side), spot = (p, q) => toXY(...place(p, q)); if (Math.hypot(...spot(kerb, (from + to) / 2)) > all) continue;
    const stand = (kind, p, q, more = 0, color) => { const [x, y] = spot(p, q); if (!taken(x, y, 0.8)) street[kind].push([x, y, STREET, turn + more, 1, 1, 1, color]); }, hedged = rnd() < 0.45; stand('lights', k.at + side * (k.half + 0.8), side * (upright ? 1 : -1) > 0 ? from - 0.6 : to + 0.6);
    for (let q = from + 8; q < to - 8; q += 3) { const [x, y] = spot(kerb, q); if (taken(x, y, 0.5) || (Math.floor(q / 24) % 4 === 0)) continue; street[hedged ? 'hedge' : 'rail'].push([x, y, STREET, turn, 1, 1, 1]); }
    for (let q = from + 12; q < to - 12; q += 9 + 16 * rnd()) { const r = rnd(); if (r < 0.2) stand('sign', kerb, q); else if (r < 0.36) stand('seat', k.at + side * (k.half + 3.9), q); else if (r < 0.62) stand('vending', k.at + side * (k.half + 5), q, 0, pick(['#e8e6e0', '#a8352c', '#2c4f86'])); else if (r < 0.7) stand('stop', k.at + side * (k.half + 2.2), q); else if (r < 0.9) for (let n = 0; n < 5; n += 1) stand('bike', k.at + side * (k.half + 4.6), q + 0.65 * n, Math.PI / 2 + 0.2, pick(['#5a6a7a', '#7a3a34', '#c9c9c4', '#2f3336'])); }
    let free = true; for (let q = from; q <= to; q += 4) if (taken(...spot(k.at + side * (k.half + 3.2), q), 1)) free = false; if (!free) continue; for (let n = 0; n < (to - from) / (light ? 16 : 7); n += 1) walkers.push({ lane: [k.at + side * (k.half + 1.5 + 2.6 * rnd()), from, to - from, 2 * (to - from) * rnd()], run: [1 + 0.6 * rnd(), upright ? 1 : 0, 0.93 + 0.13 * rnd(), rnd()], color: pick(['#2c3340', '#6b7076', '#d8d4ca', '#7d3b36', '#3f5a4b', '#b59a6c', '#8fa3b8', '#1d1e21', '#4a3f55']) });
  } });
  walk(RUN_V, RUN_U, (p, q) => [p, q], true); walk(RUN_U, RUN_V, (p, q) => [q, p], false); things3(streetThings(), street);
  if (walkers.length) { const g = person().clone(), put4 = (name, list, size) => g.setAttribute(name, new THREE.InstancedBufferAttribute(new Float32Array(list.flat()), size)); put4('aLane', walkers.map((q) => q.lane), 4); put4('aRun', walkers.map((q) => q.run), 4); put4('aTint', walkers.map((q) => new THREE.Color(q.color).toArray()), 3);
    const HEAD = `attribute vec4 aLane,aRun,aPaint; attribute vec3 aTint; varying vec4 vPaint; varying vec3 vTint; void stroll(out vec3 at,out vec3 nose){ float way=mod(aLane.w+uTime*aRun.x,2.*aLane.z), s=way<aLane.z?1.:-1., q=aLane.y+(s>0.?way:2.*aLane.z-way); vec2 a=aRun.y>.5?vec2(aLane.x,q):vec2(q,aLane.x), d=aRun.y>.5?vec2(0.,s):vec2(s,0.); at=vec3(a.x*${C.toFixed(6)}-a.y*${S.toFixed(6)},${STREET.toFixed(1)},-(a.x*${S.toFixed(6)}+a.y*${C.toFixed(6)})); nose=vec3(d.x*${C.toFixed(6)}-d.y*${S.toFixed(6)},0.,-(d.x*${S.toFixed(6)}+d.y*${C.toFixed(6)})); }`;
    const m = new THREE.InstancedMesh(g, lit({ roughness: 0.95 }, { uniforms, vertexHead: HEAD, normal: 'vec3 at0_,nose0_; stroll(at0_,nose0_); objectNormal=nose0_*normal.x+vec3(0.,normal.y,0.)+vec3(-nose0_.z,0.,nose0_.x)*normal.z;', vertex: 'vPaint=aPaint; vTint=aTint; vec3 b_=position*aRun.z; float step_=sin(uTime*aRun.x*4.4+aRun.w*6.3)*sign(position.z); if(position.y<.86) b_.x+=step_*.42*(.86-position.y); else if(abs(position.z)>.18&&position.y<1.36) b_.x-=step_*.35*(1.36-position.y); transformed=at0_+nose0_*b_.x+vec3(0.,b_.y,0.)+vec3(-nose0_.z,0.,nose0_.x)*b_.z;', head: 'varying vec4 vPaint; varying vec3 vTint;', surface: 'diffuseColor.rgb=mix(vPaint.rgb,vTint,vPaint.a);' }), walkers.length), M = new THREE.Matrix4(); m.userData.small = true; for (let i = 0; i < walkers.length; i += 1) m.setMatrixAt(i, M); m.frustumCulled = false; m.receiveShadow = true; scene.add(m); }
  for (let k = 0; k < (light ? 500 : 1500); k += 1) { const [x, y] = [-330 + 660 * rnd(), -400 + 740 * rnd()], [u, v] = toUV(x, y); if (Math.sin(x / 31 + 1) + Math.sin(y / 27) + Math.sin((x + y) / 43) > 0.75 && !onRoad(u, v, 7) && !taken(x, y, 4) && (inData(x, y) ? true : made.every(([r]) => !inside(r, x, y) && gap(r, x, y) > 3))) plant(x, y, 2.2 + 2.2 * rnd()); }
  { // a crown of a few lumps
const pos = [], nor = [], lumps = [[0, 0, 0, 0.74], [0.42, 0.16, 0.2, 0.48], [-0.4, 0.08, 0.3, 0.5], [0.05, 0.46, -0.24, 0.5], [-0.1, -0.24, -0.42, 0.46], [0.3, -0.2, 0.42, 0.4]];
    for (const [cx, cy, cz, r] of lumps) for (let k = 0; k < (light ? 40 : 150); k += 1) { // leaves stand in small bunches around each lump
      const a = 6.283 * rnd(), h = 2 * rnd() - 1, d = Math.sqrt(1 - h * h), n = new THREE.Vector3(d * Math.cos(a), h, d * Math.sin(a)), at = new THREE.Vector3(cx, cy, cz).addScaledVector(n, r * (0.62 + 0.62 * Math.sqrt(rnd()))), wide = (light ? 0.17 : 0.085) * (0.7 + 0.6 * rnd());
      const e = new THREE.Vector3(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5).cross(n).normalize(), f = e.clone().cross(n).addScaledVector(n, rnd() - 0.5).normalize(), out = n.clone().multiplyScalar(0.8).add(new THREE.Vector3(cx, cy + 0.3, cz)).normalize();
      const P = (p, q) => at.clone().addScaledVector(e, p * wide).addScaledVector(f, q * wide).toArray(); pos.push(...P(-1, 0), ...P(0, -0.62), ...P(1, 0), ...P(-1, 0), ...P(1, 0), ...P(0, 0.62)); for (let q = 0; q < 6; q += 1) nor.push(...out.toArray());
    }
    { const g = new THREE.IcosahedronGeometry(0.66, 2), p = g.attributes.position; for (let i = 0; i < p.count; i += 1) { const [x, y, z] = [p.getX(i), p.getY(i), p.getZ(i)], n = 0.86 + 0.13 * Math.sin(x * 9 + y * 4) + 0.12 * Math.sin(y * 11 + z * 7) + 0.1 * Math.sin(z * 13 - x * 5); p.setXYZ(i, x * n, y * n, z * n); } for (let i = 0; i < p.count; i += 1) { pos.push(p.getX(i), p.getY(i) * 0.95, p.getZ(i)); const q = Math.hypot(p.getX(i), p.getY(i), p.getZ(i)); nor.push(p.getX(i) / q, p.getY(i) / q, p.getZ(i) / q); } } // dark inside
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3)); copies(g, lit({ roughness: 1, side: THREE.DoubleSide }, { uniforms, bump: 'normal=normalize(mat3(viewMatrix)*vFace);', surface: 'vec3 a=vWorld*2.6; float small_=1.-smoothstep(.02,.12,length(fwidth(vWorld))); diffuseColor.rgb*=(.55+.9*vn(a.xy+a.z*1.7))*mix(1.,.45+1.1*vn(vWorld.xz*9.+vWorld.y*13.),small_)*(.55+.75*smoothstep(-.5,.9,vFace.y));' }), trees); copies(drum, metal, trunks);
  }

  // Traffic: every lane at its own speed; where a car is follows from the time alone. Cars that would stand on a crossing at red are left out.
  const cars = [], kinds = [...vehicles(), [plainCar(), 4.4, 1.5, 1.8]], halts = [[driven(17, 0)], [driven(0, 1), driven(31, 1)]], [crossU, crossV] = [RUN_U, RUN_V]; const lane = (k, upright) => { const lanes = k.half > 8 ? [0.27, 0.74] : [0.48], [from, to] = [Math.max(k.from, -800), Math.min(k.to, 800)]; for (const way of [-1, 1]) for (const share of lanes) { const speed = 7 + 7 * rnd(), long = to - from, many = Math.floor(long / (light ? 34 : 21)); let q = 0; for (let i = 0; i < many; i += 1) { q += (long / many) * (0.55 + 0.9 * rnd()); if (rnd() < 0.2) continue; const chance = rnd(), type = chance < 0.04 ? 3 : chance < 0.14 ? 2 : chance < 0.45 ? 1 : 0, size = kinds[type].slice(1), stands = halts[upright ? 0 : 1].map((s) => from + ((((q % long) + way * speed * s) % long) + long) % long); if (stands.some((p) => (upright ? crossU : crossV).some((c) => Math.abs(p - c.at) < c.half + 4 + size[0] / 2))) continue; cars.push({ type: Math.abs(k.at) > 330 && type < 2 ? 4 : type, size, upright, at: k.at - way * (upright ? -1 : 1) * share * k.half, from, long, start: q % long, speed, way, color: type === 3 ? pick(['#5f8a6a', '#b9b29c', '#8a3f38']) : pick(['#d9dadc', '#1b1d22', '#8d9299', '#f2f2f0', '#23314d', '#6d1f1f', '#3b3e44'])}); } } };
  RUN_V.forEach((k) => lane(k, true)); RUN_U.forEach((k) => lane(k, false));
  { const n = cars.length, body = (shape, some) => { const g = shape.clone(); g.setAttribute('aLane', new THREE.InstancedBufferAttribute(new Float32Array(some.flatMap((c) => [c.at, c.from, c.long, c.start])), 4)); g.setAttribute('aRun', new THREE.InstancedBufferAttribute(new Float32Array(some.flatMap((c) => [c.speed, c.way, c.upright ? 1 : 0, c.size[0]])), 4)); g.setAttribute('aSize', new THREE.InstancedBufferAttribute(new Float32Array(some.flatMap((c) => c.size)), 3)); g.setAttribute('aTint', new THREE.InstancedBufferAttribute(new Float32Array(some.flatMap((c) => new THREE.Color(c.color).toArray())), 3)); return g; };
    const DRIVE = `uniform vec2 uGo; attribute vec4 aLane,aRun; attribute vec3 aSize,aTint; varying vec3 vTint,vOn; vec3 drive(vec3 p,out vec3 nose){ float q=aLane.y+mod(aLane.w+aRun.y*aRun.x*(aRun.z>.5?uGo.x:uGo.y),aLane.z); vec2 a=aRun.z>.5?vec2(aLane.x,q):vec2(q,aLane.x), d=aRun.z>.5?vec2(0.,aRun.y):vec2(aRun.y,0.); vec2 e=vec2(a.x*${C.toFixed(6)}-a.y*${S.toFixed(6)},a.x*${S.toFixed(6)}+a.y*${C.toFixed(6)}), f=vec2(d.x*${C.toFixed(6)}-d.y*${S.toFixed(6)},d.x*${S.toFixed(6)}+d.y*${C.toFixed(6)}); nose=vec3(f.x,0.,-f.y); vec3 side=vec3(-nose.z,0.,nose.x); return vec3(e.x,${STREET.toFixed(1)},-e.y)+nose*p.x+vec3(0.,p.y,0.)+side*p.z; }`;
    const M = new THREE.Matrix4(), paint = lit({ roughness: 0.5 }, { uniforms, vertexHead: `attribute vec4 aPaint; varying vec4 vPaint; ${DRIVE}`, normal: 'vec3 nose_; vec3 w_=drive(position,nose_); objectNormal=nose_*normal.x+vec3(0.,normal.y,0.)+vec3(-nose_.z,0.,nose_.x)*normal.z;', vertex: 'vPaint=aPaint; vTint=aTint; transformed=w_;', head: 'varying vec4 vPaint; varying vec3 vTint,vOn;', surface: 'diffuseColor.rgb=mix(vPaint.rgb,vTint,vPaint.a); if(vPaint.a<.5&&vPaint.b<.03) rough_=.35;' });
    kinds.forEach(([shape], type) => { const some = cars.filter((c) => c.type === type); if (!some.length) return; const m = new THREE.InstancedMesh(body(shape, some), paint, some.length); for (let i = 0; i < some.length; i += 1) m.setMatrixAt(i, M); m.frustumCulled = false; m.receiveShadow = true; scene.add(m); });
    const pool = new THREE.PlaneGeometry(1, 1); pool.rotateX(-Math.PI / 2); /* the shade under it */ const beam = new THREE.InstancedMesh(body(pool, cars), new THREE.ShaderMaterial({ uniforms, transparent: true, depthWrite: false, vertexShader: `uniform float uTime; varying vec2 vP; ${DRIVE} void main(){ vec3 n_; vP=vec2(position.x,position.z); vec3 w=drive(vec3(position.x*(aSize.x+1.4)-.25,.06,position.z*(aSize.z+1.3)+.2),n_); gl_Position=projectionMatrix*viewMatrix*vec4(w,1.); }`,
      fragmentShader: 'varying vec2 vP; void main(){ vec2 e=smoothstep(.5,.3,abs(vP)); gl_FragColor=vec4(0.,0.,0.,.6*e.x*e.y); }' }), n); for (let i = 0; i < n; i += 1) beam.setMatrixAt(i, M); beam.frustumCulled = false; scene.add(beam); }

  // What a slow machine can do without: first the small things, then all that is there in many copies.
  const many = scene.children.filter((m) => m.isInstancedMesh), small = many.filter((m) => m.material === things || m.userData.small); let plainer = 0;
  const finish = makeFinish(renderer, light ? 2 : 4, !light);
  const simpler = () => { plainer += 1; if (plainer > 2) return false; for (const m of [small, many][plainer - 1]) m.visible = false; renderer.shadowMap.needsUpdate = true; return true; };
  if (light === 'least') { simpler(); simpler(); }
  return {
    counts: { real: real.length, made: made.length, trees: trees.length, cars: cars.length, people: walkers.length },
    /** Leaves out the next lot of detail; false when there is none left. */
    simpler,
    render(camera, seconds) { time.value = seconds; go.value.set(driven(seconds, 0), driven(seconds, 1)); const v = renderer.getDrawingBufferSize(new THREE.Vector2()); finish.size(v.x, v.y); renderer.setRenderTarget(finish.main); renderer.render(scene, camera); finish.draw(seconds % 7, camera); },
  };
}
