// Scenes of render_model_film.py, drawn with three.js: a plain scale model in daylight.
// init(width, height, scene, data) builds one; shot(s, samples) draws second s and returns the lines and words to put on it.
import * as THREE from 'three';
const RAD=Math.PI/180,INK=[38,40,43],GREY=[112,112,110],OR=[190,74,36],TE=[20,104,98];
let S,O=[0,0,0],W,H,tall,q,large,renderer,scene,cam,sun,target,acc,quad,current;
const enu=v=>new THREE.Vector3(v[0],v[2],-v[1]),V=p=>enu([p[0]-O[0],p[1]-O[1],p[2]-O[2]]);
const lerp=(a,b,k)=>a+(b-a)*k,geo=(a,b,k)=>a*Math.pow(b/a,k),vec=(...a)=>new THREE.Vector3(...a);
const smooth=(x,a,b)=>{x=Math.min(1,Math.max(0,(x-a)/(b-a)));return x*x*(3-2*x)};
function interp(st,x){let i=0;while(i<st.length-2&&x>st[i+1][0])i++;const a=st[Math.max(0,i-1)],b=st[i],c=st[i+1],d=st[Math.min(st.length-1,i+2)];
 const u=(x-b[0])/(c[0]-b[0]),h=c[0]-b[0];return b.map((_,k)=>{if(!k)return x;const m0=(c[k]-a[k])/(c[0]-a[0])*h,m1=(d[k]-b[k])/(d[0]-b[0])*h;
 return (2*u**3-3*u*u+1)*b[k]+(u**3-2*u*u+u)*m0+(3*u*u-2*u**3)*c[k]+(u**3-u*u)*m1})}
function loft(sections,ring){const pos=[],idx=[];const m=ring;sections.forEach(s=>s.forEach(p=>pos.push(...p)));
 for(let i=0;i<sections.length-1;i++)for(let j=0;j<m;j++){const a=i*m+j,b=i*m+(j+1)%m,c=a+m,d=b+m;idx.push(a,b,c,b,d,c)}
 for(const [k,f] of [[0,1],[sections.length-1,0]]){const c=pos.length/3,s=sections[k];pos.push(...s.reduce((q,p)=>q.map((v,i)=>v+p[i]/m),[0,0,0]));
  for(let j=0;j<m;j++){const a=k*m+j,b=k*m+(j+1)%m;f?idx.push(c,b,a):idx.push(c,a,b)}}
 const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));g.setIndex(idx);g.computeVertexNormals();const n=g.attributes.normal;for(let i=0;i<n.count;i++)if(!(n.getX(i)**2+n.getY(i)**2+n.getZ(i)**2>.5))n.setXYZ(i,0,1,0);return g}
function carParts(){
 const body=[[-2.2,.66,.42,.86],[-2.12,.78,.32,1.0],[-1.75,.86,.24,1.04],[-1,.89,.2,1.0],[0,.895,.2,.97],[.95,.89,.2,.94],[1.55,.875,.22,.89],[2.0,.82,.27,.82],[2.15,.74,.33,.75],[2.22,.62,.40,.68]];
 const M=64,sec=[];for(let i=0;i<=70;i++){const x=-2.2+4.42*i/70,[,w,b,t]=interp(body,x),r=[];for(let j=0;j<M;j++){const a=2*Math.PI*j/M,c=Math.cos(a),s=Math.sin(a),n=2/4.6;
  let z=Math.sign(c)*Math.abs(c)**n*w,y=(b+t)/2+Math.sign(s)*Math.abs(s)**n*(t-b)/2; z*=1-.06*smooth(y,.62,1.05); r.push([x,y,z])}sec.push(r)}
 const roof=[[-1.95,.0],[-1.55,.24],[-1.05,.44],[-.5,.50],[0,.485],[.35,.42],[.75,.22],[1.15,.0]],cab=[];
 for(let i=0;i<=60;i++){const x=-1.95+3.1*i/60,h=Math.max(.004,interp(roof,x)[1]),r=[];for(let j=0;j<M;j++){const a=Math.PI*j/(M-1),c=Math.cos(a),s=Math.sin(a);const n=2/3.4;
  const y=.93+Math.abs(s)**n*h; const w=.80-.19*(y-.93)/.5; r.push([x,y,Math.sign(c)*Math.abs(c)**n*w])}cab.push(r)}
 return {body:loft(sec,M),cabin:loft(cab,M)}}
function car(P,color,ghost){const g=new THREE.Group(),mat=(c,r,o={})=>new THREE.MeshPhysicalMaterial({color:c,roughness:r,side:THREE.DoubleSide,transparent:!!ghost,opacity:ghost||1,...o});
 const add=(geo,m,p)=>{const x=new THREE.Mesh(geo,m);if(p)x.position.set(...p);x.castShadow=!ghost||ghost>.4;x.receiveShadow=true;g.add(x);return x};
 const paint=mat(color,.42,{clearcoat:.6,clearcoatRoughness:.25});add(P.body,paint);
 const cg=P.cabin.clone(),n=cg.attributes.normal,q=cg.attributes.position,col=[];const A=new THREE.Color(color),G=new THREE.Color(0x20262c);
 for(let i=0;i<n.count;i++){const c=A.clone().lerp(G,1-smooth(Math.abs(n.getY(i)),.86,.90)*smooth(q.getY(i),1.28,1.33));col.push(c.r,c.g,c.b)}
 cg.setAttribute('color',new THREE.Float32BufferAttribute(col,3));add(cg,mat(0xffffff,.22,{vertexColors:true,clearcoat:.5}));
 const tyre=mat(0x24272a,.8),rim=mat(0xc9cdd0,.35,{metalness:.5});
 for(const x of [-1.36,1.36])for(const s of [-1,1]){let c=new THREE.CylinderGeometry(.38,.38,.05,40);c.rotateX(Math.PI/2);add(c,mat(0x191b1d,.95),[x,.36,s*.872]);
  c=new THREE.CylinderGeometry(.325,.325,.2,40);c.rotateX(Math.PI/2);add(c,tyre,[x,.325,s*.81]);c=new THREE.CylinderGeometry(.215,.215,.21,32);c.rotateX(Math.PI/2);add(c,rim,[x,.325,s*.812])}
 for(const s of [-1,1]){let b=new THREE.SphereGeometry(1,20,12);b.scale(.10,.055,.17);add(b,mat(0xfffdf5,.2,{emissive:0xfff4da,emissiveIntensity:.5}),[2.07,.70,s*.58]);
  b=new THREE.SphereGeometry(1,20,12);b.scale(.05,.05,.2);add(b,mat(0xb03028,.3),[-2.17,.86,s*.52]);
  b=new THREE.SphereGeometry(1,16,10);b.scale(.09,.07,.1);add(b,paint,[.72,1.0,s*.93])}
 g.matrixAutoUpdate=false;return g}
function sweep(line,prof,mat){const pos=[],idx=[],m=prof.length;for(let i=0;i<line.length;i++){const a=line[Math.max(0,i-1)],b=line[Math.min(line.length-1,i+1)],d=b.clone().sub(a);d.y=0;d.normalize();const r=new THREE.Vector3(-d.z,0,d.x);
  for(const [s,h] of prof)pos.push(line[i].x+r.x*s,line[i].y+h,line[i].z+r.z*s)}
 for(let i=0;i<line.length-1;i++)for(let j=0;j<m-1;j++){const a=i*m+j;idx.push(a,a+1,a+m,a+1,a+m+1,a+m)}
 let g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));g.setIndex(idx);g=g.toNonIndexed();g.computeVertexNormals();
 const x=new THREE.Mesh(g,mat);x.receiveShadow=true;x.castShadow=mat.userData.cast!==false;scene.add(x);return x}
const ease=(x,a,b)=>{x=Math.min(1,Math.max(0,(x-a)/(b-a)));return x*x*x*(x*(6*x-15)+10)};
const flat=(c,o={})=>new THREE.MeshLambertMaterial({color:c,side:THREE.DoubleSide,...o});
const shiny=(c,r=.45,o={})=>new THREE.MeshPhysicalMaterial({color:c,roughness:r,clearcoat:.4,clearcoatRoughness:.3,side:THREE.DoubleSide,...o});
/** Place a model (x forward, y up, z right) by its forward, right and up axes in east, north, up. */
const place=(g,at,f,r,u)=>{const a=enu(f),b=enu(u),c=enu(r);g.matrixAutoUpdate=false;g.matrix.set(a.x,b.x,c.x,at.x,a.y,b.y,c.y,at.y,a.z,b.z,c.z,at.z,0,0,0,1)};
const col=(m,k,s=1)=>[s*m[0][k],s*m[1][k],s*m[2][k]];
const placeFRD=(g,at,m)=>place(g,at,col(m,0),col(m,1),col(m,2,-1)),placeFLU=(g,at,m)=>place(g,at,col(m,0),col(m,1,-1),col(m,2));
const mesh=(g,m,parent=scene,p)=>{const x=new THREE.Mesh(g,m);if(p)x.position.set(...p);x.castShadow=x.receiveShadow=true;parent.add(x);return x};
const cyl=(r0,r1,h,n=48)=>new THREE.CylinderGeometry(r0,r1,h,n);
const rod=(a,b,r,m,parent)=>{const d=vec(...b).sub(vec(...a)),x=mesh(cyl(r,r,d.length(),20),m,parent);x.position.copy(vec(...a)).addScaledVector(d,.5);x.quaternion.setFromUnitVectors(vec(0,1,0),d.normalize());return x};
const px=p=>{const v=p.clone().project(cam);return[(v.x+1)/2*W,(1-v.y)/2*H]};
// words and lines, in pixels; sizes are for a picture 1920 wide
let marks;
const T=(p,text,size,c=INK,a=1,anchor='ls',weight='regular')=>{if(a>0)marks.push({p,text,size:size*q,c,a,anchor,weight})};
const LN=(pts,c=INK,a=1,w=2.2)=>{if(a>0)marks.push({pts,c,a,w:w*q})};
const tag=(p,text,c,a,up,anchor='ms')=>{const x=[p[0],p[1]-up*q];LN([p,x],c,a,1.8);T([x[0]+(anchor==='ls'?-2*q:0),x[1]-12*q],text,25,c,a,anchor,'semibold')};
const heading=(title,below)=>{const x=tall?70:64*q,y=tall?300:84*q;T([x,y],title,tall?40:30,INK,1,'ls','semibold');T([x,y+(tall?50:38)*q],below,tall?31:25,GREY)};
const aim=(look,az,el,dist,fov)=>{cam.fov=fov;cam.near=dist*.12;cam.far=dist*40+200;cam.updateProjectionMatrix();cam.position.copy(look).add(vec(Math.cos(az)*Math.cos(el),Math.sin(el),Math.sin(az)*Math.cos(el)).multiplyScalar(dist));cam.lookAt(look);cam.updateMatrixWorld();
 scene.fog.near=dist*1.6;scene.fog.far=dist*8};

const tunnel={build(){O=S.tunnel[20];
 const curve=l=>{const c=new THREE.CatmullRomCurve3(l.map(V));return c.getSpacedPoints(Math.round(c.getLength()/1.5))};
 // the road file jumps where the drive leaves it: only the piece that holds the tunnel, in the order driven
 let k=0,best=1e9;S.road.forEach((p,i)=>{const d=Math.hypot(p[0]-O[0],p[1]-O[1]);if(d<best){best=d;k=i}});
 let a=k,b=k;const ok=(i)=>Math.hypot(S.road[i+1][0]-S.road[i][0],S.road[i+1][1]-S.road[i][1])<9;while(a>0&&k-a<150&&ok(a-1))a--;while(b<S.road.length-1&&b-k<150&&ok(b))b++;
 const rl=curve(S.road.slice(a,b+1)),tl=curve(S.tunnel);S.line=rl;
 const w0=4.6;sweep(rl,[[-w0-1.2,-6],[-w0-1.2,.12],[-w0,.12],[-w0,0],[w0,0],[w0,.12],[w0+1.2,.12],[w0+1.2,-6]],flat(0xf1efea));
 sweep(rl,[[-w0,.012],[w0,.012]],flat(0x8d8f90));
 for(const s of [-w0+.35,w0-.35])sweep(rl,[[s-.07,.025],[s+.07,.025]],flat(0xf6f5f1,{}));
 for(let i=0;i<rl.length-4;i+=7)sweep(rl.slice(i,i+4),[[-.07,.025],[.07,.025]],flat(0xf6f5f1));
 // cut-away shell: far wall and part of the vault
 const side=1,R=5.7,T=.45,arc=[];const p=(r,q)=>[side*-1*r*Math.cos(q),Math.max(0,1.2+(r)*.95*Math.sin(q))];
 const prof=[[side*-R,0]];for(let q=0;q<=112;q+=4)prof.push(p(R,q*Math.PI/180));for(let q=112;q>=0;q-=4)prof.push(p(R+T,q*Math.PI/180));prof.push([side*-(R+T),-6]);
 sweep(tl,prof,flat(0xf4f2ee));
 const lamp=flat(0xffffff,{emissive:0xfff1d6,emissiveIntensity:1.0});for(let i=2;i<tl.length-3;i+=6)sweep(tl.slice(i,i+3),[p(R-.06,68*Math.PI/180),p(R-.06,72*Math.PI/180)],lamp);
 const P=carParts();S.cars={true:car(P,0xfafafa),after:car(P,0x1f7a74,.62),before:car(P,0xd05a32)};for(const c of Object.values(S.cars))scene.add(c);
 const h=S.frames.find(f=>f.t>=38).true[1];S.az=Math.atan2(-h[1][0],h[0][0])},
draw(s){const o=ease(s,2.2,8.6),i=ease(s,10.6,14.2),t=s<10.6?20.4+s*.8+s*s*.125:20.4+10.6*.8+10.6*10.6*.125+(s-10.6)*.8,rl=S.line;
 const f=S.frames.find(f=>f.t>=t-1e-6),near=p=>{const v=V(p);let k=0,b=1e9;rl.forEach((p,i)=>{const d=(p.x-v.x)**2+(p.z-v.z)**2;if(d<b){b=d;k=i}});
  const l=Math.max(0,k-1),h=Math.min(rl.length-1,k+1),a=rl[l],e=rl[h],u=Math.min(1,Math.max(0,((v.x-a.x)*(e.x-a.x)+(v.z-a.z)*(e.z-a.z))/((e.x-a.x)**2+(e.z-a.z)**2)));return{k:l+u*(h-l),y:a.y+u*(e.y-a.y)}};
 const N={},P={};for(const n in S.cars){N[n]=near(f[n][0]);P[n]=V(f[n][0]);P[n].y=N[n].y+.02;placeFRD(S.cars[n],P[n],f[n][1])}
 const near0=tall?36:27,far=tall?400:310,back=tall?38:28,D=geo(geo(near0,far,o),back,i),m=Math.max(0,(D-back-2)/(far-back-2))**(tall&&s>10.6?1.7:1);
 const look=P.true.clone().lerp(P.before,.5*m);look.y+=1-m;const az=tall?lerp(lerp(38,24,o),46,i):lerp(lerp(38,70,o),52,i),el=tall?lerp(lerp(20,40,o),28,i):lerp(lerp(15,34,o),24,i);
 aim(look,S.az+(az+s*.25)*RAD,el*RAD,D,tall?30:26);
 const at=(k,o,h)=>{k=Math.min(rl.length-1.001,Math.max(0,k));const i=Math.floor(k),a=rl[i],b=rl[i+1],d=b.clone().sub(a);d.y=0;d.normalize();const p=a.clone().lerp(b,k-i);p.x-=d.z*o;p.z+=d.x*o;p.y+=h;return px(p)};
 const off=n=>Math.hypot(f[n][0][0]-f.true[0][0],f[n][0][1]-f.true[0][1]),num=v=>v<10?v.toFixed(1)+' m':v.toFixed(0)+' m';
 const dim=(n,inner,c,a)=>{if(a<=0)return;const l=Array.from({length:41},(_,i)=>at(N[n].k+(N.true.k-N[n].k)*i/40,5.2,.14));LN(l,c,a);
  for(const [e,k] of [[l[0],N[n].k],[l[40],N.true.k]]){const b=at(k,inner,.1);LN([b,[e[0]+(e[0]-b[0])*.12,e[1]+(e[1]-b[1])*.12]],c,a*.8,1.6)}
  tall&&n==='before'?T([Math.max(230,l[20][0]-26*q),l[20][1]+30*q],num(off(n)),58,c,a,'rs','semibold'):T([l[20][0]-(tall?30*q:0),l[20][1]+62*q],num(off(n)),tall?58:46,c,a,tall?'rs':'ms','semibold')};
 const top=n=>px(P[n].clone().add(vec(0,1.75,0))),close=ease(s,12.4,13.6);
 dim('before',2.2,OR,ease(s,3,4)*(1-ease(s,10.9,11.6)));dim('after',1.2,TE,close);
 tag(top('before'),'without outage settings',OR,ease(s,2,2.6)*(1-ease(s,10.8,11.3)),large?45:120,tall?'ls':'ms');tag(top('true'),'true position',INK,ease(s,.6,1.2),large?25:62);tag(top('after'),'with outage settings',TE,close,large?112:150);
 heading('Tokyo, a real drive',`GNSS off for ${f.t.toFixed(0)} s    ${f.v.toFixed(0)} km/h`);
 return{centre:P.true.clone().lerp(P.before,.5*m),extent:Math.max(30,D*.85),sun:[.35,1,.62],turn:S.az}}};

const dish={build(){const l=S.path.map(p=>enu(p)),c=new THREE.CatmullRomCurve3(l),rl=c.getSpacedPoints(Math.round(c.getLength()/1.2)),w=3.4;
 sweep(rl,[[-w-.5,-.5],[-w-.5,.10],[-w,.10],[-w,0],[w,0],[w,.10],[w+.5,.10],[w+.5,-.5]],flat(0xf1efea));sweep(rl,[[-w,.012],[w,.012]],flat(0x8d8f90));
 for(let i=0;i<rl.length-3;i+=6)sweep(rl.slice(i,i+3),[[-.06,.024],[.06,.024]],flat(0xf6f5f1));
 const g=car(carParts(),0xfafafa);scene.add(g);S.car=g;rod([-.25,1.35,0],[-.25,1.98,0],.045,shiny(0xb9bdc0,.4),g);
 S.dish=new THREE.Group();const p=[];for(let i=0;i<=20;i++)p.push(new THREE.Vector2(.52*i/20,.17*(i/20)**2));mesh(new THREE.LatheGeometry(p,64),shiny(0xfcfcfb,.35),S.dish);
 rod([0,0,0],[0,.34,0],.014,shiny(0x55595c),S.dish);mesh(cyl(.045,.035,.08),shiny(0x55595c),S.dish,[0,.36,0]);scene.add(S.dish);
 const beam=(c,a)=>{const n=40,L=26,pos=[],rgb=[],idx=[],k=new THREE.Color(c);for(let i=0;i<=n;i++)for(let j=0;j<=48;j++){const y=.35+L*i/n,r=.40+y*Math.tan(1.25*RAD),v=j/48*2*Math.PI;pos.push(r*Math.cos(v),y,r*Math.sin(v));rgb.push(k.r,k.g,k.b,a*(1-i/n)**.8)}
  for(let i=0;i<n;i++)for(let j=0;j<48;j++){const a=i*49+j;idx.push(a,a+1,a+49,a+1,a+50,a+49)}const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));g.setAttribute('color',new THREE.Float32BufferAttribute(rgb,4));g.setIndex(idx);
  const m=new THREE.Mesh(g,new THREE.MeshBasicMaterial({vertexColors:true,transparent:true,depthWrite:false,side:THREE.DoubleSide}));scene.add(m);m.renderOrder=a>.45?2:1;return m};
 S.beams={course:beam(0xd05a32,.42),attitude:beam(0x1f7a74,.5)}},
draw(s){const f=S.frames[Math.min(S.frames.length-1,Math.round(s*30))],at=enu(f.at);placeFRD(S.car,at,f.rot);
 const hub=at.clone().add(enu([0,1,2].map(i=>f.rot[i][0]*-.25+f.rot[i][2]*-2.05))),up=vec(0,1,0);
 const to=enu(f.sat);S.dish.position.copy(hub);S.dish.quaternion.setFromUnitVectors(up,enu(f.attitude[0]).normalize());
 for(const n in S.beams){S.beams[n].position.copy(hub);S.beams[n].quaternion.setFromUnitVectors(up,enu(f[n][0]).normalize())}
 const look=at.clone().add(tall?vec(0,3.5,0):vec(0,3.6,0)),az=Math.atan2(to.z,to.x)+(208-s*2.5)*RAD;aim(look,az,9*RAD,tall?25:21,tall?38:32);
 const P=(n,d)=>px(hub.clone().addScaledVector(n==='sat'?to:enu(f[n][0]),d)),R=8.6;
 const l=[];for(let d=.6;d<22;d+=.45)LN([P('sat',d),P('sat',d+.24)],INK,.8*(1-d/23),2);
 const arc=(n,r)=>{const a=to.clone(),b=enu(f[n][0]),pts=[];for(let i=0;i<=20;i++)pts.push(px(hub.clone().addScaledVector(a.clone().lerp(b,i/20).normalize(),r)));return pts};
 const a=ease(s,.8,1.5),b=ease(s,1.8,2.5),A=arc('attitude',R),C=arc('course',R*.72);
 LN(A,TE,a,3);LN(C,OR,b,3);
 const lab=(p,side,c,k,big,small,dx)=>{const e=[p[0]+side*dx*q,p[1]];LN([[p[0]+side*8*q,p[1]],e],c,k,1.8);const an=side>0?'ls':'rs',x=e[0]+side*14*q;T([x,e[1]+4*q],big,tall?54:46,c,k,an,'semibold');T([x,e[1]+40*q],small,25,c,k,an,'semibold')};
 lab(A[20],1,TE,a,f.attitude[1].toFixed(1)+'° off','aimed by attitude',tall?70:120);lab(C[20],-1,OR,b,f.course[1].toFixed(1)+'° off','aimed by GNSS course',tall?60:120);
 if(!tall)T([P('sat',9.9)[0]+20*q,P('sat',9.9)[1]],'to the satellite',22,INK,ease(s,.3,.9)*.9);
 heading('Tokyo, a car turning on the road',`dish and beam simulated    ${f.v.toFixed(0)} km/h`);return{centre:at,extent:14,sun:[.35,1,.62],turn:Math.atan2(to.z,to.x)}}};

const disc=(r,y,step)=>{const d=mesh(cyl(r,r,.06*r,160),flat(0xf4f2ee));d.position.y=y-.03*r;const m=flat(0x9a9b99);for(let a=0;a<360;a+=step){const l=(a%90?.035:.08)*r,b=mesh(new THREE.BoxGeometry(l,.002*r,.0045*r),m);const x=(.97*r-l/2);b.position.set(x*Math.sin(a*RAD),y+.0015*r,-x*Math.cos(a*RAD));b.rotation.y=-(a-90)*RAD;b.castShadow=false}return d};
const compass=(r,y)=>{const ray=new THREE.Raycaster();for(const [n,a] of [['N',0],['E',90],['S',180],['W',270]]){const v=vec(1.09*r*Math.sin(a*RAD),y,-1.09*r*Math.cos(a*RAD)),d=v.clone().sub(cam.position),l=d.length();ray.set(cam.position,d.normalize());ray.far=l-.05;if(ray.intersectObjects(scene.children,true).some(h=>h.object.visible&&!h.object.material.transparent))continue;T(px(vec(1.09*r*Math.sin(a*RAD),y,-1.09*r*Math.cos(a*RAD))),n,24,n==='N'?INK:GREY,1,'mm','semibold')}};
const CAPS=[0x1f7a74,0xe0a93a,0x4a78b0,0xc8637f,0x7d66a8];

const drone={build(){disc(.50,-.33,10);const g=S.g=new THREE.Group(),white=shiny(0xfafafa,.4),dark=shiny(0x33373a,.5);scene.add(g);
 const b=new THREE.SphereGeometry(1,64,40);const p=b.attributes.position;for(let i=0;i<p.count;i++){const f=v=>Math.sign(v)*Math.abs(v)**.72;p.setXYZ(i,.135*f(p.getX(i)),.042*f(p.getY(i)),.07*f(p.getZ(i))*(1-.18*p.getX(i)))}b.computeVertexNormals();mesh(b,white,g);
 mesh(new THREE.SphereGeometry(.026,24,16),dark,g,[.115,-.022,0]);S.props=[];
 S.places.forEach((h,i)=>{const c=[h[0],h[2],-h[1]];rod([c[0]*.12,.0,c[2]*.12],[c[0],c[1]-.012,c[2]],.0095,white,g);mesh(cyl(.021,.019,.03),dark,g,[c[0],c[1]-.004,c[2]]);
  const r=new THREE.Group();r.position.set(c[0],c[1]+.014,c[2]);g.add(r);for(const k of [0,1]){const l=mesh(new THREE.BoxGeometry(.112,.0022,.014),dark,r);l.position.x=(k?-1:1)*.056;l.rotation.x=(k?-1:1)*.18}
  const d=new THREE.Mesh(new THREE.CircleGeometry(.115,64),new THREE.MeshBasicMaterial({color:0x5c6266,transparent:true,opacity:.13,side:THREE.DoubleSide,depthWrite:false}));d.rotation.x=-Math.PI/2;r.add(d);S.props.push(r);
  rod([c[0],c[1],c[2]],[c[0],c[1]+.05,c[2]],.004,dark,g);mesh(cyl(.026,.028,.018),shiny(CAPS[i],.4),g,[c[0],c[1]+.058,c[2]])});
 for(const s of [-1,1]){rod([.08,-.035,s*.05],[.07,-.10,s*.09],.005,dark,g);rod([-.08,-.035,s*.05],[-.07,-.10,s*.09],.005,dark,g);rod([.11,-.10,s*.09],[-.11,-.10,s*.09],.006,dark,g)}},
draw(s){const f=S.frames[Math.min(S.frames.length-1,Math.round(s*30))];placeFLU(S.g,vec(0,0,0),f.rot);S.props.forEach((r,i)=>r.rotation.y=(i%2?-1:1)*s*23);
 aim(vec(0,tall?.0:.09,0),(62+s*5)*RAD,20*RAD,tall?4.7:2.85,tall?34:30);
 for(const [n,d,level,lost] of f.sats){const u=enu(d),c=level?(lost?OR:TE):GREY,a=level?.9:.35,r0=.36,r1=.70,at=r=>px(u.clone().multiplyScalar(r));
  if(level)LN([at(r0),at(r1)],c,.28,1.6);else for(let r=r0;r<r1;r+=.05)LN([at(r),at(r+.022)],c,a,1.6);
  if(level){const A=at(r0),B=at(r1),L=Math.hypot(B[0]-A[0],B[1]-A[1])||1,m=[-(B[1]-A[1])/L,(B[0]-A[0])/L];for(let k=0;k<6;k++){const x=((k/6-.4*s)%1+1)%1,p=at(r0+x*(r1-r0)),w=9*q;LN([[p[0]-m[0]*w,p[1]-m[1]*w],[p[0]+m[0]*w,p[1]+m[1]*w]],c,.85*Math.min(1,5*x,5*(1-x)),2.4)}}
  T(at(r1+.06),n,21,c,level?1:.6,'mm','semibold')}
 const up=vec(0,1,0),t=enu(col(f.rot,2)),R=.30,p=(u,r)=>px(u.clone().normalize().multiplyScalar(r)),pts=[];for(let i=0;i<=24;i++)pts.push(p(up.clone().lerp(t,i/24),R));
 const a=ease(s,.5,1.1);LN([p(up,.05),p(up,R+.05)],GREY,a,2);LN([p(t,.05),p(t,R+.05)],INK,a,2.6);LN(pts,INK,a,2.6);const m=p(up.clone().lerp(t,.5),R+.07);T(m,f.tilt.toFixed(0)+'°',tall?54:46,INK,a,'ms','semibold');
 compass(.50,-.33);const x=tall?70:W-64*q,y=tall?1330:800*q,an=tall?'ls':'rs',b=ease(s,1,1.6);T([x,y],`${f.off.toFixed(1)}° off`,tall?54:46,TE,b,an,'semibold');T([x,y+38*q],'attitude from four antennas, without IMU',25,TE,b,an,'semibold');
 const n=f.sats.filter(v=>v[2]&&!v[3]).length;heading('Drone, simulated flight and signals',`tilt ${f.tilt.toFixed(0)}°    ${n} satellites on all antennas`);return{centre:vec(0,-.15,0),extent:.95,soft:.055,sun:[.35,1,.5],turn:.4}}};

const board={build(){disc(.72,-.34,5);const g=S.g=new THREE.Group(),c=S.centre,L=p=>[p[0]-c[0],p[2]-c[2],-(p[1]-c[1])],metal=shiny(0xc4c8ca,.35);scene.add(g);
 rod([0,-.34,0],[0,-.05,0],.032,metal,scene);mesh(cyl(.13,.15,.03),metal,scene,[0,-.325,0]);mesh(cyl(.09,.09,.02),metal,scene,[0,-.05,0]);
 const b=new THREE.BoxGeometry(.98,.03,.415,60,1,24);const n=b.attributes.position,rgb=[],A=new THREE.Color(0xc79a66),B=new THREE.Color(0xb07f4c);for(let i=0;i<n.count;i++){const z=n.getZ(i),x=n.getX(i),k=.5+.5*Math.sin(z*95+2.2*Math.sin(x*3.1+z*9)+Math.sin(z*41));const d=A.clone().lerp(B,.55*k);rgb.push(d.r,d.g,d.b)}b.setAttribute('color',new THREE.Float32BufferAttribute(rgb,3));
 mesh(b,shiny(0xffffff,.6,{vertexColors:true}),g,L([.44,-.1575,-.04]));S.hubs=[];
 S.places.forEach((p,i)=>{const h=L(p),f=L([p[0],p[1],-.025]);rod(f,h,.006,metal,g);mesh(cyl(.044,.05,.014),shiny(0x3a3e41,.5),g,[h[0],h[1]-.004,h[2]]);const d=new THREE.SphereGeometry(.043,40,20,0,2*Math.PI,0,Math.PI/2);d.scale(1,.55,1);mesh(d,shiny(CAPS[i],.35),g,[h[0],h[1]+.003,h[2]]);S.hubs.push(h)});const m=flat(0x14685f),k=flat(0x8a8b89);const bar=(m,w)=>{const g=new THREE.Group();const x=mesh(new THREE.BoxGeometry(.52,.002,w),m,g,[.44,-.3385,0]);x.castShadow=false;scene.add(g);return g};S.bars=[bar(k,.0045),bar(m,.008)];S.arc=mesh(new THREE.BufferGeometry(),m);S.arc.castShadow=false;},
draw(s){const f=S.frames[Math.min(S.frames.length-1,Math.round(s*30))];placeFLU(S.g,vec(0,0,0),f.rot);aim(vec(0,tall?-.2:-.235,0),(100-s*2)*RAD,30*RAD,tall?6.2:3.05,tall?30:28);S.g.updateMatrixWorld(true);
 S.hubs.forEach((h,i)=>T(px(vec(h[0],h[1]+.075,h[2]).applyMatrix4(S.g.matrix)),'A'+(i+1),22,INK,1,'mm','semibold'));
 const r=.60,h0=S.frames[0].heading,h=f.heading,a=ease(s,.4,1);
 S.bars[0].rotation.y=(90-h0)*RAD;S.bars[1].rotation.y=(90-h)*RAD;const A=[],I=[];for(let i=0;i<=60;i++){const v=(h0+(h-h0)*i/60)*RAD;for(const x of [r-.004,r+.004])A.push(x*Math.sin(v),-.3375,-x*Math.cos(v));if(i<60)I.push(2*i,2*i+1,2*i+2,2*i+1,2*i+3,2*i+2)}S.arc.geometry.setAttribute('position',new THREE.Float32BufferAttribute(A,3));S.arc.geometry.setIndex(I);S.arc.geometry.computeVertexNormals();
 const x=tall?70:W-64*q,y0=tall?1330:800*q,an=tall?'ls':'rs',b=a*ease(Math.abs(h-h0),1,4);T([x,y0],Math.abs(h-h0).toFixed(1)+'°',tall?58:54,TE,b,an,'semibold');T([x,y0+38*q],'turned, solved anew at every moment',25,TE,b,an,'semibold');compass(.72,-.335);
 heading(tall?'Five antennas, a real recording':'Five antennas on a turntable, a real recording',f.solved?`heading ${((h%360+360)%360).toFixed(1)}°    from carrier phases alone`:'no answer, drawn between');return{centre:vec(0,-.1,0),extent:.95,soft:.055,sun:[.35,1,.5],turn:1.2}}};

const SCENES={tunnel,dish,drone,board};
window.init=async(w,h,name,text)=>{W=w;H=h;tall=h>w;q=(tall?1:w/1920)*text;large=text>1.2;S=await(await fetch('/data/'+name+'.json')).json();current=SCENES[name];
 renderer=new THREE.WebGLRenderer({antialias:false,preserveDrawingBuffer:true});renderer.setSize(W,H);document.body.style.margin=0;document.body.appendChild(renderer.domElement);
 renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFShadowMap;scene=new THREE.Scene();const bg=new THREE.Color(...[230,224,211].map(v=>{const y=((v/255+.055)/1.055)**2.4;let c=y;for(let i=0;i<60;i++)c=y*(1+.28*c)/(1+.12*c);return c}));scene.background=bg;scene.fog=new THREE.Fog(bg,70,330);cam=new THREE.PerspectiveCamera(26,W/H,.1,3000);
 scene.add(new THREE.HemisphereLight(0xffffff,0xd8cfc2,1.55));sun=new THREE.DirectionalLight(0xfff3e0,2.6);sun.castShadow=true;sun.shadow.mapSize.set(2048,2048);scene.add(sun,sun.target);
 const g=new THREE.Mesh(new THREE.PlaneGeometry(1600,1600),flat(0xe6e3dd));g.rotation.x=-Math.PI/2;g.position.y={tunnel:-6,dish:-.45,drone:-.39,board:-.40}[name];g.receiveShadow=true;scene.add(g);current.build();
 target=new THREE.WebGLRenderTarget(W,H,{type:THREE.HalfFloatType});acc=[0,1].map(()=>new THREE.WebGLRenderTarget(W,H,{type:THREE.FloatType}));
 const mk=(fs,u)=>new THREE.ShaderMaterial({uniforms:u,vertexShader:'varying vec2 u;void main(){u=uv;gl_Position=vec4(position.xy,0.,1.);}',fragmentShader:'varying vec2 u;uniform sampler2D a,b;uniform float k;'+fs,depthTest:false,depthWrite:false,toneMapped:false});
 quad={s:new THREE.Scene(),c:new THREE.OrthographicCamera(-1,1,1,-1,0,1),m:new THREE.Mesh(new THREE.PlaneGeometry(2,2)),
  add:mk('void main(){gl_FragColor=texture2D(a,u)+texture2D(b,u);}',{a:{},b:{},k:{value:1}}),
  out:mk('void main(){vec3 c=texture2D(a,u).rgb*k;c=c*(1.+c*.12)/(1.+c*.28);c=mix(12.92*c,1.055*pow(max(c,vec3(1e-5)),vec3(1./2.4))-.055,step(.0031308,c));gl_FragColor=vec4(c,1.);}',{a:{},b:{},k:{value:1}})};quad.s.add(quad.m)};
/** Average of `n` pictures, each with its own sub-pixel shift and its own spot of a wide sun. */
window.shot=(s,n)=>{marks=[];const f=current.draw(s),e=f.extent;Object.assign(sun.shadow.camera,{left:-e,right:e,top:e,bottom:-e,near:e*.1,far:e*8});sun.shadow.camera.updateProjectionMatrix();sun.shadow.bias=-.0006;sun.shadow.normalBias=e*.001;
 let cur=0;const Y=vec(0,1,0);renderer.setClearColor(0,0);for(const x of acc){renderer.setRenderTarget(x);renderer.clear()}
 for(let i=0;i<n;i++){const r=Math.sqrt((i+.5)/n)*(f.soft||.13),p=2*Math.PI*((i*.61803398875)%1);cam.setViewOffset(W,H,((i*.7548776662)%1)-.5,((i*.5698402910)%1)-.5,W,H);
  const d=vec(...f.sun).normalize(),a=Y.clone().cross(d).normalize(),b=d.clone().cross(a);d.addScaledVector(a,r*Math.cos(p)).addScaledVector(b,r*Math.sin(p)).applyAxisAngle(Y,-f.turn);sun.position.copy(f.centre).addScaledVector(d,e*3.6);sun.target.position.copy(f.centre);
  renderer.setRenderTarget(target);renderer.render(scene,cam);quad.m.material=quad.add;quad.add.uniforms.a.value=target.texture;quad.add.uniforms.b.value=acc[cur].texture;renderer.setRenderTarget(acc[1-cur]);renderer.render(quad.s,quad.c);cur=1-cur}
 cam.clearViewOffset();quad.m.material=quad.out;quad.out.uniforms.a.value=acc[cur].texture;quad.out.uniforms.k.value=1/n;renderer.setRenderTarget(null);renderer.render(quad.s,quad.c);return marks};
