"""Opening of trust.html, drawn with Blender: two walking robots, one of them where the robot is not.

    pip install bpy pillow     # Blender as a Python module, in an environment of its own
    robots.py <work>/why <a1/meshes> <work>/hook [--samples 14] [--percent 66] [--tags-only]

The robots stand as far apart as demo5 and the reference in the log (trust/data.json). The meshes are
those of the Unitree A1 in the PyBullet source package (pybullet_data/a1/meshes); the building and
the trees are the Open3Dhk models of prepare_why.py. About 30 s a frame on four cores, 114 frames.
"""
import argparse, json, math, os, sys
import bpy
from mathutils import Matrix, Vector
ap=argparse.ArgumentParser();ap.add_argument('why');ap.add_argument('meshes');ap.add_argument('out')
ap.add_argument('--samples',type=int,default=14);ap.add_argument('--percent',type=int,default=66);ap.add_argument('--tags-only',action='store_true')
opt=ap.parse_args();WHY,A,OUT,SCALE,SPP,FR=opt.why,opt.meshes+"/",opt.out,opt.percent,opt.samples,range(114);os.makedirs(OUT,exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene;D=bpy.data
def node_mat(name,color,rough,metal=0.,coat=0.):
    m=D.materials.new(name);m.use_nodes=True;b=m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=(*color,1);b.inputs['Roughness'].default_value=rough;b.inputs['Metallic'].default_value=metal;b.inputs['Coat Weight'].default_value=coat;return m
# ---- city
M=json.load(open(WHY+'/data.json'))['models'];O=Vector((M['origin'][0],M['origin'][1],M['level']))
city=D.objects.new('city',None);sc.collection.objects.link(city);city.location=-O
for kind,i in json.load(open(WHY+'/models/models.json')):
    before=set(D.objects);bpy.ops.import_scene.gltf(filepath=f'{WHY}/models/{i}/{i}.gltf')
    for o in set(D.objects)-before:
        if o.parent is None:o.parent=city
bpy.context.view_layer.update()
# ---- light: low sun, clear evening sky
w=D.worlds.new('w');sc.world=w;w.use_nodes=True;nt=w.node_tree;sky=nt.nodes.new('ShaderNodeTexSky')
sky.sky_type=[t for t in('MULTIPLE_SCATTERING','NISHITA') if t in sky.bl_rna.properties['sky_type'].enum_items.keys()][0]
sky.sun_elevation=math.radians(7);sky.sun_rotation=math.radians(130);sky.sun_intensity=.35;sky.sun_size=math.radians(1.2)
nt.links.new(sky.outputs[0],nt.nodes['Background'].inputs[0]);nt.nodes['Background'].inputs[1].default_value=.16
def area(loc,at,size,power,col):
    l=D.lights.new('a','AREA');l.size=size;l.energy=power;l.color=col;o=D.objects.new('a',l);o.location=loc;o.rotation_euler=(Vector(at)-Vector(loc)).to_track_quat('-Z','Y').to_euler();sc.collection.objects.link(o);return o
# ---- ground: wet pavers
P0=Vector((-62,-25,.35))
bpy.ops.mesh.primitive_plane_add(size=90,location=P0);g=bpy.context.object;m=D.materials.new('pave');m.use_nodes=True;n=m.node_tree;L=n.links.new;b=n.nodes['Principled BSDF'];N=lambda t,**k:(lambda q:[setattr(q,a,v) for a,v in k.items()] and q or q)(n.nodes.new(t))
tc=N('ShaderNodeTexCoord');br=N('ShaderNodeTexBrick',offset=.5);br.inputs['Scale'].default_value=1;br.inputs['Brick Width'].default_value=.6;br.inputs['Row Height'].default_value=.3;br.inputs['Mortar Size'].default_value=.004
br.inputs['Color1'].default_value=(.085,.09,.1,1);br.inputs['Color2'].default_value=(.13,.135,.145,1);br.inputs['Mortar'].default_value=(.015,.015,.017,1);L(tc.outputs['Object'],br.inputs['Vector'])
no=N('ShaderNodeTexNoise');no.inputs['Scale'].default_value=1.1;no.inputs['Detail'].default_value=6;L(tc.outputs['Object'],no.inputs['Vector'])
fi=N('ShaderNodeTexNoise');fi.inputs['Scale'].default_value=90;fi.inputs['Detail'].default_value=4;L(tc.outputs['Object'],fi.inputs['Vector'])
rr=N('ShaderNodeMapRange');rr.inputs[1].default_value=.42;rr.inputs[2].default_value=.6;rr.inputs[3].default_value=.06;rr.inputs[4].default_value=.55;L(no.outputs[0],rr.inputs[0]);L(rr.outputs[0],b.inputs['Roughness'])
L(br.outputs['Color'],b.inputs['Base Color']);bu=N('ShaderNodeBump');bu.inputs['Strength'].default_value=.35;bu.inputs['Distance'].default_value=.004
mx=N('ShaderNodeMath',operation='MULTIPLY_ADD');L(fi.outputs[0],mx.inputs[0]);L(rr.outputs[0],mx.inputs[1]);iv=N('ShaderNodeMath',operation='MULTIPLY');iv.inputs[1].default_value=-1.5;L(br.outputs['Fac'],iv.inputs[0]);L(iv.outputs[0],mx.inputs[2]);L(mx.outputs[0],bu.inputs['Height']);L(bu.outputs[0],b.inputs['Normal']);g.data.materials.append(m)
# ---- robots
def load(name):
    b=set(D.objects);bpy.ops.wm.obj_import(filepath=A+name+'.obj',forward_axis='Y',up_axis='Z');o=(set(D.objects)-b).pop();me=o.data;D.objects.remove(o)
    for p in me.polygons:p.use_smooth=True
    return me
ME={k:load(k) for k in('trunk','hip','thigh','thigh_mirror','calf')}
img=D.images.load(A+'trunk_A1.png')
def body(tex):
    m=node_mat('b',(.62,.64,.68),.32,.55,.4)
    if tex:
        t=m.node_tree.nodes.new('ShaderNodeTexImage');t.image=img;m.node_tree.links.new(t.outputs[0],m.node_tree.nodes['Principled BSDF'].inputs['Base Color']);m.node_tree.nodes['Principled BSDF'].inputs['Metallic'].default_value=.1
    return m
def holo(m): # the same material fading into a red projection; returns the fade value
    n=m.node_tree;L=n.links.new;b=n.nodes['Principled BSDF'];o=[x for x in n.nodes if x.type=='OUTPUT_MATERIAL'][0];N=n.nodes.new
    v=N('ShaderNodeValue');mix=N('ShaderNodeMixShader');em=N('ShaderNodeEmission');tr=N('ShaderNodeBsdfTransparent');h=N('ShaderNodeMixShader');em.inputs[0].default_value=(1,.035,.06,1);em.inputs[1].default_value=2.2
    fr=N('ShaderNodeLayerWeight');fr.inputs[0].default_value=.1;ge=N('ShaderNodeNewGeometry');se=N('ShaderNodeSeparateXYZ');L(ge.outputs['Position'],se.inputs[0]);mu=N('ShaderNodeMath');mu.operation='MULTIPLY';mu.inputs[1].default_value=2*math.pi/.013;L(se.outputs[2],mu.inputs[0]);si=N('ShaderNodeMath');si.operation='SINE';L(mu.outputs[0],si.inputs[0])
    f=N('ShaderNodeMath');f.operation='MULTIPLY_ADD';f.inputs[1].default_value=.05;f.inputs[2].default_value=.03;L(si.outputs[0],f.inputs[0]);ad=N('ShaderNodeMath');ad.operation='ADD';ad.use_clamp=True;L(f.outputs[0],ad.inputs[0]);bf=N('ShaderNodeMath');bf.operation='MULTIPLY';iv=N('ShaderNodeMath');iv.operation='SUBTRACT';iv.inputs[0].default_value=1;L(ge.outputs['Backfacing'],iv.inputs[1]);L(fr.outputs['Facing'],bf.inputs[0]);L(iv.outputs[0],bf.inputs[1]);L(bf.outputs[0],ad.inputs[1])
    L(ad.outputs[0],h.inputs[0]);L(tr.outputs[0],h.inputs[1]);L(em.outputs[0],h.inputs[2]);L(v.outputs[0],mix.inputs[0]);L(b.outputs[0],mix.inputs[1]);L(h.outputs[0],mix.inputs[2]);L(mix.outputs[0],o.inputs[0]);return v
def robot(fake):
    R={'root':D.objects.new('root',None),'v':[],'legs':[]};sc.collection.objects.link(R['root'])
    mt,mb,mk=body(True),body(False),node_mat('k',(.03,.032,.036),.38,.2)
    if fake:R['v']=[holo(q) for q in(mt,mb,mk)]
    def put(me,mat):
        me=me.copy();me.materials.clear();me.materials.append(mat);o=D.objects.new('p',me);sc.collection.objects.link(o);o.parent=R['root'];return o
    R['trunk']=put(ME['trunk'],mt)
    # the antenna on its back
    for r,h,z,mat in((.012,.10,.105,mk),(.052,.028,.168,node_mat('ant',(.85,.87,.9),.3)if not fake else mb)):
        bpy.ops.mesh.primitive_cylinder_add(radius=r,depth=h,vertices=48);o=bpy.context.object;bpy.ops.object.modifier_add(type='BEVEL');o.modifiers[0].width=.008;o.modifiers[0].segments=4;o.data.materials.append(mat);o.parent=R['root'];o.location=(-.06,0,z)
        for p in o.data.polygons:p.use_smooth=len(p.vertices)>4 and False
    for f,s in((1,-1),(1,1),(-1,-1),(-1,1)):R['legs'].append((f,s,put(ME['hip'],mb),put(ME['thigh' if s>0 else 'thigh_mirror'],mb),put(ME['calf'],mk)))
    return R
Rx=lambda a:Matrix.Rotation(a,4,'X');Ry=lambda a:Matrix.Rotation(a,4,'Y');Rz=lambda a:Matrix.Rotation(a,4,'Z');T=lambda *v:Matrix.Translation(v)
def pose(R,pos,yaw,t,v=.55,f=1.7,h=.29):
    ph=t*f;R['root'].matrix_world=T(*pos)@Rz(yaw)@T(0,0,h+.02+.006*math.sin(4*math.pi*ph))@Ry(.012*math.sin(4*math.pi*ph+1))@Rx(.018*math.sin(2*math.pi*ph))
    for a,s,hip,th,ca in R['legs']:
        p=(ph+(0 if a*s>0 else .5))%1;st=v/f/2
        if p<.5:x=st*(.5-2*p);z=0                       # on the ground, moving back under the body
        else:q=(p-.5)*2;x=st*(-.5+(q-math.sin(2*math.pi*q)/(2*math.pi)));z=.075*math.sin(math.pi*q)
        L=math.hypot(x,h-z);k=math.acos(max(-1,min(1,(L*L-.08)/.08)));tq=math.atan2(-x,h-z)+k/2
        B=T(.183*a,.047*s,0);hip.matrix_local=B@(Rx(math.pi) if s<0 else Matrix())@(Rz(math.pi) if a<0 else Matrix());C=B@T(0,.08505*s,0)@Ry(tq);th.matrix_local=C;ca.matrix_local=C@T(0,0,-.2)@Ry(-k)
TRUE,FAKE=robot(False),robot(True)
# ---- camera
cd=D.cameras.new('c');cam=D.objects.new('c',cd);sc.collection.objects.link(cam);sc.camera=cam;cd.sensor_fit='VERTICAL';cd.sensor_height=36;cd.dof.use_dof=True;cd.dof.aperture_fstop=2.2
key=area((0,0,0),(0,0,-1),1.2,60,(1,.72,.45));rim=area((0,0,0),(0,0,-1),1.5,70,(.45,.65,1))
sc.render.engine='CYCLES';cy=sc.cycles;cy.samples=SPP;cy.use_denoising=True;cy.denoiser='OPENIMAGEDENOISE';cy.max_bounces=6;cy.transparent_max_bounces=24;sc.render.use_persistent_data=True;cy.use_adaptive_sampling=True
sc.render.resolution_x,sc.render.resolution_y,sc.render.resolution_percentage=1080,1920,SCALE;sc.view_settings.view_transform='AgX';sc.view_settings.look='AgX - Punchy';sc.view_settings.exposure=.7
sc.render.image_settings.file_format='PNG'
from bpy_extras.object_utils import world_to_camera_view as proj
ease=lambda x:(lambda x:x*x*(3-2*x))(max(0,min(1,x)))
OFF=1.286;ANG=math.radians(-65) # where the false robot is from the true one: the distance is the measured one
tags={}
SPEED=.55
for f in FR:
    t=f/30;go=Vector((0,-SPEED*t,0));a=P0+go+Vector((-.40,.42,0));b=a+Vector((math.cos(ANG),math.sin(ANG),0))*OFF
    yaw=-math.pi/2
    pose(TRUE,a,yaw+.3,t+.1);k=ease((t-1.25)/.45);gl=(.05*math.sin(t*97)*(1-k)*4*k) if 0<k<1 else 0
    pose(FAKE,b+Vector((gl,0,0)),yaw+.3,t+.1)
    for v in FAKE['v']:v.outputs[0].default_value=max(0,min(1,k+(.45*math.sin(t*140) if 0<k<1 else 0)))
    push=t*.03;c=P0+go+Vector((.03-.03*t,-2.7+push,.30+.02*t));cam.location=c;aim=P0+go+Vector((.02,-.1,.50));cam.rotation_euler=(aim-c).to_track_quat('-Z','Y').to_euler();cd.lens=41;cd.dof.focus_distance=(a.lerp(b,.6)-c).length
    for l,q in((key,(-1.8,-1.6,1.3)),(rim,(1.9,1.4,1.6))):
        l.location=P0+go+Vector(q);l.rotation_euler=(P0+go+Vector((0,0,.25))-l.location).to_track_quat('-Z','Y').to_euler()
    bpy.context.view_layer.update();pt=lambda v:(lambda q:[round(q.x*1080,1),round((1-q.y)*1920,1)])(proj(sc,cam,v))
    tags[str(f)]={'true':pt(a+Vector((0,0,.55))),'fake':pt(b+Vector((0,0,.55))),'gt':pt(a),'gf':pt(b),'k':round(k,3)}
    if opt.tags_only:continue
    sc.render.filepath=f'{OUT}/{f:04d}.png';bpy.ops.render.render(write_still=True)
    from PIL import Image
    Image.open(sc.render.filepath).convert('RGB').resize((1080,1920),Image.LANCZOS).save(f'{OUT}/{f:04d}.jpg',quality=93);os.remove(sc.render.filepath)
json.dump(tags,open(OUT+'/tags.json','w'))
