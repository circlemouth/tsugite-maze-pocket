"""Run from this directory with blender -b -t 6 -P render.py."""
import bpy as b,math,os,sys
from mathutils import Vector
sys.path.insert(0,os.getcwd())
from layout import *
from math import radians
b.ops.wm.read_factory_settings(use_empty=True)
s=b.context.scene
s.render.engine='CYCLES'
s.cycles.samples=7
s.cycles.use_denoising=False
s.world=b.data.worlds.new('Studio')
s.world.color=(.82,.88,1.0)
def mat(c):
    m=b.data.materials.new('PLA')
    m.diffuse_color=(*c,1)
    return m
steel=mat((.045,.105,.156))
copper=mat((.94,.17,.045))
white=mat((.95,.82,.56))
paper=mat((.7,.77,.8))
b.ops.mesh.primitive_plane_add(size=900,location=(0,0,-.03))
b.context.object.data.materials.append(paper)
b.ops.object.light_add(type='AREA',location=(-75,-95,250))
b.context.object.data.energy=900000
b.context.object.data.size=155
b.ops.object.camera_add(location=(20,-155,380))
s.camera=b.context.object
s.camera.data.type='ORTHO'
s.render.image_settings.file_format='JPEG'
s.render.image_settings.quality=91
def scene(units,name,scale,center,offset,wh,poses):
    s.render.resolution_x,s.render.resolution_y=wh
    s.camera.location=Vector(center)+Vector(offset)
    s.camera.rotation_euler=(-Vector(offset)).to_track_quat('-Z','Y').to_euler()
    s.camera.data.ortho_scale=scale
    objects=[]
    for j,(k,x,y,theta) in enumerate(units):
        for i,path in enumerate(sorted(Path('work/display').glob(k+'_*.stl'))):
            b.ops.wm.stl_import(filepath=str(path.resolve()))
            o=b.context.object
            objects.append(o)
            color=steel if i==0 else (copper if (i==1 and k not in ['Slide','Rock']) or (i==2 and k in ['Slide','Rock']) else white)
            o.data.materials.append(color)
            for frame,t in enumerate(poses,1):
                u=[t,11.25-t,11.25-t,t,t,t][j] if name=='link' else t
                a=0 if i==0 else phase(k,u)[i-1]
                c=0
                if i:
                    if k in ('Straight','Left','Right','Split','Geneva'):c=-9 if i==1 else 9
                    if k in ('Half','Double','TwoFifths','FiveHalves','Ratio17','Ratio30','Pulse','TwinPulse'):c=-10.075 if i==1 else 10.075
                v=complex(c)
                delta=v*(1-complex(cos(radians(a)),sin(radians(a))))
                if i==2 and k=='Slide':delta=complex(0,a);a=0
                if i==2 and k=='Rock':delta=complex(0,-14)*(1-complex(cos(radians(a)),sin(radians(a))))
                if i>=2 and k=='Orbit':
                    v=8.925*complex(cos(radians((i-2)*120)),sin(radians((i-2)*120)))
                    delta=v*(complex(cos(radians(t*12/42)),sin(radians(t*12/42)))-complex(cos(radians(a)),sin(radians(a))))
                delta*=complex(cos(radians(theta)),sin(radians(theta)))
                o.rotation_euler=(pi,0,-radians(theta+a))
                o.location=(x+delta.real,-y-delta.imag,23.2)
                for key in ['location','rotation_euler']:o.keyframe_insert(key,frame=frame)
    for i in range(1,len(poses)+1):
        s.frame_set(i)
        s.render.filepath=os.path.abspath(name+str(i)+'.jpg')
        b.ops.render.render(write_still=True)
    for o in objects:b.data.objects.remove(o,do_unlink=True)
scene(starter,'link',146,(-20,0,12),(25,-180,220),(1500,880),[0,157])
names=['Start','Relay','Straight','Left','Right','Split','Half','Double','TwoFifths','FiveHalves','Ratio17','Ratio30','Pulse','TwinPulse','Geneva','Slide','Rock','Orbit']
scene([(k,(j%6-2.5)*59,(j//6-1)*59,0) for j,k in enumerate(names)],'family',365,(0,0,10),(0,-122,470),(2040,1120),[0,132])
# View the latch from the print side (back of the toy).
s.camera.location=(14,-57,155)
s.camera.rotation_euler=(Vector((0,0,21))-s.camera.location).to_track_quat('-Z','Y').to_euler()
s.camera.data.ortho_scale=43
s.render.resolution_x=1250
s.render.resolution_y=870
s.cycles.samples=12
for gap,y in [(5.5,8.7),(0,-8.7)]:
    for k,x in [('Start',-9-gap/2),('Straight',18+gap/2)]:
        for i,path in enumerate(sorted(Path('work/display').glob(k+'_*.stl'))):
            b.ops.wm.stl_import(filepath=str(path.resolve()))
            o=b.context.object
            o.data.materials.append((copper if k=='Start' else steel) if not i else white)
            o.location=(x,y,0)
            if i and k=='Straight':
                c=-9 if i==1 else 9
                a=radians(11.25 if i==1 else -11.25)
                o.rotation_euler.z=a
                o.location=(x+c*(1-cos(a)),y-c*sin(a),0)
s.render.filepath=os.path.abspath('snap.jpg')
b.ops.render.render(write_still=True)
