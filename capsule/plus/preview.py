import bpy as b,os,sys,math
sys.path.insert(0,os.getcwd())
from kits import *
from mathutils import Vector
b.ops.wm.read_factory_settings(use_empty=True)
s=b.context.scene
s.render.engine='CYCLES'
s.cycles.samples=4
s.cycles.use_denoising=False
s.render.resolution_x=1500
s.render.resolution_y=1250
s.world=b.data.worlds.new("Sky")
s.world.color=(.8,.85,.9)
def mat(c):
 m=b.data.materials.new('PLA')
 m.diffuse_color=(*c,1)
 return m
grey=mat((.06,.14,.21))
white=mat((1,.89,.66))
red=mat((.93,.23,.06))
b.ops.mesh.primitive_plane_add(size=600,location=(0,0,-.2))
b.context.object.data.materials.append(mat((.55,.64,.69)))
for j,k in enumerate(['Start','Relay','Split','Half','TwoFifths','Ratio17','Pulse','TwinPulse','Geneva','Slide','Rock','Orbit']):
 for frame,t in enumerate([0,112],1):
  for h,(p,x,y,z,a,flip) in enumerate(kits[k](t)):
   if frame==1:
    path='stl/'+p+'.stl'
    b.ops.wm.stl_import(filepath=os.path.abspath(path if os.path.isfile(path) else '../out/'+p+'.stl'))
    o=b.context.object
    o.name=k+str(h)
    o.data.materials.append(grey if z==0 or p in ['button','cap','lid','bridge','ring'] else red if p in ['handle','driver','p12','p12b','p17','once','twice','slide','rock','carrier','sun'] else white)
   else:o=b.data.objects[k+str(h)]
   o.location=(x+(j%4-1.5)*68,y+(1-j//4)*68,z)
   o.rotation_euler=(math.pi if flip else 0,0,math.radians(a))
   for key in ['location','rotation_euler']:o.keyframe_insert(key,frame=frame)
b.ops.object.light_add(type='AREA',location=(-60,-80,240))
b.context.object.data.energy=750000
b.context.object.data.shape='DISK'
b.context.object.data.size=160
b.ops.object.camera_add(location=(20,-155,500))
s.camera=b.context.object
s.camera.rotation_euler=(Vector((0,0,6))-s.camera.location).to_track_quat('-Z','Y').to_euler()
s.camera.data.type='ORTHO'
s.camera.data.ortho_scale=307
for i in [1,2]:
 s.frame_set(i)
 s.render.filepath=os.path.abspath('view%d.jpg'%i)
 s.render.image_settings.file_format='JPEG'
 s.render.image_settings.quality=90
 b.ops.render.render(write_still=True)
