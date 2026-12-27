import bpy as b,math
from mathutils import Vector
b.ops.wm.read_factory_settings(use_empty=True)
s=b.context.scene
s.render.engine='CYCLES'
s.cycles.samples=5
s.cycles.use_denoising=False
s.render.resolution_x=1050
s.render.resolution_y=720
s.world=b.data.worlds.new("Sky")
s.world.color=(.68,.73,.8)
def mat(c):
 m=b.data.materials.new('PLA')
 m.diffuse_color=(*c,1)
 return m
grey=mat((.09,.14,.19))
white=mat((.97,.91,.77))
b.ops.mesh.primitive_plane_add(size=500,location=(0,0,-.1))
b.context.object.data.materials.append(mat((.48,.58,.61)))
for x,y,kind,deg in [(-38.12,0,'base',0),(0,0,'corner',0),(9.53,28.59,'base',90)]:
 for item,u,z,angle in [(kind,0,0,0),('bridge',0,7.4,0),('sun',-9.53,3.6,0),('fan',9.53,3.6,10)]:
  b.ops.wm.stl_import(filepath=__import__('os').path.abspath('out/'+item+'.stl'))
  o=b.context.object
  o.location=(x+(u if not deg else 0),y+(u if deg else 0),z)
  o.data.materials.append(white if z==3.6 else grey)
  o.rotation_euler.z=math.radians(angle+(deg if z!=3.6 else 0))
  if z==3.6:
   o.keyframe_insert('rotation_euler',frame=1)
   o.rotation_euler.z+=math.radians(86 if u<0 else -86)
   o.keyframe_insert('rotation_euler',frame=2)
b.ops.object.light_add(type='AREA',location=(-35,-40,100))
b.context.object.data.energy=130000
b.context.object.data.shape='DISK'
b.context.object.data.size=65
b.ops.object.camera_add(location=(18,-100, 175))
s.camera=b.context.object
s.camera.rotation_euler=(Vector((-17,12,4))-s.camera.location).to_track_quat('-Z','Y').to_euler()
s.camera.data.type='ORTHO'
s.camera.data.ortho_scale=113
for i in [1,2]:
 s.frame_set(i)
 s.render.filepath=__import__('os').path.abspath('pose%d.png'%i)
 b.ops.render.render(write_still=True)
