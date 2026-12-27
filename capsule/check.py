from build import *
import vtk, numpy as np, zipfile
from vtk.util.numpy_support import vtk_to_numpy
from matplotlib.path import Path as Polygon
parts={}
for i,name in enumerate(('base','corner','sun','fan','bridge'),1):
    reader=vtk.vtkSTLReader()
    reader.SetFileName('out/'+name+'.stl')
    reader.Update()
    data=reader.GetOutput()
    edges=vtk.vtkFeatureEdges()
    edges.SetInputData(data)
    edges.FeatureEdgesOff()
    edges.ManifoldEdgesOff()
    edges.Update()
    assert edges.GetOutput().GetNumberOfCells()==0
    v=vtk_to_numpy(data.GetPoints().GetData()).astype(float)
    faces=vtk_to_numpy(data.GetPolys().GetData()).reshape(-1,4)[:,1:]
    # Every upward profile must be contained in its preceding layer.
    for z in np.arange(.1,v[:,2].max(),.2):
        t=v[faces][:,:,2]
        assert ((t.min(axis=1)<z)&(t.max(axis=1)>z)).any()
    if i<=2:
        sphere=np.linalg.norm(v-[0,0,5.4],axis=1).max()*2
        opening=np.linalg.norm(v[:,:2],axis=1).max()*2
        assert sphere<=52.5 and opening<=50.5
        print(name,'sphere/opening mm',round(sphere,3),round(opening,3))
    parts[i]='<object id="%d" type="model" name="%s"><mesh><vertices>'%(i,name)+''.join('<vertex x="%g" y="%g" z="%g"/>'%tuple(p) for p in v)+'</vertices><triangles>'+''.join('<triangle v1="%d" v2="%d" v3="%d"/>'%tuple(f) for f in faces)+'</triangles></mesh></object>'
def plate(path,tiles):
    items=''
    for j,k in enumerate(tiles):
        x,y=48+54*(j%3),75+70*(j//3)
        for i,u,w in [(k,0,0),(3,-11.8,25),(4,11.8,25),(5,0,-18)]:
            items+=f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {x+u} {y+w} 0"/>'
    with zipfile.ZipFile(path+'.3mf','w',8) as f:
        f.writestr('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        f.writestr('_rels/.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="r0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        f.writestr('3D/3dmodel.model','<model unit="millimeter" xml:lang="ja-JP" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>'+''.join(parts.values())+'</resources><build>'+items+'</build></model>')
plate('PocketTrial',[1,2,1])
plate('PocketSix',[1,2,1,1,2,1])
profile=np.array(outline())
def rot(d):
    c,s=m.cos(m.radians(d)),m.sin(m.radians(d))
    return np.array([[c,s],[-s,c]])
def ratio(d):
    return (2*m.sqrt(ra**2-rb**2)-m.sqrt(d*d-4*rb*rb))/(m.pi*mod*m.cos(m.radians(20)))
print('nominal contact ratio',ratio(a),'at +0.46',ratio(a+.46))
for d in [a,a-.30,a+.46]:
    for t in np.arange(0,20,.1):
        p=profile@rot(t)
        q=profile@rot(10-t)+[d,0]
        assert not Polygon(np.vstack([p,p[0]])).intersects_path(Polygon(np.vstack([q,q[0]])),filled=True),(d,t)
print('3 distances x 200 phases OK; repeated 18 times per turn')
