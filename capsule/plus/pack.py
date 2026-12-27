from kits import *
from pathlib import Path
import vtk, numpy as np, zipfile,json
from vtk.util.numpy_support import vtk_to_numpy
from collections import Counter
def stl(p):
    return next(x for x in [Path(f'stl/{p}.stl'),Path(f'../out/{p}.stl')] if x.is_file())
def read(p):
    r=vtk.vtkSTLReader()
    r.SetFileName(str(stl(p)))
    r.Update()
    data=r.GetOutput()
    edges=vtk.vtkFeatureEdges()
    edges.SetInputData(data)
    edges.FeatureEdgesOff()
    edges.ManifoldEdgesOff()
    edges.Update()
    assert not edges.GetOutput().GetNumberOfCells(),p
    cc=vtk.vtkPolyDataConnectivityFilter()
    cc.SetInputData(data)
    cc.SetExtractionModeToAllRegions()
    cc.Update()
    assert cc.GetNumberOfExtractedRegions()==1,p
    v=vtk_to_numpy(data.GetPoints().GetData()).astype(float)
    faces=vtk_to_numpy(data.GetPolys().GetData()).reshape(-1,4)[:,1:].copy()
    assert v[:,2].min()==0
    assert np.all(np.linalg.norm(np.cross(v[faces[:,1]]-v[faces[:,0]],v[faces[:,2]]-v[faces[:,0]]),axis=1)>1e-9),p
    for z in np.arange(.1,v[:,2].max(),.2):
        t=v[faces][:,:,2]
        assert ((t.min(axis=1)<z)&(t.max(axis=1)>z)).any(),p
    return v,faces
def obj(i,p,v,f):
    return '<object id="%d" type="model" name="%s"><mesh><vertices>'%(i,p)+''.join('<vertex x="%.8g" y="%.8g" z="%.8g"/>'%tuple(x) for x in v)+'</vertices><triangles>'+''.join('<triangle v1="%d" v2="%d" v3="%d"/>'%tuple(x) for x in f)+'</triangles></mesh></object>'
def plate(name,names):
    x=y=10
    h=0
    items=''
    for k in names:
        seq=[p[0] for p in kits[k](0)]
        width=sum(np.ptp(data[p][0][:,0])+3 for p in seq)
        if x+width>243:x=10;y+=h+7;h=0
        for p in seq:
            v=data[p][0]
            w,l,_=np.ptp(v,axis=0)
            if x+w>243:x=10;y+=h+6;h=0
            h=max(h,l)
            assert y+h<243,(name,y+h)
            u,t=np.array([x,y])-v[:,:2].min(axis=0)
            items+=f'<item objectid="{ids[p]}" transform="1 0 0 0 1 0 0 0 1 {u:.5f} {t:.5f} 0"/>'
            x+=w+3
        x+=5
    used={p[0] for k in names for p in kits[k](0)}
    with zipfile.ZipFile('plates/'+name+'.3mf','w',8) as f:
        f.writestr('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        f.writestr('_rels/.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="r0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        f.writestr('3D/3dmodel.model','<model unit="millimeter" xml:lang="ja-JP" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>'+''.join(objects[p] for p in sorted(used))+'</resources><build>'+items+'</build></model>')
if __name__=='__main__':
    Path('plates').mkdir(exist_ok=True)
    bom={k:dict(Counter(x[0] for x in fn(0))) for k,fn in kits.items()}
    data={p:read(p) for p in sorted(set().union(*bom.values()))}
    ids={p:i for i,p in enumerate(data,1)}
    objects={p:obj(ids[p],p,*data[p]) for p in data}
    print('closed connected meshes',len(data))
    for k,fn in kits.items():
        plate(k,[k])
        # Conservative full-rotation disks for moving parts, exact vertices for static parts.
        origin=np.array([1.32 if 'tall' in bom[k] or k=='Geneva' else 0.,0.,{'Orbit':12,'Geneva':9,'Slide':7,'Rock':7}.get(k,8 if 'tall' in bom[k] else 5.4)])
        sphere=opening=0
        for t in range(360):
            for p,x,y,z,u,flip in fn(t):
                if t and p not in ['slide','rock','carrier','planet']:continue
                v=data[p][0]
                X,Y,Z=v.T
                offset=np.array([x,y,z])-origin
                if p in ('slide','rock','carrier','planet'):
                    X,Y=X*cos(radians(u))-Y*sin(radians(u)),X*sin(radians(u))+Y*cos(radians(u))
                if p.startswith('p') and p[1:].isdigit() or p in ['driver','cross','axis','high','higher','handle','full','once','twice','sun','fan','pin','core']:
                    r=np.hypot(X,Y)+hypot(*offset[:2])+.15
                else:r=np.hypot(X+offset[0],Y+offset[1])
                sphere=max(sphere,np.hypot(r,offset[2]+(-Z if flip else Z)).max()*2)
                opening=max(opening,r.max()*2)
        print(k,'sphere/opening',round(sphere,2),round(opening,2),'candidate' if sphere<52.5 and opening<50.5 else 'pack separately')
    for key,seq in {'Starter6':['Start','Straight','Split','Relay','Slide','Rock'],'Ratio5':['Start','Half','Straight','TwoFifths','Relay'],'Motion4':['Pulse','TwinPulse','Geneva','Orbit'],'Ratio60':['Start','Half','Straight','Ratio17','Relay']}.items():plate(key,seq)
    Path('bom.json').write_text(json.dumps(bom,indent=2)+'\n')
