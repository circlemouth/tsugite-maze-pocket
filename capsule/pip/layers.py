#!/usr/bin/env python3
"""FDM section screen; millimetres, STL in print orientation at Z=0.
Needs numpy, scipy, vtk and system libgeos_c (GEOS 3.8+). No toolpath generation.
Distinct connected watertight STL shells are treated as separate parts.
The previous layer of each shell is its only support. An island has no
positive area in common with that previous slice. The overhang metric
reports area beyond a round buffer on the previous slice, not bridge
feasibility. All comparisons are at layer midplanes, not swept solids.
"""
import argparse,ctypes as C,ctypes.util,json,math,struct
from itertools import combinations
from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from vtkmodules.vtkIOGeometry import vtkSTLReader
from vtkmodules.util.numpy_support import vtk_to_numpy

lib=C.CDLL(ctypes.util.find_library('geos_c') or 'libgeos_c.so.1')
P,D,I=C.c_void_p,C.c_double,C.c_int
def bind(name,ret,*args):
    f=getattr(lib,name);f.restype=ret;f.argtypes=args
    return f
bind('initGEOS',None,P,P)(None,None)
destroy=bind('GEOSGeom_destroy',None,P)
fromwkb=bind('GEOSGeomFromWKB_buf',P,C.c_char_p,C.c_size_t)
polygonize=bind('GEOSBuildArea',P,P)
area_=bind('GEOSArea',I,P,C.POINTER(D))
distance_=bind('GEOSDistance',I,P,P,C.POINTER(D))
intersection=bind('GEOSIntersection',P,P,P)
difference=bind('GEOSDifference',P,P,P)
buffer=bind('GEOSBuffer',P,P,D,I)
count=bind('GEOSGetNumGeometries',I,P)
item=bind('GEOSGetGeometryN',P,P,I)
valid=bind('GEOSisValid',C.c_byte,P)
length=bind('GEOSLength',I,P,C.POINTER(D))
def geom(p):
    if not p: raise ValueError('GEOS operation failed')
    return p
def scalar(f,*args):
    n=D()
    if f(*args,C.byref(n))!=1:raise ValueError('GEOS measurement failed')
    return n.value
def area(g):return scalar(area_,g)
def measured(g):
    geom(g)
    try:return area(g)
    finally:destroy(g)
def section(block,z):
    """GEOSBuildArea from exact section segments, including nested holes."""
    edges,low,high=block
    e=edges[(low<=z)&(high>z)]
    if not len(e):return None
    x,y=e[:,:,0,:],e[:,:,1,:]
    cuts=(x[:,:,2]<=z)&(y[:,:,2]>z)
    # Two ascending crossing edges per triangle. Equal coordinates are
    # interpolated in the same direction on both incident triangles.
    a,b=x[cuts],y[cuts]
    if len(a)!=2*len(e):raise ValueError('bad edge count')
    seg=(a[:,:2]+(z-a[:,2:])/(b[:,2:]-a[:,2:])*(b[:,:2]-a[:,:2])).reshape(-1,2,2)
    seg=seg[np.any(seg[:,0]!=seg[:,1],axis=1)]
    if len(seg)==0:return None
    enc=np.empty(len(seg),dtype=[('header','V9'),('coords','<f8',(2,2))])
    enc['header']=np.void(struct.pack('<BII',1,2,2))
    enc['coords']=seg
    w=struct.pack('<BII',1,5,len(seg))+enc.tobytes()
    lines=geom(fromwkb(w,len(w)))
    try:p=geom(polygonize(lines))
    finally:destroy(lines)
    if valid(p)!=1 or area(p)<1.e-8:raise ValueError(f'invalid section Z={z}')
    perimeter=np.linalg.norm(seg[:,0]-seg[:,1],axis=1).sum()
    if not math.isclose(perimeter,scalar(length,p),abs_tol=.0001,rel_tol=1.e-5):
        raise ValueError(f'open or overlapping contours at Z={z}')
    return p
def shells(path):
    r=vtkSTLReader();r.SetFileName(str(path));r.Update()
    m=r.GetOutput()
    if not m.GetNumberOfCells():raise ValueError('empty STL')
    v=vtk_to_numpy(m.GetPoints().GetData()).astype(float)
    f=vtk_to_numpy(m.GetPolys().GetData()).reshape(-1,4)[:,1:].copy()
    pairs=np.stack([f,np.roll(f,-1,axis=1)],axis=2).reshape(-1,2)
    keys=np.sort(pairs,axis=1)
    if np.any(np.unique(keys[:,0]*np.int64(len(v))+keys[:,1],return_counts=True)[1]!=2):
        raise ValueError('STL has open or non-manifold edges')
    adj=coo_matrix((np.ones(len(pairs)),pairs.T),shape=(len(v),len(v)))
    n,ids=connected_components(adj,directed=False)
    chunks=[]
    for i in range(n):
        tris=v[f[ids[f[:,0]]==i]]
        e=np.stack([tris,np.roll(tris,-1,axis=1)],axis=2)
        flip=e[:,:,0,2]>e[:,:,1,2]
        e[flip]=e[flip][:,::-1,:]
        chunks.append((e,tris[:,:,2].min(1),tris[:,:,2].max(1)))
    return chunks
def audit(path,step=.2,reach=None):
    if reach is None:reach=step+.01
    chunks=shells(path)
    zmin=min(b[1].min() for b in chunks)
    if abs(zmin)>.0001:raise ValueError(f'expected lowest Z=0, found {zmin}')
    n=math.ceil(max(b[2].max() for b in chunks)/step-1.e-5)
    bounds=[np.round(np.array([p[0].reshape(-1,3).min(0),p[0].reshape(-1,3).max(0)]),4).tolist() for p in chunks]
    prev=[None]*len(chunks)
    unsupported=[];overhang=[];base=[];min_gap=None;overlaps=[];seen=set()
    for k in range(n):
        z=round(step*(k+.5),8)
        now=[section(block,z) for block in chunks]
        for i,p in enumerate(now):
            if not p:continue
            seen.add(i)
            q=prev[i]
            if not k:
                base.append([i,count(p),round(area(p),4)])
                continue
            for j in range(count(p)):
                part=geom(item(p,j))
                if not q or measured(intersection(part,q))<1.e-8:
                    unsupported.append([z,i,round(area(part),5)])
            if q:
                b=geom(buffer(q,reach,10))
                try:excess=measured(difference(p,b))
                finally:destroy(b)
                if excess>.0001:overhang.append([z,i,round(excess,5)])
        for i,j in combinations([i for i,p in enumerate(now) if p],2):
            a,b=now[i],now[j]
            gap=scalar(distance_,a,b)
            if min_gap is None or gap<min_gap[0]:
                min_gap=[gap,z,i,j]
            if gap<.00001:overlaps.append([z,i,j,round(measured(intersection(a,b)),6)])
        for p in prev:
            if p:destroy(p)
        prev=now
    for p in prev:
        if p:destroy(p)
    if min_gap:min_gap[0]=round(min_gap[0],5)
    return dict(file=Path(path).name,shells=len(chunks),layers=n,layer_mm=step,reach_mm=round(reach,4),
                bounds=bounds,bed_shell_islandcount_area=base,unseen_shells=sorted(set(range(len(chunks)))-seen),
                min_xy_gap_z_pair=min_gap,touch_z_pair_area=overlaps,
                floating_z_shell_area=unsupported,beyond_reach_z_shell_area=overhang)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('files',nargs='+')
    p.add_argument('--step',type=float,default=.2)
    p.add_argument('--reach',type=float)
    p.add_argument('--json',help='save full findings to this JSON file')
    arg=p.parse_args()
    results=[]
    for f in arg.files:
        a=audit(f,arg.step,arg.reach)
        results.append(a)
        excess=a['beyond_reach_z_shell_area']
        print(a['file'],'shells',a['shells'],'sliced',a['layers'],'bed shells',len(a['bed_shell_islandcount_area']),'unseen',a['unseen_shells'],'minXY,z,pair',a['min_xy_gap_z_pair'],'touch count',len(a['touch_z_pair_area']),'floating count',len(a['floating_z_shell_area']),'overhang count',len(excess),'worst z,shell,mm2',max(excess,key=lambda r:r[2],default=None),flush=True)
    if arg.json:Path(arg.json).write_text(json.dumps(results,indent=2)+'\n')
