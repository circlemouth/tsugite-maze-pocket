"""Check part identities, placement and 3MF connectivity after serialization."""
from pack import *
import xml.etree.ElementTree as ET
ns='{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'
for f in sorted(Path('plates').glob('*.3mf')):
    with zipfile.ZipFile(f) as a:
        assert a.testzip() is None
        root=ET.fromstring(a.read('3D/3dmodel.model'))
    objects={}
    for o in root[0]:
        v=np.array([[float(t.get(k)) for k in 'xyz'] for t in o[0][0]])
        assert len(v)==len(np.unique(v,axis=0))
        edges=Counter()
        for t in o[0][1]:
            i,j,k=[int(t.get(b)) for b in ('v1','v2','v3')]
            assert max(i,j,k)<len(v) and min(i,j,k)>=0
            edges.update([(i,j),(j,k),(k,i)])
        assert all(c==1 and edges[j,i]==1 for (i,j),c in edges.items())
        objects[o.get('id')]=(o.get('name'),v.min(0),v.max(0))
    boxes=[]
    names=[]
    for t in root[1]:
        p,lo,hi=objects[t.get('objectid')]
        shift=np.array(list(map(float,t.get('transform').split()))[-3:])
        lo,hi=lo+shift,hi+shift
        assert lo[2]==0 and lo[:2].min()>5 and hi[:2].max()<250
        assert all(((lo[:2]-b[:2]>2.9)|(a[:2]-hi[:2]>2.9)).any() for a,b in boxes)
        boxes.append((lo,hi))
        names.append(p)
    if f.stem in kits:
        assert Counter(names)==Counter(p[0] for p in kits[f.stem](0))
    print(f.stem,len(boxes),'OK')
