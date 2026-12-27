from layers import *
from layout import *
from geometry import D
def place(block,t,layout,j):
    k,x,y,theta=layout[j]
    e,lo,hi=block
    pts=e.copy()
    if theta==90:pts[:,:,:,:2]=pts[:,:,:,:2]@np.array([[0,1],[-1,0]])
    if theta==-90:pts[:,:,:,:2]=pts[:,:,:,:2]@np.array([[0,-1],[1,0]])
    pts[:,:,:,:2]+=[x,y]
    return pts,lo,hi
def audit_joints(group):
    blocks=[place(shells('out/'+k+'.stl')[0],0,group,j) for j,(k,*_) in enumerate(group)]
    worst=0
    for z in np.arange(.1,23.2,.2):
        slices=[section(b,z) for b in blocks]
        for i,j in combinations(range(len(group)),2):
            if slices[i] and slices[j]:
                overlap=measured(intersection(slices[i],slices[j]))
                if overlap>worst: worst=overlap; bad=(i,j,z)
        for p in slices:
            if p:destroy(p)
    print('fixed frame overlap (mm2)',worst,bad if worst else '')
    assert worst<.0001
if __name__=='__main__':
    for g in [trial,starter,ratio,[('Relay',-18,0,0),('Orbit',0,0,0)],[('Relay',-27,0,0),('Geneva',0,0,0)]]:
        audit_joints(g)
