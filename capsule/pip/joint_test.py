"""Scan occupied joint heights on two example chains at a public reference pose."""
from layers import *
from layout import *
from geometry import turn
from layout_test import place
def group_test(group,angles):
    entries=[]
    for i,(k,x,y,th) in enumerate(group):
        for j,(e,lo,hi) in enumerate(shells('out/'+k+'.stl')):
            if j:
                if k in ('Straight','Split'):center=[-9 if j==1 else 9,0]
                else:center=[0,0]
                assert angles[i]==0 or k not in ('Slide','Rock')
                e[:,:,:,:2]=turn(e[:,:,:,:2]-center,angles[i]*(1 if j==1 else -1))+center
            block=place((e,lo,hi),0,group,i)
            bounds=block[0].reshape(-1,3)
            entries.append((i,j,block,bounds.min(0),bounds.max(0)))
    pairs=[]
    for m,n in combinations(range(len(entries)),2):
        i,j,_,a,b=entries[m];k,l,_,u,v=entries[n]
        if i!=k and (j or l) and not (np.any(a>v) or np.any(u>b)):pairs.append((m,n))
    low=999
    for z in np.arange(.1,12.1,.2):
        sl={}
        for m,n in pairs:
            for idx in [m,n]:
                if idx not in sl:sl[idx]=section(entries[idx][2],z)
            if sl[m] and sl[n]:
                low=min(low,scalar(distance_,sl[m],sl[n]))
                assert low>.001,(z,m,n)
        for p in sl.values():
            if p:destroy(p)
    print('Reference pose, cross-unit gap, moving parts (mm)',round(low,4))
if __name__=='__main__':
    group_test(trial,[11.25,0,0])
    group_test(starter,[0,11.25,11.25,0,0,0])
