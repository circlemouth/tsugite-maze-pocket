"""Measure the insertion envelope on the actual STL sections (not a force test)."""
import numpy as np
from layers import shells

def rows(block,z,x,sign):
    e,lo,hi=block
    e=e[(lo<=z)&(hi>z)]
    a,b=e[:,:,0],e[:,:,1]
    sel=(a[:,:,2]<=z)&(b[:,:,2]>z)
    a,b=a[sel],b[sel]
    seg=(a+(b-a)*((z-a[:,2])/(b[:,2]-a[:,2]))[:,None])[:,:2].reshape(-1,2,2)
    a,b=seg[:,0],seg[:,1]
    dx=b[:,0]-a[:,0]
    t=(x[:,None]-a[:,0])/np.where(abs(dx)<1e-10,np.nan,dx)
    y=sign*(a[:,1]+t*(b[:,1]-a[:,1]))
    return np.where((t>=0)&(t<1)&(y>0),y,np.nan)
def inspect(male,female):
    # The axial coordinate is measured inwards from the mating plane.
    x=np.arange(.005,2.5,.01)
    gap=np.arange(251)*.01
    peak=np.full(len(gap),-np.inf)
    for z in np.arange(18.5,23.2,.2):
        for side in [-1,1]:
            arm=rows(male,z,9+x,side)
            wall=rows(female,z,-18+x,side)
            outer=np.max(np.where(np.isnan(arm),-np.inf,arm),axis=1)
            throat=np.min(np.where(np.isnan(wall),np.inf,wall),axis=1)
            # The width at the bearing ridge must pass the narrowest socket section.
            for j in range(len(x)):
                peak[j]=max(peak[j],np.max(outer[j:]-throat[:len(x)-j]))
    first=np.flatnonzero(peak>0)[0]
    print('seated minimum Y clearance',round(-peak[0],4),'mm')
    print('first sampled interference on withdrawal',round(gap[first],3),'mm')
    print('peak inward travel per side',round(max(peak),4),'mm')
    assert peak[0]<0 and .20<peak.max()<.35 and 0<gap[first]<.15
    return peak
if __name__=='__main__':
    inspect(shells('out/Start.stl')[0],shells('out/Straight.stl')[0])
