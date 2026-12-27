from advanced import *
from meshcheck import gap,polygon
import layers as l
from ctypes import c_byte,c_void_p
line=l.bind('GEOSBoundary',c_void_p,c_void_p)
contains=l.bind('GEOSContains',c_byte,c_void_p,c_void_p)
def check():
    sun,moon,ring=[tooth(n) for n in (12,9,30)]
    for z in [0,1.7]:
        min1=min2=99
        arc=min(z,3.4-z)*.68
        for u in np.arange(0,40,.125):
            a=u-degrees(arc/(.425*9))
            A=turn(sun,-a*9/12)
            B=turn(moon,a)+[8.925,0]
            R=turn(ring,a*9/30)
            r,m=polygon(R),polygon(B)
            w=line(r)
            min1=min(min1,gap(A,B))
            min2=min(min2,l.scalar(l.distance_,w,m) if contains(r,m) else 0.)
            for p in [r,m,w]:l.destroy(p)
        print('orbit',z,min1,min2)
        assert min(min1,min2)>.3
if __name__=='__main__':check()
