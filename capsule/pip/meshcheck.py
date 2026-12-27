from geometry import *
from scipy.optimize import minimize
import layers
import struct
def polygon(v):
    v=np.asarray(v,dtype='<f8')
    return layers.geom(layers.fromwkb(struct.pack('<BIII',1,3,1,len(v)+1)+v.tobytes()+v[0].tobytes(),29+16*len(v)))
def gap(v,w):
    a,b=polygon(v),polygon(w)
    try:return layers.scalar(layers.distance_,a,b)
    finally:layers.destroy(a);layers.destroy(b)
def pair(n,b,d,cut=0):
    p,q=gear(n,b,d,cut),gear(b,n,d)
    minimum=100
    for u in np.arange(0,360 if cut else 360/n,.2 if cut else .1):
        if cut:
            t=(u+180/n)%(360/cut)
            v=-180/cut*floor((u+180/n)/(360/cut))-min(t,180/cut)+180/n
            # Active teeth point into mesh while driver turns clockwise
            aa,bb=-u,180+180/b-v
        else:aa,bb=u,180+180/b-u*n/b
        g=gap(turn(p,aa),turn(q,bb)+[d,0])
        if g<minimum:minimum,theta=g,u
    m,r,rb,ra,rf=spec(n,b,d)
    _,R,Rb,Ra,Rf=spec(b,n,d)
    ratio=(sqrt(ra**2-rb**2)+sqrt(Ra**2-Rb**2)-sqrt(d*d-(rb+Rb)**2))/(pi*m*cos(PA))
    assert minimum>.25 and ratio>1, (n,b,cut,minimum,ratio)
    print(n,b,cut,'gap',round(minimum,3),'deg',round(theta,2),'contact',round(ratio,3),flush=True)
if __name__=='__main__':
    for n,b,d in [(N,N,A),(12,24,D),(12,30,D),(17,30,D),(20,20,D)]:pair(n,b,d)
    for cut in [1,2]:pair(20,20,D,cut)
