from gears import *
import numpy as np
from matplotlib.path import Path
def poly(p):
    return Path(np.vstack([p,p[0]]))
def turn(p,t,x=0):
    c,s=m.cos(t),m.sin(t)
    return np.asarray(p)@[[c,s],[-s,c]]+[x,0]
for n,b in pairs:
    p,q=outline(n,b),outline(b,n)
    r,rb,ra,rf=spec(n,b)
    R,Rb,Ra,Rf=spec(b,n)
    def ratio(a):
        return (m.sqrt(ra**2-rb**2)+m.sqrt(Ra**2-Rb**2)-m.sqrt(a*a-(rb+Rb)**2))/(2*m.pi*rb/n)
    print(n,b,'contact',round(ratio(D),3),'at +0.3',round(ratio(D+.30),3),'tip',round(np.linalg.norm(np.subtract(p[11],p[12])),3),flush=True)
    for d in [D,D-.30,D+.30]:
        for u in np.arange(0,1,.01):
            if poly(turn(p,2*m.pi*u/n)).intersects_path(poly(turn(q,m.pi+(1-2*u)*m.pi/b,d)),filled=True):
                raise AssertionError(('collision',n,b,d,u))
sun,planet,ring=[orbit(n) for n in (12,14,40)]
for a in [13.1,12.93,13.27]:
    for u in np.arange(0,1,.01):
        p=poly(turn(planet,(1-2*u)*m.pi/14,a))
        s=poly(turn(sun,2*u*m.pi/12))
        r=poly(turn(ring,(1-2*u)*m.pi/40))
        if p.intersects_path(s,filled=True) or p.intersects_path(r,filled=False):
            raise AssertionError(('orbit collision',a,u))
    else: print('orbit OK',a)
from kits import kits
for name,k in [('Pulse',1),('TwinPulse',2)]:
    p,q=outline(20,20,k),outline(20,20)
    for t in np.arange(0,360,.5):
        parts=kits[name](t)
        left=turn(p,m.radians(parts[2][4]))
        right=turn(q,m.radians(parts[5][4]),D)
        if poly(left).intersects_path(poly(right),filled=True):
            raise AssertionError((name,'ideal phase collision',t))
    print(name,'ideal stopped phase OK')
