from pack import *
from matplotlib.path import Path as Polygon
# Compare the Geneva cross against the driving pin and the annular lock.
def boundary(name,z):
    v,f=read(name)
    tri=v[f]
    tri=tri[(tri[:,:,2].min(1)<z)&(tri[:,:,2].max(1)>z)]
    a=tri.reshape(-1,3)
    b=np.roll(tri,1,axis=1).reshape(-1,3)
    mask=(a[:,2]-z)*(b[:,2]-z)<0
    a,b=a[mask],b[mask]
    xy=(a+(b-a)*((z-a[:,2])/(b[:,2]-a[:,2]))[:,None])[:,:2].reshape(-1,2,2)
    points=[]
    for a,b in xy:
        points.extend(np.linspace(a,b,int(np.linalg.norm(b-a)/.06)+2))
    return np.array(points)
def rot(t):
    c,s=cos(radians(t)),sin(radians(t))
    return np.array([[c,s],[-s,c]])
def distance(x,y):
    return np.hypot(x,y)
c=boundary('cross',1.55)
pin=lock=100
for t in np.arange(-180,180,.25):
    b=geneva(t)[5][4]
    x,y=((c@rot(b)+[23.8,0])@rot(-t)).T
    pin=min(pin,distance(x-23.8/sqrt(2),y).min()-1.45)
    r=distance(x,y)
    outside=x*4-abs(y)
    lock=min(lock,np.maximum.reduce([r-10.6,5.85-r,outside/sqrt(17)]).min())
print('Geneva pin and lock sampled margins',round(pin,3),round(lock,3),flush=True)
assert min(pin,lock)>0
for p in ['slide','rock']:
    pts=boundary(p,1.61)
    gap=100
    for t in np.arange(0,360,.5):
        _,x,y,z,u,_=kits[p.title()](t)[2]
        X,Y=(pts@rot(u)+[x,y]).T
        gap=min(gap,distance(X,Y-14).min()-1.95,distance(X,Y+14).min()-1.95,distance(X+3.55*sin(radians(t)),Y-3.55*cos(radians(t))).min()-1.5)
    print(p,'guide and pin gap',round(gap,3))
    assert gap>.1
# Static hold at mid-dwell. Detect first contact against the lock in each direction.
for sign in [-1,1]:
    for delta in np.arange(0,15,.1):
        x,y=((c@rot(-45+sign*delta)+[23.8,0])@rot(-180)).T
        r=distance(x,y)
        if ((r<10.6)&(r>5.85)&(4*x<abs(y))).any():break
    else: raise AssertionError('no dwell stop')
    print('mid-dwell first lock contact (deg)',round(sign*delta,1))
