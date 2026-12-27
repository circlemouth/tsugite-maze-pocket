from build import *
from meshcheck import *
from layers import shells
from advanced import lock
def edge(b,z,ds=.09):
    e,lo,hi=b
    tr=e[(lo<=z)&(hi>z)]
    a,b=tr[:,:,0],tr[:,:,1]
    keep=(a[:,:,2]<=z)&(b[:,:,2]>z)
    a,b=a[keep],b[keep]
    points=(a+(b-a)*((z-a[:,2])/(b[:,2]-a[:,2]))[:,None])[:,:2].reshape(-1,2,2)
    if ds==1:return points.reshape(-1,2)
    return np.vstack([np.linspace(u,v,int(np.linalg.norm(u-v)/ds)+2) for u,v in points])
def index(t):
    u=(t+180)%360-180
    return (degrees(atan2(-sin(radians(u)),sqrt(2)-cos(radians(u)))) if abs(u)<45 else copysign(45,-u))-90*floor((t+180)/360)
def geneva_test():
    c=edge(shells('out/Geneva.stl')[2],1.55)-[9,0]
    p=g=99.
    for t in np.arange(-180,180,.25):
        x,y=turn(turn(c,index(t)-45)+[18,0],-t).T
        p=min(p,np.hypot(x-18/sqrt(2),y).min()-1.22)
        r=np.hypot(x,y)
        # Conservative 149 degree relief.
        g=min(g,np.maximum(r-7.97,np.minimum(r-4,x*sin(radians(74.5))-abs(y)*cos(radians(74.5)))).min())
    print('Index',p,g)
    assert min(p,g)>.3
def follower_check(k):
    pts=edge(shells('out/'+k+'.stl')[2],1.51)
    gap=100
    for t in np.arange(0,360,.5):
        a,b=turn(np.array([0.,2.]),t)
        if k=='Slide':
            x,y=(pts+[0,b-2]).T
            gap=min(gap,np.hypot(x,y-14).min()-2.55)
        else:
            x,y=(turn(pts+[0,14],degrees(atan2(-a,14+b)))-[0,14]).T
        gap=min(gap,np.hypot(x,y+14).min()-2.55,np.hypot(x-a,y-b).min()-6.55)
    print(k,gap)
    assert gap>.2
def stack():
    for k in ['Geneva','Orbit','TwoFifths','Half','Start']:
        a=shells('out/'+k+'.stl')
        b=shells('out/Relay.stl')[1]
        m=100
        for z in np.arange(.1,6.79,.2):
            c=edge(b,z,1)
            ox={'Geneva':-9,'TwoFifths':D/2,'Half':D/2}.get(k,0)
            if k=='Orbit':r=max(np.hypot(*edge(a[1],z,1).T).max(),14.98 if z<3.4 else 0)
            else:r=np.hypot(*(edge(a[2 if ox>0 else 1],z,1)-[ox,0]).T).max()
            d=A-r-np.hypot(*c.T).max()
            if d<m:m=d;s=z
        print(k,'to relay body clearance below port teeth',round(m,3),round(s,2))
        assert m>.30
if __name__=='__main__':
    geneva_test()
    for k in ('Slide','Rock'):follower_check(k)
    stack()
