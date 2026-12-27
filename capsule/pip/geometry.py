"""PIP18: radii and millimetres. Each moving shell grows directly from the build plate."""
from math import *
import numpy as np
import json
from pathlib import Path
A=18.0
D=20.15
N=16
Z=12.0
PA=radians(17.5)
def spec(n,b,d):
    m=(d-.20)*2/(n+b)
    r=n*m/2
    return m,r,r*cos(PA),r+(.89 if d==A else .865)*m,r-1.35*m
def gear(n,b,d,cut=0):
    m,r,rb,ra,rf=spec(n,b,d)
    def inv(x):
        u=acos(rb/max(x,rb))
        return tan(u)-u
    pts=[]
    for i in range(n):
        for sign in (-1,1):
            rr=[rf]+[rb+(ra-rb)*j/7 for j in range(8)]
            if cut:
                k=n//cut
                if i%k in (0,k//2-1):
                    rr=[v for v in rr if v<r-.025]+[r-.025]
                if i%k>=k//2:rr=[rf]
            for x in rr[::-sign]:
                a=2*pi*i/n+sign*(pi/(2*n)-.165/r+inv(r)-inv(x)+(.011 if x==rf else 0))
                pts.append([x*cos(a),x*sin(a)])
    return np.array(pts)
def turn(v,a):
    c,s=cos(radians(a)),sin(radians(a))
    return v@np.array([[c,s],[-s,c]])
def circ(r,n=96):
    a=np.arange(n)*(2*pi/n)
    return r*np.array([np.cos(a),np.sin(a)]).T
def profile(points,t):
    # Radial interpolation at a common angular grid, including the actual vertices.
    u=np.mod(np.arctan2(points[:,1],points[:,0]),2*pi)
    q=np.argsort(u)
    u=u[q]
    w=np.hypot(*points[q].T)
    i=np.searchsorted(u,t)%len(u)
    a=(t-u[i-1])%(2*pi)
    b=(u[i]-t)%(2*pi)
    return w[i]*w[i-1]*np.sin(a+b)/(w[i]*np.sin(b)+w[i-1]*np.sin(a))
def solid(outer,inner,grid=True):
    # Sequence of exterior loops bottom to top, then bore loops top to bottom.
    rings=outer+inner[::-1]
    p=np.vstack([loop for z,loop in rings if isinstance(loop,np.ndarray)])
    a=np.sort(np.r_[np.mod(np.arctan2(p[:,1],p[:,0]),2*pi),np.arange(90 if grid else 0)*pi/45])
    a=a[np.diff(np.r_[a,a[0]+2*pi])>1e-5]
    aa=np.column_stack((np.cos(a),np.sin(a)))
    def loop(z,r):
        xy=aa*(profile(r,a)[:,None] if isinstance(r,np.ndarray) else r)
        return np.column_stack((xy,np.full(len(a),z)))
    v=np.stack([loop(z,r) for z,r in rings])
    assert np.isfinite(v).all()
    idx=np.arange(len(v)*len(a)).reshape(-1,len(a))
    nxt=np.roll(idx,-1,axis=1)
    f=np.stack([idx,nxt,np.roll(nxt,-1,axis=0)],axis=2)
    g=np.stack([idx,np.roll(nxt,-1,axis=0),np.roll(idx,-1,axis=0)],axis=2)
    return v.reshape(-1,3),np.concatenate([f,g]).reshape(-1,3)
def spindle(slim):
    if slim:return [(0,1.61),(.8,1.61),(1.6,.96),(3.8,.96),(5.4,2.4),(12.6,2.4)]
    return [(0,2.98),(.8,2.98),(2,1.93),(4,1.93),(4.6,2.4),(12.6,2.4)]
def bore(slim):
    p=spindle(slim)
    return [(z if z<12 else Z,r+(.48 if i in (1,2,3,4) else .36)) for i,(z,r) in enumerate(p)]
def rotor(mode='plain',phase=0,lower=None,baseangle=0):
    upper=turn(gear(N,N,A),phase)
    # Clip the tooth profile by a cone; every layer expands by <= 0.2 per side.
    outer=[]
    if lower is not None:
        n,b,cut=lower
        bot=turn(gear(n,b,D,cut),baseangle)
        outer=[(0,bot),(3.4,bot),(3.4,3.75)]
        if n==30 and b==12:
            br=np.hypot(*bot.T)
            outer[:1]=[(0,bot*np.minimum(1,(max(br)-1.1)/br)[:,None]),(1.2,bot)]
        start=3.75
    elif mode=='relay':
        outer=[(0,2.58),(3.4,2.58)]
        start=2.58
    elif mode=='start':
        th=np.arange(144)*pi/72
        edge=np.column_stack((np.cos(th),np.sin(th)))*(7.75+.46*np.cos(12*th))[:,None]
        outer=[(0,edge),(3.4,edge),(3.4,5.2)]
        start=5.2
    elif mode=='cam':
        outer=[(0,circ(6.55)+[0,2.0]),(3.6,circ(6.55)+[0,2.0]),(3.6,4.38)]
        start=4.38
    else:
        outer=[(0,4.7),(.8,4.7),(1.8,4.14),(3.4,4.14)]
        start=4.14
    z0=outer[-1][0]
    _,_,_,ra,rf=spec(N,N,A)
    r=np.hypot(*upper.T)
    # Make a true sloping underside without any floating teeth.
    outer.append((z0+(rf-start)*1.0,rf))
    for rad in sorted(set(np.round(r,7)))[1:]:
        outer.append((z0+(rad-start)*1.0,upper*np.minimum(1,rad/r)[:,None]))
    outer.append((Z,upper))
    return solid(outer,bore(mode=='relay'))
if __name__=='__main__':
    for p in [(N,N,A),(12,24,D),(12,30,D),(17,30,D),(20,20,D)]:
        print(p,spec(*p),dist(*gear(*p)[8:10]))
