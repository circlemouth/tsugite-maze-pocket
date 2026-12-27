"""End units. All coordinates use the build plate as z=0."""
from geometry import *
import struct
def lathe_bore():
    return [(0,2.93),(.8,2.94),(2,1.90),(3.8,1.9),(4.8,2.92),(Z,2.76)]
def crown(bottom,neck,z,opening):
    upper=gear(N,N,A)
    r=np.hypot(*upper.T)
    outer=bottom+[(z,neck)]
    for rad in sorted(set(np.round(r,7))):
        outer.append((z+rad-neck,upper*np.minimum(1,rad/r)[:,None]))
    outer.append((Z,upper))
    return solid(outer,opening)
def lock():
    # Outer arc flat across the relief, centered on the left in the print pose.
    angles=np.linspace(-105,105,100)
    contour=[[7.97*cos(radians(a)),7.97*sin(radians(a))] for a in angles]
    contour+= [[4*cos(radians(a)),4*sin(radians(a))] for a in np.linspace(106,254,80)]
    return np.array(contour)
def geneva():
    from build import scad
    Path("work/drive.scad").write_text("teeth="+json.dumps(gear(N,N,A).tolist())+";\narc="+json.dumps(lock().tolist())+";\n")
    # refresh the boolean result when geometry is regenerated
    Path('work/arm.stl').unlink(missing_ok=True)
    driver=scad('end.scad','arm','part="arm"')
    v,f=scad('end.scad','wheel','part="wheel"')
    return [scad('frame.scad','FIndex','kind="Geneva"','span=18'),(driver[0]-[9,0,0],driver[1]),(v+[9,0,0],f)]
def tooth(n):
    internal=n==30
    m=.85
    r=n*m/2
    rb=r*cos(PA)
    low,high=(r-.73*m,r+1.31*m) if internal else (r-1.32*m,r+.83*m)
    def inv(x):
        u=acos(rb/max(x,rb))
        return tan(u)-u
    pts=[]
    for i in range(n):
        for s in (-1,1):
            for x in ([low]+[max(low,rb)+(high-max(low,rb))*j/6 for j in range(1,7)])[::-s]:
                a=2*pi*i/n+s*(pi/(2*n)+(.186 if internal else -.172)/r+inv(r)-inv(x)+(.01 if x==low else 0))
                pts.append([x*cos(a),x*sin(a)])
    return np.array(pts)
def twist(v,z):
    # keep the outer wall and the round bores stationary by radial classification
    r=np.hypot(*v[:,:2].T)
    for lo,hi,n,sign in [(3.4,6.1,12,1),(2.1,4.7,9,-1),(11.8,14,30,-1)]:
        if n!=z:continue
        mask=(r>=lo)&(r<=hi)&(v[:,2]<=3.4)
        a=sign*np.minimum(v[mask,2],3.4-v[mask,2])*.68/(n*.425)
        x,y=v[mask,:2].T.copy()
        v[mask,0]=x*np.cos(a)-y*np.sin(a)
        v[mask,1]=x*np.sin(a)+y*np.cos(a)
def orbit():
    from build import scad,write
    heights=np.linspace(0,3.4,9)
    s=crown([(z,tooth(12)) for z in heights],3.9,3.4,lathe_bore())
    p=solid([(z,tooth(9)) for z in heights],[(0,1.5),(3.4,1.5)])
    r=solid([(0,14.98),(3.4,14.98)],[(z,tooth(30)) for z in heights],False)
    for a,n in [(s,12),(p,9),(r,30)]:twist(a[0],n)
    write(Path('work/ring.stl'),[r])
    Path('work/rim.stl').unlink(missing_ok=True)
    frame=scad('end.scad','rim','part="rim"')
    # Each 120° change of position repeats both the ring and sun geometry.
    return [frame,s]+[(turn3(p[0],a),p[1]) for a in (0,120,240)]
def turn3(v,a):
    w=v.copy()
    w[:,:2]=turn(v[:,:2]+[8.925,0],a)
    return w
