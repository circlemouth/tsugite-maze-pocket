"""Upper deck involute pairs. All dimensions in mm."""
import math as m,json
D=23.8
pairs=[(12,24),(12,30),(17,30),(20,20)]
def spec(n,b):
    mod=(D-.19)*2/(n+b)
    r=n*mod/2
    return r,r*m.cos(m.radians(22.5)),r+.96*mod,r-1.25*mod
def outline(n,b,sector=0):
    r,rb,ra,rf=spec(n,b)
    def inv(x):
        u=m.acos(rb/max(x,rb))
        return m.tan(u)-u
    pts=[]
    for i in range(n):
        for s in (-1,1):
            rs=[rf]+[rb+(ra-rb)*j/10 for j in range(11)]
            # Relieve the first and last teeth next to each dwell.
            if sector and i%(n//sector) in (0,n//sector//2-1):
                rs=[x for x in rs if x<ra-1.05]+[ra-1.05]
            if sector and i%(n//sector)>=n//sector//2:rs=[rf]
            for x in rs[::-s]:
                t=2*m.pi*i/n+s*(m.pi/(2*n)-.09/r+inv(r)-inv(x))
                pts.append([round(x*m.cos(t),6),round(x*m.sin(t),6)])
    return pts
if __name__=='__main__':
    with open('upper.scad','w') as f:
        print('d=',D,';',file=f)
        for x,y in pairs:
            for n,b in sorted(set([(x,y),(y,x)])):
                print(f'g{n}_{b}={json.dumps(outline(n,b))};',file=f)
        for k in (1,2):print(f's{k}={json.dumps(outline(20,20,k))};',file=f)

def orbit(n):
    internal=n==40
    r=n/2
    rb=r*m.cos(m.radians(22.5))
    low,high=(19.22,21.42) if internal else (r-1.25,r+.925)
    def inv(x):
        u=m.acos(rb/max(x,rb))
        return m.tan(u)-u
    pts=[]
    for i in range(n):
        for s in (-1,1):
            for x in ([low]+[max(low,rb)+(high-max(low,rb))*j/10 for j in range(1,11)])[::-s]:
                t=2*m.pi*i/n+s*(m.pi/(2*n)+(.16 if internal else -.095)/r+inv(r)-inv(x))
                pts.append([round(x*m.cos(t),6),round(x*m.sin(t),6)])
    return pts
if __name__=='__main__':
    with open('upper.scad','a') as f:
        for n in (12,14,40):print(f'o{n}={json.dumps(orbit(n))};',file=f)
