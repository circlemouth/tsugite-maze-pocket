"""Generate OpenSCAD source and STL prototypes. Run from capsule/."""
import math as m, json, subprocess,sys
from pathlib import Path
n=18
mod=1.05
a=19.06
rp=n*mod/2
rb=rp*m.cos(m.radians(20))
ra=rp+mod+.10
rf=rp-1.44*mod
def inv(r):
    u=m.acos(rb/r)
    return m.tan(u)-u
def flank(r):
    return m.pi/(2*n)-.075/rp+inv(rp)-inv(max(rb,r))
def outline():
    points=[]
    for i in range(n):
        for sign in (-1,1):
            radii=[rf]+[rb+(ra-rb)*j/9 for j in range(10)]
            for r in radii[:: -sign]:
                t=2*m.pi*i/n+sign*flank(r)
                points.append([round(r*m.cos(t),6),round(r*m.sin(t),6)])
    return points
if __name__=='__main__':
    Path('profile.scad').write_text(f'a={a};\nprofile={json.dumps(outline())};\n')
    Path('out').mkdir(exist_ok=True)
    for p in sys.argv[1:] or ['base','sun','fan','bridge','corner']:
        subprocess.run(['openscad','-o',f'out/{p}.stl','-D',f'part="{p}"','pocket.scad'],check=True)
