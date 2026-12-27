from geometry import *
import vtk,subprocess,sys
from vtk.util.numpy_support import vtk_to_numpy
import struct
from concurrent.futures import ThreadPoolExecutor
sets={'Half':(12,24),'Double':(24,12),'TwoFifths':(12,30),'FiveHalves':(30,12),'Ratio17':(17,30),'Ratio30':(30,17),'Pulse':(20,20),'TwinPulse':(20,20)}
single=['Start','Relay','Slide','Rock']
plain=['Straight','Left','Right','Split']
models=single+plain+list(sets)+["Geneva","Orbit"]
def read(path):
    r=vtk.vtkSTLReader();r.SetFileName(str(path));r.Update()
    data=r.GetOutput()
    return vtk_to_numpy(data.GetPoints().GetData()).astype(float),vtk_to_numpy(data.GetPolys().GetData()).reshape(-1,4)[:,1:].copy()
def write(path,parts):
    triangles=np.concatenate([v[f] for v,f in parts]).astype('<f4')
    a,b,c=triangles.transpose(1,0,2)
    nm=np.cross(b-a,c-a)
    lengths=np.linalg.norm(nm,axis=1)
    assert lengths.min()>0,(path,lengths.min())
    records=np.zeros(len(nm),dtype=[('n','<3f4'),('v','<9f4'),('att','<u2')])
    records['n']=nm/lengths[:,None]; records['v']=triangles.reshape(-1,9)
    path.write_bytes(b'Pocket Tsugite PIP18 mm'.ljust(80,b' ')+struct.pack('<I',len(nm))+records.tobytes())
def scad(src,name,*defs):
    of=Path(f'work/{name}.stl')
    if not of.exists() or of.stat().st_mtime<Path(src).stat().st_mtime:
        args=['openscad','--export-format','binstl','-o',str(of)]
        for s in defs:args+=['-D',s]
        r=subprocess.run(args+[src],capture_output=True,text=True)
        assert r.returncode==0 and 'WARNING' not in r.stderr and 'ERROR' not in r.stderr,r.stderr
    return read(of)
def make_rotors(k):
    if k in single:return [rotor({'Start':'start','Relay':'relay'}.get(k,'cam'))]
    if k in plain:return [rotor(),rotor(phase=180/N)]
    n,b=sets[k]
    cut={'Pulse':1,'TwinPulse':2}.get(k,0)
    # Both upper wheels have independent phases. Offset lower teeth by half a pitch.
    return [rotor(lower=(n,b,cut)),rotor(lower=(b,n,0),baseangle=180+180/b)]
def parts(k):
    if k=="Geneva":
        from advanced import geneva
        return geneva()
    if k=="Orbit":
        scad("frame.scad","FOrbit",'kind="Orbit"',"span=0")
        from advanced import orbit
        return orbit()
    d=D if k in sets else 0 if k in single else A
    frame='Box' if k in sets else k
    base=scad('frame.scad','F'+frame,f'kind="{frame}"',f'span={d}')
    p=[base]
    for (v,f),x in zip(make_rotors(k),[-d/2,d/2]):p.append((v+[x,0,0],f))
    if k in ['Slide','Rock']:p.append(scad('follow.scad','P'+k,'rock='+str(k=='Rock').lower()))
    return p
def build(k):
    p=parts(k)
    write(Path(f'out/{k}.stl'),p)
    print(k,len(p),flush=True)
if __name__=='__main__':
    for d in ['work','out','plates']:Path(d).mkdir(exist_ok=True)
    todo=sys.argv[1:] or models
    if any(k in sets for k in todo):scad('frame.scad','FBox','kind="Box"',f'span={D}')
    with ThreadPoolExecutor(4) as pool:list(pool.map(build,todo))
