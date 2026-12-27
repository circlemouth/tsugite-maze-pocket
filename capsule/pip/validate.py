"""Run after build.py and plates.py; fail on disconnected starts, interference or missing meshes."""
from build import models,sets
from fit import dims
import layers,plate,plates
from pathlib import Path
import numpy as np,json,zipfile
from concurrent.futures import ProcessPoolExecutor
def screen(k):
    f=Path('out',k+'.stl')
    a=layers.audit(f)
    expected=5 if k=='Orbit' else 2 if k in ('Start','Relay') else 3
    assert a['shells']==expected==len(a['bed_shell_islandcount_area']),k
    assert not a['touch_z_pair_area'] and not a['floating_z_shell_area'] and not a['unseen_shells'],k
    assert a['min_xy_gap_z_pair'][0]>.30,k
    x,z,ball,mouth,used=dims(k)
    assert used<1,k
    worst=max((r[2] for r in a['beyond_reach_z_shell_area']),default=0)
    assert worst<.04,k
    return [k,expected,a['layers'],round(a['min_xy_gap_z_pair'][0],4),worst,round(x,3),round(z,3),round(ball,3),round(mouth,3)]
def verify():
    for key,names in (dict({k:[k] for k in models},**plates.groups)).items():
        ids={n:i for i,n in enumerate(dict.fromkeys(names),1)}
        data={i:plate._read('out/'+n+'.stl') for n,i in ids.items()}
        blob=Path('plates/'+key+'.3mf').read_bytes()
        plate._verify(blob,[ids[n] for n in names],data)
    print('3MF OK',len(models)+len(plates.groups))
if __name__=='__main__':
    with ProcessPoolExecutor(4) as pool:
        result=list(pool.map(screen,models))
    Path('results.csv').write_text('name,shells,layers,min_xy_mm,peak_excess_mm2,center_x,center_z,ball_mm,opening_mm\n'+''.join(','.join(map(str,row))+'\n' for row in result))
    verify()
