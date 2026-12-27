from build import models
from plate import make
from pathlib import Path
groups={'Snap2':['Start','Straight'],'Try3':['Start','Straight','Slide'],
        'Starter6':['Start','Straight','Relay','Split','Slide','Rock'],
        'Ratio6':['Start','Relay','Half','Relay','TwoFifths','Relay'],
        'Display6':['Start','Relay','Geneva','Orbit','Pulse','TwinPulse'],
        'Line6':['Straight']*6}
if __name__=='__main__':
    import sys
    for name in sys.argv[1:] or models+list(groups):
        make(Path('plates/'+name+'.3mf'),[Path(f'out/{k}.stl') for k in groups.get(name,[name])])
        print(name,flush=True)
