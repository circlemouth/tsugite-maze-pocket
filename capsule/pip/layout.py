# assemblies are specified in print orientation; flip over to play.
# Numbers are axis positions, not STL bounding-box centres.
from math import *
from pathlib import Path
starter=[('Start',-72,0,0),('Straight',-45,0,0),('Relay',-18,0,0),
         ('Split',9,0,0),('Slide',18,18,90),('Rock',18,-18,-90)]
trial=[('Start',-27,0,0),('Straight',0,0,0),('Slide',27,0,0)]
ratio=[('Start',-46,0,0),('Relay',-28,0,0),('Half',.075,0,0),('Relay',28.15,0,0),('TwoFifths',56.225,0,0),('Relay',84.3,0,0)]
def phase(k,t):
    """Input phase in degrees on a straight chain; zero means tooth at +X."""
    if k in ('Straight','Left','Right','Split'):return [t,-t]
    if k=='Rock':return [t,degrees(atan2(2*sin(radians(t)),14+2*cos(radians(t))))]
    if k=='Slide':return [t,2*cos(radians(t))-2]
    if k=='Geneva':
        a=t%360-180
        return [t,(degrees(atan2(-sin(radians(a)),sqrt(2)-cos(radians(a)))) if abs(a)<45 else copysign(45,-a))-45-90*floor(t/360)]
    if k=='Orbit':return [t]+[-t*12/9+12*t/42*(1+12/9)]*3
    if k in ('Pulse','TwinPulse'):
        steps=1 if k=='Pulse' else 2
        u=(-t+9)%(360/steps)
        return [t,180/steps*floor((-t+9)/(360/steps))+min(u,180/steps)-9]
    if k in ('Half','Double','TwoFifths','FiveHalves','Ratio17','Ratio30'):
        return [t,-t*dict(Half=.5,Double=2,TwoFifths=.4,FiveHalves=2.5,Ratio17=17/30,Ratio30=30/17)[k]]
    return [t]
