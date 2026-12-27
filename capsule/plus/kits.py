from math import *
# part, x, y, z of print origin, rotation about Z, flip about X
def pos(p,x=0,y=0,z=0,t=0,flip=False):
    return (p,x,y,z,t,flip)
def simple(p,q):
    return lambda t:[pos(p),pos(q,z=3.6,t=t),pos('cap',z=7.4)]
def twins(p):
    return lambda t:[pos(p),pos('sun',-9.53,0,3.6,t),pos('fan',9.53,0,3.6,10-t),pos('bridge',z=7.4)]
def box(p,q,n,b,steps=0):
    def at(t):
        if steps:
            u=t%360
            # sectors of ten (or five) successive teeth
            v=180*(t//360)+sum(min(180/steps,max(0,u-j*360/steps)) for j in range(steps))
        else: v=t*n/b
        return [pos('tall')]+[w for i,k,a in [(-11.9,p,t+(9-180/steps if steps else 0)),(11.9,q,180+(0 if steps else 180/b)-v)] for w in (pos('high',i,0,3.6,a),pos(k,i,0,11.4,a),pos('lid',i,0,15))]
    return at
def geneva(t):
    u=(t+180)%360-180
    b=degrees(atan2(-sin(radians(u)),sqrt(2)-cos(radians(u)))) if abs(u)<45 else copysign(45,-u)
    b-=90*floor((t+180)/360)
    return [pos('index'),pos('high',-11.9,0,3.6,t),pos('driver',-11.9,0,11.4,t),pos('lid',-11.9,0,15),
            pos('higher',11.9,0,3.6,b),pos('cross',11.9,0,15,b),pos('lid',11.9,0,18.6)]
def terminal(p):
    def at(t):
        u=radians(t)
        k=atan2(3.55*sin(u),14+3.55*cos(u))
        body=pos('slide',0,3.55*cos(u),7.4) if p=='slide' else pos('rock',-14*sin(k),14*cos(k)-14,7.4,degrees(k))
        return [pos('end'),pos('pin',z=3.6,t=t),body]+[pos('button',0,j,11) for j in (-14,14)]
    return at
def orbit(t):
    b=t*12/52
    return [pos('orbitbase'),pos('axis',z=3.6,t=t+15),pos('ring',z=11.4,t=0),
            pos('core',z=13.8,t=t+15),pos('carrier',z=21, t=b,flip=True),
            pos('lid',z=21.2)]+[pos('planet',i*13.1*cos(radians(b)),i*13.1*sin(radians(b)),13.4,b-(t-b)*12/14) for i in (-1,1)]
kits={'Start':simple('start','handle'),'Relay':simple('relay','sun'),'Straight':twins('base'),'Left':twins('corner'),'Right':twins('right'),
      'Split':twins('split'),'Half':box('p12','p24',12,24),'Double':box('p24','p12',24,12),
      'TwoFifths':box('p12b','p30b',12,30),'FiveHalves':box('p30b','p12b',30,12),
      'Ratio17':box('p17','p30',17,30),'Ratio30':box('p30','p17',30,17),
      'Pulse':box('once','full',20,20,1),'TwinPulse':box('twice','full',20,20,2),
      'Geneva':geneva,'Slide':terminal('slide'),'Rock':terminal('rock'),'Orbit':orbit}
