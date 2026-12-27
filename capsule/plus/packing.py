from pack import *
for name,f in kits.items():
    if f(0)[0][0] not in ('tall','index'):continue
    sphere=opening=0
    depth=0
    for p,x,y,z,a,flip in f(0):
        v,_=read(p)
        if p in ('tall','index'):
            r=np.hypot(v[:,0]-1.32,v[:,1])
        elif p in ('high','higher','lid'):
            r=np.hypot(v[:,0],v[:,1])+abs(x-1.32)+.15
        else:
            depth+=.35+v[:,2].max()
            z=-depth
            r=np.hypot(v[:,0],v[:,1])
        opening=max(opening,r.max()*2)
        sphere=max(sphere,np.hypot(r,v[:,2]+z-4.5).max()*2)
    print(name,round(sphere,2),round(opening,2))
    assert sphere<=52.5 and opening<=50.5
