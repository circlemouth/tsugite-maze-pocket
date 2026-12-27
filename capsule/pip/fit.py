from build import *
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
def dims(k):
    p=parts(k)
    points=[p[0][0]]
    for i,(v,f) in enumerate(p[1:],1):
        u=v.copy()
        if k=="Orbit" and i>=2:
            points.append(np.array([[x,0,z] for x in [-13.6,13.6] for z in [0,3.4]])); continue
        if i==2 and k=='Slide':
            for y in [0,-4]:points.append(u+[0,y,0])
            continue
        if i==2 and k=='Rock':
            for a in np.linspace(-8.22,8.22,35):
                w=u.copy()
                w[:,:2]=turn(w[:,:2]+[0,14],a)-[0,14]
                points.append(w)
            continue
        x=0 if k in single+["Orbit"] else (1 if i==2 else -1)*(D if k in sets else A)/2
        for z in np.unique(u[:,2]):
            r=np.hypot(*(u[u[:,2]==z,:2]-[x,0]).T).max()
            points.append(np.array([[x-r,0,z],[x+r,0,z]]))
    v=np.vstack(points)
    v=v[ConvexHull(v).vertices]
    def radii(q):
        return (np.linalg.norm(v-q,axis=1).max()*2,np.linalg.norm(v[:,:2]-q[:2],axis=1).max()*2)
    def fun(q):return max(np.array(radii([q[0],0,q[1]]))/[52.5,50.5])
    res=minimize(fun,[0,11],method='Nelder-Mead',options={'initial_simplex':[[0,11],[2,11],[0,12]]})
    x,z=res.x
    return [x,z,*radii([x,0,z]),res.fun]
if __name__=='__main__':
    for k in models:print(k,*np.round(dims(k),3))
