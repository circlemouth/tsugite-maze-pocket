from build import *
from layers import coo_matrix,connected_components
def export(k):
    v,f=read(Path('out',k+'.stl'))
    a=f.ravel()
    b=np.roll(f,1,axis=1).ravel()
    n,ids=connected_components(coo_matrix((np.ones(len(a)),(a,b)),shape=(len(v),len(v))),directed=False)
    for i in range(n):write(Path('work/display',k+'_'+str(i)+'.stl'),[(v,f[ids[f[:,0]]==i])])
if __name__=='__main__':
    Path('work/display').mkdir(exist_ok=True)
    for k in models:export(k)
