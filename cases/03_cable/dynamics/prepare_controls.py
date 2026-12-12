"""Freeze static rest-length estimates and terminal-only telemetry before simulation."""
from controls import np,unit,write,HERE
def drive(ref,cuts):
    start=np.zeros(len(ref),int)
    start[cuts[:-1]]=1
    rest=np.median(np.linalg.norm(np.diff(ref,axis=1),axis=-1),axis=0)
    t=unit(np.diff(ref,axis=1))[:,[0,-1]]
    return rest,np.c_[start,ref[:,0],ref[:,-1],t.reshape(len(ref),6)]
if __name__=='__main__':
    with np.load(HERE/'reference.npz') as d:
        r,b=drive(d['ref']/1000,d['cuts'])
    write(HERE/'observed.txt',r,b)
    print(r,b.shape)

