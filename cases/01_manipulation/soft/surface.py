"""One-way export of the GPU run. All calculations use the original float32 positions.
All particle labels are classifications of the saved physics results. All material groups
on the same connected liquid use the same level set. No screen-space path fitting."""
import json,struct
import numpy as np,mcubes
from scipy.ndimage import gaussian_filter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
base=Path(__file__).resolve().parent
N=48000
per=345./N
dx=(345.e-6/N)**(1/3)
def groups(p,pose):
 x,y,z,s,c=pose
 u=(p[:,0]-x)*s+(p[:,1]-y)*c
 r=((p[:,0]-x)*c-(p[:,1]-y)*s)**2+(p[:,2]-z)**2
 bottle=(u<0)&(u>=-.172)&(r<.036**2)
 cup=((p[:,0]-.111)**2+p[:,2]**2<.042**2)&(p[:,1]<.087)&(p[:,1]>.01825)
 assert not np.any(bottle&cup)
 spill=(p[:,1]<=.01825)&~bottle
 return bottle,cup,spill
def levelset(positions,step,sigma,threshold):
 # Splat all 3-D samples on a fixed grid with a fixed material kernel.
 if len(positions)==0:return np.empty((0,3)),np.empty((0,3),dtype=np.int32)
 lo=np.floor(positions.min(0)/step)-6
 v=positions/step-lo
 field=np.zeros(tuple((v.max(0)+7).astype(int)),dtype='f')
 k=np.floor(v).astype(int)
 for bit in np.ndindex(2,2,2):
    np.add.at(field,tuple((k+bit).T),np.prod(1-np.abs(v-k-bit),axis=1))
 rho=gaussian_filter(field,sigma/step)
 verts,indices=mcubes.marching_cubes(rho,threshold*(step/dx)**3)
 return (verts+lo)*step,indices[:,::-1].astype(np.int32)
def split(v,tr):
 if len(tr)==0:return np.empty((0,3)),tr
 ii,j=np.unique(tr.ravel(),return_inverse=True)
 return v[ii],j.reshape(-1,3)
def encode(v,i):
 assert len(v)<65536 and (len(v)==0 or np.max(abs(v))<.32767)
 return struct.pack('<II',len(v),i.size)+np.rint(v*1.e5).astype('<i2').tobytes()+i.astype('<u2').tobytes()
def process(buf):
 values=np.frombuffer(buf,dtype='<f4')
 assert values.size==N*3+5 and np.isfinite(values).all()
 p=values[:-5].reshape(-1,3);q=values[-5:]
 b,c,sp=groups(p,q)
 a=~(b|c|sp)
 record=[per*c.sum(),*map(float,q),per*b.sum(),per*a.sum(),per*sp.sum()]
 assert abs(sum(record[k] for k in (0,6,7,8))-345)<1.e-9
 v0,t0=levelset(p[b],.00212,.00228,.39)
 v,t=levelset(p[~b],.00115,.00114,.259)
 mid=v[t].mean(1)
 stream=mid[:,1]>.01825+record[0]*1e-6/(np.pi*.041**2)+.004
 vp,tp=split(v,t[~stream]);vj,tj=split(v,t[stream])
 return record, encode(np.concatenate([v0,vp]),np.concatenate([t0,tp+len(v0)])),encode(vj,tj)
def build():
 import hashlib,sys,collections
 file=sys.stdin.buffer
 sha=hashlib.sha256()
 stats=[];q=collections.deque()
 with ThreadPoolExecutor(4) as pool,open(base/'liquid.bin','wb') as bulk,open(base/'drops.bin','wb') as jet:
    for j in range(877+8):
        if j<877:
            buf=file.read((3*N+5)*4)
            sha.update(buf)
            q.append(pool.submit(process,buf))
        if j>=8:
            stat,a,b=q.popleft().result()
            stats.append(stat);bulk.write(a);jet.write(b)
            if j%100==0:print(j,len(a),len(b),flush=True)
 assert not file.read(1) and sha.hexdigest()==sys.argv[1]
 stats=np.array(stats)
 (base/'volume.json').write_text(json.dumps(stats.tolist(),separators=(',',':')))
 np.savetxt(base/'pour/telemetry.csv',np.c_[np.arange(523,1400),stats],delimiter=',',header='frame,cup_mL,lipX_m,lipY_m,lipZ_m,sinTheta,cosTheta,bottle_mL,air_mL,spill_mL')
 print('SHA256',sha.hexdigest(),'Final mL',stats[-1,[0,6,7,8]],'first cup frame',523+np.argmax(stats[:,0]>0))
if __name__=='__main__':build()
