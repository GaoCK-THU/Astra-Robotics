"""Compare raw dynamics logs and rendered telemetry. No fitting or modifying logs."""
from pathlib import Path
import numpy as np, json,sys
from scipy.spatial.transform import Rotation
def load(name):return json.loads(Path(name).read_text())
def same(x,y):
 np.testing.assert_array_equal(x,y)
state=load('state.json'); latch=load('connector.json')
a=np.load("raw/latch.npy")
video=a[np.clip(np.arange(155)-12,0,118)*30]
same(video[:,1:3],latch['ffc']);same(video[:,3:5],latch['sides_mm'])
same(np.load("raw/shell.npy")[::8],state['dent'])
same(np.load("raw/thread.npy")[::8,1:4],state['lid'])
same(np.load("raw/thread.npy")[::8,4],state['thread'])
same(np.load("raw/gantry.npz")['positions'].reshape(216,-1),state['cord'])
c=load('loads/tracks.json')
x=np.loadtxt('loads/chosen.csv',delimiter=',',skiprows=1)
same(c['vialGrip'],x[x[:,0]==1][::48,22:27])
for n,name,count in [(1,'bag',523),(9,'zip',278)]:
 r=np.load('raw/'+name+'.npz')
 l=r['closed'][:count]
 same(l,load('lock.json')[name])
 z=np.array(load('zippers.json')[name])
 same(z[:,1],l.sum(axis=1))
 same(z[:,5:],r['rails'][:count,0,:,2])
 body=x[x[:,0]==n][::48,3:10].copy()
 if n==1:body[:,:3]+=Rotation.from_quat(body[:,3:]).apply([0,-.038,0])
 same(c[name],body)
 print(name,'fully closed for',len(l)-1-np.flatnonzero(~l.all(1))[-1],'frames')
v=np.array(load('volume.json'))
ref=np.loadtxt('pour/u1.log',skiprows=1,max_rows=877)
assert v.shape==(877,9)
same(np.loadtxt('pour/telemetry.csv',delimiter=',')[:,1:],v)
same(ref[:,0],np.arange(523,1400))
print('max discrepancy float32 GPU readback mL',np.max(abs(ref[:,1:3]-v[:,[0,6]])))
assert np.max(abs(ref[:,1:3]-v[:,[0,6]]))<.0001
assert np.max(abs(v[:,[0,6,7,8]].sum(axis=1)-345))<1e-10
print('first particle in cup',523+np.flatnonzero(v[:,0]>0)[0],'last cup, bottle, airborne, spill',v[-1,[0,6,7,8]])
