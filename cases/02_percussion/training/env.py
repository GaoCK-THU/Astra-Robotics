import os,subprocess,ctypes,json,mujoco,numpy as np
from pathlib import Path
base=Path(__file__).resolve().parent
os.chdir(base)
root=Path(mujoco.__file__).resolve().parent
import tempfile,sys
def compile_runner():
 with tempfile.TemporaryDirectory() as tmp:
  path=Path(tmp)
  if sys.platform=='darwin':
   lib=next(root.glob('libmujoco.*.dylib'))
   nested=path/'mujoco.framework/Versions/A'
   nested.mkdir(parents=True);(nested/lib.name).symlink_to(lib)
   options=['clang++','-dynamiclib','-Wl,-rpath,'+str(path)]
  else:
   lib=next(root.glob('libmujoco.so.*'))
   options=['g++','-shared','-fopenmp']
  dest=str(path/'dynamics.so')
  subprocess.run(options+['-O3','-std=c++17','-fPIC','rollout.cpp','-I'+str(root/'include'),str(lib),'-Wl,-rpath,'+str(root),'-o',dest],check=True)
  return ctypes.CDLL(dest)
sim=compile_runner()
piece=np.load('piece.npz')
Q=piece['Q'];goal=piece['goals']
def ptr(a):return ctypes.c_void_p(a.ctypes.data)
assert sim.setup(ptr(Q),ptr(goal))==0
def batch(ids,a,params):
 ids=np.ascontiguousarray(ids,dtype=np.int32)
 actions=np.ascontiguousarray(a,dtype=np.float64)
 params=np.ascontiguousarray(params,dtype=np.float64)
 out=np.zeros((len(ids),3,6))
 sim.sim(len(ids),ptr(ids),ptr(actions),ptr(out),ptr(params))
 return out
def play(a):
 a=np.ascontiguousarray(a,dtype=np.float64)
 out=np.zeros((21,3,6));log=np.zeros((14000,68))
 sim.play(ptr(a),ptr(out),ptr(log))
 return out,log
if __name__=='__main__':
 for k in [0,.7,-.55]:
  a=np.zeros((21,10));a[:,0::4]=k
  b,l=play(a)
  print(k,(b[:,:,0]>0).sum(),np.round(b[:,:,[0,1,2]][[0,13,16,17]],4),l.max(),abs(l[:,23:41]).max(),flush=True)
