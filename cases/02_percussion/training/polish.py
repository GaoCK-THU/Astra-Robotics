"""Local trajectory optimization for the known score, after GPU PPO.
Preserve the network and evaluate both policies. Do not call this transfer to a new score."""
from env import goal,batch,play
import numpy as np,json,os
from pathlib import Path
home=Path('.')
assert (home/'ppo.npz').exists(), 'Run train.py first or use the supplied PPO actions.'
A=np.load('ppo.npz')['a'].astype(float)
Z=goal[:,1::2];V=goal[:,2::2]
P=np.array([[[-.423,.986,.071],[.046,.693,.001],[-.132,.338,.192]]]*21)
P[12:15,0]=[-.465,.706,-.084];P[16:,0]=[-.039,.693,.003];P[16:,1]=[.427,.863,-.043]
def errors(H):
 r=np.concatenate([(H[:,:,1]*1700)[:,:,None],(H[:,:,2]-V)[:,:,None]*4.2,(H[:,:,3:6]-P)*480],-1)
 r[Z<0]=0
 r[(Z>=0)&(H[:,:,0]!=Z+1)]=30
 return r.reshape(21,15)
def score(H):
 idx=Z>=0
 return dict(matched=int(((H[:,:,0]==Z+1)&idx).sum()),timing_mae_ms=abs(H[:,:,1][idx]).mean()*1000,
  speed_mae_mps=abs(H[:,:,2]-V)[idx].mean(),position_mae_mm=np.linalg.norm(H[:,:,3:]-P,axis=2)[idx].mean()*1000,
  rms_objective=np.mean(errors(H)**2)**.5)
def solve(x):return play(x)[0]
cur=solve(A); hist=[score(cur)]
print('start',hist[0],flush=True)
# Jacobian colours correspond to simultaneous independent cues. A second
# continuous run after each correction catches coupling between adjacent cues.
for step in range(9):
 err=errors(cur);delta=.044 if step<4 else .019
 J=np.zeros((21,15,10))
 for k in range(10):
  trial=A.copy();trial[:,k]+=delta
  J[:,:,k]=(errors(solve(trial))-err)/delta
 dp=np.array([np.linalg.solve(j.T@j+np.eye(10)*.74,-j.T@r) for j,r in zip(J,err)])
 dp=np.clip(dp,-.21,.21)
 best=np.sum(err**2,axis=1);C=A.copy()
 for amount in [.98,.55,.30]:
  trial=np.clip(A+amount*dp,-1.3,1.58)
  y=np.sum(errors(solve(trial))**2,axis=1)
  mask=y<best
  C[mask]=trial[mask];best[mask]=y[mask]
 cand=solve(C)
 if score(cand)['rms_objective']<=hist[-1]['rms_objective']:A=C;cur=cand
 hist.append(score(cur))
 print(step,hist[-1],flush=True)
out,log=play(A)
assert np.all(np.isfinite(log)) and hist[-1]['matched']==51
np.savez_compressed('concert.npz',a=A,hits=out,trajectory=log)
json.dump(dict(rounds=hist,last=hist[-1],max_delta=float(np.max(abs(A-np.load('ppo.npz')['a'])))),open('refinement.json','w'),indent=2)
