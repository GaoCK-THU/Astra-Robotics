"""CPU inference from saved policy and a fresh continuous roll-out. No file modifications."""
from env import play,goal
import torch,json,numpy as np,mujoco
from torch import nn
torch.set_num_threads(1)
p=nn.Module()
p.encoder=nn.Sequential(nn.Linear(23,128),nn.Tanh(),nn.Linear(128,128),nn.Tanh())
p.actor=nn.Linear(128,10)
p.critic=nn.Linear(128,1)
p.load_state_dict({k:torch.from_numpy(v) for k,v in np.load('policy.npz',allow_pickle=False).items()})
ids=goal[:,1::2].astype(int)
state=np.c_[np.eye(6)[ids+1].reshape(21,18),goal[:,2::2]/4,np.zeros((21,2))]
with torch.no_grad():
 raw=torch.tanh(p.actor(p.encoder(torch.as_tensor(state,dtype=torch.float32)))).numpy()
print('torch',torch.__version__,'mujoco',mujoco.__version__)
print('max action discrepancy',np.max(np.abs(raw-np.load('ppo.npz')['a'])))
np.testing.assert_allclose(raw,np.load('ppo.npz')['a'],atol=2e-6)
for kind,action in [('baseline',np.zeros((21,10))),('ppo',raw),('concert',np.load('concert.npz')['a'])]:
 hits,roll=play(action)
 mask=ids>=0
 matches=hits[:,:,0]==ids+1
 assert np.isfinite(roll).all() and np.all(matches[mask])
 print(kind,'hits',int(np.sum(matches&mask)),'timing ms',float(abs(hits[:,:,1][mask]).mean()*1e3))
 if kind=='concert':
  saved=np.load('concert.npz')
  error=abs(hits[:,:,1][mask]-saved['hits'][:,:,1][mask]).max()*1e3
  max_tip=float(np.linalg.norm((roll[:,59:]-saved['trajectory'][:,59:]).reshape(-1,3),axis=1).max()*1e3)
  print('max time drift ms',error,'maximum tip drift mm',max_tip)
  assert error<.1 and max_tip<1
