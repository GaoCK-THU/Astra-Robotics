"""GPU policy optimization over articulated MuJoCo stroke episodes.
CPU simulator, CUDA actor + critic. At each cue, an action modulates references
of the 500 Hz joint servos. The contact detector, not a fixed event list, scores them.
"""
from env import goal,play,batch,base
import torch,time,json,numpy as np,sys
from torch import nn
seed=620;torch.manual_seed(seed);rng=np.random.default_rng(seed);device='cuda'
torch.set_num_threads(1)
torch.cuda.set_per_process_memory_fraction(.05)
print('Device',torch.cuda.get_device_name(),torch.__version__,flush=True)
def gpu(x):return torch.as_tensor(x,device=device,dtype=torch.float32)
ids=goal[:,1::2].astype(int)
sp=goal[:,2::2]
where=np.array([[[-.423,.986,.071],[.046,.693,.001],[-.132,.338,.192]]]*21)
where[12:15,0]=[-.465,.706,-.084];where[16:,0]=[-.039,.693,.003];where[16:,1]=[.427,.863,-.043]
def obs(ind,p):
    return gpu(np.c_[np.eye(6)[ids[ind]+1].reshape(len(ind),18),sp[ind]/4.,(p[:,0]-1)*10,p[:,1]*500])
def measures(y,i,per=False):
    mask=ids[i]>=0
    right=(y[:,:,0]-1==ids[i])&mask
    ms=abs(y[:,:,1]*1000);ve=abs(y[:,:,2]-sp[i]);mm=np.linalg.norm((y[:,:,3:]-where[i])*1000,axis=-1)
    loss=np.where(right,.64*(ms/5)**1.4+.92*(ve/.93)**1.4+1.12*(mm/6)**1.8,np.where(mask,9.5,(y[:,:,0]>0)*3.))
    if per:return -loss.sum(1)/mask.sum(1)
    return dict(reward=float(-loss.mean(1).mean()*3),targets=int(mask.sum()),matched=int(right.sum()),timing_mae_ms=float(ms[right].mean()),speed_mae_mps=float(ve[right].mean()),position_mae_mm=float(mm[right].mean()))
class Agent(nn.Module):
 def __init__(self):
    super().__init__()
    self.encoder=nn.Sequential(nn.Linear(23,128),nn.Tanh(),nn.Linear(128,128),nn.Tanh())
    self.actor=nn.Linear(128,10)
    self.critic=nn.Linear(128,1)
    nn.init.zeros_(self.actor.bias);nn.init.normal_(self.actor.weight,0,.002)
 def forward(self,x):
    z=self.encoder(x)
    return self.actor(z),self.critic(z).squeeze(-1)
model=Agent().to(device);opt=torch.optim.Adam(model.parameters(),lr=.00185,eps=1e-5)
def score(x,m,s):return -.5*(((x-m)/s)**2).sum(1)
testN=21*14;ii=np.arange(testN)%21;tp=np.c_[rng.uniform(.91,1.09,testN),rng.uniform(-.002,.002,testN)]
plain=np.arange(21);fixed=obs(plain,np.tile([1,0],(21,1)))
baseline=measures(play(np.zeros((21,10)))[0],plain)
stats=[];best=-1e10;start=time.time();B=672;E=205
for epoch in range(E):
    i=np.arange(B)%21
    p=np.c_[rng.uniform(.905,1.095,B),rng.uniform(-.002,.002,B)]
    state=obs(i,p)
    sd=gpu([.35,.4,.29,.29,.35,.4,.29,.29,.38,.48])*(.115+.885*(1-epoch/E)**1.2)
    actmask=gpu(np.repeat(ids[i]>=0,[4,4,2],axis=1))
    with torch.no_grad():
        mean,value=model(state)
        u=mean+sd*torch.randn_like(mean)*actmask
        action=torch.tanh(u).cpu().numpy()
        logp=score(u,mean,sd)
        hits=batch(i,action,p)
        r=gpu(measures(hits,i,True))
        advantage=r-value;advantage=(advantage-advantage.mean())/(advantage.std()+1e-5)
    for _ in range(4):
        mu,val=model(state)
        ratio=torch.exp((score(u,mu*actmask+mean*(1-actmask),sd)-logp).clamp(-12,8))
        loss=-torch.minimum(advantage*ratio,advantage*ratio.clamp(.8,1.2)).mean()+.06*(val-r).square().mean()
        opt.zero_grad();loss.backward();torch.nn.utils.clip_grad_norm_(model.parameters(),.65);opt.step()
    stats.append([epoch,float(r.mean()),float(loss.detach())])
    if epoch%10==0 or epoch==E-1:
        with torch.no_grad():
            actions=torch.tanh(model(fixed)[0]).cpu().numpy();out,log=play(actions)
            v=measures(out,plain)
            print(epoch,round(time.time()-start,1),{k:round(a,4) for k,a in v.items()},flush=True)
            if v['reward']>best and v['matched']==v['targets']:
                best=v['reward'];np.savez_compressed('policy.npz',**{k:v.detach().cpu().numpy() for k,v in model.state_dict().items()})
                np.savez_compressed('concert.npz',a=actions,hits=out,trajectory=log)
                bestEpoch=epoch;bestV=v
    opt.param_groups[0]['lr']=.00185*(.09+.91*(1-(epoch+1)/E))
model.load_state_dict({k:torch.from_numpy(v).to(device) for k,v in np.load('policy.npz',allow_pickle=False).items()})
with torch.no_grad():
    aa=torch.tanh(model(obs(ii,tp))[0]).cpu().numpy()
    validation=measures(batch(ii,aa,tp),ii)
    zero=measures(batch(ii,np.zeros_like(aa),tp),ii)
summary=dict(device=torch.cuda.get_device_name(),compute=torch.cuda.get_device_capability(),torch=torch.__version__,cuda=torch.version.cuda,memory=torch.cuda.max_memory_allocated(),episodes=E*B,batch_size=B,steps=E*B*110,epochs=E,bestEpoch=bestEpoch,scoreBefore=baseline,scoreAfter=bestV,perturbationBefore=zero,perturbationAfter=validation,seed=seed,wall_s=time.time()-start,curve=stats)
np.savez_compressed('ppo.npz',a=np.load('concert.npz')['a'])
open('training.json','w').write(json.dumps(summary,indent=1))
print('Validation',validation,flush=True)
