"""Model-free cross-entropy policy search for normal strokes of a stick or pedal.
The score and target zone are inputs. Only the strike stroke is learned.
Run python policy.py with NumPy, deterministic seed.
"""
from pathlib import Path
import json,numpy as np
base=Path(__file__).resolve().parents[1]
rng=np.random.default_rng(527)
T=.120
dt=.002
pop=100
def episode(weights,spec,record=False):
    # State x is the distance travelled towards the surface. Effective end mass
    # includes reflected wrist inertia. PD drives on the other axes are separate.
    h,vgoal,mass,drag=spec
    w=weights.T[:,:,None]
    x=np.zeros((len(weights),len(h)))
    vel=x.copy(); hit=x.copy(); speed=x.copy(); effort=x.copy(); series=[x[0].copy()]
    for k in range(84):
        phase=k*dt/T
        remaining=1-phase
        # A time-conditioned feedback policy, normalized to keep coefficients O(1).
        u=(w[0]+w[1]*phase+w[2]*(h-.237)*16+w[3]*(vgoal-3.2)*.55+
           w[4]*((h-x)-.24*remaining)*7+w[5]*vel*.25+w[6]*phase*phase+
           w[7]*(vgoal-3.2)*phase+w[8]*(mass-.055)*30+w[9]*(h-.237)*phase*18)
        force=np.clip(u,-1.,1.)*4.5
        prev=x; old=vel
        vel=vel+dt*(force-drag*vel)/mass
        x=x+dt*(vel+old)*.5
        effort+=np.where(hit==0,force**2*.00025,0)
        first=(hit==0)&(x>=h)
        frac=np.clip((h-prev)/np.maximum(x-prev,1e-7),0,1)
        hit=np.where(first,(k+frac)*dt,hit)
        speed=np.where(first,old+frac*(vel-old),speed)
        if record:series.append(x[0].copy())
    # Reward the first real crossing, with an explicit missed-hit penalty.
    cost=np.where(hit>0,np.minimum(((hit-T)/.006)**2,30)+np.minimum(((speed-vgoal)/.4)**2,30),
        70.+np.minimum(30,90*np.maximum(0,h-x)))+.26*effort
    return -cost.mean(axis=1),hit-T,speed,np.array(series)
def sample(n):
    return (rng.uniform(.186,.279,n),rng.uniform(1.6,4.75,n),
            rng.uniform(.041,.073,n),rng.uniform(.045,.11,n))
ref=sample(400)
mu=np.array([.28,.05,0.,0.,0.,0.,0.,0.,0.,0.])
sigma=np.full(len(mu),.32);hist=[];start=episode(mu[None],ref)[0][0]
best=(-np.inf,None)
for generation in range(132):
    W=mu+rng.normal(size=(pop,len(mu)))*sigma
    W[0]=mu
    reward=episode(W,sample(44))[0]
    elite=W[np.argsort(-reward)[:12]]
    mu=mu*.35+elite.mean(0)*.65
    sigma=np.maximum(.0018,.58*sigma+.42*elite.std(0))
    # Only training distribution samples used for selection.
    if reward.max()>best[0]:best=(reward.max(),elite[0])
    hist.append([generation,round(float(reward.mean()),6),round(float(reward.max()),6)])
weights=mu[None]
score,offset,speed,_=episode(weights,ref)
print('400 randomized evaluation strokes',start,score[0],(offset[0]>-T).sum(),np.mean(abs(offset[0]))*1e3,np.mean(abs(speed[0]-ref[1])))
notes=json.loads((base/'drum.json').read_text())
# Upper-body IK uses these same wrist and shaft geometries in kinematics.js.
presets={'ride':(-.420,.30,.063),'floor':(-.56,.23,.056),'snareL':(-.523,.19,.034),'snareR':(-.515,.25,.038),'hat':(-.448,.25,.054)}
gains={'ride':.82,'snare':1.04,'floor':1.05,'hat':.77,'kick':1.07}
specs=[];keys=[]
for i,e in enumerate(notes):
    for hand in ('R','L','kick'):
        if not e[hand]: continue
        inst='kick' if hand=='kick' else e[hand]
        if inst=='kick':h=.201
        else:
            contact,rest,dh=presets[inst+hand if inst=='snare' else inst]
            s=-1 if hand=='R' else 1
            h=dh+.009*np.sin(6.08*e['t']+s)+.271*(np.sin(rest+.044*np.sin(5.9*e['t']+s))-np.sin(contact))
        spec=[h,np.clip(gains[inst]*(1.22+.0415*e['flux']),1.60,4.75),.062 if inst=='kick' else .051,.074]
        keys.append((i,hand));specs.append(spec)
spec=np.array(specs).T
_,dtimes,v,travel=episode(weights,spec,True)
assert np.all(v>0)
out=[{'R':0.,'L':0.,'kick':0.} for _ in notes];strokes=[]
for k,(i,hand) in enumerate(keys):
    impact=dtimes[0,k]+T
    out[i][hand]=round(float(v[0,k]),6)
    out[i][hand+'_dt']=round(float(dtimes[0,k]),7)
    n=int(impact/dt)+1
    strokes.append(dict(note=i,hand=hand,t=round(notes[i]['t']+float(dtimes[0,k]),7),duration=round(float(impact),7),
                        height=spec[0,k],target=spec[1,k],velocity=v[0,k],positions=np.round(np.clip(travel[:n,k]/spec[0,k],0,1),6).tolist()+[1.]))
print('piece:',len(strokes),'timing MAE ms',np.abs(dtimes).mean()*1000,'peak',np.abs(dtimes).max()*1000,'speed range',v.min(),v.max())
(base/'training/velocities.json').write_text(json.dumps(out,indent=1))
(base/'training/performance.json').write_text(json.dumps(dict(seed=527,step=dt,weights=weights[0].tolist(),history=hist,
    evaluation=dict(samples=400,initial=start,trained=score[0],hits=int((offset[0]>-T).sum()),maeMs=np.mean(abs(offset[0]))*1e3,speedMAE=np.mean(abs(speed[0]-ref[1]))),
    strokes=strokes),separators=(',',':')))
