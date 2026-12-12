"""Fit constant gains for each independent take. Finite differences call the
same full forward solver used at export. Only the offline objective sees HUD data.
"""
from tune import *
from controls import settings, get_input, command
import sys
base,drive=get_input()
spec=settings()
names=[q[0]for q in spec]
mean,scale,lo,hi=np.array([v[1:]for v in spec]).T
blocks=list(zip(cuts,cuts[1:]))
target=np.column_stack((hud,np.zeros(len(hud))))
def trial(z):
    p=np.clip(mean+z*scale,lo,hi)
    obs=[]
    for i,(a,b) in enumerate(blocks):
        r,u,args=command(base,drive[a:b],p[i],steps)
        scratch='clip_'+str(get_ident())
        write(scratch+'.in',r,u)
        proc=subprocess.run(['./cable',scratch+'.in',scratch+'.txt',*args],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        if proc.returncode:
            obs.append(np.full((b-a,10,3),900.))
        else:obs.append(np.loadtxt(scratch+'.txt').reshape(-1,10,3)*1000)
    return calc(np.concatenate(obs))
def losses(c):
    result=[]
    for a,b in blocks:
        e=c[a:b]-hud[a:b]
        mae=abs(e).mean(0)
        rmse=np.sqrt(np.mean(e*e,axis=0))
        corr=np.array([np.corrcoef(v,w)[0,1] for v,w in zip(c[a:b].T,hud[a:b].T)])@[.15,.15,.15,.55]
        result.append(mae@[.19,.19,.19,.43]+.15*rmse@[.19,.19,.19,.43]-3.4*corr)
    return np.nan_to_num(result,nan=9999)
def run(start,cycles,tag):
    global steps
    z=json.loads(Path(start).read_text())
    values=np.array(z.get('params',z.get('best',[0,0,[]])[2]))
    if values.ndim==1:values=np.tile(values,(7,1))
    p=np.zeros((7,len(mean)));p[:,:values.shape[1]]=(values-mean[:values.shape[1]])/scale[:values.shape[1]]
    rng=np.random.default_rng(82)
    hist=[]; t_start=time.time()
    def clip(z): return (np.clip(mean+z*scale,lo,hi)-mean)/scale
    with ThreadPoolExecutor(6) as pool:
        obs=trial(p)
        for g in range(cycles):
            h=max(.076,.26*(.92**g))
            ids=list(range(82,len(mean))) if g<6 else list(range(82,len(mean)))+[0,1,3,7,8,9,10,11,12,25,26]+list(range(47,54))
            n=len(ids)
            changes=np.array([clip(p+h*np.eye(len(mean))[j]*np.where(p[:,j:j+1]>0,-1.,1.))-p for j in ids])
            outcomes=list(pool.map(trial, [p+q for q in changes]))
            candidates=[p]+[p+q for q in changes]; predictions=[obs]+outcomes
            step=[]
            for i,(a,b) in enumerate(blocks):
                y=obs[a:b]; e=y-hud[a:b]
                jacs=[]
                for j,r in enumerate(outcomes):
                    diff=(r[a:b]-y)/changes[j,i,ids[j]]
                    diff[abs(diff)>45.]=0
                    jacs.append(diff.ravel())
                J=np.array(jacs).T
                F=e.ravel()
                weights=(np.array([1.,1.,1.,2.2])/(1.+abs(e)*.24)).ravel()
                mat=(J.T*weights)@J; rhs=-(J.T*weights)@F
                # Derivative of the normalized trace. This only contributes to the
                # offline objective, never to the actuator or displayed coordinates.
                for ch,coefficient in enumerate((2.,1.5,1.5,10.)):
                    def norm(x):return (x-x.mean())/max(x.std(),.01)
                    q=norm(y[:,ch]); t=norm(hud[a:b,ch])
                    G=J[ch::4].copy();G-=G.mean(0)
                    G=(G-q[:,None]*np.mean(q[:,None]*G,axis=0))/max(.01,y[:,ch].std())
                    mat+=coefficient*(G.T@G)
                    rhs-=coefficient*(G.T@(q-t))
                lam=max(1.1,5.*(.75**g))
                delta=np.linalg.solve(mat+np.eye(n)*lam,rhs-.34*p[i,ids])
                step.append(np.clip(delta,-1.1,1.1))
            updates=np.array(step);step=np.zeros_like(p);step[:,ids]=updates
            new=[clip(p+q*step)for q in (1.,.55,.26,1.4)]
            new.extend([clip(p+.55*step+rng.normal(size=p.shape)*.008) for _ in range(2)])
            candidates+=new;predictions+=list(pool.map(trial,new))
            compare=np.stack([losses(x)for x in predictions])
            pick=compare.argmin(0)
            p=np.stack([candidates[j][i] for i,j in enumerate(pick)])
            obs=np.concatenate([predictions[j][a:b]for j,(a,b)in zip(pick,blocks)])
            mae=np.mean(abs(obs-hud),axis=0)
            cor=[np.corrcoef(v,w)[0,1]for v,w in zip(obs.T,hud.T)]
            perf=[g,losses(obs).mean(),*mae,*cor,np.sqrt(np.mean(obs[:,3]**2))]
            hist.append(perf)
            print(round(time.time()-t_start,1),np.round(perf,3),flush=True)
            Path(tag+'.json').write_text(json.dumps(dict(names=names,steps=steps,params=(mean+p*scale).tolist(),history=hist),indent=1))
if __name__=='__main__':
    steps=int(sys.argv[3]);run(sys.argv[1],int(sys.argv[2]),sys.argv[4])
