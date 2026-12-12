"""Parallel offline search. Evaluate every proposal by running the entire SDK."""
from tune import *
from angular_controls import command,get_input,settings
import sys
spec=settings()[:27]
names=[q[0]for q in spec]
mean,scale,lo,hi=np.array([v[1:]for v in spec]).T
lengths,u=get_input()
def test(inp):
    z,steps=inp
    p=np.clip(mean+z*scale,lo,hi)
    r,s,args=command(lengths,u,np.pad(p,(0,len(settings())-len(p))),steps)
    base='scratch_'+str(get_ident())
    write(base+'.in',r,s)
    proc=subprocess.run(['./angular',base+'.in',base+'.txt',*args],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    if proc.returncode: return (1e4,None,p.tolist())
    v=scores(np.loadtxt(base+'.txt').reshape(-1,10,3)*1000)
    return (v[0],v,p.tolist())
def run(gens=36,steps=16,start=None,seed=194):
    rng=np.random.default_rng(seed)
    n=len(mean)
    m=np.zeros(n);sig=0.62
    if start:
        ps=np.array(json.loads(Path(start).read_text())['best'][2])
        m[:len(ps)]=(ps-mean[:len(ps)])/scale[:len(ps)]
        sig=.28
    C=np.eye(n);elites=6;pop=18
    w=np.log((elites+.5)/np.arange(1,elites+1));w/=w.sum();effective=1/(w@w)
    pc=np.zeros(n);ps=np.zeros(n);cc=4/(n+4);cs=(effective+2)/(n+effective+5)
    best=[1e6];history=[];t=time.time()
    with ThreadPoolExecutor(6) as pool:
        for g in range(gens):
            D,B=np.linalg.eigh(C);D=np.sqrt(np.maximum(1e-6,D))
            W=B*D; W_inv=(B/D)@B.T
            samples=m+sig*(rng.normal(size=(pop,n))@W.T)
            if g==0: samples[0]=m
            out=list(pool.map(test,[(sample,steps)for sample in samples]))
            rank=np.argsort([e[0]for e in out])
            if out[rank[0]][0]<best[0]:best=out[rank[0]]
            y=(samples[rank[:elites]]-m)/sig;step=w@y
            pc=(1-cc)*pc+np.sqrt(cc*(2-cc)*effective)*step
            ps=(1-cs)*ps+np.sqrt(cs*(2-cs)*effective)*(W_inv@step)
            C=.932*C+.018*np.outer(pc,pc)+.05*(y.T*w)@y
            sig=np.clip(sig*np.exp(cs/1.45*(np.linalg.norm(ps)/np.sqrt(n)-1)),.015,.9)
            m=w@samples[rank[:elites]]
            history.append([g,best[0],out[rank[0]][0],int(sum(x[0]>999 for x in out))])
            print(g,round(time.time()-t,1),np.round(best[1],3),flush=True)
            Path('search'+str(seed)+'.json').write_text(json.dumps(dict(names=names,steps=steps,best=best,history=history),indent=1))
if __name__=='__main__':
    run(int(sys.argv[1]),int(sys.argv[2]),sys.argv[3] if len(sys.argv)>3 else None,int(sys.argv[4]) if len(sys.argv)>4 else 194)
