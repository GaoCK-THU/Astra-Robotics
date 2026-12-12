from scan import *
from scipy.optimize import minimize
def runfit(w):
 checkpoint(w)
 p=base.copy();p[11]=12.;p[2]=31.;p[1]=12.84;p[6]=15.;p[7]=5.55;p[8]=1.;p[14]=1.
 show(measure(w,p))
 damp=np.array([.12,.31,4.5,.65,.8,0,5.,.42,.31,0,0,2,.15,.35,.21])
 rng=np.random.default_rng(1232)
 def trial(z):
    s=measure(w,z)
    return s[1]+.22*s[2]+.36*abs(s[3]-18.6)+10*abs(s[4]-.42054)+.10*abs(s[5]-50)+max(0,s[5]-50.09)*3,s
 with ThreadPoolExecutor(4) as pool:
    for k,a in enumerate([1,.9,.85,.72,.62,.51,.42,.33,.25,.19,.13,.08,.05]):
        pop=p+a*rng.normal(size=(23,len(p)))*damp
        pop[0]=p
        pop[:,8]=np.clip(pop[:,8],.45,3)
        pop[:,11]=np.minimum(pop[:,11],18.8)
        winner=min(pool.map(trial,pop),key=lambda t:t[0])
        show(winner[1])
        p=winner[1][6]
        params=json.loads((here/'prior.json').read_text())
        params['parameters']=p.tolist();params['loss']=float(winner[0])
        (here/'proposed.json').write_text(json.dumps(params,indent=2))
if __name__=='__main__':
 with tempfile.TemporaryDirectory(dir=here) as t:
    w=Path(t);prepare(w);runfit(w)
