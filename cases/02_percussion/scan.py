from tuned_solver import *
obs=np.loadtxt(here/'reference_force.csv',delimiter=',').T
target=np.interp(np.arange(23040)/192-10,*obs)
base=np.array(json.loads((here/'prior.json').read_text())['parameters'])
def measure(w,p):
 f,z=evaluate(w,p)
 rmse=np.mean((f-target)**2)**.5
 valley=f[15*192:16*192].mean()
 peak=f.max();imp=f.sum()/RATE;span=np.ptp(z[:,0])*1000
 score=rmse+.14*valley+.2*abs(peak-18.6)+6*abs(imp-.42054)+.04*abs(span-50)+max(0,span-50.1)
 return score,rmse,valley,peak,imp,span,p,f
def show(s):
 print(' '.join(f'{v:6.3f}' for v in s[:6]),s[6].round(3),'shape',s[7][1920:4700:192].round(1),flush=True)
def init(w):
 checkpoint(w)
 with ThreadPoolExecutor(4) as pool:
  pop=[]
  for brake in [0,4,8,12,16,20]:
   for damp in [12,22,32,42,52,62]:
    p=base.copy();p[11]=brake;p[2]=damp
    pop.append(p)
  results=list(pool.map(lambda p:measure(w,p),pop))
  for s in results:show(s)
if __name__=='__main__':
 with tempfile.TemporaryDirectory(dir=here) as t:
    w=Path(t);prepare(w);init(w)
