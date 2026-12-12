"""Offline identification only. Only boundary drives and constants enter PhysX."""
import numpy as np, subprocess, os, json, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from angular_controls import write,unit
from threading import get_ident

h=Path(__file__).resolve().parent
ref=np.load(h/'reference.npz')['ref']
cuts=np.load(h/'reference.npz')['cuts']
hud=np.loadtxt(h/'objective.csv',delimiter=',')
rot=np.array([[-.565,0,.825],[0,1,0],[-.825,0,-.565]])
rot[:,[0,2]]/=np.hypot(.565,.825)
def calc(x):
    e=(x[:,1:-1]-ref[:,1:-1])@rot
    ch=np.c_[np.mean(e,axis=1),np.sqrt(np.mean(np.sum(e**2,axis=2),axis=1))]
    return ch
def scores(x):
    c=calc(x); delta=c-hud
    mae=np.mean(abs(delta),axis=0)
    rms=np.sqrt(np.mean(c[:,3]**2))
    corr=np.array([np.corrcoef(a,b)[0,1] for a,b in zip(c.T,hud.T)])
    rmse=np.sqrt(np.mean(delta*delta,axis=0))
    loss=(mae@[.17,.17,.17,.49]+.28*rmse@[.15,.15,.15,.55]-.8*corr.mean()+.05*rms)
    return [float(loss),*[float(v) for v in mae],*[float(v) for v in corr],float(rms)]
def basic(p):
    try:
        path='scratch_'+str(get_ident())+'.txt'
        proc=subprocess.run(['./angular','observed.txt',path,'1',*[str(v) for v in p]],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        if proc.returncode:return [1e3]
        return scores(np.loadtxt(path).reshape(-1,10,3)*1000)
    except Exception as ex:
        print(ex,flush=True);return [1e3]
if __name__=='__main__':
    print('initial',scores(np.loadtxt('first.txt').reshape(-1,10,3)*1000),flush=True)
    grid=[[s,k,d,16] for s in [.99,1.0,1.012,1.024] for k in [.00025,.0005,.0008,.0012,.0016,.0024] for d in [3,7,12]]
    with ThreadPoolExecutor(6) as pool: results=sorted(zip(pool.map(basic,grid),grid))
    print(results[:5],flush=True)
    Path('coarse.json').write_text(json.dumps(results))
