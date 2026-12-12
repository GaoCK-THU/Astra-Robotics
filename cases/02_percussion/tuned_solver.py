"""A single 192 kHz solve. Checkpoints are used only while identifying parameters."""
from identify import sim,deform,here
import sys,json,os,subprocess,tempfile,shutil
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.io import wavfile
from scipy.optimize import differential_evolution
from scipy.spatial.transform import Rotation
import mujoco
RATE=192000
OUT=here/'coupled'
PARAM=here/'active.json'
CENTER=[3.5,12.45,44.,25.,18.,25.,6.,6.5,1.35,6.06,.31]
DENSITY=2.15
def prepare(w):
    a=sim.arm.GEOMETRY['snare']
    sim.arm.GEOMETRY['snare']=(*a[:6],DENSITY,82.)
    import ride
    ride.calibrate()
    np.r_[ride.XYZ,ride.ORIENT.as_matrix().ravel()].tofile(w/'mount.bin')
    root=Path(mujoco.__file__).parent
    lib=next(p for p in root.glob('libmujoco*') if p.suffix=='.dylib' or '.so.' in p.name)
    if sys.platform=='darwin':
        target=w/'mujoco.framework/Versions/A'/lib.name
        target.parent.mkdir(exist_ok=True,parents=True)
        target.symlink_to(lib)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O3','-ffp-contract=fast',str(here/'live.cpp'),'-I'+str(root/'include'),str(lib),'-Wl,-rpath,'+str(w),'-Wl,-rpath,'+str(root),'-o',str(w/'live')],check=True)
    sim.arm.parameters(w/'mode.dat',sim.VOICES)
    ref=np.load(sim.SOURCE/'concert.npz')['trajectory']
    setting=json.loads((here/'identification.json').read_text())['selected'][1:4]
    from hat_pattern import reference
    controller=reference(deform(ref,*setting),ref,mujoco.MjModel.from_xml_path(str(sim.SOURCE/'player.xml')))
    controller.astype('f8').tofile(w/'concert.bin')
def run(w,p,pilot=False,warm=False,render=True):
    env=os.environ.copy()
    for key in ('PILOT','WARM'):env.pop(key,None)
    if pilot:env['PILOT']='1'
    if warm:env['WARM']='1'
    env.pop('REBOUND',None)
    if len(p)>11:env['REBOUND']=','.join(map(str,p[11:]))
    env.update(PRESS=','.join(map(str,p[:9])),CONTACT_K=str(10.**p[9]),CONTACT_LOSS=str(p[10]))
    subprocess.run([str(w/'live'),str(sim.SOURCE/'player.xml'),str(RATE),'130',str(int(render)),*map(str,sim.SETTINGS)],cwd=w,env=env,check=True,stdout=subprocess.DEVNULL if pilot else None)
def checkpoint(w):
    run(w,CENTER,pilot=True,render=False)
    row=np.fromfile(w/'rows.bin',dtype=sim.arm.HEADER)[1420]
    np.r_[row['q'],row['vel']].tofile(w/'warm.bin')
def evaluate(w,p):
    with tempfile.TemporaryDirectory(dir=w) as d:
        a=Path(d)
        for name in ['warm.bin','mode.dat','concert.bin','mount.bin','live']:(a/name).symlink_to(w/name)
        run(a,p,pilot=True,warm=True,render=False)
        c=np.fromfile(a/'contacts.bin').reshape(-1,16)
        z=c[(c[:,2]==1)&(c[:,3]>.001)]
        if len(z)<1:return None
        track=np.zeros(23040)
        ids=np.rint((z[:,0]-z[0,0])*RATE).astype(int)+1920
        keep=ids<len(track)
        track[ids[keep]]=z[keep,3]
        return track,z
def fit(w):
    checkpoint(w)
    x,y=np.loadtxt(here/'reference_force.csv',delimiter=',').T
    truth=np.interp(np.arange(23040)/192-10,x,y)
    impulse=truth.sum()/RATE
    def loss(p,show=False):
        result=evaluate(w,p)
        if result is None:return 1e5
        track,z=result
        peak=track.max()
        span=np.ptp(z[:,0])*1e3
        rmse=np.mean((track-truth)**2)**.5
        val=rmse+.33*abs(peak-18.6)+.06*abs(span-50)+7*abs(track.sum()/RATE-impulse)+.12*abs(track.argmax()/192-11.9)
        if show:print('loss,rmse,peak,span,impulse',val,rmse,peak,span,track.sum()/RATE,'force',track[1920:10000:192].round(2),flush=True)
        return val
    for logk in [4.8,5.4,5.9,6.4,7.4]:
        p=CENTER.copy();p[9]=logk;loss(p,True)
    bounds=[(2,5),(10,14),(18,66),(22,31),(13,26),(8,33),(-5,24),(5,10),(.6,3),(5.75,6.4),(.05,.75)]
    def record(xk,convergence):
        PARAM.write_text(json.dumps({'parameters':xk.tolist(),'loss':loss(xk,True)},indent=2))
    with ThreadPoolExecutor(3) as pool:
        result=differential_evolution(loss,bounds,seed=113,x0=CENTER,maxiter=24,popsize=3,polish=False,updating='deferred',workers=pool.map,callback=record,disp=True)
        record(result.x,0)
if __name__=='__main__':
    with tempfile.TemporaryDirectory(dir=here) as folder:
        w=Path(folder)
        prepare(w)
        if '--fit' in sys.argv:fit(w)
