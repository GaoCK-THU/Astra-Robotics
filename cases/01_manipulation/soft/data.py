"""Numerical inputs only from our solvers. No frame pixels or sampled chart traces are used."""
from pathlib import Path
import numpy as np,json
here=Path(__file__).resolve().parent
root=here.parents[1]
data={}
import math,mechanics
from mechanics import ramp,driver,GRAVITY
_,rod=mechanics.gantry(1.07,1)
np.savez(here/'raw/gantry.npz',**rod)
data['cord']=rod['positions'].reshape(-1,87).tolist()
print('stroke',np.ptp(rod['positions'][:,-1,0]),rod['positions'].shape)
def thread_motion(squeeze=3.5):
    hz=240;dt=1/hz
    ts,cmd=driver(2,hz)
    log=[]
    detached=False
    cap_angle, omega = 0.,0.
    thread = 5.27
    detached = opened = recapped = False
    cap_center = cmd[0,1].copy()
    for i,t in enumerate(ts):
        command = 2.75*(ramp(t,22.25,23.63)+ramp(t,25.04,26.5)-
                        ramp(t,39.01,40.44)-ramp(t,41.99,43.32))
        free = any(a<t<b for a,b in [(23.7,24.85),(40.62,41.88)])
        torque_limit = 0. if free else min(3*squeeze*.54*.016,4*5*.42*.034)
        tau = float(np.clip(.53*(command-cap_angle)-.003*omega,-torque_limit,torque_limit))
        # Inertia, viscous loss and Coulomb thread friction.
        if not detached:
            moment = 1.3e-5
            impulse = moment*omega + tau*dt
            omega = math.copysign(max(0.,abs(impulse)-dt*.024),impulse)/(moment+.002*dt)
            cap_angle = float(np.clip(cap_angle+dt*omega,0.,thread))
            if cap_angle in (0.,thread):
                omega = 0.
            if cap_angle>=thread and command>thread and 26.4<t<30 and squeeze*.54*3>.015*GRAVITY:
                detached = opened = True
        else:
            cap_center = cmd[i,1].copy()
            if t>38. and np.linalg.norm(cap_center-cmd[i,0])<.014:
                detached = False
                recapped = True
        if not detached:
            cap_center = cmd[i,0]+[0.,-.001+cap_angle*.012/thread,0.]
        log.append([t,*cap_center,cap_angle,omega,tau,detached])
    a=np.asarray(log)
    np.save(here/'raw/thread.npy',a)
    data['lid']=a[::8,1:4].tolist();data['thread']=a[::8,4].tolist()
    print('open',opened,'recapped',recapped,len(data['lid']))
thread_motion()
# Quasi-static squeezing of a thin PET ring with dynamic damping. The force envelope is estimated.
theta=np.linspace(0,2*np.pi,96,endpoint=False)
L=2*np.eye(96)-np.roll(np.eye(96),1,0)-np.roll(np.eye(96),-1,0)
K=122000*(L@L)+34*np.eye(96)+3*np.ones((96,96))
profile=-np.exp(-((np.sin(theta-.72)/.27)**2))
dt=1/240;v=np.zeros_like(theta);r=np.zeros_like(theta);m=.00022;c=.093
B=np.linalg.inv(K+np.eye(96)*(m/dt**2+c/dt))
def ramp(i,a,b):
 t=np.clip((i-a)/(b-a),0,1);return t*t*(3-2*t)
out=[]
for i in np.arange(523,1400,.125):
 f=1.32*(ramp(i,572,601)-ramp(i,625,648))
 rr=B@((m/dt**2+c/dt)*r+m*v/dt+f*profile)
 v=(rr-r)/dt;r=rr
 out.append(r.copy())
np.save(here/'raw/shell.npy',out)
data['dent']=np.asarray(out)[::8].tolist()
print('peak deformation mm',-np.min(out)*1000)
(here/'state.json').write_text(json.dumps(data,separators=(',',':')))
