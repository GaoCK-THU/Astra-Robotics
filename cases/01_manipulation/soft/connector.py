"""Two-edge variational FFC and a compliant over-centre latch. SI throughout."""
from pathlib import Path
import json, math
import numpy as np

from math import pi,sin,atan2
HERE=Path(__file__).resolve().parent
R=pi/180
W=.024
def ramp(t,a,b):
    u=max(0,min(1,(t-a)/(b-a)))
    return u*u*(3-2*u)

def latch(rate,params):
    # Printed 0.75x replay. Dynamics run at source time, 40 delivered frames/s.
    start,span,drag,barrier=params
    dt=1/rate
    upper=55.01*R
    arm=.008
    free=atan2(.000088,arm)
    theta=53.86*R;omega=0.
    I=1.9e-7
    moment=.00360
    kstop=.70
    detent=False
    series=[]
    for n in range(int(2.95*rate)+1):
        t=n*dt
        series.append(theta)
        press=ramp(t,start,start+span)-ramp(t,1.60,1.69)
        # Viscous finger, detent torque and inertial motion. Bistable potential
        # minima at the open stop and the unloaded closed pad.
        cam=1+.72*math.cos(pi*(theta-free)/(upper-free))
        tau=barrier*cam*sin(2*pi*(theta-free)/(upper-free)-pi)-moment*press
        if detent:
            # Over-centre load is carried by a compressible gasket. The pad has
            # different effective loss on loading and unloading.
            c=kstop*(.054 if omega<0 else .016)
            omega=(I*omega+dt*(tau-kstop*(theta-free)))/(I+dt*c+kstop*dt*dt)
        else:
            omega=(I*omega+dt*tau)/(I+dt*drag)
        theta+=dt*omega
        if theta>upper:theta=upper;omega=0.
        if theta<free and not detent:
            theta=free
            omega=0.
            detent=True
        if theta<0:theta=0.;omega=0.
    return np.array(series)
def ribbon(rate,params,angle=.00245,pull_N=.22,stiffness=1290.):
    # 17 nodes on each of two edges. Axial compliance, shear between edges
    # and transverse bending are implicit. Width fixed by the stiffener.
    dt=1/rate;n=17;L=.046;ds=L/(n-1);m=.00085/(2*n)
    D=np.diff(np.eye(n),axis=0);B=np.diff(np.eye(n),n=2,axis=0)
    Kx=np.kron(np.eye(2),D.T@D*(170/ds))
    shear=np.kron([[1.,-1.],[-1.,1.]],np.eye(n)*6.)
    Kx+=shear
    H=np.kron(np.eye(2),B.T@B*(4e-5/ds**3))+shear
    # End support and back rail. Positions measured from entry centre.
    x=np.zeros(n*2);y=np.zeros_like(x)
    vx=x.copy();vy=x.copy()
    edges=np.array([n-1,2*n-1])
    grip=np.r_[0:3,n:n+3]
    guide=np.r_[3:12,n+3:n+12]
    g=m*(1/dt**2+35/dt)
    controls=latch(rate,params)
    x0=np.tile(np.linspace(-L,0,n),2)
    lock=None
    out=[]
    for i,theta in enumerate(controls):
        t=i*dt
        progress=ramp(t,.20,.86)
        release=ramp(t,1.69,1.94)
        push=.0077*progress
        load=pull_N*(ramp(t,2.,2.18)-ramp(t,2.43,2.67))
        k=np.zeros_like(x);k[grip]=550*(1-release)
        f=k*(push+np.repeat([.5*W*angle,-.5*W*angle],n))
        f[[0,n]]-=load*.5
        # The rigid housing stops either edge if it is over-inserted.
        for idx in edges:
            if x[idx]>.00775:k[idx]+=7.5e4;f[idx]+=7.5e4*.00775
        if theta<3*R and min(x[edges])>.002 and max(abs(y[edges]))<.00095:
            if lock is None:lock=x[edges].copy()
            kl=stiffness/2
            bound=(.43*1.15/2)/kl
            lock=np.clip(lock,x[edges]-bound,x[edges]+bound)
            k[edges]+=kl;f[edges]+=kl*lock
        delta=np.linalg.solve(Kx+np.diag(k+g),f+m*vx/dt-Kx@x-k*x)
        x+=delta;vx=delta/dt
        h=np.zeros_like(y);h[grip]=1400;h[guide]=20
        w=np.full_like(y,-9.81*m);w[grip]+=h[grip]*.00065*(1-progress)
        h[x+x0>=0]+=1050
        dy=np.linalg.solve(H*(1+.007/dt)+np.diag(h+g),w+m*vy/dt-H@y-h*y)
        y+=dy;vy=dy/dt
        a,b=x[edges]
        out.append([t,(a+b)*500,theta/R,a*1000,b*1000,atan2(a-b,W),load,1.*(lock is not None),*y[edges]*1000])
    return np.array(out)
def main():
    p=np.array(json.loads((HERE/'switch.json').read_text()));print('identified',p)
    a=ribbon(1200,p)
    z=a[np.clip(np.arange(155)-12,0,118)*30]
    np.save(HERE/'raw/latch.npy',a)
    running=np.zeros(len(a))
    running[2400:]=a[2400,1]-np.minimum.accumulate(a[2400:,1])
    print('angles',np.c_[np.arange(2430,2458),z[57:85,2]].round(4))
    print('final',z[-1])
    b=a[a[:,6]>0]
    draw=a[(a[:,0]>=1.87)&(a[:,0]<=2.),1].mean()-b[:,1].min()
    print('draw',draw)
    # Re-run at twice the integration rate and perturb frictional compliance.
    fine=ribbon(2400,p)
    reference=np.arange(0,len(fine),2)
    checks=dict(angle_max_change_deg=float(np.max(abs(fine[reference,2]-a[:,2]))),
        angle_video_change_deg=float(np.max(abs(fine[::60,2]-a[::30,2]))),
        depth_max_change_mm=float(np.max(abs(fine[reference,1]-a[:,1]))),
        last_lr_change_mm=np.abs(fine[-1,3:5]-a[-1,3:5]).tolist(),
        first_closed_frame=int(2373+np.flatnonzero(z[:,2]<3)[0]))
    print(checks)
    for kw in [dict(angle=0.),dict(stiffness=1100.),dict(pull_N=.16)]:
        y=ribbon(1200,p,**kw)
        checks[str(kw)]=[y[-1,3],y[-1,4],y[y[:,6]>0,1].min()]
    assert np.isfinite(a).all() and z.shape[0]==155
    out=dict(checks=checks,pullback_running=running[np.clip(np.arange(155)-12,0,118)*30].tolist(),ffc=np.c_[z[:,1],z[:,2]].tolist(),
            left_mm=z[-1,3],right_mm=z[-1,4],pullback_mm=draw,
            tip_mm=z[:,1].tolist(),yaw_rad=z[:,5].tolist(),
            time_s=z[:,0].tolist(),sides_mm=z[:,3:5].tolist(),
            height_mm=z[:,8:10].mean(axis=1).tolist(),
            params=p.tolist())
    (HERE/'connector.json').write_text(json.dumps(out,separators=(',',':'))+'\n')
if __name__=='__main__':main()
