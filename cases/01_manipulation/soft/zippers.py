from pathlib import Path
import numpy as np,json
import mechanics as sim
HERE=Path(__file__).resolve().parent
original_driver=sim.driver
PARAM={k:np.polynomial.Polynomial(a,domain=d) for k,(a,d) in json.load(open(HERE/'motors.json')).items()}
TARGET_X=-.058
def motor(f, p):
    # End-stop saturation only, no per-station control.
    return np.clip(p(np.clip(f,p.domain[0]-5,p.domain[1]+6)),0,1)


def calibrated(n,hz):
    ts,cmd=original_driver(n,hz)
    if n==1:
        # Invert the pinhole projection of the tray and suspended vial in views 189 and 215.
        # The gripper target is moved in XZ only during approach, then blends to the measured entry.
        def ramp(a,b):
            q=np.clip((ts-a)/(b-a),0,1)
            return q*q*(3-2*q)
        cmd[:,1,0]+=.108+.03*ramp(6.6,7.17)-.138*ramp(7.17,7.88)
        cmd[:,1,0]+=(TARGET_X-.005)*ramp(7.17,8.04)
        cmd[:,1,1]=np.interp(np.minimum(ts,8.967),ts,cmd[:,1,1])
        cmd[:,1,2]=-.2098+.1113*ramp(6.65,7.17)+.0985*ramp(7.17,7.88)
        # Preserve the zip shoulder curvature.
        for name,mask in [('open',ts<9),('shut',ts>=9)]:
            xyz=cmd[mask,0].copy()
            s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xyz,axis=0),axis=1))]
            onset=motor(ts[mask]*30, PARAM[name])
            cmd[mask,0]=np.array([np.interp(s[-1]*onset,s,v) for v in xyz.T]).T
    elif n==9:
        cmd[:,1,0]=-.104+.206*motor(ts*30, PARAM['seal'])
    return ts,cmd


def main():
    data={}
    locks={}
    for n,key,size in [(1,'bag',523),(9,'zip',278)]:
        limit=sim.DEFAULT[n][1]
        sim.driver=calibrated
        opts=dict(placement=TARGET_X,drop_time=9.074,bounce=.255) if n==1 else {}
        outcome,a=sim.zip_case(n,limit,1,**opts)
        print(key, outcome['summary'])
        assert outcome['ok']
        np.savez_compressed(HERE/"raw"/(key+".npz"),**a)
        length=a['driver_m'].max() if n==1 else .206
        series=np.c_[a['slider_m']/length,a['closed'].sum(axis=1),a['jaw'],a['rails'][:,0,:,2]]
        assert len(series)>=size and np.isfinite(series).all()
        assert (series[:,0]>=0).all() and (series[:,0]<=1.000001).all()
        print('length',length, 'solved',len(series),'export',size)
        data[key]=series[:size].tolist()
        locks[key]=a['closed'][:size].astype(int).tolist()
        assert all(sum(flags)==row[1] for flags,row in zip(locks[key],data[key]))
    (HERE/'lock.json').write_text(json.dumps(locks,separators=(',',':')))
    (HERE/'zippers.json').write_text(json.dumps(data,separators=(',',':'))+'\n')


if __name__=='__main__':
    main()
