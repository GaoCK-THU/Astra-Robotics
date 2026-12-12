"""Full solve and a controlled intervention. Every published sample starts at t=0."""
from tuned_solver import *
import csv,hashlib
from scipy.spatial.transform import Rotation as R
def digest(a):
    return hashlib.sha256(a.tobytes()).hexdigest()
def traces(w):
    result={}
    c=np.fromfile(w/'contacts.bin').reshape(-1,16)
    z=c[(c[:,2]==1)&(c[:,0]<2.96)&(c[:,3]>.001)]
    f=np.zeros(23040)
    f[np.rint((z[:,0]-2.837)*RATE).astype(int)]=z[:,3]
    result['forceN']=f
    result['qRad']=np.fromfile(w/'rows.bin',dtype=sim.arm.HEADER)[1423:1478]['q'][:,18:22].copy()
    result['velocityRadS']=np.fromfile(w/'rows.bin',dtype=sim.arm.HEADER)[1423:1478]['vel'][:,14:17].copy()
    result['micPa']=np.fromfile(w/'sound.bin',dtype='f4').reshape(-1,2)[round(2.837*48000):round(2.957*48000)].copy()
    result['modalM']=np.fromfile(w/'slow.bin').reshape(-1,144)[250:3050,:4].copy()
    result['padN']=np.fromfile(w/'hand.bin').reshape(-1,8)[3200:6080,4:].copy()
    return result
def intervene(w,p):
    q=list(p)
    q[1]*=.75
    run(w,q,pilot=True)
    return traces(w)
def audit(a,b,p):
    out={'control':'first left stroke active preload','nominalN':p[1],'perturbedN':p[1]*.75,'seconds':[2.837,2.957]}
    for k,x in a.items():
        y=b[k]
        out[k]={'rmsChange':float(np.mean((x-y)**2)**.5),'peakChange':float(abs(x-y).max()),'nominalSha256':digest(x),'perturbedSha256':digest(y)}
        assert np.isfinite(x).all() and out[k]['rmsChange']>0
    out['sameBeforeFirstContact']=all(np.array_equal(a[k][:n],b[k][:n]) for k,n in [('forceN',1680),('micPa',480),('qRad',1)])
    assert out['sameBeforeFirstContact']
    out['impulseNs']=[float(d['forceN'].sum()/RATE) for d in (a,b)]
    np.savez_compressed(OUT/'intervention.npz',**{prefix+k:v for prefix,d in [('nominal_',a),('perturbed_',b)] for k,v in d.items()})
    (OUT/'intervention.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))
def motion(q):
    def quat(i):return R.from_quat(np.roll(q[:,i:i+4],-1,axis=1))
    torso=quat(0);parts=[torso.as_quat()]
    for idx in [4,13]:
        upper=torso*quat(idx)
        lower=upper*R.from_rotvec(q[:,idx+4,None]*[1,0,0])
        hand=lower*quat(idx+5)
        parts.extend([upper.as_quat(),lower.as_quat(),hand.as_quat()])
    parts.append(q[:,22,None])
    return np.hstack(parts)
def export(w):
    import hat_pattern as pattern
    ctrl=np.fromfile(w/'concert.bin',dtype='f8').reshape(14000,68)
    with np.load(sim.SOURCE/'concert.npz') as data:
        performance=pattern.targets(ctrl,sim.SCORE,data['hits'])
    summary,logs,raw=sim.evaluate(w,RATE,performance)
    (OUT/'score.json').write_text(json.dumps(performance[2],indent=2)+'\n')
    np.savez_compressed(OUT/'hat_commands.npz',startIndex=9578,controlHz=500,controller=ctrl[9578:11081],cues=pattern.ONSETS,frames=pattern.VISIBLE)
    print(json.dumps(summary['summary'],indent=2))
    state=np.hstack([logs['q'],logs['vel'],logs['input'],logs['position'].reshape(-1,9)])
    frames=np.fromfile(w/'frames.bin').reshape(1680,23)
    np.testing.assert_array_equal(frames[::3],state[::25,:23])
    (OUT/'motion.json').write_text(json.dumps(dict(fps=60,frames=motion(frames).tolist()),separators=(',',':')))
    np.savez_compressed(OUT/'simulation.npz',trajectory=state,frames=frames,controlHz=500,
            contactRate=RATE,steps=np.rint(raw[:,0]*RATE).astype('i4'),contactData=raw[:,1:].astype('f4'),
            columns=np.array(sim.COLUMNS[1:]))
    with (OUT/'contacts.csv').open('w',newline='') as stream:
        writer=csv.writer(stream)
        keys='group hand instrument cueS timeS lastS speedMS peakN impulseNs peakDeflectionMm peakWristNm'.split()
        writer.writerow(keys)
        for e in summary['events']:writer.writerow([e[k] for k in keys])
    pressure=np.fromfile(w/'sound.bin',dtype='f4').reshape(28*48000,2)
    # Fixed microphone sensitivity. No normalization, gating, gain ride, EQ, replacement or added ambience.
    mic=.035
    print('raw Pa peak',np.max(abs(pressure)),'rms',np.mean(pressure**2)**.5)
    assert np.isfinite(pressure).all() and np.max(abs(pressure))*mic<1.
    samples=np.rint(pressure*mic*32767).astype('i2')
    wavfile.write(OUT/'room.wav',48000,samples)
    wavfile.write(OUT/'continuous.wav',48000,samples)
    summary['audio']=dict(pascalsToFullScale=mic,peakPa=float(abs(pressure).max()),rate=48000,samples=len(samples),pcmSha256=digest(samples))
    (OUT/'validation.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    read=lambda name,n:np.fromfile(w/(name+'.bin')).reshape(-1,n).astype('f4')
    np.savez_compressed(OUT/'probe.npz',modal=read('modal',144).reshape(1680,5,2,144),
            modes=read('modes',144).reshape(-1,2,144),air=read('air',144),hand=read('hand',8),
            slow=read('slow',144),slowStart=542400,airStart=int(17.57*RATE),modeStart=545280)
def main():
    with tempfile.TemporaryDirectory(dir=here) as folder:
        w=Path(folder)
        prepare(w)
        OUT.mkdir(exist_ok=True)
        p=json.loads((here/'selected.json').read_text())['parameters']
        print('selected',p)
        changed=intervene(w,p)
        run(w,p)
        audit(traces(w),changed,p)
        export(w)
if __name__=='__main__':main()
