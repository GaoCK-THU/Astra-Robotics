"""Read solver logs and assign actual contact groups to the score."""
from pathlib import Path
import json,hashlib
import numpy as np
import arm
HERE=Path(__file__).resolve().parent
SOURCE=HERE/'training'
VOICES=['ride','snare','floor','hat','kick']
HANDS=['R','L','kick']
SCORE=json.loads((HERE/'drum.json').read_text())
HZ=192000
SETTINGS=(70.,.005,.019,7.)
OMEGA=130.

THRESHOLD=.001
MATCH=.050
COLUMNS=['timeS','hand','instrument','forceN','tipDepthM','tipSpeedMS','deflectionM',
         'surfaceSpeedMS','wireForceN','wireCount','wristNm','tipX','tipY','tipZ','gapSpeedMS','energyJ']


def blocks(d,hz,gap_ms=0.):
    if len(d)==0:return []
    steps=np.rint(d[:,0]*hz).astype(np.int64)
    # Number of strictly unloaded samples between the end and re-entry.
    return np.split(d,np.flatnonzero(np.diff(steps)>max(1,int(np.ceil(hz*gap_ms/1000))))+1)


def describe(d,hz):
    parts=blocks(d,hz)
    normalized=blocks(d,hz,2.)
    reentries=[]
    for prev,nxt in zip(normalized,normalized[1:]):
        reentries.append(dict(timeS=float(nxt[0,0]),gapMs=float((nxt[0,0]-prev[-1,0]-1/hz)*1000),
                              speedMS=float(nxt[0,5]),closingMS=float(nxt[0,14]),
                              peakN=float(nxt[:,3].max()),impulseNs=float(nxt[:,3].sum()/hz)))
    return dict(timeS=float(d[0,0]),lastS=float(d[-1,0]),speedMS=float(d[0,5]),
                peakN=float(d[:,3].max()),impulseNs=float(np.sum(d[:,3])/hz),
                loadMs=len(d)*1000/hz,peakDeflectionMm=float(np.max(abs(d[:,6]))*1000),
                peakWristNm=float(np.max(abs(d[:,10]))),peakWireCount=int(d[:,9].max()),
                xyz=d[0,11:14].tolist(),rawSegments=len(parts),
                returnCounts={str(k):len(blocks(d,hz,k))-1 for k in (.5,1,2,5,10)},
                recontacts=reentries)


def stats(a):
    return dict(zip(['minimum','median','maximum'],map(float,np.percentile(a,[0,50,100]))))


def evaluate(tmp,hz,performance=None):
    if performance is None:
        with np.load(SOURCE/'concert.npz') as npz:
            original=npz['trajectory'];goal=npz['hits']
        score=SCORE
    else:
        original,goal,score=performance
        assert len(score)==len(goal)

    raw=np.fromfile(tmp/'contacts.bin',dtype='f8').reshape(-1,len(COLUMNS))
    retained=raw[raw[:,3]>THRESHOLD]
    log=np.fromfile(tmp/'rows.bin',dtype=arm.HEADER)
    clock,sats,impulse,power,peak_tau=np.loadtxt(tmp/'checks.txt')
    assert len(log)==14000 and abs(clock-28)<1e-6
    assert np.isfinite(raw).all() and np.isfinite(log['vel']).all()
    assert impulse<1e-9 and power<1e-6
    assert np.max(log['ncon'])==0
    np.testing.assert_array_equal(log['q'][0],original[0,:23])
    np.testing.assert_array_equal(log['vel'][0],original[0,23:41])
    np.testing.assert_allclose(log['time'],np.arange(14000)/500,atol=1e-9)
    cue=np.array([e['t'] for e in score])
    matched=np.zeros(len(retained),dtype=bool)
    records=[];all_events=[];missing=[];spreads=[];groups=[]
    for i,e in enumerate(score):
        times=[]
        for j,h in enumerate(HANDS):
            if not e[h]:continue
            name='kick' if h=='kick' else e[h]
            mask=(retained[:,1]==j)&(retained[:,2]==VOICES.index(name))&(abs(retained[:,0]-cue[i])<=MATCH)
            matched[mask]=True
            row=dict(group=i+1,hand=h,instrument=name,cueS=float(cue[i]))
            if not mask.any():missing.append(row);continue
            row.update(describe(retained[mask],hz))
            row['cueErrorMs']=(row['timeS']-cue[i])*1000
            row['refErrorMs']=(row['timeS']-cue[i]-goal[i,j,1])*1000
            row['speedErrorMS']=float(row['speedMS']-goal[i,j,2])
            axes=[0,1] if h=='kick' else [0,2]
            dx=np.array(row['xyz'])[axes]-goal[i,j,3:][axes]
            row['impactPositionErrorMm']=float(1000*np.linalg.norm(dx))
            records.append(row)
            times.append(row['timeS'])
        spread=(max(times)-min(times))*1000 if len(times)>1 else None
        if spread is not None:spreads.append(spread)
        groups.append(dict(id=i+1,cueS=e['t'],matched=len(times),spreadMs=spread))
    extra=[]
    other=retained[~matched]
    for j,hand in enumerate(HANDS):
        for k,name in enumerate(VOICES):
            wrong=other[(other[:,1]==j)&(other[:,2]==k)]
            for group in blocks(wrong,hz,20.):
                extra.append(dict(hand=hand,instrument=name,**describe(group,hz)))
    tip_error=np.linalg.norm(log['position']-original[:,59:].reshape(-1,3,3),axis=-1)*1000
    repeat={str(gap):sum(e['returnCounts'][str(gap)] for e in records) for gap in (.5,1,2,5,10)}
    summary=dict(durationS=float(clock),solverHz=hz,solverSteps=28*hz,
            references=len(log),controlHz=500,releaseHz=4000,commandLimitHz=4000,releaseParameters=SETTINGS,resets=0,activeDof=18,controlOmega=OMEGA,
            trackingRmsMm=float(np.sqrt(np.mean(tip_error**2))),trackingMm=stats(tip_error.ravel()),
            maxReturnedNm=float(peak_tau),saturationCount=int(sats),saturationFraction=float(sats/(252000*8)),
            maxPowerResidualW=float(power),maxImpulseResidualNms=float(impulse),
            intended=len(records)+len(missing),matched=len(records),missed=len(missing),
            extraPairs=len(extra),extraRecontactCounts=repeat,
            pairsWithRecontact2ms=sum(bool(h['recontacts']) for h in records),
            rawLoadSegments=sum(h['rawSegments'] for h in records),
            spreadMs=stats(spreads),multiple=len(spreads),
            within1ms=sum(v<=1 for v in spreads),within2ms=sum(v<=2 for v in spreads),
            within5ms=sum(v<=5 for v in spreads),
            absoluteCueMs=stats([abs(e['cueErrorMs']) for e in records]),
            absoluteReferenceMs=stats([abs(e['refErrorMs']) for e in records]),
            absoluteSpeedMS=stats([abs(e['speedErrorMS']) for e in records]),
            pointErrorMm=stats([e['impactPositionErrorMm'] for e in records]),
            sourceSha256=hashlib.sha256(original.tobytes()).hexdigest())
    return dict(summary=summary,events=records,missing=missing,extra=extra,groups=groups),log,raw


