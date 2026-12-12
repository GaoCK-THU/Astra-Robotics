"""Check workcell telemetry and the samples consumed by each viewport."""
import csv, json, sys
import numpy as np
from pathlib import Path

HERE = Path(__file__).resolve().parent


def check():
    data = json.loads((Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "active.json").read_text())
    assert set(data) == {"40", "50", "51", "60", "70", "71"}
    seated=np.array(data['60']['stats'])[:,5]
    first=float(data["60"]["stats"][-1][10])
    assert (seated[-60:]==48).all()
    assert data['40']['stats'][-1][0]==3
    cloth=[data[i]['stats'][-1][1] for i in ['50','51']]
    hose=[data[i]['stats'][-1][9] for i in ['70','71']]
    assert all(data[i]['stats'][-1][7]==2 for i in ['70','71'])
    for key,d in data.items():
        series=np.asarray(d["stats"])
        stride=d["stride"]
        assert np.allclose(series[:,8],np.arange(len(series))/120.,rtol=0,atol=1e-12)
        assert np.isfinite(series).all()
        frames=np.asarray(d["x"])
        assert len(frames)==len(series[::stride])
        if key=="40":
            assert np.allclose(frames[:,0],series[::stride,12:15])
            assert np.allclose(frames[:,-1],series[::stride,15:18])
        if key=="60":
            points=frames[:,:48,:]
            arc=np.linalg.norm(points-np.roll(points,-1,axis=1),axis=2).sum(1)
            raw_stretch=100*(arc/(.041*96*np.sin(np.pi/48))-1)
            assert np.max(abs(raw_stretch-series[::stride,9]))<1e-10
            assert np.all(frames[:,48,1]==series[::stride,4])
        if key in ("70","71"):
            assert np.allclose(1000*(.098-frames[:,0,0]),series[::stride,0])
            assert (np.diff(series[:,9])>=0).all()
        for a in d["arms"]:
            assert len(a["frames"])==len(frames)
    print("O-ring seated at", first, "s, fabric coverage (%)", cloth, "hose gaps (mm)", hose)
    with (HERE/'signals.csv').open('w',newline='',encoding='utf-8') as fp:
        out=csv.writer(fp)
        out.writerow(['run','local_s',*[f's{i}' for i in range(18)]])
        for k,d in data.items():
            for j,v in enumerate(d['stats']):out.writerow([k,v[8],*v])


if __name__=='__main__':
    check()
