"""Export PhysX positions, orientations and independently auditable contact times."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent


def summary(rows):
    f = rows[:, 1]
    start = np.flatnonzero(rows[:, 20] > 0)[0]
    released = start+np.flatnonzero(rows[start:, 20] == 0)[0]
    impacts = np.flatnonzero((rows[:, 16] > 1.e-6) & (rows[:, 20] == 0))
    if not len(impacts):
        lips = np.flatnonzero(rows[:, 17] > 1.e-8)
        return dict(hz=round(1/np.min(np.diff(rows[:,2]))), contact_frame=None,
                    lip_first_frame=round(float(f[lips[0]]), 5) if len(lips) else None,
                    lip_contact_steps=len(lips), final_xyz_mm=np.round(rows[-1,3:6]*1000,4).tolist(),
                    sleeping=bool(rows[-1,21]))
    impact = impacts[0]
    speeds = np.linalg.norm(rows[:, 10:13], axis=1)
    spins = np.linalg.norm(rows[:, 13:16], axis=1)
    moving = np.flatnonzero((speeds > .010) | (spins > .25))
    rest = max(impact, moving[-1]+1)
    assert rest < len(rows)-1
    rebound = impact + np.argmax(rows[impact:rest+1, 4])
    angles = Rotation.from_quat(rows[-1, 6:10]).as_euler("xyz", degrees=True)
    dt = rows[impact, 2] - rows[impact-1, 2]
    return dict(
        hz=round(1/dt),
        release_frame=round(float(f[released]), 5),
        contact_frame=round(float(f[impact]), 5),
        fall_ms=round(float((rows[impact,2] - rows[released,2])*1000), 3),
        vertical_speed_before_mps=round(float(rows[impact-1,11]), 5),
        vertical_speed_after_mps=round(float(rows[impact,11]), 5),
        first_step_impulse_Ns=round(float(rows[impact,16]), 7),
        peak_contact_overlap_mm=round(float(-rows[:,19].min()*1000), 5),
        lip_contact_steps=int((rows[:,17] > 1.e-8).sum()),
        rise_after_contact_mm=round(float((rows[rebound,4] - rows[impact,4])*1000), 4),
        apex_frame=round(float(f[rebound]), 5) if rebound != impact else None,
        rest_frame=round(float(f[rest]), 5),
        final_xyz_mm=np.round(rows[-1,3:6]*1000, 4).tolist(),
        final_angles_xyz_deg=np.round(angles, 4).tolist(),
        sleeping=bool(rows[-1,21])
    )


def sample(rows, key):
    start, count = (0,523) if key == "bag" else (2528,278)
    hz=round(1/(rows[1,2]-rows[0,2]))
    assert hz%30==0 and np.allclose(np.diff(rows[:,2]),1/hz)
    grab=rows[::hz//30]
    assert np.array_equal(grab[:,1],np.arange(start,start+count))
    data=grab[:,3:10].copy()
    if key=="bag":
        # Renderer pivot is on the bottle foot, 38 mm below the local origin.
        data[:,:3] += Rotation.from_quat(data[:,3:7]).apply([0.,-.038,0.])
    return data.tolist()


def read(name):
    table = np.loadtxt(name, delimiter=",", skiprows=1)
    assert table.shape[1] == 27 and np.all(np.isfinite(table))
    parts = {key:table[table[:,0]==n] for key,n in (("bag",1),("zip",9))}
    for rows in parts.values():
        assert np.all(np.diff(rows[:,1])>0) and np.all(np.diff(rows[:,2])>0)
        assert np.allclose(np.linalg.norm(rows[:,6:10],axis=1),1,atol=2.e-6)
    return parts


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("trace", type=Path, nargs="?", default=HERE/"trace.csv")
    parser.add_argument("checks", type=Path, nargs="*")
    args = parser.parse_args()
    stats = {}
    for path in [args.trace] + args.checks:
        parts = read(path)
        stats[path.stem] = {key:summary(rows) for key,rows in parts.items()}
        if path == args.trace:
            data = {key:sample(rows,key) for key,rows in parts.items()}
            data['vialGrip']=parts['bag'][::48,22:27].tolist()
            jaw=np.loadtxt(HERE/"chosen.txt")
            for key,n in (("bag",1),("zip",9)): data[key+"Jaw"]=jaw[jaw[:,0]==n,2:6].tolist()
            (HERE/"tracks.json").write_text(json.dumps(data,separators=(",",":"))+"\n")
    result = json.dumps(stats,indent=2, allow_nan=False)
    (HERE/"events.json").write_text(result+"\n")
    print(json.dumps(stats[args.trace.stem],indent=2))
