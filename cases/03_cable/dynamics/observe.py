"""Read the two marker plots only. Don't examine the source error display."""
import json,hashlib,sys
from pathlib import Path
import numpy as np
import cv2
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT))
from cable_track import markers,reconstruct,constrain,cuts

def recover(video):
    v=cv2.VideoCapture(str(video))
    plots=[]
    while True:
        ok,im=v.read()
        if not ok:break
        # Crop away everything to the right of the two position plots.
        pos=im[:,:639]
        plots.append((markers(pos,396,484,210,169),markers(pos,76,493,167,131)))
    assert len(plots)==cuts[-1]
    def world(w):
        x,y,z=np.moveaxis(w,2,0)
        return np.stack([195-.565*(x+290)+.825*(z-88),y-60,-95-.825*(x+290)-.565*(z-88)],axis=2)
    unconstrained=[]
    measured=[]
    for a,b in zip(cuts,cuts[1:]):
        w=reconstruct(plots[a:b])
        unconstrained.append(world(w))
        measured.append(world(constrain(w.copy())).round(1))
    measured=np.vstack(measured)
    raw=np.vstack(unconstrained)
    legacy=np.array(json.loads((ROOT/'cable.json').read_text())['frames'])[:,:30].reshape(-1,10,3)
    print('maximum discrepancy',np.max(abs(measured-legacy)))
    print('raw difference',np.percentile(np.linalg.norm(raw-measured,axis=-1),[0,50,95,99,100]))
    print('raw lengths',np.round(np.percentile(np.linalg.norm(np.diff(raw,axis=1),axis=-1),[1,50,99],axis=0),1))
    assert np.max(abs(measured-legacy))<1.e-7
    np.savez_compressed(HERE/'reference.npz',ref=measured,plots=raw,cuts=cuts)
    record=dict(plot_rects_xywh=[[396,484,210,169],[76,493,167,131]],
        input_observation='cable.json',used_error_panel=False,
        recovered_vs_legacy_max_mm=float(np.max(abs(measured-legacy))),
        recovered_vs_legacy_rms_mm=float(np.sqrt(np.mean(np.sum((measured-legacy)**2,axis=-1)))),
        legacy_hash=hashlib.sha256((ROOT/'cable.json').read_bytes()).hexdigest())
    (HERE/'source_check.json').write_text(json.dumps(record,indent=2)+'\n')
if __name__=='__main__': recover(sys.argv[1])
