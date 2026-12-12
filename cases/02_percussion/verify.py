"""Decode every frame for shot QA. No source pixels are exported or used for rendering."""
from pathlib import Path
import json,sys,hashlib,csv
import numpy as np
import cv2
H=Path(__file__).resolve().parent
(H/'evidence').mkdir(exist_ok=True)
dst=H/'02.mp4'
shots=[
    (0,'wide','Front three-quarter view'),
    (291,'pedal','Mallet and kick pedal'),
    (368,'front','Front view between cymbals'),
    (528,'chest','Wrists and torso'),
    (696,'wide','Full kit and vibration field'),
    (798,'reverse','Reverse wide view'),
    (918,'wide','Front three-quarter view'),
    (1032,'high','High angle on the kit'),
    (1173,'overhead','Overhead snare and hi-hat'),
    (1242,'high','Final alternating strokes'),
    (1440,'wide','Release and fade')
]
chapters=[0,240,480,690,960]
with (H/'shots.csv').open('w',encoding='utf-8-sig') as f:
    writer=csv.writer(f);writer.writerow(['startFrame','endFrameInclusive','startSeconds','camera','view'])
    for (i,name,desc),end in zip(shots,[a[0] for a in shots[1:]]+[1680]):
        writer.writerow([i,end-1,round(i/60,6),name,desc])
cams=json.loads((H/'cameras.json').read_text())
def trajectory(i):
    k=max(j for j,(start,_,_) in enumerate(shots) if start<=i)
    start,name,_=shots[k]
    stop=shots[k+1][0] if k+1<len(shots) else 1680
    eye,tgt,fov=cams[name]
    m={'wide':.010,'pedal':0,'front':-.027,'chest':.029,'reverse':-.029,'high':-.016,'overhead':0}[name]
    angle=m*((i-start)/(stop-start)-.5)
    x,y,z=np.array(eye)-tgt
    a,b=np.cos(angle),np.sin(angle)
    pos=tgt+np.array([a*x+b*z,y,-b*x+a*z])
    return [i,name,*pos.round(7),*np.round(tgt,7),round(fov,7),.52 if name=='overhead' else 0]
with (H/'camera_track.csv').open('w') as f:
    w=csv.writer(f);w.writerow('frame camera eyeX eyeY eyeZ targetX targetY targetZ fovDeg localRollRad'.split())
    for i in range(1680):w.writerow(trajectory(i))
def scan(file):
    cap=cv2.VideoCapture(str(file))
    assert tuple(int(cap.get(x)) for x in [3,4,5,7])==(1280,720,60,1680)
    prev=None
    metrics=[]
    for i in range(1680):
        ok,x=cap.read()
        assert ok
        y=cv2.resize(x,(320,180),interpolation=cv2.INTER_AREA)
        if prev is None:prev=y
        d=cv2.absdiff(y,prev)
        stats=[y[:,:192].mean(),y[:,192:].mean(),d[:,:192].mean(),d[:35,192:].mean(),y.mean()]
        metrics.append(stats);prev=y
    assert not cap.read()[0]
    cap.release()
    a=np.array(metrics)
    return a
b=scan(dst)
def peaks(m,j,n):
    return np.sort(np.argsort(-m[:1470,j])[:n]).tolist()
stats={'frames':1680,'fps':60,'size':[1280,720],'sha256':hashlib.sha256(dst.read_bytes()).hexdigest(),
       'leftTransitions':peaks(b,2,11),
       'rightCuts':peaks(b,3,4),
       'lastFrameMean':float(b[-1,4])}
assert stats['rightCuts']==chapters[1:],stats
assert stats['leftTransitions']==sorted([1194]+[t[0] for t in shots[1:]]),stats
np.savetxt(H/'evidence/timeline.csv',np.c_[np.arange(len(b)),b],fmt=['%d']+['%.4f']*5,delimiter=',',header='frame,sceneLeft,sceneRight,sceneLeftChange,sceneHeaderChange,sceneMean',comments='')
(H/'checks.json').write_text(json.dumps(stats,indent=2))
print(stats)

# Decoder priming and mux timing check against the synthesized source.
import subprocess,os,shutil
from scipy.io import wavfile
from scipy.signal import correlate
exe=os.getenv('FFMPEG') or shutil.which('ffmpeg')
if not exe:
    import imageio_ffmpeg
    exe=imageio_ffmpeg.get_ffmpeg_exe()
raw=subprocess.check_output([exe,'-v','error','-i',str(dst),'-f','f32le','-ac','2','-'])
a=np.frombuffer(raw,'<f4').reshape(-1,2)
fs,b=wavfile.read(H/'coupled/room.wav')
assert fs==48000
b=b.astype('f4')/32768
a=a[:len(b)]
r={}
for j in range(2):
    corr=correlate(a[:,j],b[:,j],mode='full',method='fft')
    r[['left','right'][j]]={'lagSamples':int(corr.argmax()+1-len(b)),'pearson':float(np.corrcoef(a[:,j],b[:,j])[0,1])}
assert all(t['lagSamples']==0 and t['pearson']>.99 for t in r.values())
(H/'evidence/audio.json').write_text(json.dumps(r,indent=2))
