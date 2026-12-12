"""Independent post-run measurements. The report is never read by the solver."""
from pathlib import Path
import hashlib,json
import numpy as np
from scipy.io import wavfile
from extract import curve
from perform import motion
from signals import audio
H=Path(__file__).resolve().parent
C=H/'coupled'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
src=np.load(C/'simulation.npz')
sig=json.loads((H/'signals.json').read_text())
rec=json.loads((C/'validation.json').read_text())
ev=next(e for e in rec['events'] if e['group']==1 and e['hand']=='L')
np.testing.assert_array_equal(motion(src['frames']),json.loads((C/'motion.json').read_text())['frames'])
control=src['trajectory']
np.testing.assert_array_equal(control[::25,:23],src['frames'][::3])
steps,c=src['steps'],src['contactData']
idx=(c[:,0]==1)&(c[:,1]==1)
first=int(steps[idx][0])
index=steps[idx]-first+1920
valid=(index>=0)&(index<23040)
f=np.zeros(23040)
f[index[valid]]=c[idx,2][valid]
np.testing.assert_array_equal(f,sig['force'])
probe=np.load(C/'probe.npz')
sensor=probe['hand']
i=np.searchsorted(sensor[:,0],first/192000-.095)
np.testing.assert_array_equal(sig['loads'],sensor[i:i+5760,4:])
np.testing.assert_array_equal(sig['curves'],sensor[i:i+5760,2:4].T)
sr,pcm=wavfile.read(C/'room.wav')
assert rec['audio']['pcmSha256']==hashlib.sha256(pcm.tobytes()).hexdigest()
derived={}
audio(derived)
assert derived['wave']==sig['wave'] and derived['spectro']==sig['spectro']
firstNonzero=int(np.flatnonzero(pcm.any(1))[0])
assert firstNonzero/sr>=min(e['timeS'] for e in rec['events'])
target=np.loadtxt(H/'reference_force.csv',delimiter=',')
x,y=target.T
def metrics(v):
 return dict(rmseN=float(np.mean((v-y)**2)**.5),peakN=float(v.max()),mean5to6msN=float(v[(x>=5)&(x<=6)].mean()))
meas=curve(H/'02.mp4')[0][:,1]
out=dict(simulationHz=192000,frames=len(src['frames']),firstPcmAtS=firstNonzero/sr,firstContactS=ev['timeS'],
         impulseNs=f.sum()/192000,peakN=float(f.max()),durationMs=float(np.ptp(np.flatnonzero(f)))/192,
         referenceImpulseNs=float(np.sum(np.diff(x)*(y[:-1]+y[1:]))*.0005),
         rawProfile=metrics(np.interp(x,np.arange(23040)/192-10,f)),encodedProfile=metrics(meas),
         movieSha256=sha(H/'02.mp4'),wavSha256=sha(C/'room.wav'),
         chartDataSha256=sha(H/'signals.json'),signedStateSha256=sha(C/'simulation.npz'),
         matched=rec['summary']['matched'],missed=rec['summary']['missed'],extraPairs=rec['summary']['extraPairs'],
         exactChecks=['all 1680 world poses','force at all 23040 samples','hand and wrist reactions','four pad spring forces',
                      'pressure PCM','waveform','spectrogram'])
# Preserve the prior 48 non-hat strikes. Validate all eleven hi-hat
# strokes against independently read first visible frames, not the score count.
att=c[:,1]==3
hatSteps=steps[att & (c[:,2]>0)]
groups=np.split(hatSteps,np.flatnonzero(np.diff(hatSteps)>.02*192000)+1)
expected=[1165,1179,1194,1211,1225,1241,1255,1271,1286,1303,1317]
starts=[int(x[0]) for x in groups]
out['hatStartS']=[t/192000 for t in starts]
out['hatResponseFrames']=[(t+3199)//3200 for t in starts]
assert out['hatResponseFrames']==expected,out['hatResponseFrames']
assert len([x for x in rec['events'] if x['instrument']!='hat'])==48
assert out['matched']==48+len(expected) and out['missed']==out['extraPairs']==0
(H/'evidence').mkdir(exist_ok=True)
(H/'acceptance.json').write_text(json.dumps(out,indent=2)+'\n')
np.savetxt(H/'evidence/force.csv',np.c_[target,np.interp(x,np.arange(23040)/192-10,f),meas],
           header='timeMs,referenceVideoN,simN,encodedN',delimiter=',',comments='',fmt='%.7g')
print(json.dumps(out,indent=2))
