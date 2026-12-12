"""Validate all current samples against this experiment, including raw modal coordinates."""
from signals import *
from transfer import radiation_mode,_phase
import hashlib
sig=json.loads((HERE/'signals.json').read_text())
q=np.load(P/'probe.npz')
d=np.load(P/'simulation.npz')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
accept=json.loads((HERE/'acceptance.json').read_text())
for label,file in [('movie',HERE/'02.mp4'),('wav',P/'room.wav'),('chartData',HERE/'signals.json'),('signedState',P/'simulation.npz')]:
    assert digest(file)==accept[label+'Sha256']
assert (P/'room.wav').read_bytes()==(P/'continuous.wav').read_bytes()
assert accept['hatResponseFrames']==[1165,1179,1194,1211,1225,1241,1255,1271,1286,1303,1317]
assert accept['matched']==59 and accept['extraPairs']==0 and accept['missed']==0
s=d['steps'];c=d['contactData'];active=(c[:,1]==0)&(c[:,2]>0)
hits=np.split(s[active],np.flatnonzero(np.diff(s[active])!=1)+1)
assert len(hits)==12 and all(len(x)>1 for x in hits)
assert all(np.diff([x[0] for x in hits])>192000*.45)
f=np.asarray(sig['force'])
assert np.max(np.abs(f[2880:3072]))==0
a={}
fields(a,q);contact(a,q,d)
for k in a:assert a[k]==sig[k],k
b=ins.instrument('ride')
j=radiation_mode(b)
phase,info=_phase(b,j,q)
np.testing.assert_array_equal(sig['pressurePhase'],phase)
assert np.isclose(sig['pressureHz'],b['f'][j])
assert (P/'room.wav').stat().st_size==44+48000*28*4
assert json.loads((P/'intervention.json').read_text())['sameBeforeFirstContact']
sync=json.loads((HERE/'evidence/audio.json').read_text())
assert all(y['lagSamples']==0 for y in sync.values())
report=dict(rideContacts=len(hits),rideWindowsS=[[x[0]/192000,x[-1]/192000] for x in hits],
    strokePeakN=float(f.max()),pressureProbe=info,checks=list(a),matched=accept['matched'],
    movieSha256=digest(HERE/'02.mp4'),rawModalProbeSha256=digest(P/'probe.npz'),audio=sync)
(HERE/'evidence/ride-audit.json').write_text(json.dumps(report,indent=2)+'\n')
print('OK',len(hits),'uninterrupted ride contacts,',accept['matched'],'total planned strikes')
