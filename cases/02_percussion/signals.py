"""Physical observables of a single integration. No external display references."""
import base64,json,sys,subprocess,tempfile,hashlib
from pathlib import Path
import numpy as np
from scipy.io.wavfile import read
from scipy import signal
HERE=Path(__file__).resolve().parent
P=HERE/'coupled'
import instruments as ins
params=json.loads((HERE/'selected.json').read_text())
g=ins.DRUMS['snare']
ins.DRUMS['snare']=(*g[:6],params['snareArealDensity'],params['snareDecayBase'])
import ride
ride.calibrate()
def pack(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode('ascii')
def uint(a):return pack(np.rint(np.clip(a,0,1)*255).astype('u1'))
def sint(a):return pack(np.rint(np.clip(a,-1,1)*127).astype('i1'))
from transfer import pressure
def audio(out):
    sr,w=read(P/'room.wav')
    assert sr==48000 and len(w)==28*sr
    assert hashlib.sha256(w.tobytes()).hexdigest()==json.loads((P/'validation.json').read_text())['audio']['pcmSha256']
    w=w.astype('f8').mean(1)/32768
    out['wave']=np.abs(w.reshape(960,-1)).max(1).tolist()
    f,t,z=signal.stft(w,sr,nperseg=2048,noverlap=1598)
    x=np.stack([np.interp(np.linspace(0,28,920),t,row.max(0)) for row in np.array_split(abs(z[:428])[::-1],120)])
    out['spectro']=uint((20*np.log10(x+1.e-12)+106.)/106.)
def envelope(b,shape,state):
    # Discrete oscillator q' = v, v' = -omega^2 q - 2 gamma v.
    # v is the staggered velocity of the kick-drift integrator. Recover
    # the quadrature from q[t-1] and q[t] at the SAME measured instant.
    # No temporal filtering, phase alignment or reference amplitudes.
    n=len(shape)
    q,v=state[:,0,:n],state[:,1,:n]
    dt=1/192000
    gamma=b['damping'][:n]
    rho=np.sqrt(1.-2*gamma*dt)
    c=(1+rho**2-4*np.sin(np.pi*b['f'][:n]*dt)**2)/(2*rho)
    u=(rho*(q-dt*v)-c*q)/np.sqrt(1.-c*c)
    return np.sqrt((q*q+u*u)@(shape*shape))
def fields(out,probe):
    nr,na=24,64
    r=np.repeat(np.linspace(0,1,nr),na)
    a=np.tile(np.arange(na)*2*np.pi/na,nr)
    out.update(nr=nr,na=na,fields={},peaks={},signed={},modes=[],scales={})
    modal=probe['modal'].astype('f8')
    coords=probe['modes']
    idx=np.arange(210)+int(round((2.8465-int(probe['modeStart'])/192000)*24000))
    for j,name in enumerate(['ride','snare','floor','hat','kick']):
        b=ins.instrument(name)
        shape=ins.plate_shape(b['geom'],r,a) if b['plate'] else ins.membrane(r,a)
        m=len(shape)
        delta=modal[:,j,0,:m]@shape
        peak=abs(delta).max(1)
        ids=np.flatnonzero(peak>0)
        out['signed'][name]=[ids.tolist(),peak[ids].tolist(),sint(delta[ids]/peak[ids,None])]
        disp=envelope(b,shape,modal[660:1440,j])*1000
        peaks=disp.max(1)
        out['peaks'][name]=peaks.tolist()
        out['fields'][name]=uint(disp/np.maximum(peaks[:,None],1e-28))
        out['scales'][name]=float(np.ceil(max(.01,peaks.max())*10)/10)
        print(name,'mm',peak.max()*1000,'vibration panel',peaks.max())
        if j<2:
            block=[]
            for k in ([0,5] if j==1 else [int(np.argmin(abs(b['f']-target))) for target in (366.3,1204.8)]):
                v=coords[idx,j,k].astype(float)
                block.append([float(b['f'][k]),sint(shape[k]/abs(shape[k]).max()),(v/abs(v).max()).tolist()])
            out['modes'][0:0]=block
def contact(out,probe,src):
    steps=src['steps']
    c=src['contactData']
    ids=(c[:,1]==1)&(c[:,0]==1)
    first=int(steps[ids][0])
    start=first-1920
    seen=ids&(steps>=start)&(steps<start+23040)
    f=np.zeros(23040)
    f[steps[seen]-start]=c[seen,2]
    out.update(startMs=-10.,force=f.tolist())
    h=probe['hand']
    i=np.searchsorted(h[:,0],first/192000-.095)
    # Exact 24 kHz sensor samples in the same 240 ms window.
    h=h[i:i+5760]
    assert len(h)==5760
    out.update(curves=h[:,2:4].T.tolist(),loads=h[:,4:].tolist())
    # Instantaneous signed surface displacement. No Hilbert envelope or smoothing.
    # Inspect the latter part of the contact and its release at 1:100.
    # The full 120 ms curve still includes all samples, including the attack.
    axes=np.linspace(45.2,85.4,240)*192
    out['cursor']=((axes/192)/120).tolist()
    ix=np.rint((start+axes-int(probe['slowStart']))/8).astype(int)
    r=np.repeat(np.linspace(0,1,24),64)
    a=np.tile(np.arange(64)*2*np.pi/64,24)
    s=probe['slow'][ix,:64]@ins.membrane(r,a)
    out['slowPeak']=float(abs(s).max()*1000)
    out['slow']=sint(s/abs(s).max())
    print('loads N',h.max(0),'contact N',f.max(),'impulse Ns',f.sum()/192000)
if __name__=='__main__':
    out={}
    probe=np.load(P/'probe.npz')
    contact(out,probe,np.load(P/'simulation.npz'))
    fields(out,probe)
    audio(out)
    pressure(out,probe)
    (HERE/'signals.json').write_text(json.dumps(out,allow_nan=False,separators=(',',':')))
