"""Phase-resolved two-sided transfer for a unit modal acceleration.

Call pressure(out, probe) after signals.py has registered the calibrated
instrument laws. No footage, reference measurements or WAV input is used.
"""
import base64
import numpy as np
import instruments as ins
import ride
ride.calibrate()

def _phase(b, k, probe):
    # live.cpp writes the previous step's acceleration before sample().
    # Read the final 10 ms directly, after release. For a damped mode
    # a(t)=A exp(-gamma*t) cos(theta(t)), the preceding sample supplies
    # the sine quadrature without an adjustable phase or a time fit.
    fs=48000.
    n=480
    history=np.asarray(probe['air'],dtype=float)
    a=history[-n:,k]
    prev=history[-n-1:-1,k]
    f=float(b['f'][k])
    if len(prev)!=n or not 0.<f<fs/2 or not np.any(a):
        raise ValueError('a resolved and excited ride mode is required')
    delta=2*np.pi*f/fs
    rho=np.exp(-float(b['damping'][k])/fs)
    u=(rho*prev-a*np.cos(delta))/np.sin(delta)
    amp=np.hypot(a,u)
    if not np.all(amp>0):raise ValueError('missing free response')
    phi=np.unwrap(np.arctan2(u,a))
    start=(int(probe['airStart'])+4*(len(history)-n)-1)/192000.
    # Evaluate 720 instants spanning the half-open 10 ms probe window.
    # Start each substep from the measured phase at its left endpoint.
    x=np.arange(720)*n/720
    idx=np.floor(x).astype(int)
    phase=phi[idx]+delta*(x-idx)
    info=dict(startS=start,durationS=n/fs,probeRateHz=fs,probeCount=n,
              phaseAtStartRad=float(phi[0]),measuredPhaseCycles=float((phi[-1]-phi[0])/(2*np.pi)),
              measuredModeAccelerationRmsMS2=float(np.mean(a*a)**.5),
              minQuadratureMS2=float(amp.min()),maxQuadratureMS2=float(amp.max()))
    return phase,info

def _section(b,k,axis,nx=184,ny=104,nr=120,na=256):
    # Same geometry, static surface scattering and two-sided Rayleigh
    # directivity as the plate radiation in instruments.py.
    # Positive y is upper air. Element area is projected onto the x-z disk.
    R=float(ins.PLATES['ride'][0])
    ka=2*np.pi*float(b['f'][k])/ins.C
    # Gauss-Legendre in radius. Pair angular midpoints symmetric about the
    # observation plane. Every source has nonzero transverse separation,
    # avoiding any artificial minimum-distance cutoff at the plate.
    u,weight=np.polynomial.legendre.leggauss(nr)
    r=np.repeat((u+1)*.5,na)
    a=np.tile((np.arange(na)+.5)*(np.pi/na),nr)
    area=R*R*r*np.repeat(weight*.5,na)*np.pi/na
    x=R*r*np.cos(a)
    z2=(R*r*np.sin(a))**2
    height=.006*(1-r)+.025*np.exp(-70*r*r)
    if not np.all(z2>0):raise ArithmeticError('invalid quadrature node')
    shape=np.zeros_like(r)
    for angle in [axis+a,axis-a]:
        phi=ins.plate_shape(tuple(np.asarray(v)[k:k+1] for v in b['geom']),r,angle)[0]
        scatter=1+.37*np.sin(51*np.sin(angle)*r+27*np.cos(3*angle)*r)+.27*np.cos(97*r*np.sin(4*angle))
        shape+=phi*scatter
    strength=ins.RHO/(2*np.pi)*area*shape
    # Pixel centres in the same physical window used for the plate outline.
    px=((np.arange(nx)+.5)/nx-.5)*1.03
    py=(.5-(np.arange(ny)+.5)/ny)*.58
    H=np.empty((ny,nx),dtype=complex)
    # Separate horizontal and vertical distances. Blocks bound working RAM.
    for i in range(0,nx,16):
        d2xz=(px[i:i+16,None]-x)**2+z2
        for j,y in enumerate(py):
            dy=y-height
            d2=d2xz+dy*dy
            kr=ka*np.sqrt(d2)
            # exp(+i omega t) convention, so the retarded phase is -k*d.
            h=strength*dy/d2
            H[j,i:i+16]=(h*np.cos(kr)).sum(1)-1j*(h*np.sin(kr)).sum(1)
    return H

def radiation_mode(b):
    # This is an actual retained circumferential branch of the solver.
    # Do not substitute a nearby frequency if an older basis is loaded.
    _,n,m,s=b['geom']
    ids=np.flatnonzero((n==5)&(m==4)&(s==0))
    if len(ids)!=1:raise ValueError('ride basis must retain n=5, m=4, s=0')
    return int(ids[0])

def pressure(out,probe):
    b=ins.instrument('ride')
    k=radiation_mode(b)
    freq=float(b['f'][k])
    _,n,m,s=(float(v[k]) for v in b['geom'])
    # With the real mode shape cos(m*theta + s*pi/2), theta=0 may be
    # a nodal cut. The vertical antinodal section has cos(...)=+1.
    axis=-(np.pi/2)*s/m if m else 0.
    phase,info=_phase(b,k,probe)
    H=_section(b,k,axis)
    # Pa per (m/s^2) -> mPa for a unit-amplitude acceleration, not a gain.
    mpa=H*1000.
    peak=float(np.max(np.abs(mpa)))
    if not (np.isfinite(peak) and peak>0):raise ValueError('invalid transfer')
    def packed(a):
        return base64.b64encode(np.ascontiguousarray(a,dtype='<f4').tobytes()).decode('ascii')
    ny,nx=mpa.shape
    info.update(modeIndex=k,radialOrder=n,angularOrder=m,polarization=s,
                azimuthRad=axis,unitAccelerationMS2=1.,units='mPa',
                widthM=1.03,heightM=.58,radiusM=float(ins.PLATES['ride'][0]),
                radialNodes=120,angularNodes=512)
    out.update(nx=nx,ny=ny,pressureHz=freq,pressureScale=peak,
               pressureRe=packed(mpa.real),pressureIm=packed(mpa.imag),
               pressurePhase=phase.tolist(),pressureMeta=info)
    print('Ride transfer Hz, mPa at 1 m/s^2, phase probe',freq,peak,info)
