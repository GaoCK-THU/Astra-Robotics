"""Mounted ride, identified approximate free-edge modes, SI throughout."""
import numpy as np
from scipy.spatial.transform import Rotation
RADIUS=.245
XYZ=(-.576,1.00411,.243)
ANGLES=(-.12,-.062)
ORIENT=Rotation.from_euler('xz',ANGLES)
import instruments as ins
# A 60 Hz projection does not uniquely determine frequency. The dominant
# visible circumferential orders are m=2,3,5. Pick a monotonically increasing
# bending branch, using the onset phase and the 2nd view to reject aliases.
# order: (Hz, loss /s, equivalent rim mass kg, split Hz).
BOW={2:(23.412,.54,.221,.025),3:(43.196,.65,.110,.015),
     4:(69.,1.18,.275,.37),5:(89.594,.53,.124,.029)}
def calibrate():
    if getattr(ins,'_ride_laws',False):return
    ins.PLATES['ride']=(RADIUS,XYZ[1],(XYZ[0],XYZ[2]),.00130)
    standard=ins.plate_modes
    def modes(R,h):
        f,n,m,s=standard(R,h)
        if R==ins.PLATES['ride'][0]:
            # The generic bank drops low branches below its 66 Hz cutoff.
            # Reserve two slots for that doublet and one for the measured
            # near-1.21 kHz radiating mode of the same dispersion law.
            n[-2:]=0; m[-2:]=2; s[-2:]=[0,1]
            n[33],m[33],s[33]=5,4,0
            coeff=np.sqrt(1.06e11*h*h/(12*8700*(1-.34**2)))/(2*np.pi*R*R)
            freq=coeff*(((5+.58)*np.pi)**2+(4*1.13)**2)+(.7*4**2+29)*np.exp(-5*.68)
            f[33]=freq*(1+.011*np.sin(4.35*4+8.47*5))
            for order,(freq,decay,mass,split) in BOW.items():
                k=(n==0)&(m==order)
                f[k]=freq+split*(s[k]-.5)
        return f,n,m,s
    ins.plate_modes=modes
    ins.instrument.cache_clear()
    b=ins.instrument('ride')
    f,n,m,s=b['geom']
    # Mass normalized at the rim. Compact annular Ritz basis with effective
    # masses of a tapered bow. The nonlinear coupling is located inside the
    # bell, so the pure rim modes have weak participation there.
    for order,(freq,decay,mass,split) in BOW.items():
        k=(n==0)&(m==order)
        assert k.sum()==2
        b['mass'][k]=mass
        b['damping'][k]=decay
        b['wa'][k]*=.09
        b['wb'][k]*=.09
    # Rotate quadrature points and recompute both receivers. Static tilt
    # enters contact mechanics, rendering and propagation from a single rig.
    r,a=ins.polar(44,104)
    points=np.c_[RADIUS*r*np.cos(a),.006*(1-r)+.025*np.exp(-70*r*r),RADIUS*r*np.sin(a)]
    xyz=np.asarray(XYZ)+ORIENT.apply(points)
    normal=ORIENT.apply([0,1.,0])
    phi=ins.plate_shape(b['geom'],r,a)
    phi*=1+.37*np.sin(51*np.sin(a)*r+27*np.cos(3*a)*r)+.27*np.cos(97*r*np.sin(4*a))
    def transfer(ears):
        # Transform receiver coordinates into the local plate basis.
        return ins.transfer(np.zeros(3),points,phi,f,np.pi*RADIUS**2,plate=True,ears=ORIENT.inv().apply(ears-XYZ))
    b['radiation']=transfer(ins.EARS)+.088*transfer(XYZ+ORIENT.apply([[-.046,.103,-.134],[.093,.123,-.102]]))
    ins._ride_laws=True
