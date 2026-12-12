"""Geometry, mode shapes, mass integrals, and two-ear radiation.

Numeric units are metres, kg, seconds. Model parameters are estimates.
"""
from functools import lru_cache
from math import pi
import numpy as np
from scipy.special import jn_zeros, jv

N, HEAD, SHELL = 144, 64, 16
SITES, WIRES, CONTACT_MODES = 7, 20, 24
RHO, C = 1.2, 343.
# Radius, depth, vertical location of striking surface, surface center,
# isolated fundamental, bottom tuning ratio, upper areal density, decay.
DRUMS = {
    'snare':(.163,.126,.679,(0.,-.003),162.,1.52,.39,6.7),
    'kick': (.293,.430,.313,(0.,.217),52.,1.20,.53,5.9),
    'floor':(.184,.337,.692,(-.475,-.069),107.,1.12,.42,4.8),
}
PLATES = {'ride':(.213,.974,(-.508,.207),.00130),
          'hat': (.174,.849,(.498,.018),.00111)}
# Effective striker mass, contact stiffness (Hertz), loss, grip stiffness and drag.
TIPS = dict(snare=(.012,2.9e7,.078,360.,.49),
            kick=(.043,2.5e6,.125,910.,1.14),
            floor=(.012,2.3e7,.086,360.,.49),
            ride=(.010,1.5e8,.058,400.,.55),
            hat=(.010,1.45e8,.078,400.,.55))
# Receiver locations in scene coordinates.
EARS=np.array([[-.093,1.40,1.50],[.093,1.40,1.50]])


@lru_cache(maxsize=8)
def polar(nr,na):
    # Equal-area sampling in a disk.
    return np.repeat(np.sqrt((np.arange(nr)+.5)/nr),na), np.tile(2*pi*np.arange(na)/na,nr)


@lru_cache(maxsize=1)
def membrane_modes():
    rows=[]
    for m in range(18):
        for n,z in enumerate(jn_zeros(m,9)):
            for s in range(1+(m!=0)):
                rows.append((z,m,n,s))
    roots,harm,order,polarization=np.array(sorted(rows)[:HEAD]).T
    # Normalize shapes by the maximum over radius for each m,n.
    mx=np.abs(jv(harm[:,None], roots[:,None]*np.linspace(0,1,384))).max(axis=1)
    return roots,harm,order,polarization,mx


def membrane(r,a):
    roots,harm,order,polarization,mx=membrane_modes()
    rr,rev=np.unique(np.atleast_1d(r),return_inverse=True)
    radial=jv(harm[:,None],roots[:,None]*rr)/mx[:,None]
    azimuth=harm[:,None]*np.atleast_1d(a)+polarization[:,None]*pi/2
    return radial[:,rev.ravel()]*np.cos(azimuth)


def plate_modes(R,h):
    # Thin bronze plate dispersion omega=sqrt(D/(rho*h))*k^2.
    # A fitted annular basis approximates a bolted bell with a free rim.
    E,rho,nu=1.06e11,8700.,.34
    rigidity=E*h**3/(12*(1-nu**2))
    coeff=np.sqrt(rigidity/(rho*h))/(2*pi*R**2)
    pool=[]
    for n in range(25):
        for m in range(46):
            for s in range(1+(m!=0)):
                k2=((n+.58)*pi)**2+(m*1.13)**2
                f=coeff*k2+(.7*m**2+29)*np.exp(-n*.68)
                f*=1+.011*np.sin(4.35*m+8.47*n+1.72*s)
                if 66<f<15700:pool.append((f,n,m,s))
    # Preserve slow flexure and spread the remaining budget up to 15.7 kHz.
    pool=np.array(sorted(pool))
    ids=np.r_[np.arange(25),np.round(np.linspace(25,len(pool)-1,N-25)).astype(int)]
    f,n,m,s=pool[ids].T
    return f,n,m,s


def plate_shape(desc,r,a):
    f,n,m,s=desc
    r,a=np.atleast_1d(r),np.atleast_1d(a)
    b=np.sin(pi*(n[:,None]+.5)*r)
    return b*(1-np.exp(-24*r))*np.cos(m[:,None]*a+s[:,None]*pi/2)


def world_disk(c,R,r,a,bass=False):
    x=R*r*np.cos(a);z=R*r*np.sin(a)
    if bass:return np.array(c)+np.c_[x,z,0*x]
    return np.array(c)+np.c_[x,0*x,z]


def transfer(c,points,phi,freq,area,scale=1.,bass=False,plate=False,ears=EARS):
    """Retarded Rayleigh quadrature reduced to complex gains near each mode.
    The bulk propagation delay is added to the time-domain output separately.
    Sign and normal use the modal axis. Units of these gains are Pa/(m/s^2).
    """
    out=[]
    c=np.asarray(c)
    for ear in ears:
        d0=np.linalg.norm(ear-c)
        path=np.linalg.norm(ear-points,axis=1)
        # Dipole-like two-sided plate radiation. Drum skins use a baffled piston.
        direct=((ear-points)[:,2 if bass else 1]/path) if plate else 1.
        phase=(-2j*pi/C)*freq[:,None]*(path-d0)
        integral=np.sum(phi*direct*np.exp(phase)/path,axis=1)*(area/len(path))
        out.append(integral*scale*RHO/(2*pi))
    return np.array(out).T


def wires(R):
    # Slightly uneven independent strings, 7 movable sites, fixed ends.
    result=[]
    for j in range(WIRES):
        y=(j-9.5)*.00435
        half=np.sqrt((R*.967)**2-y*y)
        x=np.linspace(-half,half,SITES+2)[1:-1]
        dx=2*half/(SITES+1)
        r=np.hypot(x,y)/R
        phi=membrane(r,np.arctan2(y,x))[:CONTACT_MODES]
        mass=(.00248+.00035*np.cos(2.27*j))*dx
        tension=16.5+3.3*np.sin(2.52*j)
        for s in range(SITES):
            gap=1e-6*(74+39*np.cos(j*1.48)+14*np.sin(s*3.32+1.27*j))
            # A high-frequency compliance at each winding approximates the
            # local flexure omitted by the coarse transverse string.
            cm=8.7e-6
            cf=3000.+6500.*((.7623*j+.31416*s+.0893*s*j)%1.)
            result.append([mass,tension/dx,2*mass*12.,gap,18100.+1300*np.sin(1.17*j+s),
                           .112,dx*.00045,cm,cm*(2*pi*cf)**2,2*cm*132.,*phi[:,s]])
    return np.array(result)


@lru_cache(maxsize=8)
def instrument(name):
    if name in DRUMS:
        R,h,y,(cx,cz),fundamental,ratio,density,loss=DRUMS[name]
        center=np.array([cx,y,cz])
        area=pi*R**2
        bass=name=='kick'
        roots,harm,order,pol,mx=membrane_modes()
        r,a=polar(32,56)
        phi=membrane(r,a)
        # Tension modes J_m(k_mn*r) with small splitting of degenerate pairs.
        freq=fundamental*roots/roots[0]*(1+pol*.006)
        bottom=freq*ratio
        shell=np.geomspace(380,8900,SHELL)*(.75 if bass else 1.)
        f=np.r_[freq,bottom,shell]
        damping=np.r_[loss+freq*.013,loss+1+bottom*.014,15+shell*.008]
        area_mass=area*np.mean(phi**2,axis=1)
        air_loading=1.35*RHO*R/roots
        mass=np.r_[area_mass*(density+air_loading),
                   area_mass*(density*.78+air_loading),
                   np.linspace(.119,.031,SHELL)]
        # Broadband shell transfer through shared, conservative rank-one springs.
        stiffness=mass*(2*pi*f)**2
        ratio_s=.039+.061*np.exp(-harm**2)
        wa=np.zeros(N);wb=np.zeros(N)
        wa[:HEAD]=np.sqrt(stiffness[:HEAD]*ratio_s)
        wa[HEAD:HEAD*2]=np.sqrt(stiffness[HEAD:HEAD*2]*ratio_s)
        wb[:HEAD]=np.sqrt(stiffness[HEAD*2:][np.arange(HEAD)%SHELL]*.032)
        wb[HEAD:HEAD*2]=area*np.mean(phi,axis=1)
        # Effective cavity bulk modulus, with leakage factor for vents.
        airK=RHO*C*C/(area*h)*(.121 if bass else .227)
        stretch=56000 if bass else 133000
        coord=world_disk(center,R,r,a,bass)
        normal=np.array([0,0,-1.]) if bass else np.array([0,1.,0])
        rear=coord-h*normal
        # Opposite outward normals. Attenuate the head facing away.
        front_scale=-.49 if bass else -1.
        rear_scale=1. if bass else .42
        radiation=np.vstack([transfer(center,coord,phi,freq,area,front_scale,bass),
                             transfer(center,rear,phi,bottom,area,rear_scale,bass)])
        theta=np.linspace(0,2*pi,72,endpoint=False)
        shell_points=world_disk(center-h*normal*.5,R,np.ones(len(theta)),theta,bass)
        shell_shape=np.cos((np.arange(SHELL)[:,None]+1)*theta)
        radiation=np.vstack([radiation,transfer(center,shell_points,shell_shape,shell,
                                                2*pi*R*h,.32,bass)])
        wireGain=-RHO/(2*pi*np.linalg.norm(EARS-center,axis=1))*1.2
        return dict(f=f,mass=mass,damping=damping,wa=wa,wb=wb,radiation=radiation,
                    center=center,wireGain=wireGain,k=airK,beta=stretch,plate=False,
                    geom=None,wires=wires(R) if name=='snare' else None)
    R,y,(cx,cz),thickness=PLATES[name]
    center=np.array([cx,y,cz])
    geom=plate_modes(R,thickness)
    f,n,m,s=geom
    # Sampling density resolves all azimuthal and radial basis orders.
    r,a=polar(44,104)
    phi=plate_shape(geom,r,a)
    mass=8700*thickness*pi*R*R*np.mean(phi**2,axis=1)
    loss=(1.11 if name=='ride' else 10.8)+(.00034 if name=='ride' else .00106)*f
    coord=world_disk(center,R,r,a)
    coord[:,1]+=.006*(1-r)+.025*np.exp(-70*r*r)
    # Two local compliance coordinates linking all selected modes.
    wa=plate_shape(geom,.79,.56)[:,0]
    wb=plate_shape(geom,.91,-.86)[:,0]
    # Hammered irregularity breaks axial cancellation. Use deterministic
    # local radiation weights, without feeding sound or noise to the system.
    scatter=1+.37*np.sin(51*np.sin(a)*r+27*np.cos(3*a)*r)+.27*np.cos(97*r*np.sin(4*a))
    rad=transfer(center,coord,phi*scatter,f,pi*R*R,1.,plate=True)
    # Time-aligned, close overhead microphones contribute the near field,
    # where complex angular modes would otherwise nearly cancel.
    spot=center+np.array([[-.046,.103,-.134],[.093,.123,-.102]])
    rad+=.088*transfer(center,coord,phi*scatter,f,pi*R*R,1.,plate=True,ears=spot)
    return dict(f=f,mass=mass,damping=loss,wa=wa,wb=wb,radiation=rad,center=center,
                wireGain=(0.,0.),k=3700.,beta=1150.,plate=True,geom=geom,wires=None)


def projection(name,hit):
    # Impact location follows the 3D stick targets, relative to each center.
    points=dict(ride=(.085,-.136),hat=(-.071,-.061),floor=(.010,-.015),kick=(-.132,.025))
    x,z=(.046,.004) if hit['hand']=='L' else (-.039,.006)
    if name!='snare':x,z=points[name]
    # Dynamic rollouts override the legacy nominal contact locations. The
    # second tangent coordinate lies along Y on the kick and Z otherwise.
    if 'localM' in hit:x,z=hit['localM']
    # Optional perturbation used by controlled position tests.
    x+=hit.get('xOffset',0.)
    z+=hit.get('zOffset',0.)
    R=(PLATES if name in PLATES else DRUMS)[name][0]
    r,a=np.hypot(x,z)/R,np.arctan2(z,x)
    if r>=1:raise ValueError('strike lies outside surface')
    if name in PLATES:return plate_shape(instrument(name)['geom'],r,a)[:,0]
    return np.r_[membrane(r,a)[:,0],np.zeros(N-HEAD)]
