"""Reproducible, reduced-order contact experiments for five manipulation clips.
All internal units are SI. No external simulation service is used.
"""
from pathlib import Path
import json
import argparse
import math
import numpy as np

HERE = Path(__file__).resolve().parent
with np.load(HERE/'controls.npz') as source:
    SOURCE = {name: source[name] for name in source.files}
GRAVITY = 9.81
OUTPUT_HZ = 30
DEFAULT = {
    1: ('pull_N', 7., 1.75),
    2: ('cup_z_mm', 0., 39.),
    3: ('cable_m', 1.07, .91),
    8: ('guide_z_mm', 0., 3.5),
    9: ('pull_N', 4., .70),
}


def ramp(t, start, end):
    a = min(1., max(0., (t-start)/(end-start)))
    return a*a*(3-2*a)


def driver(n, hz):
    start, end = SOURCE[f'interval_{n}']
    ts = np.arange(round((end-start)*hz))/hz + start
    assert hz % OUTPUT_HZ == 0
    axes = 1 if n in (3,8) else 2
    commands = np.empty((len(ts), axes, 3))
    for i in range(axes):
        f = SOURCE[f'drive_{n}_{i}']
        for k in range(3):
            commands[:, i, k] = np.interp(ts, f[:,0], f[:,k+1])
    return ts, commands


class History:
    def __init__(self, hz):
        self.stride = hz//OUTPUT_HZ
        self.values = {}

    def save(self, i, metric1, metric2, **extra):
        if i % self.stride:
            return
        extra['frame'] = [round((i//self.stride)/OUTPUT_HZ, 6), float(metric1), float(metric2)]
        for name, arr in extra.items():
            self.values.setdefault(name, []).append(np.array(arr, copy=True))

    def result(self, params, ok, summary):
        arrays = {key: np.array(records) for key, records in self.values.items()}
        if not all(np.isfinite(x).all() for x in arrays.values()):
            raise ValueError("Non-finite state encountered")
        out = dict(params=params, ok=bool(ok), summary=summary,
                   frames=np.round(arrays['frame'], 5).tolist())
        return out, arrays


class Rod:
    """Implicit mass, bending and stretch solve on a 3D centreline.
    Bending energy EI/(2*l^3) * sum |x[i+1]-2*x[i]+x[i-1]|^2.
    Stretch energy EA/(2*l) * sum (|x[i+1]-x[i]|-l)^2.
    Point contacts and prescribed grips add diagonal stiffness terms.
    """
    def __init__(self, x, length, mass, EA, EI, drag, dt, viscous):
        self.x = x.copy()
        self.v = np.zeros_like(x)
        self.n = n = len(x)
        self.l = length/(n-1)
        self.k = EA/self.l
        self.dt = dt
        self.mass = mass/n
        self.ids = np.arange(n*3)
        self.nonlin = np.zeros((n-1,3*n))
        self.diff=np.kron(np.diff(np.eye(n),axis=0),np.eye(3))
        self.rows = np.arange(n-1)[:,None]
        self.cols = 3*self.rows + np.arange(3)[None,:]
        B = np.diff(np.eye(n), axis=0, n=2)
        K = np.kron(B.T @ B * EI / self.l**3, np.eye(3))
        self.A = np.eye(3*n)*self.mass*(dt**-2 + drag/dt) + K*viscous/dt
        self.H = self.A + K

    def advance(self, target, stiff, force=None, iterations=3):
        dt, m = self.dt, self.mass
        x = self.x
        rhs = self.A @ x.ravel() + (m/dt)*self.v.ravel()
        rhs[1::3] -= m*GRAVITY
        if force is not None:
            rhs += force.ravel()
        rhs += (stiff*target).ravel()
        diag = stiff.ravel()
        q = x.copy()
        for j in range(iterations):
            edge = np.diff(q, axis=0)
            norm = np.maximum(np.linalg.norm(edge,axis=1),1.e-10)
            tangent = edge/norm[:,None]
            J = self.nonlin
            J[self.rows,self.cols] = -tangent
            J[self.rows,self.cols+3] = tangent
            # Include tensile prestress in the tangent; project negative
            # compression eigenvalues to zero to keep the step definite.
            w = np.minimum(1.,self.l/norm)
            H = self.H + self.k*(J.T @ (J*w[:,None]) + self.diff.T @ (self.diff*(1-w).repeat(3)[:,None]))
            H[self.ids,self.ids] += diag
            vec = rhs + self.k*self.l*J.sum(axis=0)
            q = np.linalg.solve(H, vec).reshape(-1,3)
        self.v = (q-x)/dt
        self.x = q
        return q

    def strain(self):
        return np.linalg.norm(np.diff(self.x,axis=0),axis=1)/self.l-1


def gantry(length, rate):
    hz = 240*rate
    ts, command = driver(3, hz)
    hist = History(hz)
    # Only the initial centreline is used as an initial condition.
    ref = SOURCE['initial_rod_mm']*[.001,-.001]
    origin = np.array([-.528, .766, .177])
    ref = np.concatenate([ref,np.zeros((*ref.shape[:-1],1))],axis=2)+origin
    x0 = ref[0].copy()
    x0[:,1] = origin[1] + (x0[:,1]-origin[1])*length/1.07
    rod = Rod(x0, length, mass=.115*length, EA=1700, EI=.015, drag=4.1, dt=1/hz, viscous=.008)
    pins = np.zeros_like(x0)
    targets = np.zeros_like(x0)
    pins[0] = pins[-1] = 8.e5
    pins[1,0] = pins[1,2] = pins[-2,0] = pins[-2,2] = 350.
    targets[:2] = origin
    high = 0.

    low = 2.
    for i in range(-hz, len(ts)):
        targets[-2:] = command[max(0,i),0]
        x = rod.advance(targets,pins)
        if i < 0:
            continue
        strain = max(0.,rod.strain().max())
        high = max(high,strain)
        low = min(low,x[:,1].min())
        sag = (origin[1]-x[:,1].min())*1000
        reaction = np.linalg.norm((targets[-1]-x[-1])*pins[-1])
        hist.save(i, sag, strain*100, positions=x, velocity=rod.v, endpoint_force_N=reaction,
                  motor_target=targets[-1], segment_strain=rod.strain())
    return hist.result(str(length),bool(high<.025 and low>.095),f'Peak strain {high}, min height {low}')
def zip_case(n, pull_limit, rate, *, placement=.005, drop_time=9., bounce=.065):
    """Two flexible rails reduced to mirror-symmetric transverse modes.

    Remaining coordinates are slider arclength and payload translation.
    The receiving floor, closed teeth and gripper jaws are unilateral contacts.
    """
    travel = n==1
    hz = 360*rate
    dt = 1./hz
    hist = History(hz)
    ts, cmd = driver(n,hz)
    N = 51 if travel else 23
    if travel:
        # Integrate the command along the actual curved path, in both directions.
        turn = np.searchsorted(ts,9.)
        arclength = np.r_[0,np.cumsum(np.linalg.norm(np.diff(cmd[:turn,0],axis=0),axis=1))]
        length = arclength[-1]
        s = (np.arange(N)+.5)*length/N
        rail = np.array([np.interp(s,arclength,axis) for axis in cmd[:turn,0].T]).T
        reverse = np.r_[0,np.cumsum(np.linalg.norm(np.diff(cmd[turn:,0],axis=0),axis=1))]
        motor = np.r_[arclength,np.maximum(0,length-reverse)]
        grip = cmd[:,1].copy()
        grip[:,1] -= .034
        release = drop_time
        floor, mouth = .034,.278
        radius, height, half_depth, item_mass = .017, .038, .017, .049
        rest = np.full(N,.013)
        zipped = np.ones(N,dtype=bool)
        k, mass, cd = 38., .0035,.77
    else:
        length = .206
        s = np.linspace(0,length,N)
        rail = np.column_stack([s-.104, np.full(N,.193), np.zeros(N)])
        motor = cmd[:,1,0]+.104
        grip = cmd[:,0].copy()
        release = 86.73
        floor,mouth = .026,.193
        radius,height,half_depth,item_mass = .016,.014,.0056,.024
        rest = .0013+.024*np.sin(np.pi*s/length)
        zipped = np.arange(N)==0
        k,mass,cd = 24., .0018,.51
    pitch = s[1]-s[0]
    # The stitch line transmits tension to the adjacent sites.
    D = np.diff(np.eye(N), axis=0)
    seam = .0013
    width = np.where(zipped,seam,rest)
    velocity = np.zeros(N)
    coupling = (44. if travel else 27.)*(D.T@D)
    B = coupling+np.eye(N)*(mass/dt**2+cd/dt+k)
    diag = np.arange(N)
    slider = speed = 0.
    cam_mass = .026
    most_open = 0
    for i,t in enumerate(ts):
        opening = travel and t<12.35
        # Finite impedance motor and Coulomb friction. Curved shoulders
        # add friction and a closing cam works against the rim springs.
        driver_force = np.clip(1350*(motor[i]-slider),-pull_limit,pull_limit)
        base = .38 if travel else .22
        if travel:
            corner = (.147 < min(slider,length-slider) < .272)
            base += (.94 if opening else .58)+(.83 if corner else 0.)
        local_rest = np.interp(slider,s,rest)
        resistance = base if opening else base + k*(local_rest-seam)**2/pitch
        impulse = cam_mass*speed+dt*driver_force
        speed = math.copysign(max(0.,abs(impulse)-dt*resistance),impulse)/(cam_mass+dt*6.1)
        slider = min(length,max(0.,slider+speed*dt))
        if slider in (0.,length):
            speed = 0.
        if opening:
            zipped[s<=slider] = False
        # Local cam compresses both rails. Teeth catch only in the throat
        # after the slider has passed and the residual gap is small.
        cam = np.zeros(N) if opening else np.clip(2.1-abs(s-slider)/pitch,0,1)
        fasteners = 3200*zipped+1900*cam
        spread = np.zeros(N)
        if travel:
            u = ramp(t,7.34,8.14)-ramp(t,9.39,10.14)
            spread = 180*u*np.exp(-((rail[:,0]-placement)/.049)**2)*(~zipped)
        # Unloaded rail in the clearance regime. The independent payload
        # solution must report zero lip impulses to accept this approximation.
        H=B.copy()
        H[diag,diag]+=fasteners+spread
        rhs=(mass/dt**2+cd/dt)*width+mass*velocity/dt+k*rest+fasteners*seam+spread*.038
        new = np.linalg.solve(H, rhs)
        velocity = (new-width)/dt
        width = new
        if not opening:
            crossed = (s>=slider-.00075 if travel else s<=slider+.00075)
            zipped[crossed & (cam>.25) & (width<.00255)] = True
        most_open = max(most_open,N-int(zipped.sum()))
        points = np.stack([rail.copy(),rail.copy()])
        points[0,:,2]=width
        points[1,:,2]=-width
        hist.save(i,int(zipped.sum()),slider,rails=points,closed=zipped,
                  slider_m=slider,driver_m=motor[i],motor_force_N=driver_force,
                  jaw=grip[i],speed_mps=speed)
    return hist.result('rail and slider',bool(zipped.all() and (not travel or most_open==N)),str(most_open))
