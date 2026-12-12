"""Solve seven independent articulated trajectories before rasterization.

Only observed jaw positions, captured tool angle, and inverse-image estimates
of the visible links enter the trajectory solve. No simulated result enters.
"""
import numpy as np
from scipy import sparse as sp
from scipy.sparse.linalg import spsolve
from cameras import track,here,cuts,get,project
from dynamics.controls import get_input

_,boundary=get_input()
tcp=boundary[:,1:4]*1.e3
base=boundary[:,4:7]*1.e3
assert np.array_equal(np.flatnonzero(boundary[:,0]),cuts[:-1])
old_camera=[get(j) for j in range(2)]
old_joint=np.load(here/'arm_pose.npy')
with np.load(here/'tracking.npz') as d:
    old_grip=[d['left'],d['right']]
raw_angle=np.deg2rad(track[:,30])

# Fixed chain dimensions in the original lab's scene units, set to
# the median physical size of the calibrated geometry, once for all takes.
ARM_SCALE=.836
BODY_SCALE=(.94,.82)
def geometry(theta,j):
    a=theta*(.85 if j else 1.)
    tilt=np.full_like(a,.88) if j else -.45+.15*np.sin(theta)
    roll=.66+.42*np.sin(a) if j else .21+.56*np.sin(theta)
    return a,tilt,roll

def mount(p,j,theta):
    # The strain-relief socket lies on the long axis of the yellow body.
    # Solve for the centre in the exact pinhole coordinates used in raster.cpp.
    uv=project(tcp,p,j);fixed=project(base,p,j)
    F=p[6]
    origin=np.array([328+624*j,253.5])
    z=(uv[:,2]-fixed[:,2])*.52-38
    a,tilt,_=geometry(theta,j)
    d=BODY_SCALE[j]*(23.5 if j else 32.5)
    axis=d*np.c_[np.cos(a)*np.cos(tilt),np.sin(a)*np.cos(tilt),np.sin(tilt)]
    centre_z=z-axis[:,2]
    xy=origin+((uv[:,:2]-origin)*(1+z[:,None]/F)-axis[:,:2])/(1+centre_z[:,None]/F)
    return xy,centre_z

def D(n,k):
    c=np.diff(np.eye(k+1),n=k,axis=0)[0]
    return sp.diags(c,np.arange(k+1),shape=(n-k,n),format='csr')

def pitch():
    ans=[]
    for l,r in zip(cuts,cuts[1:]):
        q=np.unwrap(raw_angle[l:r])
        # Plan a minimum-jerk rotation through the captured hand angle.
        A=sp.eye(len(q),format='csr')
        for k,w in [(1,.08),(2,2.),(3,4.)]:
            M=D(len(q),k);A=A+w*(M.T@M)
        ans.append(spsolve(A,q))
    return np.concatenate(ans)

def config(robot):
    a,h,b,s,e,y=robot.T
    return np.c_[a,np.arccos(np.clip(h,-1.,1.)),b,a+e,np.arctan(y+.14)]

def joints(q):
    a,h,b,e,y=q.T
    return np.c_[a,h,b,np.full(len(a),ARM_SCALE),e-a,np.tan(y)-.14]

def fk(q,xy,z,p,scale=ARM_SCALE):
    # Project wrist centre, elbow centre, upper arm shell and jaw lug.
    a,h,b,e,y=q.T
    axis=np.c_[np.cos(a)*np.cos(h),-np.sin(a)*np.cos(h),np.sin(h)]
    normal=np.c_[np.sin(a),np.cos(a),np.zeros(len(a))]
    v=normal*np.cos(b[:,None])+np.cross(axis,normal)*np.sin(b[:,None])
    out=np.c_[np.cos(e)*np.cos(y),-np.sin(e)*np.cos(y),np.sin(y)]
    scale=np.broadcast_to(scale,len(z)); origin=np.array([952.,253.5])
    xyz=np.c_[(xy-origin)*(1+z/p[6])[:,None],z]
    elbow=-233*axis
    delta=np.stack([-119*axis,elbow,elbow-81*out,-87*axis+63*v],axis=1)
    X=xyz[:,None,:]+scale[:,None,None]*delta
    return (origin+X[...,:2]/(1+X[...,2:3]/p[6])).reshape(len(a),8)

def legacy():
    p=old_camera[1];uv=project(tcp,p,1);fixed=project(base,p,1)
    z=(uv[:,2]-fixed[:,2])*.52-45
    return fk(config(old_joint),old_grip[1]-[5,6],z,p,old_joint[:,3]*(1+z/p[6]))

def plan(p,xy,z):
    # Robust simultaneous inverse kinematics. Every rigid link is attached
    # exactly to its parent. Penalize discrete angular rate, acceleration
    # and jerk and Cartesian acceleration/jerk at four visible link points.
    scales=np.array([.12,.14,.32,.17,.23])
    pix=np.repeat([17.,24.,32.,19.],2)
    q0=config(old_joint)
    landmarks=legacy()
    ok=(track[:,33]>685)&(track[:,34]>100)&(track[:,34]<411)
    ans=[]
    for l,r in zip(cuts,cuts[1:]):
        n=r-l
        W=np.where(ok[l:r],1.,.035)[:,None]
        Qt=q0[l:r].copy()
        Qt[:,[0,2,3]]=np.unwrap(Qt[:,[0,2,3]],axis=0)
        Xt=landmarks[l:r]
        q=Qt.copy()
        M=sp.csr_matrix((5*n,5*n));P=sp.csr_matrix((8*n,8*n))
        for k,g,t in [(1,[.6,.7,3.6,1.7,2.1],2.5),
                      (2,[4.5,5.,11.,6.,7.],4.),
                      (3,[7.,9.,18.,10.,14.],9.)]:
            d=D(n,k); normal=d.T@d
            M+=sp.kron(normal,sp.diags((g/scales)**2),format='csr')
            P+=sp.kron(normal,sp.diags((t*np.repeat([.55,1.35,1.,.28],2)/pix)**2),format='csr')
        def f(x):return fk(x,xy[l:r],z[l:r],p)
        for _ in range(15):
            X=f(q)
            blocks=np.stack([(f(q+da)-X)*1.e5 for da in np.eye(5)*1.e-5],axis=2)
            J=sp.bsr_matrix((blocks,np.arange(n),np.arange(n+1)),shape=(8*n,5*n)).tocsr()
            # Huber-like influence limits for independent image inversions.
            U=sp.diags((W/(scales**2*np.sqrt(1+((q-Qt)/scales)**2))).ravel())
            V=sp.diags((W/(pix**2*np.sqrt(1+((X-Xt)/pix)**2))).ravel())
            # Soft joint stop on forearm elevation keeps the elbow on
            # the observed side of the wrist without clipping an output.
            limit=np.zeros_like(q)
            limit[:,1]=np.where(q[:,1]<.15,1/.02**2,0.)
            H=sp.diags(limit.ravel())
            A=H+M+U+J.T@(P+V)@J
            b=H@(.15-q).ravel()+U@(Qt-q).ravel()-M@q.ravel()+J.T@(V@(Xt-X).ravel()-P@X.ravel())
            dq=spsolve(A,b).reshape(n,5)
            q+=.45*dq
        ans.append(q)
    return np.vstack(ans)

def solve():
    theta=pitch(); p=old_camera
    grip,depth=zip(*(mount(p[j],j,theta)for j in range(2)))
    robot=plan(p[1],grip[1],depth[1])
    return p,grip,depth,theta,robot
if __name__=='__main__':
    p,g,z,t,a=solve()
    print('camera',p)
    print('range',np.percentile(a,[0,50,100],axis=0))
    def stats(v):
        for k in (1,2,3):
            dx=np.vstack([np.diff(v[l:r].reshape(r-l,-1),n=k,axis=0) for l,r in zip(cuts,cuts[1:])])
            mag=np.linalg.norm(dx,axis=1)
            print(k,np.array([np.mean(mag**2)**.5,np.percentile(mag,95),mag.max()]).round(3),end=' ')
        print()
    for j in range(2):
        print('grip',j)
        stats(old_grip[j]);stats(g[j])
    old=legacy();new=fk(a,g[1],z[1],p[1])
    for i in range(4):
        print('link',i)
        stats(old[:,2*i:2*i+2]);stats(new[:,2*i:2*i+2])
    for i in range(5):
        print('param',i)
        stats(np.rad2deg(config(old_joint)[:,i]));stats(np.rad2deg(a[:,i]))
