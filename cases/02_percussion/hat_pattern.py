"""Control targets for the final hi-hat run. No simulated qpos is edited.
The first visible response frame bounds each onset to a 16.67 ms shutter.
The original high-energy attack detector misses offbeat left-hand strokes.
"""
import numpy as np,mujoco
from scipy.spatial.transform import Rotation
from scipy.interpolate import CubicHermiteSpline
# rate 60, frame 0 at t=0. times in s, estimated from stick and field.
VISIBLE=np.array([1165,1179,1194,1211,1225,1241,1255,1271,1286,1303,1317])
ONSETS=np.array([19.408,19.643,19.893,20.175,20.410,20.675,20.911,21.176,21.428,21.709,21.945])
# Weaker approach on the upbeat, with a gradual opening stroke.
WEIGHT=np.array([.68,.81,.99,.79,.94,.81,.99,.83,.98,.87,1.])
def ease(x):
    x=np.clip(x,0,1)
    return (x*x*x)*(10+x*(-15+6*x))
def rot(q):return Rotation.from_quat(np.roll(q,-1,axis=-1))
def quat(q):return np.roll(q.as_quat(),1,axis=-1)
def reference(ctrl,src,model):
    t=np.arange(len(src))/500
    mask=(t>19.155)&(t<22.16)
    ids=np.flatnonzero(mask)
    ts=t[ids]
    w=ease((ts-19.155)/.176)*ease((22.16-ts)/.099)
    # Use actual joint configurations from the isolated hi-hat gesture
    # for the apex and strike. Blend on SO(3), correcting for torso motion.
    rest=src[round(19.753*500)]
    hit=src[round(19.900*500)]
    a=rot(rest[:4])*rot(rest[13:17]); b=rot(hit[:4])*rot(hit[13:17])
    u=rot(rest[18:22]);v=rot(hit[18:22])
    j=np.argmin(abs(ts[:,None]-ONSETS),axis=1)
    phase=ts-ONSETS[j]
    amp=WEIGHT[j]
    # The controller requests slight overtravel to establish contact;
    # the contact integrator and the 4kHz release loop determine actual motion.
    h=CubicHermiteSpline([-.112,-.070,-.036,-.012,0.,.005,.014,.032,.062,.095,.112],
             [.193,.163,.099,.035,-.0016,-.008,.001,.027,.109,.183,.193],
             [0.,-1.24,-2.38,-2.96,-2.82,0.,.80,2.24,2.61,1.14,0.])
    ht=h(np.clip(phase,-.112,.112))
    ht=ht*(.43+.57*amp)
    # Constant apex shared by neighboring beats.
    ht+=.193*(1-(.43+.57*amp))*ease((np.abs(phase)-.048)/.062)
    z=(.224-ht)/.226
    pose=src[ids,:23].copy()
    pose[:,13:17]=quat(rot(pose[:,:4]).inv()*a*Rotation.from_rotvec((a.inv()*b).as_rotvec()*z[:,None]))
    pose[:,17]=rest[17]+(hit[17]-rest[17])*z
    pose[:,18:22]=quat(u*Rotation.from_rotvec((u.inv()*v).as_rotvec()*z[:,None]))
    # Jacobian IK in world coordinates, moving the left arm only.
    d=mujoco.MjData(model)
    tip=model.geom('tipL').id
    jac=np.zeros((3,model.nv))
    for i,p in enumerate(pose):
        for _ in range(3):
            d.qpos[:]=p

            mujoco.mj_fwdPosition(model,d)
            mujoco.mj_jacGeom(model,d,jac,None,tip)
            f=jac[:,10:17]
            goal=np.array([.423+.122*ht[i],.862+ht[i],-.041-.018*ht[i]])
            delta=goal-d.geom_xpos[tip]
            step=np.zeros(model.nv)
            step[10:17]=f.T@np.linalg.solve(f@f.T+np.eye(3)*1e-6,delta)
            mujoco.mj_integratePos(model,p,step,1.)
    for start in (13,18):
        old=rot(src[ids,start:start+4]);new=rot(pose[:,start:start+4])
        ctrl[ids,start:start+4]=quat(old*Rotation.from_rotvec((old.inv()*new).as_rotvec()*w[:,None]))
    ctrl[ids,17]+=(pose[:,17]-ctrl[ids,17])*w
    # Velocity targets and inverse dynamics are computed BEFORE simulation.
    for k in ids:
        mujoco.mj_differentiatePos(model,d.qvel,.004,ctrl[k-1,:23],ctrl[k+1,:23])
        ctrl[k,33:40]=d.qvel[10:17]
    for k,g in zip(ids,w):
        d.qpos[:]=ctrl[k,:23];d.qvel[:]=ctrl[k,23:41]
        d.qacc[:]=0.
        d.qacc[10:17]=np.clip((ctrl[k+1,33:40]-ctrl[k-1,33:40])/.004,-450.,450.)
        mujoco.mj_fwdPosition(model,d);mujoco.mj_fwdVelocity(model,d)
        bias=d.qfrc_bias-d.qfrc_passive
        tau=np.zeros(18)
        mujoco.mj_mulM(model,d,tau,d.qacc)
        ctrl[k,51:58]=(1-g)*src[k,51:58]+g*(tau+bias)[10:17]
        ctrl[k,62:65]=d.geom_xpos[tip]
    return ctrl

def targets(src,score,hits):
    """Merge measured subdivisions with the 15 unchanged earlier groups.
    Keep original foot and right-hand target clocks, including the offset
    between the first kick and subsequent left-hand hi-hat attack.
    """
    assert len(score)==len(hits)==21
    program=[dict(e) for e in score[:15]]
    specs=list(hits[:15].copy())
    for j,t in enumerate(ONSETS):
        if j%2:
            entry=dict(t=float(t),L='hat',R=None,kick=False)
            goal=np.zeros((3,6))
        else:
            idx=15+j//2
            entry=dict(score[idx]);entry['L']='hat'
            goal=hits[idx].copy()
        entry['hatFrame']=int(VISIBLE[j]);entry['hatTimeS']=float(t)
        goal[1,:]=[4.,t-entry['t'],2.82*(.43+.57*WEIGHT[j]),.423,.862,-.041]
        program.append(entry);specs.append(goal)
    return src,np.array(specs),program
