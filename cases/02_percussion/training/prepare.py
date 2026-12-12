"""Build a floating orientation on a fixed pelvis, arms of 7 DoF each and a pedal.
Angles are mapped from Cartesian geometry. References are NOT joint observations."""
import json
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.ndimage import gaussian_filter1d
from pathlib import Path
root=Path(__file__).resolve().parent
D=[('ride',-.508,.974,.207,.213),('snare',0,.679,-.003,.163),('floor',-.475,.692,-.069,.184),('hat',.498,.849,.018,.174)]
xml="""<mujoco model="Percussion"><compiler angle="radian"/><option timestep=".002" gravity="0 -9.81 0" integrator="implicitfast" solver="Newton" iterations="12" cone="elliptic"/><default><joint armature=".008" damping=".12"/><geom type="capsule" contype="0" conaffinity="0" rgba=".8 .87 .92 1" friction=".35 .002 .0001" solref=".004 .84"/></default><worldbody>"""
for i,(name,x,y,z,r) in enumerate(D):
 xml+=f'<geom type="cylinder" name="{name}" zaxis="0 1 0" size="{r} .008" pos="{x} {y-.008} {z}" contype="2" conaffinity="1" rgba=".21 .44 .46 1"/>'
xml+='''<geom name="kick" type="cylinder" size=".293 .008" pos="0 .313 .225" contype="4" conaffinity="8"/>
<body name="trunk" pos="0 .603 -.461"><joint name="waist" type="ball" armature=".08" damping="1.1"/>
<geom size=".111" fromto="0 .04 0 0 .35 0" mass="8.8"/>
<geom type="sphere" size=".091" pos="0 .538 0" mass="1.3"/>'''
for side,x in [('R',-.186),('L',.186)]:
 xml+=f'''<body name="upper{side}" pos="{x} .377 0"><joint name="shoulder{side}" type="ball" armature=".021" damping=".26"/>
 <geom size=".045" fromto="0 0 0 0 .276 0" mass="1.25"/>
 <body name="fore{side}" pos="0 .276 0"><joint name="elbow{side}" axis="1 0 0" range=".02 2.93"/>
 <geom size=".037" fromto="0 0 0 0 .301 0" mass=".84"/>
 <body name="hand{side}" pos="0 .301 0"><joint name="wrist{side}" type="ball" armature=".0026" damping=".041"/>
 <geom type="sphere" size=".039" mass=".296"/>
 <geom size=".007" fromto="0 -.096 0 0 .265 0" mass=".048" rgba=".84 .55 .28 1"/>
 <geom type="sphere" name="tip{side}" pos="0 .271 0" size=".013" mass=".008" contype="1" conaffinity="2"/>
 </body></body></body>'''
xml+='''</body><body name="pedal" pos="-.132 .121 .196"><joint name="foot" axis="1 0 0" armature=".006" damping=".05"/>
<geom size=".005" mass=".074" fromto="0 0 0 0 .217 0"/>
<geom name="mallet" type="sphere" size=".025" pos="0 .217 0" mass=".043" contype="8" conaffinity="4"/>
</body></worldbody></mujoco>'''
(root/'player.xml').write_text(xml)
raw=np.fromfile(root/'reference.bin').reshape(-1,31)
base=R.from_quat(raw[:,:4])
def norm(a):return a/np.linalg.norm(a,axis=1,keepdims=True)
def quats(r):
 q=r.as_quat()
 q[1:]*=np.cumprod(np.sign((q[1:]*q[:-1]).sum(1)))[:,None]
 q=norm(gaussian_filter1d(q,3.,axis=0,mode='nearest'))
 return np.roll(q,1,1)
qs=[quats(base)]
for i in [4,17]:
 shoulder=raw[:,i:i+3];elbow=raw[:,i+3:i+6];hand=raw[:,i+6:i+9]
 a,b=norm(elbow-shoulder),norm(hand-elbow)
 axis=norm(np.cross(a,b))
 upper=R.from_matrix(np.stack([axis,a,np.cross(axis,a)],axis=-1))
 fore=R.from_matrix(np.stack([axis,b,np.cross(axis,b)],axis=-1))
 wrist=R.from_quat(raw[:,i+9:i+13])
 flexion=np.arccos(np.clip((a*b).sum(1),-1,1))
 qs.extend([quats(base.inv()*upper),gaussian_filter1d(flexion,3.)[:,None],quats(fore.inv()*wrist)])
qs.append(gaussian_filter1d(raw[:,-1],3.)[:,None])
Q=np.hstack(qs)
print('q',Q.shape, np.max(abs(np.diff(Q,axis=0)),axis=0))
assert Q.shape==(14001,23)
notes=json.loads((root.parent/'drum.json').read_text())
goal=json.loads((root/'performance.json').read_text())['strokes']
strokes=[]
for j,e in enumerate(notes):
 row=[e['t']]
 for h in ['R','L','kick']:
  drum={'ride':0,'snare':1,'floor':2,'hat':3,True:4}
  hit=next((k for k in goal if k['note']==j and k['hand']==h),None)
  row.extend([drum[e[h]],hit['target']] if hit else [-1,0])
 strokes.append(row)
np.savez(root/'piece.npz',Q=Q,goals=strokes)
