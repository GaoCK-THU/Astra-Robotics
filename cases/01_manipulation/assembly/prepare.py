"""Convert saved XPBD samples and solve Panda IK for the new mounting points."""
from pathlib import Path
import drivers
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
import sys, json, numpy as np

ROOT=Path(__file__).resolve().parents[3]/'vendor'
source=json.loads((ROOT/'pose.json').read_text())
bounds=np.array([[-2.8973,2.8973],[-1.7628,1.7628],[-2.8973,2.8973],[-3.0718,-.0698],
                 [-2.8973,2.8973],[-.0175,3.7525],[-2.8973,2.8973]]).T
mats=np.array(source['50'][0]['frames'][0]['b'])
T=np.tile(np.eye(4),(11,1,1))
T[:,:3,:3]=R.from_quat(mats[:,3:]).as_matrix()
T[:,:3,3]=mats[:,:3]
local=np.linalg.inv(T[[0,0,1,2,3,4,5,6,7,8,8]])@T
qref=np.array(source['50'][0]['frames'][0]['j'])[:7]
local[1:8,:3,:3]=local[1:8,:3,:3]@R.from_euler('z',-qref[:,None]).as_matrix()


def arm(n,side,poses,fps):
    base,axis,jaw,tip,pole={
        4:([-.468 if side<0 else .224,0 if side<0 else .026,.206 if side<0 else .303],[0,.02,-1],
           [0,1,0] if side<0 else [1,0,0],.103,[-.267 if side<0 else -.069,.538 if side<0 else .457,.12 if side<0 else .277]),
        5:([.689*side,0,.302 if side<0 else -.179],[-side,0,0],[0,1,0],.104,
           [.716*side,.62,.195 if side<0 else -.22]),
        6:([-.495,0,-.015],[0,-1,0],[1,0,0],.103,[-.46,.66,0]),
        7:([.62*side,0,-.182 if side<0 else .207],[-.68*side,-1,0],[0,0,1],.151,
           [.62*side,.615,-.163 if side<0 else .198])
    }[n]
    start=np.eye(4)
    base=np.array(base)
    start[:3,3]=base
    initial=np.array(poses[0]['p'])
    yaw=np.arctan2(-(initial-base)[2],(initial-base)[0])
    if n==4:yaw=1.18 if side<0 else 1.60
    if n in (5,7):yaw=-.20 if side<0 else 3.24
    start[:3,:3]=(R.from_euler('y',yaw)*R.from_euler('x',-np.pi/2)).as_matrix()
    axis=np.array(axis,dtype=float);axis/=np.linalg.norm(axis)
    across=np.cross(jaw,axis);across/=np.linalg.norm(across)
    aug=np.cross(axis,across)
    # World-to-image map, using the same orthographic projection as scene.js.
    scale,ox,oy,az,el={4:[540,493,466,.11,.50],5:[296,318,221,.053,.367],6:[286,280,240,.42,.254],7:[306,322,238,.052,.228]}[n]
    proj=(R.from_euler('x',el)*R.from_euler('y',-az)).as_matrix()[:2]*np.array([[scale],[-scale]])
    origin=np.array([ox,oy])
    # Centre of elbow housings as seen in the master wide shot.
    if n==4:
        path=np.array([[338,260],[338,258],[338,245],[310,233],[314,268],[314,294],[314,299],[312,293],[310,288]] if side<0 else
                      [[457,321],[457,319],[472,302],[468,300],[477,296],[515,261],[597,253],[646,267],[657,274]])
        elbow=np.stack([drivers.sampled(np.arange(len(poses))/30,np.c_[.8*np.arange(len(path)),v]) for v in path.T],axis=1)
    out=[];errors=[]
    q=np.array(poses[0]['j'])[:7]
    def fk(x):
        m=local.copy()
        m[0]=start
        m[1:8,:3,:3]=local[1:8,:3,:3]@R.from_euler('z',x[:,None]).as_matrix()
        for a in range(1,9):m[a]=m[a-1]@m[a]
        m[9,1,3]=gap;m[10,1,3]=-gap
        m[9:]=m[8]@m[9:]
        return m
    for i in sorted(set(range(0,len(poses),1))|{len(poses)-1}):
        p=poses[i]
        gap=p['j'][7]
        goal=np.array(p['p'])
        target=proj@goal+origin
        if n==4:
            joint=elbow[i]
            wrist=target+[-16,80]
        if n==5:
            joint=[101+1.05*(target[1]-108)+1.5*(target[0]-261),65] if side<0 else [542-.96*(target[1]-110)+1.5*(target[0]-375),34]
            wrist=target+np.array([side*64,-21])
        if n==6:joint=[157,48];wrist=target+[-24,-60]
        if n==7:
            joint=[115+.85*(target[0]-282),32] if side<0 else [466+.9*(target[0]-325), 71]
            wrist=target+np.array([side*61,-62])
        def error(x):
            m=fk(x);h=m[8]
            return np.r_[8*(h[:3,3]+tip*h[:3,2]-goal),
                     (h[:3,2]-axis)*.19,(h[:3,1]-orient)*.105,
                     (.265 if n==4 else .143)*(proj@m[4,:3,3]+origin-joint)/scale,
                     (.153 if n==4 else .052)*(proj@m[6,:3,3]+origin-wrist)/scale,(.004 if i==0 else .009 if n==4 else .029)*(x-q)]
        def solve(x):
            return least_squares(error,np.clip(x,*bounds),bounds=bounds,gtol=1e-8,max_nfev=55)
        if i==0:
            choices=[]
            for orient in (aug,-aug):
                for x in (q,*([v for v in np.random.default_rng(214).uniform(*bounds,size=(17,7))] if n==4 else []),[.1,-.15,-.15,-2.1,.85,3.23,.04],[.1,-.17,-.11,-2.25,.21,3.07,-2],[1,.22,-1,-2.32,-1.2,2.88,-2.7],[-.32,-.39,.143,-2.31,.77,2.83,1.81],[0,-.01,0,-1.8,0,2,0],[.7,-.4,-.5,-2,-1.4,2.5,.8],[-.7,-.4,.5,-2,1.4,2.5,-.8]):
                    res=solve(x)
                    choices.append((res.cost,orient,res.x))
            _,orient,q=min(choices,key=lambda z:z[0])

        q=solve(q).x
        m=fk(q)
        errors.append(np.linalg.norm(error(q)[:3]))
        b=np.c_[m[:,:3,3],R.from_matrix(m[:,:3,:3]).as_quat()]
        out.append(dict(p=p['p'],b=b.tolist()))
    print(n,side,'max error mm',round(125*max(errors),3),file=sys.stderr)
    return dict(base=base.tolist(),fps=fps,max_ik_error_mm=float(max(errors)*125),frames=out)


def export():
    data={}
    for key,(x,stats) in drivers.solves().items():
        n,j=map(int,key)
        # Each exposure selects an actual 120 Hz sample. No frame retiming.
        stride=4 if n==4 else 3
        sampled=stats[::stride]
        q=sampled[:,12:18].reshape((-1,2,3))
        if n==6:
            # Sleeve pose is the servo output, the hand flange sits 125 mm above it.
            q=np.zeros_like(q)
            q[:,0,1]=sampled[:,4]+.125
        gap=sampled[:,11]
        assert np.allclose(sampled[:,8],np.arange(len(sampled))*stride/120.)
        arms=[]
        for i,template in enumerate(source[key]):
            poses=[dict(p=p.tolist(),j=[*template['frames'][0]['j'][:7],h,h]) for p,h in zip(q[:,i],gap)]
            arms.append(arm(n,(-1,1)[i],poses,120//stride))
        data[key]=dict(arms=arms,x=x[::stride].tolist(),stats=stats.tolist(),stride=stride)
    return data

if __name__=='__main__':
    json.dump(export(),sys.stdout,separators=(',',':'))

