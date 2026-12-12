"""Fit two virtual cameras from manually annotated sparse landmarks at cable markers. Millimetres."""
import numpy as np,cv2,json
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pathlib import Path
here=Path(__file__).parent.resolve()
root=here
solver=here/'dynamics'
with np.load(solver/'reference.npz') as observed:
    cuts=observed['cuts']
    ref=observed['ref']
# Unit conversion only. Render and measure the very same simulation samples.
sim=np.loadtxt(solver/'raw.txt').reshape(-1,10,3)*1000.
assert sim.shape==ref.shape and np.max(abs(sim[:,[0,-1]]-ref[:,[0,-1]]))<1.e-4
valid=np.ones(len(sim),bool)
valid[cuts[:-1]]=False
track=np.array(json.loads((root/'cable.json').read_text())['frames'])
# landmarks (x,y) manually identified from reference
target=[{0:[[362,403],[397,387],[412,350],[412,310],[405,278],[397,241],[400,203],[421,164]],
125:[[265,218],[282,219],[300,220],[319,215],[343,205],[365,197],[384,188],[406,175],[421,164]],
250:[[292,170],[301,197],[308,228],[322,259],[342,267],[356,260],[365,245],[381,215],[397,187],[421,164]],
725:[[219,307],[241,333],[279,346],[318,334],[347,306],[365,277],[379,235],[393,198],[421,164]],
1250:[[188,326],[206,336],[229,349],[266,352],[305,334],[332,306],[352,275],[373,232],[393,195],[421,164]]},
{0:[[998,403],[1022,394],[1039,350],[1037,311],[1028,275],[1018,241],[1023,202],[1044,163]],
250:[[922,149],[946,155],[950,186],[950,213],[959,244],[979,253],[990,235],[1006,209],[1021,184],[1044,163]],
725:[[859,316],[878,342],[911,352],[948,338],[974,309],[990,274],[1004,228],[1017,200],[1044,163]],
1250:[[825,346],[848,355],[876,364],[907,361],[936,341],[962,310],[984,274],[1003,232],[1021,194],[1044,163]]}]
def project(x,par,j):
 z=x@Rotation.from_rotvec(par[:3]).as_matrix().T+par[3:6]
 return np.concatenate((z[...,:2]*par[6]/z[...,2:3]+[328+624*j,253],z[...,2:3]),axis=-1)
def get(j=0):
 U=np.vstack(list(target[j].values()))
 X=np.vstack([ref[i,-len(v):] for i,v in target[j].items()])
 p=np.r_[Rotation.from_euler('xyz',[np.pi,-.35,.0]).as_rotvec(),-100,235,1200,900]
 def fun(p):
    return np.r_[(project(X,p,j)[:,:2]-U).ravel(),(project(ref[0,-1],p,j)[:2]-U[-1])*10,(p[6]-950)*.005]
 sol=least_squares(fun,p,max_nfev=1000)
 sol=least_squares(fun,sol.x,loss='soft_l1',f_scale=5,max_nfev=750)
 return sol.x
if __name__=='__main__':
 for j in [0,1]:
    p=get(j)
    print(p)
    print(Rotation.from_rotvec(p[:3]).as_matrix())
    uv=project(ref,p,j)
    for i,im in target[j].items():print(i,uv[i,:,:2].round().astype(int).tolist(), 'err',np.round(np.linalg.norm(uv[i,-len(im):,:2]-im,axis=1),1))
    print('grip offsets',np.percentile(uv[:,0,:2]-track[:,31+j*2:33+j*2],[5,25,50,75,95],axis=0))
from scipy.ndimage import gaussian_filter1d,median_filter
def clean(x,mask,sigma=1.,width=3):
    y=np.zeros_like(x)
    for l,r in zip(cuts,cuts[1:]):
        a=x[l:r].copy()
        k=np.flatnonzero(mask[l:r])
        for b in a.T:
            b[:]=np.interp(np.arange(len(a)),k,b[k])
        y[l:r]=gaussian_filter1d(median_filter(a,(width,1),mode='nearest'),sigma,axis=0,mode='nearest')
    return y
def wrist(video):
    raw=track[:,33:35]
    q=clean(raw,(raw[:,0]>674)&(raw[:,1]>90),.9)
    l=clean(track[:,31:33],(track[:,31]>60)&(track[:,32]>90),.7)
    cap=cv2.VideoCapture(str(video))
    grid=np.mgrid[:343,:368][::-1]
    vals=[]
    for i,pt in enumerate(q):
        _,img=cap.read()
        gray=cv2.cvtColor(img[82:425,648:1016],cv2.COLOR_BGR2GRAY)
        d=cv2.distanceTransform((gray<60).astype('uint8'),cv2.DIST_L2,5)
        d[:,0]=0
        dx,dy=pt[:,None,None]-np.array([648,82])[:,None,None]-grid
        rr=np.hypot(dx,dy)
        a=np.arctan2(-dy,dx)
        score=d-.4*np.maximum(0,abs(rr-120)-25)-.5*np.maximum(0,abs(a-.34)-.54)*100
        j,k=np.unravel_index(score.argmax(),d.shape)
        vals.append([a[j,k],rr[j,k],d[j,k],k+648,j+82])
    np.savez(here/'tracking.npz',left=l,right=q,servo=vals)
    for i in range(0,len(vals),50):print(i,q[i].round().astype(int),np.round(vals[i],2))
if __name__=='__main__':
    import sys
    if len(sys.argv)>1:wrist(sys.argv[1])
