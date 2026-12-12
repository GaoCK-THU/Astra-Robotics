"""Optional image-based pose initialization from a separately supplied calibration clip.

This code adapts the original image-fit parameterization to the fixed-scale
rasterizer. It writes a new estimate without altering the shipped observations.
"""
import sys
import time
from cameras import np, cv2, here, cuts, ref, track, clean, project
from lab import R, par, scene
cv2.setNumThreads(1)

def motion():
    trackdata=np.load(here/'tracking.npz')
    a=trackdata['servo'];q=trackdata['right'];l=trackdata['left']
    # Hand measurements at 2-second intervals constrain roll and camera-facing jaw foreshortening.
    obs=np.array([
    [0,57,0,0],[.73,85,0,0],[.53,107,.15,0],[.80,85,.08,0],[.35,104,.12,0],
    [.40,124,.39,0],[.36,99,-.1,0],[.2,67,-.16,0],[.56,92,-.13,0],[.38,114,.05,0],
    [.79,53,.70,0],[.23,77,.0,0],[.58,121,.04,0],[.73,95,-.1,0],[.23,133,.41,0],
    [.15,131,.07,0],[.13,59,-.22,0],[.62,110,-.15,0],[.52,129,-.14,0],[.01,128,.48,0],
    [.37,118,-.09,0],[.41,112,.03,0],[.85,52,.56,0],[.31,131,.4,0],[.4,70,.39,0],
    [.19,106,.34,0],[.62,113,.04,0],[.3,120,.34,0],[.29,103,.34,0],[.61,104,.08,0],
    [.59,59,.64,0],[.43,123,.28,0],[.31,128,.42,0]])
    # Estimate wrist axis from grip track, image blob, and instantaneous endpoint state.
    from scipy.spatial.distance import cdist
    feat=np.c_[q/120,l/130,track[:,30]/27,ref[:,0]/230]
    d=cdist(feat,feat[::50])
    W=np.exp(-d*d/.62)
    W/=W.sum(axis=1,keepdims=True)
    estimate=W@obs
    g=clean(a,(a[:,2]>16)&(a[:,1]>68)&(a[:,0]<1.08),2.,7)
    angle=estimate[:,0]*.79+g[:,0]*.21-.26*np.clip((q[:,1]-331)/42,0,1)
    length=np.clip(estimate[:,1]*.78+g[:,1]*.22,48,141)
    roll=estimate[:,2]*.85+track[:,30]*.004
    # Explicitly recover dropped points while clamps leave the top of the camera crop.
    for j,point in enumerate([l,q]):
        uv=project(ref[:,0],par[j],j)
        clipped=point[:,1]<95
        if clipped.any():
            point[clipped,1]=np.minimum(point[clipped,1],np.maximum(45,uv[clipped,1]-7))
    return [l,q],angle,length,roll
grip,angle,length,roll=motion()

def estimate_offsets(video):
    cap=cv2.VideoCapture(str(video))
    zero=np.zeros((342,608,3),np.uint8)
    depth=np.full((342,608),400.,np.float32)
    F=par[1][-1]
    R.setup(zero.ctypes.data,depth.ctypes.data,1,F)
    uv=project(ref,par[1],1)
    z0=np.clip((uv[:,0,2]-uv[:,-1,2])*.52-38,-285,-65)
    def white(g):return g>223
    def dark(g):return g<53
    corrections=np.zeros((len(ref),3))
    start=time.time()
    for i in range(len(ref)):
        if i%3 and i not in cuts and i+1 not in cuts:
            cap.grab();continue
        _,img=cap.read()
        target=cv2.cvtColor(img[83:425:3,648:910:3],cv2.COLOR_BGR2GRAY)
        x,y=grip[1][i]-[648,82.5]
        yy,xx=np.mgrid[:target.shape[0],:target.shape[1]]*3
        roi=(xx<x-25)&(yy>y-85)&((xx<201)|(yy<270))
        ta=white(target)&roi;tb=dark(target)&roi
        size=1.+np.clip((-z0[i]-90)/830,-.09,.18)
        a0=angle[i];h0=np.clip(length[i]/(110*size),.25,.998)
        def trial(a,h):
            if not(-.17<a<1.2 and .20<h<.999):return -1.
            zero[:,:,:]=0
            depth[:]=400
            R.wrist(x-5,y-6,z0[i]-7,a,h,.52-roll[i]*.49,size*(1+(z0[i]-7)/F))
            g=cv2.cvtColor(zero[::3,:262:3],cv2.COLOR_RGB2GRAY)
            aa=white(g)&roi;bb=dark(g)&(g>2)&roi
            overlap1=(np.count_nonzero(aa&ta)+22.)/(np.count_nonzero(aa|ta)+22.)
            overlap2=(np.count_nonzero(bb&tb)+65.)/(np.count_nonzero(bb|tb)+65.)
            return overlap1*.75+overlap2-.94*(a-a0)**2-.85*(h-h0)**2
        a,h=a0,h0
        val=trial(a,h)
        for step in [.145,.078,.034,.015]:
            for da,dh in [(step,0),(-step,0),(0,-step),(0,step)]:
                score=trial(a+da,h+dh)
                if score>val:
                    a+=da;h+=dh;val=score
        corrections[i]=[a-a0,h-h0,1]
        if i%300==0:print(i,round(time.time()-start,2),flush=True)
    smooth=clean(corrections[:,:2],corrections[:,2].astype(bool),1.8,3)
    return smooth

def estimate_pose(video,offsets):
    start,stop,stride = 0,len(ref),2
    cap=cv2.VideoCapture(str(video))
    cap.set(cv2.CAP_PROP_POS_FRAMES,start)
    bg,zb=scene(1)
    bg=cv2.resize(bg,(608,342),interpolation=cv2.INTER_AREA)
    zb=cv2.resize(zb,(608,342),interpolation=cv2.INTER_NEAREST)
    im=bg.copy();z=zb.copy();F=par[1][-1]
    R.setup(im.ctypes.data,z.ctypes.data,1,F)
    uv=project(ref,par[1],1)
    z0=np.clip((uv[:,0,2]-uv[:,-1,2])*.52-38,-285,-65)
    log=[]
    t=time.time()
    grid=np.mgrid[:342:3,:324:3]
    for i in range(start,stop):
        if i%stride and i not in cuts and i+1 not in cuts:cap.grab();continue
        _,frame=cap.read()
        tgt=cv2.cvtColor(frame[83:425,648:972],cv2.COLOR_BGR2GRAY)
        tgt=cv2.GaussianBlur(tgt,(7,7),1.4)[1::3,1::3]
        x,y=grip[1][i]-[648,82.5]
        roi=((grid[1]<x-20)&(grid[0]>y-101)&(grid[1]<298)).astype('uint8')
        f0=1.+np.clip((-z0[i]-90)/830,-.09,.18)
        a0=angle[i]+offsets[i,0]
        h0=np.clip(length[i]/(110*f0),.25,.998)+offsets[i,1]
        seed=np.array([a0,np.clip(h0,.2,.998),.52-roll[i]*.49,f0,0.,0.])
        def loss(p):
            a,h,r,f,e,u=p
            if not(-.23<a<1.38 and .12<h<=.999 and -.83<r<1.31 and .62<f<1.31 and abs(e)<.9 and abs(u)<.41):return 1e9
            im[:]=bg;z[:]=zb
            R.wrist2(x-5,y-6,z0[i]-7,a,np.arccos(h),r,f*(1+(z0[i]-7)/F),e,u)
            gray=cv2.cvtColor(im[:,:324],cv2.COLOR_RGB2GRAY)
            pred=cv2.GaussianBlur(gray,(5,5),1.)[1::3,1::3]
            # Robust absolute photometric objective, weak pose regularization.
            err=cv2.absdiff(pred,tgt)
            return cv2.mean(err,mask=roi)[0]+2.1*(a-a0)**2+2.4*(h-h0)**2+.055*(r-.4)**2+2.6*(f-f0)**2+.35*e*e+.14*u*u
        p=seed.copy();initial=best=loss(p)
        for s in (1.,.53,.25,.12):
            for k,v in enumerate([.122,.12,.38,.11,.29,.20]):
                d=np.zeros(6);d[k]=v*s
                q=p.copy()
                for sign in (1.,-1.):
                    trial=q+sign*d;value=loss(trial)
                    if value<best:p=trial;best=value
        log.append(np.r_[i,p,initial,best])
        if i%150==0:print(i,round(time.time()-t,2),initial,best,flush=True)
    q=np.vstack(log)
    v=np.zeros((len(ref),6));mask=np.zeros(len(ref),bool)
    mask[np.array(q[:,0],int)]=True
    v[mask]=q[:,1:7]
    return clean(v,mask,.9,3)


if __name__=='__main__':
    if len(sys.argv)!=2:raise SystemExit('Usage: python3 fit_pose.py input.mp4')
    video=sys.argv[1]
    pose=estimate_pose(video,estimate_offsets(video))
    np.save(here/'estimated_pose.npy',pose)
    print('Wrote estimated_pose.npy')
