"""Reconstruct cable trajectories from chart raster and both views.
python cable_track.py input.mp4 --out cable.json  (requires OpenCV NumPy SciPy)
All image positions refer to the supplied 1280 x 720, 25 fps video.
"""
import sys,json,argparse,cv2
import numpy as np
from pathlib import Path
from scipy.optimize import least_squares,linear_sum_assignment
from scipy.ndimage import gaussian_filter1d,median_filter

def markers(img,x,y,w,h):
    s=cv2.cvtColor(img[y:y+h,x:x+w],cv2.COLOR_BGR2GRAY).astype(np.float32)
    # Dots are 4px diameter. Narrow trails and the graticule have less circular support.
    b=cv2.GaussianBlur(s,(5,5),.93)
    response=b-.72*cv2.GaussianBlur(s,(13,13),2.7)
    yy,xx=np.where((response==cv2.dilate(response,np.ones((5,5),np.uint8))) & (response>36))
    peaks=[]
    for j,i in zip(yy,xx):
        if i<2 or j<2 or i>=w-2 or j>=h-2: continue
        p=s[j-2:j+3,i-2:i+3]
        q=np.maximum(p-p.max()*.47,0)
        u=(q.sum(0)@np.arange(-2,3))/max(q.sum(),1)
        v=(q.sum(1)@np.arange(-2,3))/max(q.sum(),1)
        peaks.append([i+x+u,j+y+v,p.max(),b[j,i],response[j,i]])
    return np.array(peaks,float)

def yellow(img,x,u):
    h=cv2.cvtColor(img[84:421,x:u],cv2.COLOR_BGR2HSV)
    m=cv2.inRange(h,(19,88,126),(43,255,255))
    y,i=np.nonzero(m)
    if len(i)<20:return [np.nan]*4
    p=np.array([i+x,y+84],float)
    p=p[:,np.linalg.norm(p-np.median(p,axis=1)[:,None],axis=0)<55]
    if p.shape[1]<20:return [np.nan]*4
    (cx,cy),(a,b),r=cv2.minAreaRect(p.T.astype('f'))
    # Long axis angle with period pi.
    return [cx,cy,((r+(a<b)*90+90)%180)-90,len(i)]

def decode(video):
    c=cv2.VideoCapture(video)
    frames=[]
    while True:
        ok,f=c.read()
        if not ok:break
        a=markers(f,396,484,210,169)
        b=markers(f,76,493,167,131)
        ys=yellow(f,40,388)
        yr=yellow(f,680,1004)
        # Plot playhead is reset on each new trial
        ph=np.argmax(f[480:650,693:1134,1].mean(axis=0))
        frames.append((a,b,ys,yr,ph))
    return frames

cube=np.array([
 [-600,0,-400,95,627.5],[-400,0,-400,124,635],[-200,0,-400,154,642],[0,0,-400,185,651],[100,0,-400,202,655],
 [100,0,-200,221,642],[100,0,0,239,630],[100,0,150,251,622],
 [100,200,150,252,589],[100,400,150,253,555],[100,600,150,253,521],
 [-600,0,150,149,598],[-600,200,150,149,566],[-600,400,150,148,535],[-600,600,150,148,503],
 [-600,200,-400,94,594],[-600,400,-400,93,561],[-600,600,-400,93,527]],float)
def pinhole(v,p):
    a=v@p[:,:3].T+p[:,3]
    return a[...,:2]/a[...,2:]
def fit(v,b):
    p=np.eye(3,4);p[2]=[0,0,0,1]
    p[:2]=np.linalg.lstsq(np.c_[v,np.ones(len(v))],b,rcond=None)[0].T
    return np.r_[least_squares(lambda x:(pinhole(v,np.r_[x,1].reshape(3,4))-b).ravel(),p.ravel()[:-1]).x,1].reshape(3,4)
P=fit(cube[:,:3],cube[:,3:])
def triangulate(a,b):
    x=(a[...,0]-586.8)/.3226
    z=(a[...,1]-611.5)/.3226
    v=b[...,1]
    y=((P[2,0]*x+P[2,2]*z+1)*v-(P[1,0]*x+P[1,2]*z+P[1,3]))/(P[1,1]-P[2,1]*v)
    return np.stack([x,y,z],axis=-1)
def assign(m,expected=None):
    n=np.arange(10)
    lo=np.minimum(np.max(m[:,2])-245,10)
    # compression alters peak luminance more than the weighted local averages.
    a=np.array([246,233,217,205,191,173,158,140,120,100])+lo
    cost=((m[:,2:3]-a)/10)**2+((m[:,3:4]-.84*a)/18)**2+((m[:,4:5]-.59*a)/18)**2
    if expected is not None:
        cost+=np.minimum(((m[:,0:1]-expected)/1.8)**2,36)
    ii,jj=linear_sum_assignment(np.vstack([cost,14*np.ones((10,10))]))
    k=ii<len(m)
    z=np.full((10,2),np.nan)
    z[jj[k]]=m[ii[k],:2]
    return z
def filled(v):
    for a in v.reshape(len(v),-1).T:
        k=np.isfinite(a)
        if k.any(): a[~k]=np.interp(np.where(~k)[0],np.where(k)[0],a[k])
    return v
def reconstruct(f):
    a=np.array([assign(x[0]) for x in f])
    def repair(z):
        m=median_filter(filled(z.copy()),size=(7,1,1),mode='nearest')
        z[np.linalg.norm(z-m,axis=-1)>7]=np.nan
        return filled(z)
    a=repair(a)
    x=pinhole(triangulate(a, np.zeros_like(a)+574),P)[...,0]+.65
    b=repair(np.array([assign(frame[1],xp) for frame,xp in zip(f,x)]))
    w=triangulate(a,b)
    w[:,-1]=[-290,377,88]
    w=gaussian_filter1d(median_filter(w,size=(5,1,1),mode='nearest'),1.45,axis=0,mode='nearest')
    return w
cuts=[0,304,556,754,1037,1281,1449,1650]
def getpaths(f):
    return np.vstack([reconstruct(f[a:b])for a,b in zip(cuts[:-1],cuts[1:])])
def constrain(w):
    # Robust projection on measured per-segment lengths. The fixed end is pinned.
    length=np.array([43.6,46.6,58.2,49.4,49.4,43.1,56.7,47.7,53.8])
    goal=w.copy()
    for _ in range(35):
        d=np.diff(w,axis=1)
        off=d*(1-length[None,:,None]/np.maximum(1,np.linalg.norm(d,axis=2,keepdims=True)))
        off[:,-1,:]*=1.65
        w[:,:-1]+=.36*off
        w[:,1:-1]-=.36*off[:,:-1]
        w[:,1:-1]+=.073*(w[:,:-2]+w[:,2:]-2*w[:,1:-1])
        w[:,:-1]+=.082*(goal[:,:-1]-w[:,:-1])
        w[:,0]=goal[:,0]
    return w
def export(f,out):
    assert len(f)==cuts[-1], 'Unexpected video length'
    tracks=[]
    for a,b in zip(cuts[:-1],cuts[1:]):
        w=reconstruct(f[a:b])
        w=constrain(w)
        x,y,z=np.moveaxis(w,2,0)
        r=np.stack([195-.565*(x+290)+.825*(z-88),y-60,-95-.825*(x+290)-.565*(z-88)],axis=2)
        # A two-dimensional observation, not a 3-D hand measurement. Raw unclipped
        # centroids are retained as evidence for both panes.
        sim,real=[np.array([v[k][:3]for v in f[a:b]]) for k in (2,3)]
        sim[abs(sim[:,2])>64,2]=np.nan
        roll=gaussian_filter1d(median_filter(filled(sim[:,2:3].copy()),size=(7,1),mode='nearest'),2,axis=0)[:,0]
        tracks.extend([np.r_[rr.ravel(),q,np.nan_to_num(u[:2],nan=-1),np.nan_to_num(v[:2],nan=-1)].round(1).tolist() for rr,q,u,v in zip(r,roll,sim,real)])
    print('ranges mm',np.percentile(np.array(tracks)[:,:3],[0,50,100],axis=0))
    Path(out).write_text(json.dumps(dict(fps=25,cuts=cuts,frames=tracks),separators=(',',':')))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('video')
    p.add_argument('--out',default='cable.json')
    args=p.parse_args()
    export(decode(args.video),args.out)
