"""Procedural metric staged views. A compact depth-buffered renderer plus matte lighting."""
from cameras import *
from ctypes import c_float as fl, c_void_p as ptr,c_int as it,CDLL
import subprocess
import sys
mac = sys.platform == 'darwin'
library = here / ('raster.dylib' if mac else 'raster.so')
if not library.exists() or (here/'raster.cpp').stat().st_mtime > library.stat().st_mtime:
    flags=['-dynamiclib'] if mac else ['-shared','-fPIC']
    subprocess.run(['c++','-std=c++17','-O3',*flags,str(here/'raster.cpp'),'-o',str(library)],check=True)
R=CDLL(str(library))
for fn,args in {'setup':[ptr,ptr,it,fl],'prism':[ptr,it],'wire':[ptr,it,fl,it,fl],'cable':[ptr,it],'handle':[fl]*6+[it],'wrist':[fl]*7,'wrist2':[fl]*9,'kinematics':[ptr]}.items():
 f=getattr(R,fn);f.argtypes=args;f.restype=None
def col(n):return (n>>16&255,n>>8&255,n&255)
K=2
def points(q):return np.round((np.array(q)-[0,82.5])*K).astype('int32')
def scene(j):
    rng=np.random.default_rng(123)
    Y,X=np.mgrid[:342*K,:608*K]/K; Y+=82.5
    if j:
        B=208+X*.013-44*np.exp(-((X-125)/48)**2)-30*np.exp(-((X-454)/37)**2)-17*np.exp(-((X-285)/109)**2)-8*np.clip((Y-137)/120,0,1)
        for x,y in [(227,169),(430,199)]:B-=48*np.exp(-((X-x)/48)**2-((Y-y)/51)**2)
        # Indirect light fades toward the lower rail.
        B+=6*np.clip((250-X)/150,0,1)-11*np.clip((Y-137)/90,0,1)*np.clip((295-X)/150,0,1)
        B+=4*np.exp(-((X-365)/100)**2)-11*np.exp(-((X-489)/38)**2)
    else:B=236+1.5*(Y<209)+.8*X/608
    img=np.clip(B[:,:,None]+([-1,-1,-1] if j else [-1,-1,-3]),0,255).astype('uint8')
    z=np.full(img.shape[:2],500.,'f')
    F=par[j][-1]
    R.setup(img.ctypes.data,z.ctypes.data,K,F)
    def point(x,y,d):return [(x-304)*(1+d/F),(y-253.5)*(1+d/F),d]
    def quad(v,c,d):
        p=np.array([point(x,y,w)for (x,y),w in zip(v,np.broadcast_to(d,4))],'f')
        R.prism(p.ctypes.data,c)
    def tube(v,r,c,d,sh=18):
        p=np.array([point(x,y,w)for (x,y),w in zip(v,np.broadcast_to(d,len(v)))],'f')
        R.wire(p.ctypes.data,len(v),r*(1+np.mean(d)/F),c,sh)
    def curve(a,b,c,d,r,color,dep):
        u=np.linspace(0,1,45)[:,None]
        uv=(1-u)**3*a+3*(1-u)**2*u*b+3*(1-u)*u*u*c+u**3*d
        tube(uv,r,color,dep)
    # Wall extrusions with stainless channels, tie wraps and binocular tracking heads.
    if j:
        quad([(0,247),(155,219),(613,320),(0,416)],0x5c5d5e,440)
        quad([(0,307),(282,249),(292,259),(0,317)],0xc5c5c5,431)
        quad([(245,274),(289,257),(341,276),(282,299)],0x8f8c8c,429)
        for A,B in [([0,241],[157,215]),([154,215],[620,314]),([155,214],[147,55]),([456,285],[464,54])]:
            a=np.array(A); b=np.array(B);q=b-a;n=np.array([-q[1],q[0]])/np.linalg.norm(q)
            for i,l,c in [(0,11,0x757578),(-2,10,0x8c8f92),(-8,3,0xa3a6ab),(1,1,0x98999d),(6,1,0x75777a),(-5,.7,0xe2e2e2),(11,1.4,0x414147)]:
                quad([a+(i-l)*n,b+(i-l)*n,b+(i+l)*n,a+(i+l)*n],c,395-i*.01-l*.001 if l==11 else 390+l*.09)
        for x in [250,344,539]:
            y=215+(x-154)*.212
            tube([(x,y+11),(x+1,y-10),(x+12,y-15)],.8,0x24242b,342)
        tube([(451,278),(458,60)],4.6,0x303038,322)
        for x,y,s in [(207,140,1),(404,159,1.08)]:
            def ring(rad,c,dep,offset=(0,0)):
                a=np.linspace(0,2*np.pi,81)
                tube(np.c_[x+offset[0]+rad*s*np.sin(a),y+offset[1]+rad*s*np.cos(a)],2.3,c,dep,-1)
            curve([x-41,y+53],[x-25,y+61],[x+64,y-5],[x+28,y+11],1.4,0x191b29,336)
            tube([(x-44,y+48),(x-20,y+47),(x,y+27)],7,0x22232a,330)
            tube([(x-49,y+49),(x-56,y+28),(x-37,y+27),(x,y+37)],2.3,0x808083,325)
            for radius,d,c in [(31,321,0x101116),(30,320,0x0c0e12)]:
                quad([(x+radius*s*u,y+radius*s*v)for u,v in ((0,-1.13),(1.13,0),(0,1.13),(-1.13,0))],c,d)
            quad([(x-9,y+32),(x+9,y+32),(x+4,y+52),(x-7,y+52)],0x18181e,319)
            for rr,c in [(19,0x286867),(17,0xb2ffff),(15,0xd7fff9),(13,0x8bccc7),(11,0x223235),(9,0x19232a),(4,0x10131d)]:
                ring(rr,c,300+rr*.5)
            for a in np.arange(20)*np.pi/10:
                p=np.array([x,y])+16*s*np.array([np.cos(a),np.sin(a)])
                tube([p,p+[0,.45]],1.2,0xffffff,293,-1)
            for i in [-1,1]:
                tube([(x+i*3,y-27*s),(x+i*3,y-24*s)],2.7,0xff2915,289,-1)
                tube([(x+i*3,y-27*s),(x+i*3,y-25*s)],1.1,0xff7512,286,-1)
            tube([(x+1,y-1),(x+2,y)],1.3,0x747d7f,291,-1)
            if x==207:
                curve([157,200],[161,215],[193,180],[182,166],1.65,0x1e1f24,238)
                curve([157,202],[165,212],[185,179],[176,163],1.1,0x343442,236)
                curve([210,177],[222,178],[255,151],[239,147],1.2,0x303139,247)
                tube([(151,210),(158,177),(164,149)],3.,0x9999a0,231)
                tube([(141,218),(153,207),(174,216)],3.1,0xa6a5a9,228)
                tube([(161,214),(149,218)],1.7,0x656569,224)
                tube([(164,201),(160,203)],1.8,0xd9d8dd,222)
            else:
                tube([(453,264),(468,218),(462,200)],.85,0xd5d5d7,220)
    # Drilled optical table as perspective plane with procedural circular wells.
    A=np.array([334,278]) if not j else np.array([338,279])
    L=np.array([[-20.6,7.8],[23,5.45]]) if not j else np.array([[-6.7,1.55],[8.6,2.03]])
    def floor(x,y):
        a=np.array([x,y])@L
        return A+a/(1-a[1]*(.0037 if not j else .0043))
    if j:
        p=np.array([[0,325],[211,275],[286,291],[337,279],[610,344],[608,426],[0,426]])
        mask=np.zeros(z.shape,'uint8');cv2.fillPoly(mask,[points(p)],255)
        d=mask>0
        b=89+4*X/608+1*(Y-313)/102-3*np.cos(X/89)-8*np.exp(-((X-207)/63)**2)-17*np.exp(-((X-404)/51)**2-((Y-395)/20)**2)
        # Low-frequency illumination and cast shadows across the metal top.
        b += 12*np.exp(-((X-33)/65)**2) - 7*np.exp(-((X-150)/98)**2)
        b += 6*np.exp(-((X-340)/80)**2) - 10*np.exp(-((X-465)/40)**2)
        b += 10*np.exp(-((X-557)/45)**2) - 11*np.clip((Y-326)/95,0,1)
        base=np.clip(b[:,:,None]+[-1,1,1],0,255).astype('uint8')
        refl=np.exp(-((X-227)/100)**2-((Y-310)/39)**2)
        base[:,:,1]+=np.uint8(8*refl)
        base[:,:,2]+=np.uint8(7*refl)
        img[d]=base[d];z[d]=(315-(Y[d]-278)*.5)
        # Brushed aluminium lip behind the optical table.
        quad([(469,292),(613,323),(613,346),(469,312)],0xb9b9bc,241)
        tube([(476,297),(612,326)],1.15,0xcfd2d2,225)
        for x0 in [491,537,584]:
            y0=300+(x0-491)*.215
            tube([(x0,y0),(x0+5,y0+7)],1.2,0x56575b,180)
        for i in range(4):
            a=357+i*66;b=285+i*15.5
            tube([(a,b),(a+35,b+8)],.82,0xd5c963,155,-1)
    else:
        quad([(0,404),(334,278),(610,343),(610,429)],0x28292b,185)
        quad([(0,404),(0,430),(610,430),(610,428)],0x28292b,184)
    m=np.array(json.loads((here/'table.json').read_text())[j])
    if j:ix=np.mgrid[-38:66,-54:43]
    else:ix=np.mgrid[-3:25,-3:23]
    seeds=np.c_[ix.reshape(2,-1).T,np.ones(ix[0].size)]@m.T
    for a,b in seeds[:,:2]/seeds[:,2:]:
        if a<0 or a>=607.7 or b<280 or b>=424:continue
        x,y=points([a,b])
        if j and (z[y,x]>319 or z[y,x]<260):continue
        if not j and z[y,x]>198:continue
        rad=(1.55 if j else 3.57)*(1.0+(b-282)*.0031)
        for offset,c in [(1,0x707071 if j else 0x33343a),(0,0x292a2c if j else 0x121416)]:
            cv2.ellipse(img,(int(x+1),int(y+offset+1)),(round(K*rad),max(1,round(K*rad*.30))),0,0,360,col(c),-1,cv2.LINE_AA)
    if j:
        tube([(382,280),(385,261),(377,247),(397,239),(410,249)],1.25,0x656568,167)
        quad([(374,248),(385,234),(408,239),(398,254)],0x323135,142)
        quad([(370,270),(400,279),(402,296),(383,291)],0x131319,142)
        tube([(370,269),(395,278)],1.6,0x323137,138)
    # Pocketed bench support, fasteners and chamfered locating blocks.
    if j:
        curve([416,390],[503,340],[499,210],[445,161],2.15,0x14161c,114)
        tube([(447,164),(433,157),(393,155)],4.2,0x252630,136)
        tube([(449,163),(457,158),(428,129)],1.6,0xc0c0c5,128)
    x=410 if not j else 410
    def rect(base,y,w,h,t,b,c,d):
        a=np.array([x+base,y]);e=np.array([w,-t]); f=np.array([b,t*.83]); g=np.array([-.022*h,h])
        quad([a,a+e,a+e+f,a+f],c[0],[d,d+15,d,d-14])
        quad([a,a+f,a+f+g,a+g],c[1],[d,d-14,d-14,d])
        quad([a+f,a+f+e,a+f+e+g,a+f+g],c[2],[d-14,d,d,d-14])
    gold=[0xf0ff42,0xbcd02a,0xc8d92d] if j else [0xe2f648,0x9fae28,0x8e9b29]
    blue=[0x1980ad,0x107599,0x127296] if j else [0x125c82,0x146890,0x136388]
    cx=x+3
    rect(-37,411,28,7,12,48,gold,56)
    rect(-18 if not j else -13,372,13,39,6,22 if not j else 13,gold,43)
    for sx in [-1,1]:
        quad([(x+sx*10,384),(x+sx*11,398),(x+sx*21,411),(x+sx*6,415)],0xb5c725,21)
    rect(-13 if not j else -9,279,12,92,6,18 if not j else 13,blue,51)
    rect(-10 if not j else -7,198,12,84,6,18 if not j else 13,blue,57)
    rect(-20,283,20,12 if not j else 8,8,26,blue,20)
    rect(-11 if not j else -6,159,13,41,6,22 if not j else 14,gold,28)
    rect(-19,149 if not j else 154,25,12 if not j else 7,8,28,[0x2d2d31,0x212124,0x202024],12)
    if j:
        for yy,hh,offset in [(202,80,0),(293,84,-3)]:
            for i in (1,3,7,11,13,17):
                tube([(x-6+i+offset,yy),(x-8+i+offset,yy+hh)],.7,0x2c87a5,18)
        for y in (163,285):
            for a in (x-8,x+16):tube([(a,y),(a+.7,y+1)],1.9,0x191e25,4)
        quad([(400,416),(405,409),(422,413),(417,419)],0x3c3d41,1)
    if j:
        # Dark cable hanging behind the top cap and optical calibration wire.
        tube([(445,165),(438,162),(421,165),(402,163)],1.55,0x5d5e68,0)
    for k,(x,y) in enumerate([(205,367),(264,385)]):
        if j:x+=1
        w=28;h=41
        a=np.array([x,y]);b=np.array([w,11.]);c=np.array([30.,-9.]);g=np.array([0,h])
        d=-94
        quad([a+g,a+b+c+g,a+b+c+g+[0,40],a+g+[0,40]],0x0f0f10,d+2)
        quad([a,a+b,a+b+g,a+g],0xcdc9c5 if j else 0xa2a4a2,d)
        quad([a+b,a+b+c,a+b+c+g,a+b+g],0xccc8c4 if j else 0xb0b1ad,d)
        for u,v,offset,color in [(0,.33,0,0xffffff),(.33,.42,0,0xcbcbcb),(.42,.6,3,0xf3f3f3),(.6,.68,0,0xe7e7e7),(.68,1,0,0xffffff)]:
            quad([a+u*c,a+b+u*c,a+b+v*c,a+v*c],color,d-1)
        quad([a+.31*c,a+.7*c,a+.57*c+[0,9],a+.42*c+[0,9]],0xebebea,d-2)
        quad([a+b+.35*c,a+b+.68*c,a+b+.56*c+[0,9],a+b+.47*c+[0,9]],0xfefefe,d-2)
        if j:
            tube([a+5,a+b+3],.6,0xfdfcf8,d-3,-1)
            tube([a+b,a+b+g],.9,0xf6f4f3,d-4,-1)
    return img,z
from arm_control import solve,joints,geometry,BODY_SCALE
par,grip,depth,angles,control=solve()
robot=joints(control)
class Lab:
    def __init__(self,j):
        self.img,self.z=scene(j);self.j=j
        self.p=par[j];self.F=self.p[-1]
        self.depth=self.p[5]
        self.uv=project(ref if j else sim,self.p,j)
    def draw(self,i):
        j=self.j; img=self.img.copy(); z=self.z.copy()
        F=self.F
        R.setup(img.ctypes.data,z.ctypes.data,K,F)
        uv=self.uv[i].copy()
        x,y=grip[j][i]
        self.registered=uv.copy()
        phi,tilt,r=geometry(angles[i],j)
        x-=24+624*j;y-=82.5
        # Depth is referenced to the upper fixture in the procedural set.
        z0=(uv[:,2]-uv[-1,2])*.52-38
        plane=uv[:,:2]-[328+624*j,253.5]
        p=np.c_[plane*(1+z0[:,None]/F),z0].astype('f')
        # The moving socket is a fixed vertex on the handle. No stretchable line
        # or frame-specific registration connects the handle to the endpoint.
        zc=depth[j][i]
        origin=np.array([(x-304)*(1+zc/F),(y-171)*(1+zc/F),zc])
        axis=np.array([np.cos(phi)*np.cos(tilt),np.sin(phi)*np.cos(tilt),np.sin(tilt)])
        self.socket=origin+axis*BODY_SCALE[j]*(23.5 if j else 32.5)
        self.socket_error=np.linalg.norm(self.socket-p[0])
        assert self.socket_error<.0003
        R.cable(p.ctypes.data,j)
        if j:
            R.wrist2(x,y,zc,*robot[i])
        R.handle(x,y,zc,phi,tilt,r,j)
        self.xyz=np.empty((8,3),'f')
        R.kinematics(self.xyz.ctypes.data)
        self.xyz=self.xyz[:8 if j else 2].astype(float)
        assert np.linalg.norm(self.xyz[0]-p[0])<.0003
        if j:assert np.linalg.norm(self.xyz[1]-self.xyz[2])<.0003
        self.projected=self.xyz[:,:2]/(1+self.xyz[:,2:3]/F)+[328+624*j,253.5]
        assert np.linalg.norm(self.projected[0]-uv[0,:2])<.0005
        out=cv2.resize(img,(608,342),interpolation=cv2.INTER_AREA)
        if j:
            out=cv2.GaussianBlur(out,(7,7),0.74)
        return out
if __name__=='__main__':
    import time
    cv2.setNumThreads(1)
    a,b=Lab(0),Lab(1)
    t=time.time()
    cells=[]
    for i in [0,125,250,725,1250,300,400,650,950,1500]:
        cells.append(np.hstack((a.draw(i),b.draw(i))))
    print('ms/frame',100*(time.time()-t))
    cv2.imwrite('check.jpg',np.vstack(cells)[:,:,::-1])
