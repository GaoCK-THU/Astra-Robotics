"""Dashboards typeset and plotted directly from marker coordinates and solver trajectories."""
from cameras import *
from PIL import Image,ImageFont,ImageDraw
import functools,csv
from cable_track import P,pinhole,cube
colors=[(30,173,146),(221,150,50),(147,119,245)]
grey=(166,166,166);white=(249,249,249);pink=(255,119,152)
V=np.array([[-.565,0,.825],[0,1,0],[-.825,0,-.565]])
# Invert the horizontal rotation used in cable_track.py, retaining exact metric scale.
V[:,[0,2]]/=np.sqrt(.565**2+.825**2)
truth=(ref-[195,-60,-95])@V+[-290,0,88]
trial=(sim-[195,-60,-95])@V+[-290,0,88]
diff=trial[:,1:9]-truth[:,1:9]
delta=diff.mean(1)
rms=np.sqrt((diff**2).sum(2).mean(1))
top=trial[:,:,[0,2]]*.3226+[586.8,611.5]
ortho=pinhole(trial,P)
# Rising-end highlights come from the simulated moving jaw, never video time.
raised=sim[:,0,1]>210.
dt=np.arange(len(truth))/25.
def metrics():
 out=[]
 with (here/'trace.csv').open('w') as fp:
    writer=csv.writer(fp);writer.writerow(['frame','segment','relative_s','mean_dx_mm','mean_dy_mm','mean_dz_mm','rms_mm','score_frame'])
    for n,(a,b) in enumerate(zip(cuts,cuts[1:])):
        mask=valid[a:b]
        vals=rms[a:b][mask]
        for i in range(a,b):
            writer.writerow([i,n+1,'%.2f'%((i-a)/25),*['%.5f'%v for v in [*delta[i],rms[i]]],int(mask[i-a])])
        out.append(dict(segment=n+1,from_frame=int(a),until_exclusive=int(b),rmse_mm=float(np.sqrt((vals**2).mean())),max_frame_rmse_mm=float(vals.max())))
 (here/'statistics.json').write_text(json.dumps(out,indent=2))
 return out
def txt(im,x,y,s,h=9,color=white,w=0,rotate=0,align='l',bold=False):
 m=glyph(s,h,color,w,rotate,bold)
 if align=='c':x-=m.width*.5
 if align=='r':x-=m.width
 im.paste(m,(int(round(x)),int(round(y))),m)
@functools.lru_cache(1024)
def glyph(s,h,color,w,rotate,bold):
 f=typeface(bold);l,t,r,b=f.getbbox(s)
 m=Image.new('L',(r-l+4,b-t+4));ImageDraw.Draw(m).text((2-l,2-t),s,font=f,fill=255)
 if rotate:m=m.rotate(rotate,expand=True,resample=Image.Resampling.BICUBIC)
 m=m.resize((w or int(m.width*h/m.height+.5),h),Image.Resampling.LANCZOS)
 a=Image.new('RGBA',m.size,color);a.putalpha(m)
 return a
@functools.lru_cache()
def typeface(bold):
 for f in ['/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf','DejaVuSans.ttf']:
    try:return ImageFont.truetype(f,90)
    except OSError:pass
 raise RuntimeError('Install Arial or DejaVuSans.ttf')
def pt(v):return tuple(np.round(np.array(v)*16).astype('int32'))
def line(im,a,b,c,t=1):cv2.line(im,pt(a),pt(b),c,t,cv2.LINE_AA,4)
def path(im,v,c,t=1):cv2.polylines(im,[np.round(v*16).astype('int32')],False,c,t,cv2.LINE_AA,4)
def dot(im,v,c,r):
    x,y=np.rint(v).astype(int)
    if x<4 or y<4 or x>=im.shape[1]-4 or y>=im.shape[0]-4:return
    dy=v[1]-y;dx=v[0]-x
    mask=disc(round(dx*8),round(dy*8),r)
    rect=im[y-3:y+4,x-3:x+4]
    rect[:]=rect*(1-mask)+np.array(c)*mask
@functools.lru_cache(512)
def disc(i,j,r):
    y,x=np.mgrid[-3:4,-3:4]
    return np.clip(r+.45-np.hypot(x-i/8,y-j/8),0,1)[:,:,None]
def frame():
 im=Image.new('RGB',(1280,720))
 d=ImageDraw.Draw(im)
 for x,w in [(16,624),(648,617)]:
    d.rounded_rectangle((x,431,x+w-1,679),radius=10,fill=(10,10,10))
 txt(im,23,17,'Cable motion calibration',19,w=248)
 txt(im,24,45,'Video-derived endpoint motion and simulated cable dynamics',10,grey,w=316)
 d.rounded_rectangle((24,65,26,76),1,fill=(141,145,255))
 d.rounded_rectangle((648,65,650,76),1,fill=(248,248,248))
 txt(im,33,65,'Simulation · Rigid-link cable model',11,w=198)
 txt(im,657,65,'Reconstructed lab view',10,w=124)
 txt(im,29,440,'Simulated marker tracks',10,w=137)
 txt(im,40,474,'3D view',9,w=40)
 txt(im,393,469,'Top view X–Z',10,w=69)
 txt(im,408,451,'n1 gripper',8,grey,w=42)
 txt(im,508,452,'n5',7,grey,w=10)
 txt(im,577,451,'n10 clamp',8,grey,w=41)
 palette=np.linspace([70,47,242],[255,255,255],173).astype('uint8')[None].repeat(6,0)
 im.paste(Image.fromarray(palette),(427,443))
 txt(im,661,440,'Marker error | Simulation output',11,w=193)
 txt(im,693,462,'Mean offset from reference (markers n2–n9)',10,w=226)
 txt(im,1150,473,'Error now (mm)',10,w=74)
 txt(im,1150,556,'RMSE now',8,w=50)
 txt(im,661,540,'error (mm)',47,grey,w=9,rotate=90,align='c')
 txt(im,913,670,'time (s)',9,grey,w=32,align='c')
 for x,c,s,w in zip([947,991,1070,1114,1181],colors+[(94,37,56),(44,21,118)],['ΔX','ΔY vertical','ΔZ','± RMSE','end raised'],[12,45,12,33,44]):
    if x<1100:d.line((x,445,x+16,445),fill=c,width=1)
    else:d.rectangle((x,443,x+15,448),fill=c)
    txt(im,x+23,441,s,8,grey,w=w)
 for k,c in enumerate(colors):
    y=491+k*16
    d.rectangle((1151,y,1158,y+6),fill=c)
    txt(im,1163,y,'Δ'+'XYZ'[k],8,grey,w=12)
 txt(im,506,679,'X (mm)',9,grey,32,align='c')
 txt(im,355,555,'Z (mm)',32,grey,8,90)
 txt(im,279,543,'Y up (mm)',40,grey,8,90)
 txt(im,122,664,'X (mm)',15,grey,29,-13)
 txt(im,236,656,'Z (mm)',20,grey,27,31)
 for x in range(-600,101,100):
    xx=586.8+.3226*x
    txt(im,xx,667,str(x),7,grey,align='c')
 for z in range(-400,101,100):
    yy=611.5+.3226*z
    txt(im,388,yy-3,str(z),7,grey,align='r')
 for v in [-50,-25,0,25,50]:
    txt(im,688,560-v*1.75,('%+d'%v)if v else '0',7,grey,align='r')
 a=np.asarray(im).copy()
 for x in range(-600,101,100):
    xx=586.8+.3226*x
    line(a,[xx,483],[xx,660],(72,72,72)if x==-600 else (27,27,27))
    line(a,[xx,660],[xx,663],(66,66,66))
 for z in range(-400,151,100):
    yy=611.5+.3226*z
    line(a,[393,yy],[620,yy],(26,26,26))
    line(a,[390,yy],[393,yy],(61,61,61))
 line(a,[393,660],[620,660],(72,72,72))
 def wire(v):path(a,pinhole(np.array(v),P),(24,24,25))
 for x in range(-600,101,200):
    wire([[x,0,-400],[x,0,150],[x,700,150]])
 for z in range(-400,151,200):
    wire([[-600,700,z],[-600,0,z],[100,0,z]])
 for y in range(0,701,200):
    wire([[-600,y,-400],[-600,y,150],[100,y,150]])
    wire([[100,y,150],[100,y,115]])
 for u,v in [([-600,0,-400],[100,0,-400]),([100,0,-400],[100,0,150]),([100,0,150],[100,700,150])]:
    path(a,pinhole(np.array([u,v]),P),(66,66,68))
 im=Image.fromarray(a)
 for x in range(-600,101,200):
    u,v=pinhole(np.array([x,0,-400]),P)
    txt(im,u,v+10,str(x),7,grey,align='c')
 for z in range(-400,151,200):
    u,v=pinhole(np.array([100,0,z]),P)
    txt(im,u+8,v+8,str(z),7,grey,align='c')
 for y in range(0,700,200):
    u,v=pinhole(np.array([100,y,150]),P)
    txt(im,u+5,v-2,str(y),7,grey)
 return np.array(im)
def panel(base,k,metrics):
    a,b=cuts[k:k+2]
    ann=base.copy()
    hot=raised[a:b]
    edges=np.flatnonzero(np.diff(np.r_[False,hot,False]))
    for lo,hi in edges.reshape(-1,2):
        ann[476:651,round(693+440*lo/(b-a)):round(693+440*hi/(b-a))]=[15,13,39]
    tick=1 if b-a<=210 else 2
    dur=(b-a-1)/25
    tx=np.arange(0,dur+.001,tick)
    xs=693+440*tx/dur
    for v,x in zip(tx,xs):
        line(ann,[x,476],[x,651],(33,32,45))
    for v in [-50,-25,0,25,50]:
        y=563.5-1.75*v
        line(ann,[693,y],[1134,y],(33,32,45))
    line(ann,[693,476],[693,651],(71,71,73))
    line(ann,[693,651],[1134,651],(71,71,73))
    x=np.linspace(693,1133,b-a);y=rms[a:b]*1.75
    s=np.vstack([np.c_[x,563.5+y],np.c_[x,563.5-y][::-1]])
    cv2.fillPoly(ann,[np.round(s*16).astype('int32')],(66,28,48),cv2.LINE_AA,4)
    for j,c in enumerate(colors):
        path(ann,np.c_[x,563.5-1.75*delta[a:b,j]],c)
    # Fine line anti-aliasing at native display resolution.
    band=ann[475:653,692:1135]
    cv2.GaussianBlur(band,(3,3),.54,dst=band)
    im=Image.fromarray(ann)
    m=metrics[k]
    txt(im,1150,598,'Clip RMSE  %.1f mm'%m['rmse_mm'],9,grey,w=90)
    txt(im,1150,613,'Clip max  %.1f mm'%m['max_frame_rmse_mm'],9,grey,w=84)
    for v,q in zip(tx,xs):txt(im,q,658,str(int(v)),7,grey,align='c')
    return np.array(im)
def overlay(a,i):
    k=np.searchsorted(cuts,i,side='right')-1
    start,end=cuts[k:k+2]
    for t in [top,ortho]:
        p=t[i]
        # short persistence trails with per-marker intensity.
        for j in range(1,20,3):
            if i-j<start:break
            z=t[max(i-j-2,start):i-j+2]
            for n in range(9):
                val=int((1-.045*j)*(57-2*n))
                path(a,z[:,n],(10+val,10+val,10+val+13))
        path(a,p,(124,124,142))
        for m,v in enumerate(p):
            c=(244-18*m,242-20*m,255-3*m)
            dot(a,v,(7,7,12),2.55)
            dot(a,v,c,1.75 if t is top else 1.65)
    x=693+440*(i-start)/(end-start-1)
    line(a,[x,476],[x,650],(240,240,244))
    for j in range(3):
        p=(x,563.5-1.75*delta[i,j])
        dot(a,p,(8,7,13),2.1);dot(a,p,colors[j],1.4)
    sub=Image.fromarray(a[486:593,1147:1254].copy())
    for j in range(3):
        txt(sub,84,5+16*j,'%+.1f'%delta[i,j],8,(233,233,234),align='r')
    txt(sub,4,87,'%.1f mm'%rms[i],15,pink,w=78 if rms[i]>=10 else 67)
    a[486:593,1147:1254]=np.asarray(sub)
