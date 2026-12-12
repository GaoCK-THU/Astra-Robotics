"""Read chart coordinates for calibration and audit, never for playback."""
from pathlib import Path
import numpy as np,cv2,json,sys
here=Path(__file__).resolve().parent
def curve(path):
 v=cv2.VideoCapture(str(path)); frames=[];p=[]
 for i in range(240):
  ok,b=v.read();assert ok
  if i%13==0:frames.append(b[436:551,820:1233])
  p.append(b[207:338,920:1124].mean((0,1)))
 v.release()
 img=np.median(frames,0).astype(float)
 line=img[:,:,2]-img[:,:,0]
 # median over multiple playhead positions; use the centre of the yellow stroke
 a=np.maximum(0,line-4.)*np.clip((img[:,:,2]-46)/60,0,1)
 z=a.sum(0)
 k=z>1
 y=(np.arange(len(a))@a)[k]/z[k]
 f=np.maximum(0,(547.6-436-y)*20/107)
 r=np.interp(np.arange(a.shape[1]),np.flatnonzero(k),f)
 r[r<.14]=0
 return np.c_[np.linspace(-10,110,len(r)),r],np.array(p)
if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser(description="Read a 720p contact chart from a local video.")
 parser.add_argument('video',type=Path)
 parser.add_argument('output',type=Path)
 args=parser.parse_args()
 values,_=curve(args.video)
 np.savetxt(args.output,values,fmt='%.5f',delimiter=',',header='ms,force_N')
