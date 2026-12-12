"""Bottle Cartesian servo, SI, inverse actuator dynamics prior to each integration.
No video, measurement trace or desired flow signal is read in this module.
"""
import numpy as np,json,sys
from pathlib import Path
from scipy.interpolate import PchipInterpolator
def drive(delay=.21803,level=93.33547,final=100.59426,off=35.3949,power=1.65,ry=0,rx=0,omega=68):
 h=1/600
 t=523/30+np.arange(877*20)*h
 def ramp(s,e):
    u=np.clip((t-s)/(e-s),0,1);return u*u*(3-2*u)
 # Translation set points of the spout. Calibrated once, frozen before simulation.
 pts=np.array([[27.50,-75,228],[28,-75,228],[28.5,-67.49,231.5],[29,-40.45,237.87],
  [29.5,-2.414,231.79],[30,34.68,205.36],[30.5,59.98,166.85],[31,68.50,129.70],
  [31.5,68.11,109.92],[31.90,67.52,105.67],[35.45,67.52,105.67],[35.75,64.17,148.42],
  [36,13.77,236.21],[36.25,-23.54,241.33],[36.5,-60.79,234.12],[36.8,-75,228],[37.5,-75,228]])
 x,y=PchipInterpolator(pts[:,0],pts[:,1:]*.001)(np.clip(t,27.50,37.5)).T
 y+=.054*(ramp(20.32,21.29)-ramp(43.65,44.54)-1)
 mid=ramp(29,31.3)-ramp(35.47,36.44)
 a=np.deg2rad(level+(final-level)*np.clip((t-32)/3.48,0,1)**power)*(ramp(28.18,31.85+delay)-ramp(off,off+.73))
 # Wrist retracts while the paddle is rotating back.
 a+=np.deg2rad(9.45)*(ramp(35.6,35.86)-ramp(35.86,36.17))
 target=np.stack([x+.001*rx*mid,y+.001*ry*mid,a],1)
 q=target[0].copy();v=np.zeros(3);out=[];acc=[]
 for i,b in enumerate(target):
    speed=(b-target[max(0,i-1)])/h
    u=omega**2*(b-q)+2*omega*(speed-v)
    u=np.clip(u,[-6,-6,-35],[6,6,35])
    v+=h*u;q+=h*v
    out.append(q.copy());acc.append(u.copy())
 q=np.array(out)
 return np.c_[q[:,0],q[:,1],np.zeros(len(q)),np.sin(q[:,2]),np.cos(q[:,2])].astype('<f4')
def export(tag,args):
 a=drive(**args); a.tofile(tag+'.bin')
 Path(tag+'.json').write_text(json.dumps(args,indent=2))
if __name__=='__main__':
 export(sys.argv[1],json.loads(Path(sys.argv[1]+'.json').read_text()))
