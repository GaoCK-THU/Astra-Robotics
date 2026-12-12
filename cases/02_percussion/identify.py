"""Constrained identification of the opening left-stick stroke from its peak and cue time.
Only change the smooth joint reference clock and the feedforward reference on the first stroke.
All forces/measured motion, modal states and pressure are integrated again.
"""
from pathlib import Path
import sys,numpy as np
here=Path(__file__).resolve().parent
import simulate as sim
def deform(a,speed,dt,rise):
 t=np.arange(len(a))/500
 phase=t-2.847
 g=np.exp(-(phase/np.where(phase<0,.078,rise))**4)
 v=t+((speed-1)*phase+dt*.001)*g
 scale=np.gradient(v)*500
 q=a.copy()
 for k in [*range(13,22),*range(33,40)]:
  q[:,k]=np.interp(v,t,a[:,k])
  if k>=33 and k<40:q[:,k]*=scale
 for j in (13,18):q[:,j:j+4]/=np.linalg.norm(q[:,j:j+4],axis=1,keepdims=True)
 q[np.abs(phase)>.18]=a[np.abs(phase)>.18]
 for cue in sim.SCORE:
  if cue.get('R')=='ride':right_retract(q,a,t,cue['t'])
 return q

def right_retract(command,source,t,onset):
 """Ride strokes. Program a short dwell in the right-arm servo reference.
 Only reference angles and angular speeds change. Keep applied torques,
 sensed state, integration clock and mechanical rebound feedback intact.
 """
 from scipy.interpolate import CubicHermiteSpline
 age=t-onset
 brake,stop,release,finish=.011,.017,.066,.318
 active=(age>brake)&(age<finish)
 ramp=CubicHermiteSpline([brake,stop,release,finish],
                           [brake,.014,.014,finish],[1.,0.,0.,1.])
 with_time=onset+ramp(age[active])
 rate=ramp(age[active],1)
 for k in range(4,13):
  command[active,k]=np.interp(with_time,t,source[:,k])
 for k in range(26,33):
  command[active,k]=np.interp(with_time,t,source[:,k])*rate
 for start in (4,9):
  cmd=command[active,start:start+4]
  command[active,start:start+4]=cmd/np.linalg.norm(cmd,axis=1,keepdims=True)
