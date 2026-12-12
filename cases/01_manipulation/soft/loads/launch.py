# Calibrate release time, servo velocity and restitution before simulation.
from pathlib import Path
import numpy as np,sys,subprocess
def command(base,speed,release):
    d=base.copy()
    # Brake the downward axis before reversing. The servo trajectory has
    # continuous velocity at both ends. Never assign a pose to the payload.
    bag=d[:,0]==1
    u=np.clip((d[bag,1]-(release-3.6))/5.,0,1)
    d[bag,3]-=.046*speed*u*u*(3.-2.*u)
    return d
def run(speed,release,e,nut,tag="trial",hz=1440):
    d=command(np.loadtxt('drive.txt'),speed,release)
    np.savetxt(tag+'.txt',d,fmt=['%d','%d']+['%.9f']*5)
    subprocess.run(['./loads',tag+'.txt',tag+'.csv',str(hz),str(e),'.338','.0191','1',str(release),str(nut)],check=True,stdout=subprocess.DEVNULL)
if __name__=='__main__':run(*map(float,sys.argv[1:5]),*sys.argv[5:])
