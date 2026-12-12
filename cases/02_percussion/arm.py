"""Data layout and modal parameter export for live.cpp."""
import numpy as np
from instruments import instrument,membrane_modes,TIPS,PLATES,DRUMS as GEOMETRY

NAMES=['ride','snare','kick']
HEADER=np.dtype([
    ('time','f8'), ('hit','f8',(3,14)), ('position','f8',(3,3)), ('reaction','f8',(3,3)),
    ('wrist','f8',(3,)),('q','f8',(23,)), ('vel','f8',(18,)),('input','f8',(18,)),
    ('returned','f8',(18,)),('impulseError','f8'),('powerError','f8'),('ncon','f8')])
# record.hit columns
CHANNELS=['tipDepthM','tipSpeedMS','surfaceM','surfaceSpeedMS','contactN','gapSpeedMS',
          'gradientU','gradientV','wireN','wires','wireFlow','modalJ','pressureL','pressureR']


def parameters(path,names=NAMES):
    with path.open('w') as out:
        for name in names:
            b=instrument(name)
            radius=(PLATES if b['plate'] else GEOMETRY)[name][0]
            print(int(b['plate']),int(b['wires'] is not None),radius,*TIPS[name][1:3],
                  *b['wireGain'],b['k'],b['beta'],file=out)
            rad=b['radiation']
            np.savetxt(out,np.c_[b['f'],b['mass'],b['damping'],rad[:,0].real,rad[:,0].imag,
                       rad[:,1].real,rad[:,1].imag,b['wa'],b['wb']],fmt='%.16g')
            if b['wires'] is not None:np.savetxt(out,b['wires'],fmt='%.16g')
            if b['plate']:
                _,n,m,s=b['geom']
                desc=np.c_[np.pi*(n+.5),m,s*np.pi/2,np.ones(len(s))]
            else:
                root,m,n,s,amp=membrane_modes()
                desc=np.c_[root,m,s*np.pi/2,amp]
            np.savetxt(out,desc,fmt='%.16g')
            if not b['plate']:
                # Integrated squared gradient from the Laplacian eigenvalue.
                from instruments import polar,membrane,RHO
                r,az=polar(32,56); area=np.pi*radius**2
                grad=area*np.mean(membrane(r,az)**2,axis=1)*(root/radius)**2
                density=GEOMETRY[name][6]
                thickness=density/1390.
                k=3.8e9*thickness/(4*area*(1-.37))
                print(k,k*.78,*grad,file=out)


