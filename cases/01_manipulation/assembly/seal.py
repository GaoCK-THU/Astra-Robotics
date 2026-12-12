"""Re-run the same compliant ring solver with dimensions and sleeve travel estimated from layout."""
from pathlib import Path
import tempfile, ctypes as C, subprocess, os
import numpy as np
from scipy.interpolate import PchipInterpolator

SOURCE=Path(__file__).resolve().with_name('kernel.cpp')
# Optical centre of the left face of the split sleeve. Local y from upper viewport edge.
edge=[76,76,76,76,76,76,76,78,82,86,99,108,129,156,171,186,216,247,262,277,303,315,336,349,354,358,358,359,359,359,359,352,340,294,264,227,145,64,28]
height=PchipInterpolator(np.r_[np.arange(len(edge))/20,2.05,2.15,3.],
                         np.r_[(904.-np.array(edge))/3390,.303,.309,.309])

def build():
    with tempfile.TemporaryDirectory() as tmp:
        code=SOURCE
        filename=Path(tmp)/'pbd.so'
        subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-O3','-fPIC','-shared',str(code),'-o',str(filename)],check=True)
        solver=C.CDLL(str(filename)).step_task
        solver.restype=None
        solver.argtypes=[C.c_int]*4+[C.c_double]+[np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')]*4
        return solver

_solver=None

def compute(multiplier=1,config=None,offset=.00345):
        global _solver
        if _solver is None:_solver=build()
        solver=_solver
        rate=4800*multiplier
        time=np.arange(3*rate+1)/rate
        drive=np.zeros((len(time),2,3))
        drive[:,0,1]=height(time)+.125-offset*np.exp(-((time-.953)/.247)**4)
        params=np.array(config or [9.,.025,.135,.78,54000.,280.])
        x=np.zeros((361,49,3));stats=np.zeros((361,18))
        solver(6,3*rate,40*multiplier,12,1/rate,drive,params,x,stats)
        assert np.isfinite(x).all()
        return x,stats
if __name__=='__main__':
    x,s=compute()
    print(s[70:180:10,:].round(5))
    print('peak',s.max(axis=0),'end',s[-1],'first hit',np.flatnonzero(s[:,5]==48)[0]/120)
