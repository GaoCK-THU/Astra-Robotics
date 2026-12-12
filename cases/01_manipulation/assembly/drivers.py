"""Additional layout-calibrated XPBD runs at the editorial clock.
Distances in m, forces in N. The arrays below are pose landmarks, not chart data.
"""
import os,ctypes as C,tempfile,subprocess
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.interpolate import PchipInterpolator
from seal import SOURCE,compute as ring

DURATION={4:7.,5:4.25,6:3.,7:2.75}
RATE={4:2400,5:960,6:4800,7:5760}
COUNT={4:65,5:403,6:49,7:121}
STRIDE=120

def ramp(t,a,b):
    x=np.clip((t-a)/(b-a),0.,1.)
    return x*x*(3.-2.*x)

def sampled(t,points):
    x,y=np.asarray(points).T
    return PchipInterpolator(x,y)(np.clip(t,x[0],x[-1]))

def drive(n,j,t,bearings=(.437,459)):
    q=np.zeros((len(t),2,3))
    if n==4:
        # Front view in the input. Each pair gives the right gripper position.
        px=[982,982,982,984,986,992,1002,1014,1026,1040,1046,1056,1064,1068,
            1076,1092,1114,1124,1130,1138,1146,1154,1170,1184,1196,1208,1218,
            1228,1232,1238,1240,1242]
        py=[410,410,410,410,408,403,398,397,398,401,413,431,453,471,493,507,
            504,490,474,449,426,408,397,396,407,419,428,436,443,451+.25*(bearings[1]-459),457+.75*(bearings[1]-459),bearings[1]]
        t0=np.arange(len(px))*.2
        q[:,1,0]=(PchipInterpolator(t0,px)(t.clip(0,t0[-1]))-1022)/580
        q[:,1,1]=.47+(440-PchipInterpolator(t0,py)(t.clip(0,t0[-1])))/580
        # Left tip is occluded early. Constrain the approach and terminal bearing
        # using the visible wrist and its late appearance in front view.
        q[:,0,0]=sampled(t,[[0,-.543],[.58,-.54],[1.6,-.472],[2.6,-.383],[3.22,-.313],[4.25,-.203],[5.38,-.138],[6.2,-.12]])
        q[:,0,1]=sampled(t,[[0,.118],[.6,.121],[1.6,.139],[2.46,.16],[3.25,.26],[4,.366],[4.7,.42],[5.38,.435],[6.14,bearings[0]]])
        q[:,:,2]=-.22
    if n==5:
        # Centres of the two grip plates every 0.2 s in the close-up.
        yt=[389,388,385,387,395,412,434,458,478,497,509,513,514,514,514,503,481,481]
        yt2=[[388,387,387,394,418,439,442,467,503,514,514,514,514,513,514,503,482,482],
             [395,395,395,403,427,448,452,452,451,452,475,519,525,525,526,514,493,493]]
        xt=[169,169,170,170,170,170,170,170,170,170,170,170,170,169,169,152,126,125]
        xt2=[[169,170,170,172,179,183,185,180,172,170,170,170,169,168,169,152,126,125],
             [465,465,465,463,456,451,450,450,450,450,455,463,465,464,465,482,508,509]]
        for i in range(2):
            samp=lambda y: PchipInterpolator(.2*np.arange(len(y)),y)(t.clip(0,3.4))
            timeY=yt2[i] if j else np.array(yt)+i*9
            center=samp(xt2[i]) if j else samp(xt)*(1-2*i)+i*635
            q[:,i,0]=(center-317.5)/831+(2*i-1)*.015
            q[:,i,1]=(710.-samp(timeY)+(2*i-1)*4.3)/782
        q[:1,:,1]=q[0,:,1].mean()
    if n==7:
        # Gripper travel from tracks in both cutaways. Scale from 95 mm change
        # of grip separation (238 pixels) at fixed camera settings.
        dx=sampled(t,[[0,0],[.2,.00015],[.4,.0004],[.6,.004],[.8,.0151],[1.,.0285],
                      [1.2,.0368],[1.4,.038],[1.65,.038],[1.95,.0378]])
        release=ramp(t,1.78,2.28)
        q[:,0,0]=.0635+dx-.193
        q[:,1,0]=.0635+dx-(.053+.095*j)
        q[:,:,1]=(.206+.034*release)[:,None]
    return q

def native(tmp):
    code=SOURCE
    dll=Path(tmp)/'solver.so'
    subprocess.run([os.environ.get('CXX','c++'),'-O3','-std=c++17','-shared','-fPIC',str(code),'-o',str(dll)],check=True)
    solve=C.CDLL(str(dll)).step_task
    solve.restype=None
    solve.argtypes=[C.c_int]*4+[C.c_double]+[np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')]*4
    return solve

def run(solve,n,j,config=None,multiplier=1):
    if n==6:return ring(multiplier)
    params={4:[130.,.043,.018,1.04,1.4e-5,.68,2.855,5.70,.51,.49,.095,.424,469,1.32],
            5:[.400,.174,.245,5600.,70.,2.32e-5,.37,2.83,7.],
            7:[1.16e6,1100.,.120,3000.,125.,.2604,.098,1.71]}
    hz=RATE[n]*multiplier;steps=round(hz*DURATION[n]);stride=hz//STRIDE
    positions=np.zeros((steps//stride+1,COUNT[n],3))
    stats=np.zeros((len(positions),18))
    if config is not None:
        if n==5 and len(config)==8:config=[*config,10.]
        config=[*config,*params[n][len(config):]]
        assert len(config)==len(params[n])
    params_run=config or params[n]
    q=drive(n,j,np.arange(steps+1)/hz,params_run[11:13])
    solve(n,steps,stride,26 if n==4 else 18 if n==5 else 12,1./hz,q,
          np.asarray(config or params[n],float),positions,stats)
    assert np.isfinite(positions).all() and np.isfinite(stats).all()
    return positions,stats

def solves(multiplier=1):
    with tempfile.TemporaryDirectory() as temp:
        solver=native(temp)
        jobs=[(4,0),(5,0),(5,1),(6,0),(7,0),(7,1)]
        with ThreadPoolExecutor(3) as pool:
            out=list(pool.map(lambda job:run(solver,*job,multiplier=multiplier),jobs))
        return {str(n)+str(a):r for (n,a),r in zip(jobs,out)}

if __name__=='__main__':
    for key,(x,s) in solves().items():
        print(key,'end',s[-1].round(5),'peak',s.max(0).round(4))
        if key=='40':print(s[::24,[0,3,4,5,6]].round(3))
