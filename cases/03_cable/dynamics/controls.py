"""Drive two terminal axes from observed jaw trajectories. SI units."""
import numpy as np
from pathlib import Path
HERE=Path(__file__).resolve().parent

def unit(v):
    return v/np.maximum(1e-8,np.linalg.norm(v,axis=-1,keepdims=True))
def write(path,length,boundary):
    with open(path,'w') as stream:
        np.savetxt(stream,length[None],fmt='%.11g')
        np.savetxt(stream,boundary,fmt=['%d']+['%.11g']*(boundary.shape[1]-1))
def get_input():
    lengths=np.loadtxt(HERE/'observed.txt',max_rows=1)
    u=np.loadtxt(HERE/'observed.txt',skiprows=1)
    return lengths,u

def settings():
    return [
        # name, central value, search scale, lower bound, upper bound
        ('length_scale',1.010,.012,.965,1.054),
        ('EI',.00050,.00025,.00009,.0023),
        ('viscous_drag',6.,3.,.5,20.),
        ('EA',32.,18.,3.,220.),
        ('moving_spring',.21,.09,.035,.6),('fixed_spring',.17,.08,.035,.6),
        ('angular_damping',.00008,.000045,.00001,.0004),
        ('moving_splay',0,.20,-.6,1.),('fixed_splay',0,.20,-.6,1.),
        ('moving_pitch',0,.13,-.4,.4),('fixed_pitch',0,.13,-.4,.4),
        ('moving_yaw',0,.11,-.4,.4),('fixed_yaw',0,.11,-.4,.4),
        ('moving_pitch_slack',0,.20,-.75,.75),('fixed_pitch_slack',0,.20,-.75,.75),
        ('moving_yaw_slack',0,.18,-.8,.8),('fixed_yaw_slack',0,.18,-.8,.8),
        ('moving_preview_s',0,.028,-.08,.08),('fixed_preview_s',0,.028,-.08,.08),
        ('tip_rate',0,.16,-.6,.6),('base_rate',0,.16,-.6,.6),
        ('moving_yaw_pitch',0,.16,-.5,.5),('fixed_yaw_pitch',0,.16,-.5,.5),
        ('moving_pitch_angle',0,.15,-.6,.6),('fixed_pitch_angle',0,.15,-.6,.6),
        ('grip_segment_scale',0,.05,-.14,.14),('clamp_segment_scale',0,.05,-.14,.14),
        ('moving_splay_slack',0,.4,-1.1,1.1),('fixed_splay_slack',0,.4,-1.1,1.1),
        ('moving_splay_pitch',0,.3,-1.,1.),('fixed_splay_pitch',0,.3,-1.,1.),
        ('moving_splay_yaw',0,.3,-1.,1.),('fixed_splay_yaw',0,.3,-1.,1.),
        ('moving_azimuth',0,.24,-.8,.8),('fixed_azimuth',0,.24,-.8,.8),
        ('moving_azimuth_sag',0,.4,-1.,1.),('fixed_azimuth_sag',0,.4,-1.,1.),
        ('moving_pitch_yaw',0,.24,-.8,.8),('fixed_pitch_yaw',0,.24,-.8,.8),
        ('moving_swing_rate',0,.14,-.5,.5),('fixed_swing_rate',0,.14,-.5,.5),
        ('moving_heave_rate',0,.14,-.5,.5),('fixed_heave_rate',0,.14,-.5,.5),
        ('moving_damping',0,.15,-.6,.6),('fixed_damping',0,.15,-.6,.6),
        ('moving_splay_velocity',0,.12,-.6,.6),('fixed_splay_velocity',0,.12,-.6,.6)
        ]+[(f'section_scale_{j}',0.,.04,-.105,.105)for j in range(2,9)]+[
           (f'{side}_{axis}_{term}',0.,.15,-.5,.5)
           for side in ('moving','fixed') for axis in ('pitch','yaw')
           for term in ('sag_squared','inclination_squared','yaw_pitch','bend','twist','swing','heave')]+[
           (f'{side}_travel_{term}',0.,.005,-.023,.023)
           for side in ('moving','fixed')
           for term in ('preload','sag','pitch','azimuth','bend','twist','vertical','reach','swing','heave','tip_pitch','tip_yaw')]
def command(lengths,u,p,steps):
    # Causal, rate-dependent feed-forward at the two jaws only.
    state=u.copy();k=np.arange(len(u));prev=np.maximum(k-2,np.maximum.accumulate(k*(u[:,0]>0)))
    chord=u[:,4:7]-u[:,1:4]; axis=unit(chord)
    up=np.array([0.,1.,0.])
    side=unit(np.cross(axis,up))
    sag=(np.linalg.norm(chord,axis=1,keepdims=True)/sum(lengths)-.78)
    speed=(u[:,1:4]-u[prev,1:4])/.08
    for j in (0,1):
        sl=slice(7+3*j,10+3*j); d=u[:,sl]
        dt=(d-d[prev])/.08
        y=p[9+j]+p[13+j]*sag+p[23+j]*axis[:,1:2]
        z=p[11+j]+p[15+j]*sag+p[21+j]*axis[:,1:2]
        az=axis[:,2:3]+.42
        splay=p[7+j]+p[27+j]*sag+p[29+j]*axis[:,1:2]+p[31+j]*az
        z+=p[33+j]*az+p[35+j]*sag*az+p[39+j]*np.sum(speed*side,axis=1,keepdims=True)
        y+=p[37+j]*az+p[41+j]*speed[:,1:2]
        splay+=p[45+j]*np.sum(speed*axis,axis=1,keepdims=True)
        # Feed-forward based on cable pitch, reach and terminal angles.
        # Two orthogonal servo axes, constant gains throughout each take.
        gains=p[54+j*14:68+j*14].reshape(2,7)
        local_pitch=unit(np.cross(side,d))
        lateral=unit(np.cross(d,local_pitch))
        t=np.c_[4*sag**2,axis[:,1:2]**2,az*axis[:,1:2],
            np.sum(d*axis,axis=1)-.72,np.sum(d*side,axis=1),
            np.sum(dt*side,axis=1)*.075,(speed[:,1]**2)]
        servo=t@gains.T
        desired=servo[:,:1]*local_pitch+servo[:,1:]*lateral+d+splay*(d-axis)+y*up+z*side+p[17+j]*dt+p[19+j]*speed+p[43+j]*np.cross(d,side)
        w=unit(desired)-d
        state[:,sl]=unit(d+w*np.minimum(1.,.46/np.maximum(1e-6,np.linalg.norm(w,axis=1,keepdims=True))))
    # Target displacement for each terminal spring. Jaw positions stay unchanged.
    for j in (0,1):
        sl=slice(7+3*j,10+3*j)
        d=u[:,sl]
        q=np.c_[np.ones(len(u)),sag*3.,axis[:,1],az,
              np.sum(d*axis,axis=1)-.7,np.sum(d*side,axis=1),d[:,1],
              np.sum(speed*axis,axis=1),np.sum(speed*side,axis=1),speed[:,1],
              u[:,7],u[:,12]]
        travel=.010*np.tanh((q@p[82+j*12:94+j*12])/.010)
        state=np.c_[state,travel]
    r=lengths.copy()
    r[0]*=(1+p[25]);r[-1]*=(1+p[26]);r[1:-1]*=1+np.asarray(p[47:54]);r*=sum(lengths)/sum(r)
    args=[1,*p[:3],steps,9.81,*p[3:7]]
    return r,state,[str(v) for v in args]
