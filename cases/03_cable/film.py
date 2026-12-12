"""Render the two panes without opening the source video."""
from lab import *
import charts,time,os,sys,shutil
def main():
    cv2.setNumThreads(1)
    left,right=Lab(0),Lab(1)
    base=charts.frame()
    data=charts.metrics()
    trace=np.loadtxt(here/'trace.csv',skiprows=1,delimiter=',')
    d=sim[:,1:-1]-ref[:,1:-1]
    expected=np.c_[d.mean(1)@charts.V,np.sqrt(np.mean(np.sum(d*d,axis=2),axis=1))]
    assert np.max(abs(trace[:,3:7]-expected))<6e-6
    assert np.shares_memory(sim,charts.sim)
    assert np.max(abs(left.uv-project(sim,left.p,0)))<1e-6
    assert np.max(abs(right.uv-project(ref,right.p,1)))<1e-6
    panels=[charts.panel(base,j,data) for j in range(7)]
    mask=np.ones((342,608),np.uint8)*255
    for xx in [0,1]:
        for yy in [0,1]:
            q=np.mgrid[0:8,0:8] -7.6
            mask[::1-2*yy,::1-2*xx][:8,:8]=np.uint8(np.clip((8.3-np.linalg.norm(q,axis=0))*255,0,255))
    def draw(i):
        k=np.searchsorted(cuts,i,side='right')-1
        out=panels[k].copy()
        for q,scene in zip([24,648],[left,right]):
            pane=scene.draw(i)
            assert np.array_equal(scene.registered,scene.uv[i])
            out[83:425,q:q+608]=cv2.multiply(pane,cv2.merge([mask,mask,mask]),scale=1/255)
        charts.overlay(out,i)
        return out
    if len(sys.argv)>1:
        for k in sys.argv[1:]:
            im=draw(int(k));cv2.imwrite('preview%s.png'%k,im[:,:,::-1])
        return
    fp=here/'03.mp4';fp.parent.mkdir(exist_ok=True,parents=True)
    ff=os.environ.get('FF') or os.environ.get('FFMPEG') or os.environ.get('ffmpeg') or shutil.which('ffmpeg')
    cmd=[ff,'-nostdin','-loglevel','error','-y','-f','rawvideo','-r','25','-s','1280x720','-pix_fmt','rgb24','-i','-','-an','-vcodec','libx264','-threads','3','-preset','fast','-pix_fmt','yuv420p','-crf','14','-movflags','faststart',str(fp)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    from arm_control import tcp,base,fk
    coordinates=[[],[]];images=[[],[]]
    t=time.time()
    for i in range(len(ref)):
        proc.stdin.write(draw(i).tobytes())
        for j,m in enumerate([left,right]):
            coordinates[j].append(m.xyz)
            images[j].append(m.projected)
        if i%250==0:print(i,round(time.time()-t,2),flush=True)
    proc.stdin.close()
    assert not proc.wait()
    assert np.max(abs(np.asarray(images[1])[:,3:7].reshape(len(ref),-1)-fk(control,grip[1],depth[1],par[1])))<.001
    np.savez_compressed(here/'continuous_control.npz',
        frame=np.arange(len(ref)),seconds=np.arange(len(ref))/25,cuts=cuts,
        camera=np.asarray(par),angles=angles,control=control,grip=np.stack(grip,axis=1),
        control_labels=np.array(['forearm_azimuth','forearm_elevation','wrist_roll',
                                 'upper_arm_azimuth','upper_arm_elevation']),
        elbow_bend=control[:,3]-control[:,0],tcp_mm=tcp,base_mm=base,
        joint_labels=np.array(['cable_socket','handle_centre','finger_centre','wrist','elbow',
                               'upper_arm_shell','finger_lug','upper_arm_end']),
        left_scene=coordinates[0],left_uv=images[0],
        right_scene=coordinates[1],right_uv=images[1])
    print('wrote',fp,fp.stat().st_size)
if __name__=='__main__':main()
