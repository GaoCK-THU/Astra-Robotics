import * as T from '../../vendor/three.module.min.js'
import {createTask} from './scene.js'
import cameras from './cameras.json'
import {dashboard} from './dashboard.js'
const canvas=document.createElement('canvas');canvas.width=1280;canvas.height=720
const ctx=canvas.getContext('2d',{alpha:false})
window.film=canvas
const renderer=new T.WebGLRenderer({antialias:true,alpha:true,powerPreference:'high-performance',preserveDrawingBuffer:true})
renderer.setSize(768,720,false)
renderer.shadowMap.enabled=true
renderer.shadowMap.type=T.PCFSoftShadowMap
const scene=new T.Scene(),camera=new T.PerspectiveCamera(36,768/720,.005,30)
scene.background=new T.Color(0x05060a)
const task=createTask(scene)
const studio=new T.Scene()
studio.background=new T.Color(0x222631)
for(const [x,y,z,w,h,v] of [[-4,5,4,6,7,1.9],[-3.2,2.3,-3.5,1.25,7,8],[3.1,2.8,-3.2,1.18,6,7],[5,2,-3,4,6,1.1],[1,6,0,4,2,.72],[0,-6,0,15,15,.035],[-3,0,-5,8,3,.24],[-4,2,-3,1.4,5,1.71],[3,2,4,1.5,4,3.8]]){
 const a=new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({color:new T.Color(v,v,v)}))
 a.position.set(x,y,z);a.lookAt(0,0,0);studio.add(a)
}
const pm=new T.PMREMGenerator(renderer)
scene.environment=pm.fromScene(studio,.035).texture
pm.dispose()
scene.environmentIntensity=.38
const key=new T.DirectionalLight(0xe4edff,1.41),side=new T.DirectionalLight(0xffdfc8,.62),ambient=new T.HemisphereLight(0xd2e0ff,0x717178,.64)
key.position.set(-.36,3.25,2.69);side.position.set(2,3,-1.4)
key.target.position.set(0,.55,0);key.castShadow=true
key.shadow.mapSize.set(1536,1536);Object.assign(key.shadow.camera,{left:-1.75,right:1.75,top:1.8,bottom:-1.65,near:.01,far:8})
key.shadow.bias=-.00014;key.shadow.normalBias=.002
key.shadow.camera.updateProjectionMatrix()
scene.add(key,key.target,ambient,side)
const shots=[[0,'wide'],[291,'pedal'],[368,'front'],[528,'chest'],[696,'wide'],[798,'reverse'],[918,'wide'],[1032,'high'],[1173,'overhead'],[1242,'high'],[1440,'wide'],[1680,null]]
window.shots=shots;window.rigCameras=cameras
const ui=dashboard(renderer,ctx,scene.environment)
window.drawFrame=i=>{
 const k=shots.findLastIndex(([x])=>x<=i)
 const [start,kind]=shots[k],u=(i-start)/(shots[k+1][0]-start)
 const [at,target,fov]=cameras[kind]
 const offset={wide:.010,pedal:0,front:-.027,chest:.029,reverse:-.029,high:-.016,overhead:0}[kind]*(u-.5)
 camera.position.fromArray(at)
 const center=new T.Vector3(...target)
 camera.position.sub(center).applyAxisAngle(new T.Vector3(0,1,0),offset).add(center)
 camera.lookAt(center)
 if(kind==='overhead')camera.rotateZ(.52)
 // Studio lighting. The under-kit insert sits in the shadow of the shells.
 const dim=kind==='pedal'?.36:kind==='wide'?.78:kind==='front'?.79:kind==='chest'?.81:.85
 scene.environmentIntensity=.304*dim
 ambient.intensity=.66*dim;side.intensity=.52*dim;key.intensity=1.35*dim
 camera.near=.005;camera.fov=fov;camera.updateProjectionMatrix()
 task.update(i)
 renderer.setViewport(0,0,768,720);renderer.render(scene,camera)
 ctx.drawImage(renderer.domElement,0,0)
 const vignette=ctx.createRadialGradient(374,332,145,374,332,555)
 vignette.addColorStop(0,'rgba(0,0,0,0)')
 vignette.addColorStop(1,'rgba(0,0,0,.16)')
 ctx.fillStyle=vignette;ctx.fillRect(0,0,768,720)
 ui(i)
 const t=Math.min(1,Math.max(0,(i-1488)/186))
 if(t>0){ctx.fillStyle='rgba(0,0,0,'+(t*t*(3-2*t))+')';ctx.fillRect(0,0,1280,720)}
}
let coder,queue=[],fatal
window.startCapture=async()=>{
 const settings={codec:'avc1.64002A',width:1280,height:720,bitrate:11900000,framerate:60,hardwareAcceleration:'prefer-hardware',avc:{format:'annexb'},latencyMode:'realtime'}
 if(!(await VideoEncoder.isConfigSupported(settings)).supported)settings.hardwareAcceleration='no-preference'
 coder=new VideoEncoder({output(chunk){const u=new Uint8Array(chunk.byteLength);chunk.copyTo(u);queue.push(u)},error:e=>fatal=e})
 coder.configure(settings)
}
window.capture=async(a,b)=>{
 for(let i=a;i<b;i++){
  window.drawFrame(i)
  const frame=new VideoFrame(film,{timestamp:Math.round(i*1e6/60),duration:16667})
  coder.encode(frame,{keyFrame:i%120===0});frame.close()
  while(coder.encodeQueueSize>6)await new Promise(r=>setTimeout(r,2))
  if(fatal)throw fatal
 }
 await coder.flush()
 if(fatal)throw fatal
 if(queue.length!==b-a)throw Error('frame count')
 let binary=''
 for(const u of queue)for(let j=0;j<u.length;j+=16384)binary+=String.fromCharCode(...u.subarray(j,j+16384))
 queue=[];return btoa(binary)
}
