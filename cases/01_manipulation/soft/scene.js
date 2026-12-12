import {transmit} from './glass.js'
import * as T from '../../../vendor/three.module.min.js'
import {unpack} from './liquid.js'
import {createSoft} from './geometry.js'
import {cam,closeup} from './camera.js'
import {panel} from './panel.js'
const R=new T.WebGLRenderer({antialias:true,preserveDrawingBuffer:true,alpha:true,powerPreference:'high-performance'})
R.shadowMap.enabled=true;R.shadowMap.type=T.PCFSoftShadowMap
const scene=new T.Scene(),camera=new T.PerspectiveCamera(30,1,.0007,100)
const studio=new T.Scene()
studio.background=new T.Color(0x484849)
for(let [x,y,z,w,h,v]of [[-3,3,1,2.7,6,6],[4,2,-4,2,7,5],[.4,4,0,5,4,4],[-3,0,-5,8,3,.29],[3,1,2,.57,5,6],[0,-3,0,12,7,.34]]){
 let g=new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({color:new T.Color(v,v,v)}))
 g.position.set(x,y,z);g.lookAt(0,0,0);studio.add(g)
}
let pm=new T.PMREMGenerator(R)
scene.environment=pm.fromScene(studio,.015).texture;pm.dispose()
let sun=new T.DirectionalLight(0xfff5e7,1.6),rim=new T.DirectionalLight(0xdbf3ff,1.1),hemi=new T.HemisphereLight(0xe9efff,0xa79480,.56)
sun.position.set(-1,2,1);rim.position.set(2,3,-2)
scene.add(sun,sun.target,rim,hemi)
sun.castShadow=true;sun.shadow.bias=-.00028;sun.shadow.mapSize.set(2048,2048);sun.shadow.normalBias=.00063
const film=document.createElement('canvas'),ctx=film.getContext('2d',{alpha:false})
film.width=1280;film.height=720;window.film=film
let lib={},last=0,task
window.init=async assets=>{
 unpack(window.mediaParts.stream,window.mediaParts.drops);delete window.mediaParts
 for(let name of ['Body','Bold']){
  let face=new FontFace(name,'url('+assets[name]+')')
  document.fonts.add(await face.load())
 }
}
const V=(...q)=>new T.Vector3(...q)
function background(x,y,w,h,a,b,vars){
 const gradient=ctx.createLinearGradient(0,y,0,y+h)
 if(vars)vars.forEach(([i,c])=>gradient.addColorStop(i,c))
 else {gradient.addColorStop(0,a);gradient.addColorStop(1,b)}
 ctx.fillStyle=gradient;ctx.fillRect(x,y,w,h)
}
function draw(q,x,y,w,h){
 const [yaw,pitch,scale,u,v,ax,ay,az,d]=q,rad=Math.PI/180,A=yaw*rad,B=pitch*rad
 const focus=V(ax,ay,az)
 camera.position.set(Math.sin(A)*Math.cos(B),Math.sin(B),Math.cos(A)*Math.cos(B)).multiplyScalar(d).add(focus)
 camera.lookAt(focus)
 // Give the gantry ruler enough depth precision to separate its millimetre markings.
 camera.near=last===3?.08:.0007
 camera.aspect=w/h;camera.fov=2*Math.atan(h*.5/scale/d)/rad;camera.updateProjectionMatrix()
 camera.projectionMatrix.elements[8]=1-2*(u-x)/w;camera.projectionMatrix.elements[9]=2*(v-y)/h-1
 camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert()
 if(R.domElement.width!==w||R.domElement.height!==h)R.setSize(w,h,false)
 if(last===2)transmit(R,scene,camera)
 R.render(scene,camera)
 ctx.drawImage(R.domElement,x,y,w,h)
}
window.drawFrame=(f,trial=null)=>{
 const n=f<523?1:f<1400?2:f<1616?3:f<2528?8:9
 if(n!==last){
  if(task)scene.remove(task.root)
  if(!lib[n]){
   let root=new T.Group();lib[n]={root,...createSoft(root,n)}
  }
  task=lib[n];scene.add(task.root);last=n
 }
 const wide=f>=152&&f<184
 const size=wide?3:n===1?.62:n===2?.36:n===3?1.26:n===8?.16:.28
 rim.intensity=n===1?.82:1.17;sun.intensity=n===1?1.58:1.45;hemi.intensity=n===1?.62:.58
 scene.environmentIntensity=n===1?.43:n===8?.38:.56
 const k=V(0,n===3?.5:.12,0)
 sun.target.position.copy(k);sun.position.copy(k).add(V(-1.4,3,1.5).multiplyScalar(size))
 Object.assign(sun.shadow.camera,{left:-size,right:size,top:size,bottom:-size,far:7*size,near:.001})
 sun.shadow.normalBias=.00098*size;sun.shadow.camera.updateProjectionMatrix()
 task.update(f/30)
 const q=trial||cam(f)
 if(n===2||n===8)rim.intensity=.97
 ctx.fillStyle='#1b2b2b';ctx.fillRect(0,0,1280,720)
 if(n===1){
  let front=f<18||f>=484||f>=184&&f<226||f>=272&&f<313
  const col=front?['#737b74','#a4a9a1']:['#b7b9b1','#c8c6be']
  background(0,0,1280,632,...(wide?['#657174','#657174']:col))
  draw(q,0,0,1280,632)
 }else if(n===2||n===3){
  let y1=n===3?.10:f>=645&&f<800||f>=1160&&f<1303?.168:f>=931&&f<1086?.116:.34
  background(78,0,1124,632,0,0,[[0,n===3?'#52565a':'#323735'],[y1,n===3?'#57595c':'#3d4242'],[y1+.13,'#848d84'],[y1+.305,'#bec2bb'],[1,'#cacecc']])
  if(f>=931&&f<1086)background(78,0,1124,632,0,0,[[0,"#383f3f"],[.13,"#3b4140"],[.23,"#8c938b"],[.36,"#c6c9c2"],[1,"#cbcbc9"]])
  if(f>=575&&f<645)background(78,0,1124,632,'#747b78','#c9c9c4')
  draw(q,78,0,1124,632)
 }else if(n===8){
  background(2,0,831,632,'#445560','#7c909c')
  draw(q,2,0,831,632)
  background(844,9,436,254,'#88999f','#a0afb5')
  task.inspection(true);draw(closeup,844,9,436,254);task.inspection(false)
 }else{
  background(166,0,948,632,0,0,[[0,'#424f54'],[.31,'#57686e'],[.63,'#becacc'],[1,'#d2dcdd']])
  draw(q,166,0,948,632)
 }
 panel(ctx,f,n)
}
let coder,queue=[],fatal
window.startCapture=()=>{
 coder=new VideoEncoder({output:b=>{let a=new Uint8Array(b.byteLength);b.copyTo(a);queue.push(a)},error:e=>{fatal=e}})
 coder.configure({codec:'avc1.640029',width:1280,height:720,bitrate:7200000,framerate:30,hardwareAcceleration:'prefer-hardware',avc:{format:'annexb'},latencyMode:'realtime'})
}
window.capture=async(a,b)=>{
 for(let i=a;i<b;i++){
  drawFrame(i)
  const k=i<1616?i:i-757
  const frame=new VideoFrame(film,{timestamp:Math.round(k*1e6/30),duration:33333})
  coder.encode(frame,{keyFrame:k%60===0||i===2373});frame.close()
  while(coder.encodeQueueSize>6)await new Promise(r=>setTimeout(r,2))
  if(fatal)throw fatal
 }
 await coder.flush()
 let binary=''
 for(const block of queue)for(let j=0;j<block.length;j+=16384)binary+=String.fromCharCode(...block.subarray(j,j+16384))
 const n=queue.length;queue=[]
 return [n,btoa(binary)]
}
