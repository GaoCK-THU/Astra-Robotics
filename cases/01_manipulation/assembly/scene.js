import * as T from '../../../vendor/three.module.min.js'
import links from '../../../vendor/panda.json'
const PI=Math.PI, sin=Math.sin,cos=Math.cos,min=Math.min,max=Math.max
const V=(...a)=>new T.Vector3(...a), clamp=x=>max(0,min(1,x)),mix=(x,y,f)=>x+(y-x)*f
const out=window.out=document.createElement('canvas');out.width=1280;out.height=720
const c=out.getContext('2d',{alpha:false})
c.imageSmoothingEnabled=true;c.imageSmoothingQuality='high'
window.ready=Promise.all([document.fonts.load('700 23px Panels'),document.fonts.load('400 16px Panels')])
const rd=new T.WebGLRenderer({alpha:true,antialias:true,preserveDrawingBuffer:true,powerPreference:'high-performance'})
rd.setSize(1800,1280,false);rd.setClearColor(0,0)
rd.shadowMap.enabled=true;rd.shadowMap.type=T.VSMShadowMap
const studio=new T.Scene()
studio.background=new T.Color(0x8699a2)
for(let [x,y,z,w,h,v] of [[-4,4,3,4,5,4.6],[4,3,4,3,4,4.5],[0,5,-4,6,2,4],[-2,-4,2,3,3,.08],[5,0,0,4,4,.13],[-6,1,0,3,6,.15]]){
 let g=new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({color:new T.Color(v,v,v)}))
 g.position.set(x,y,z);g.lookAt(0,0,0);studio.add(g)
}
const pm=new T.PMREMGenerator(rd),env=pm.fromScene(studio,.02).texture;pm.dispose()
function material(color,metalness=.18,roughness=.38,more={}){
 return new T.MeshStandardMaterial({color,metalness,roughness,...more})
}
function metalFinish(m,fragment){
 m.onBeforeCompile=shader=>{
  shader.uniforms.motion={value:m.userData.motion}
  shader.vertexShader='varying vec3 pLocal;\n'+shader.vertexShader.replace('#include <begin_vertex>','#include <begin_vertex>\npLocal = position;')
  shader.fragmentShader='varying vec3 pLocal;uniform vec3 motion;\n'+shader.fragmentShader
  shader.fragmentShader=shader.fragmentShader.replace('#include <opaque_fragment>',fragment+'\n#include <opaque_fragment>')}
 m.userData.motion=V();m.customProgramCacheKey=()=>fragment
 return m
}
function chrome(){
 return metalFinish(material(0xb2becb,.57,.3),
  `float h = smoothstep(0.40,0.85,normal.y);
   float bright=0.15+0.33*pow(max(normal.z,0.0),1.4);
   bright+=0.22*exp(-pow(abs((normal.x+0.76)*7.0),2.))+0.12*exp(-pow(abs((normal.x-0.34)*4.4),2.));
   bright-=0.10*exp(-pow(abs((normal.x+0.48)*8.0),2.));
   vec3 polished=vec3(0.61,0.76,0.82)*mix(bright,.58,h);
   float neck=.988*smoothstep(motion.x+.038,motion.x+.061,pLocal.y);
   float cap=smoothstep(.216,.223,pLocal.y);
   polished=mix(polished,vec3(.235,.30,.345),cap);
   polished+=vec3(.04)*exp(-pow(abs((normal.x+.57)*9.),2.));
   float edge=exp(-pow(abs((pLocal.y-.1412)/.00066),2.))+.63*exp(-pow(abs((pLocal.y-.222)/.00065),2.));
   polished+=vec3(.55)*edge;
   float ring=.98*exp(-pow(abs((pLocal.y-motion.y+.001)/.0074),2.));
   float tint=exp(-pow(abs((pLocal.y-motion.y-.004)/.006),2.));
   polished+=vec3(.19,.024,.01)*tint;
   float seated=1.-smoothstep(.150,.167,motion.y);
   float slot=smoothstep(.140,.143,pLocal.y)*(1.-smoothstep(.158,.165,pLocal.y));
   polished=mix(polished,vec3(.205,.095,.067),.85*slot*seated);
   float lip=.24*exp(-pow(abs((pLocal.y-.1642)/.0029),2.));
   float black=.96*exp(-pow(abs((pLocal.y-.144)/.004),2.))*(1.-smoothstep(.151,.173,motion.y));
   float groove=.28*smoothstep(.160,.163,pLocal.y)*(1.-smoothstep(.163,.168,pLocal.y));
   outgoingLight=(0.21*outgoingLight+0.79*polished)*(1.-neck)*(1.-ring)*(1.-groove)*(1.-lip)*(1.-black);`)
}
const steel=material(0xa2adb3,.6,.33),silver=material(0xd7d9d8,.26,.42),black=material(0x24292c,.45,.46)
const teal=material(0x578e87,.32,.45),white=material(0xe4e4e4,.022,.57),gold=material(0xe7a751,.7,.29)
function obj(parent,geo,mat,x=0,y=0,z=0){
 let m=new T.Mesh(geo,mat?.isMaterial?mat:material(mat));parent.add(m)
 m.position.set(x,y,z);m.castShadow=m.receiveShadow=true;return m
}
const box=(s,m,x,y,z,w,h,d)=>obj(s,new T.BoxGeometry(w,h,d),m,x,y,z)
const cyl=(s,m,x,y,z,r,h,rt=r,k=64)=>obj(s,new T.CylinderGeometry(rt,r,h,k),m,x,y,z)
const joint=(s,m,a,b,r)=>{const p=V(...a),q=V(...b),o=cyl(s,m,...p.clone().lerp(q,.5).toArray(),r,p.distanceTo(q))
 o.quaternion.setFromUnitVectors(V(0,1,0),q.sub(p).normalize());return o}
function lathe(s,m,pts,x=0,y=0,z=0,slice=false){
 const g=new T.LatheGeometry(pts.map(([a,b])=>new T.Vector2(a,b)),96,slice?PI/2:0,slice?PI:2*PI)
 const o=obj(s,g,m,x,y,z)
 if(slice) {
  const outline=new T.Shape(pts.map(([a,b])=>new T.Vector2(a,b)))
  for(const k of [1,-1]){let f=obj(o,new T.ShapeGeometry(outline),m);f.scale.x=k}
 }
 return o
}
function shadow(s,x,y,z,w,d,intensity=.43){
 let canvas=document.createElement('canvas');canvas.width=canvas.height=128
 let ctx=canvas.getContext('2d'),grad=ctx.createRadialGradient(64,64,0,64,64,62)
 grad.addColorStop(0,'rgba(0,10,16,1)');grad.addColorStop(.55,'rgba(0,16,22,.43)');grad.addColorStop(1,'rgba(10,24,24,0)')
 ctx.fillStyle=grad;ctx.fillRect(0,0,128,128)
 let o=obj(s,new T.PlaneGeometry(w,d),new T.MeshBasicMaterial({map:new T.CanvasTexture(canvas),transparent:true,opacity:intensity,depthWrite:false}),x,y,z)
 o.rotation.x=-PI/2;o.castShadow=o.receiveShadow=false;return o
}
function room(n){
 let s=new T.Scene();s.environment=env;s.environmentIntensity=.62
 const key=new T.DirectionalLight(0xfff6f2,1.03),fill=new T.DirectionalLight(0xfef8f5,.81)
 key.position.set(-1.4,2.7,1.04);fill.position.set(1,1,2.55)
 s.add(key,key.target,fill,new T.HemisphereLight(0xf1ffff,0xbac5ce,.65))
 key.castShadow=true;key.shadow.mapSize.set(2048,2048)
 let d=n===6?.795:1.16
 Object.assign(key.shadow.camera,{left:-d,right:d,bottom:-d,top:d,near:.1,far:6})
 key.shadow.camera.updateProjectionMatrix()
 key.shadow.bias=-.00013;key.shadow.normalBias=.00060;key.shadow.radius=36;key.shadow.blurSamples=16
 return s
}
function view(s,[x,y,w,h],[scale,ox,oy,yaw,elev],colors){
 const cam=new T.OrthographicCamera(-ox/scale,(w-ox)/scale,oy/scale,(oy-h)/scale,.1,12)
 cam.position.set(4*sin(yaw)*cos(elev),4*sin(elev),4*cos(yaw)*cos(elev));cam.lookAt(0,0,0)
 let grad=c.createLinearGradient(0,y,0,y+h)
 colors.forEach((color,k)=>grad.addColorStop(k/(colors.length-1),color))
 c.fillStyle=grad;c.fillRect(x,y,w,h)
 rd.setViewport(0,0,w*2,h*2);rd.setScissor(0,0,w*2,h*2);rd.setScissorTest(true)
 rd.render(s,cam)
 c.save();c.filter="blur(0.58px)";c.drawImage(rd.domElement,0,1280-h*2,w*2,h*2,x,y,w,h);c.restore()
}
const studioBg=['#424f52','#9eaaae','#bac4c6','#c0c9cb']
function platform(s,arms,n){
 const [x,w,d,z,col]=({4:[-.069,1.405,1.01,-.035,0xb7b9b9],5:[0,1.74,1.06,.064,0x516169],6:[-.216,.94,.54,0,0x809694],7:[0,1.684,.972,.038,0xbfc4c6]})[n]
 const floor=n===4?-.03:0
 box(s,material(n===4?0x666969:0x536164,.5,.47),x,floor-(n===4?.065:.022),z,w,n===4?.125:.037,d)
 box(s,metalFinish(material(col,.43,.43),`float q=length(pLocal.xz); float vignette=1.16-.16*q;
   float glow=.058*exp(-20.*pow(abs(q-.53),2.));
   float refl=exp(-pow(abs(4.*pLocal.x),2.))*smoothstep(.12,.53,pLocal.z);
   outgoingLight=outgoingLight*vignette+vec3(.74,.82,.81)*glow-vec3(.024*refl);
   outgoingLight+=vec3(.04)*pow(max(0.,sin(7.4*pLocal.x+1.5*pLocal.z)),4.0)*smoothstep(.0,.4,pLocal.z);`),x,floor-.003,z,w-.006,.006,d-.006)
 for(const [i,a]of arms.entries()){
   let [u,dy,v]=a.base
   if(n===4){
    box(s,teal,u,-.015+dy/2,v,.254,.03+dy,.234)
    for(const xx of [-.1,.1])for(const zz of [-.095,.095])cyl(s,black,u+xx,.0001+dy,v+zz,.005,.001)
   }
   shadow(s,u,floor+.00035,v,.54,.51,.55)
   cyl(s,material(0x54565b,.26,.39),u,.127+dy,v,.059,.033)
   for(let b=0;b<2;b++){
    const angle=(i?-.42:-.66)+b*.46
    const j=cyl(s,material(0xc23037),u+.057*sin(angle),.133+dy,v+.057*cos(angle),.0075,.019)
    j.rotation.x=PI/2;j.rotation.z=-angle
   }
 }
}
function sweep(samples,radius,radial,closed){
 const g=new T.BufferGeometry(),coords=[],indices=[],n=samples.length
 for(let i=0;i<n;i++){
   const point=V(...samples[i])
   const previous=V(...samples[closed?(i+n-1)%n:max(i-1,0)])
   const next=V(...samples[closed?(i+1)%n:min(i+1,n-1)])
   const direction=next.sub(previous).normalize()
   const u=V().crossVectors(direction,closed?V(0,1,0):V(0,0,1)).normalize()
   const v=V().crossVectors(direction,u)
   for(let j=0;j<radial;j++){
      const angle=j*2*PI/radial
      coords.push(...point.clone().addScaledVector(u,radius*cos(angle)).addScaledVector(v,radius*sin(angle)).toArray())
      if(i<n-1||closed){
        const k=(i+1)%n,a=i*radial+j,b=i*radial+(j+1)%radial,c=k*radial+j,d=k*radial+(j+1)%radial
        indices.push(a,b,c,b,d,c)
      }
   }
 }
 g.setAttribute('position',new T.Float32BufferAttribute(coords,3))
 g.setIndex(indices);g.computeVertexNormals()
 return g
}
function decode(text,ctor){
 const raw=atob(text),bytes=new Uint8Array(raw.length)
 for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i)
 return new ctor(bytes.buffer)
}
const pandaMeshes=links.map(l=>{
 const g=new T.BufferGeometry()
 g.setAttribute('position',new T.BufferAttribute(decode(l.pos,Float32Array),3))
 g.setIndex(new T.BufferAttribute(decode(l.idx,Uint16Array),1));g.computeVertexNormals();return g
})
function panda(scene,arm){
 const groups=Array.from({length:11},(_,i)=>{let q=new T.Group();q.name='Panda_'+i;scene.add(q);return q})
 const colors=[0xf3f5f6,0xdce6ea,0x282d34,0x39dfb4,0x318abf]
 links.forEach((l,i)=>obj(groups[l.b-1],pandaMeshes[i],material(colors[l.m],.17,.32),...l.xyz).quaternion.fromArray(l.rot))
 return index=>{
   const pose=arm.frames[index]
   groups.forEach((o,i)=>{o.position.fromArray(pose.b[i]);o.quaternion.fromArray(pose.b[i],3)})
   return pose.p
 }
}
function robot(s,a){
 let old=s.children.length,run=panda(s,a),links=s.children.slice(old)
 for(let [i,o]of links.entries())o.traverse(m=>{
   if(!m.material)return
   m.material=m.material.clone()
   let v=m.material.color.getHex()
   if(v===0xf3f5f6||v===0xdce6ea)m.material=metalFinish(white.clone(),`outgoingLight=.74*outgoingLight+vec3(.194,.201,.205);`)
   else if(v===0x282d34)m.material=material(0x53555b,.22,.5)
   else if(v===0x39dfb4)m.material=material(0xf43434,.12,.52)
 })
 return {links,run}
}
function wire(s,arms){
 box(s,metalFinish(material(0x669b97,.24,.53),`float right=smoothstep(-.41,.58,pLocal.x);outgoingLight*=.84+smoothstep(-.25,.28,pLocal.y)*.36+right*.11;
 float shade=0.;
 for (int j=0;j<3;j++){
  float h=j==1?.042:.085;
  vec2 pt=pLocal.xy-vec2(.062+float(j)*.126,h-.019);
  shade+=exp(-dot(pt,pt)*294.);
 }
 outgoingLight*=1.-shade*.44;`),-.053,.388,-.285,1.222,.60,.039)
 let holes=new T.InstancedMesh(new T.CircleGeometry(.0026,8),black,16*8),u=0
 for(let i=0;i<16;i++)for(let j=0;j<8;j++)holes.setMatrixAt(u++,new T.Matrix4().makeTranslation(-.605+i*.0735,.135+j*.068,-.2652))
 s.add(holes)
 for(let i=0;i<4;i++)holes.setMatrixAt(i*8+7,new T.Matrix4().makeScale(0,0,0))
 box(s,material(0xc2d6d7,.3,.36),-.053,.700,-.28,1.237,.002,.056)
 for(let x of [-.62,.507])box(s,black,x,.071,-.295,.064,.061,.062)
 for(let y of [.092,.688])box(s,teal,-.053,y,-.28,1.237,.02,.064)
 let cs=document.createElement('canvas');cs.width=512;cs.height=66
 let cc=cs.getContext('2d');cc.font='400 51px Panels';cc.fillStyle='#f2ffff';
 let label=obj(s,new T.PlaneGeometry(.226,.032),new T.MeshBasicMaterial({map:new T.CanvasTexture(cs),transparent:true}),-.492,.642,-.2648)
 label.castShadow=false
 const guide=metalFinish(material(0xc5d1d3,.26,.29),`
 float g=exp(-pow(abs(9.*(normal.y-.4)),2.))*.11+exp(-pow(abs(8.*(normal.x-.14)),2.))*.13;
 outgoingLight=outgoingLight*.91+vec3(.97,1.,1.)*g;`)
 for(const [x,y]of [[0,.47],[.126,.430],[.252,.47]]){
   let roll=lathe(s,guide,[[0,-.043],[.029,-.043],[.033,-.037],[.033,.024],[.032,.027],[.029,.031],[.025,.033],[.019,.035],[0,.035]],x,y,-.224)
   roll.rotation.x=PI/2
   cyl(s,black,x,y,-.188,.0055,.002).rotation.x=PI/2
 }
 let line=obj(s,new T.BufferGeometry(),material(0xf87b66,.08,.47))
 line.frustumCulled=false
 return (x,t,ps)=>{
  line.geometry.dispose();line.geometry=sweep(x,.0046,10,false)
 }
}


function cloth(s,arms){
 const body=material(0x121d20,.17,.41)
 box(s,body,0,.063,0,.34,.126,.33)
 box(s,material(0xdee7ea,.24,.39),0,.143,0,.403,.02,.396)
 for(let i of [-1,1])for(let j of [-1,1])cyl(s,material(0x778586),i*.178,.1532,j*.174,.0065,.001)
 shadow(s,0,.0004,0,.79,.72,.65)
 const dome=metalFinish(material(0x3b7779,.32,.37),
  `vec3 n=normal;
   float a=pow(max(dot(n,normalize(vec3(-.22,.34,1.))),0.),52.);
   float b=pow(max(dot(n,normalize(vec3(.39,.34,1.))),0.),55.);
   float c=pow(max(dot(n,normalize(vec3(-.13,.92,.59))),0.),52.);
   float clothShade=smoothstep(.22,.36,motion.x);
   float shadow=(1.-smoothstep(.086,.108,pLocal.z))*(1.-smoothstep(.14,.19,abs(pLocal.x)))*(1.-clothShade);
   float reflection=pow(max(normal.z,0.),1.6)*.12;
   outgoingLight=(outgoingLight*.915+vec3(.88,.96,1.)*(.48*a+.54*b+.68*c+.35*reflection))*(1.-shadow*.80);`)
 const ball=obj(s,new T.SphereGeometry(.18,80,48,0,2*PI,0,PI/2),dome,0,.131,0)
 const canvas=document.createElement('canvas')
 canvas.width=canvas.height=64;const cx=canvas.getContext('2d')
 for(let i=0;i<64;i++)for(let j=0;j<64;j++){
   const thread=((i>>2)+(j>>2))%4<2, u=thread?i:j, v=thread?j:i
   const a=138+(thread?20:-20)+20*sin((u%4)*.85)+12*cos(v*.65)
   cx.fillStyle='rgb('+a+','+a+','+(a+6)+')';cx.fillRect(i,j,1,1)
 }
 const fabricTexture=new T.CanvasTexture(canvas);fabricTexture.wrapS=fabricTexture.wrapT=T.RepeatWrapping
 fabricTexture.repeat.set(19.2,8.18);fabricTexture.colorSpace=T.SRGBColorSpace;fabricTexture.anisotropy=12
 const fabric=metalFinish(material(0x909196,.15,.61,{map:fabricTexture,side:T.DoubleSide}),`float gloss=pow(max(0.,dot(normal,normalize(vec3(-.12,.93,.40)))),28.);outgoingLight+=vec3(.29,.29,.28)*gloss;
   float high=smoothstep(.31,.362,pLocal.y);
   outgoingLight=mix(outgoingLight,vec3(.44,.46,.47),.82*high);`)
 let textile=obj(s,new T.PlaneGeometry(1,1,30,12),fabric)
 textile.frustumCulled=false
 let plates=[]
 for(let i of [0,1]){
  let pair=[-1,1].map(k=>{
   let q=box(s,material(k>0?0xffebd0:0xc1833a,.25,.44),0,0,0,.032,.008,.131)
   return q
  })
  plates.push(pair)
 }
 return (x,t,ps,stats)=>{
  dome.userData.motion.set(x[6*31][1],0,0);let f=textile.geometry.attributes.position
  x.forEach((p,i)=>f.setXYZ(i,...p))
  f.needsUpdate=true;textile.geometry.computeVertexNormals()
  const opening=stats[11]
  for(let i of [0,1]){
   for(let j of [0,1]){
    const p=ps[i],y=p[1]+(j*2-1)*opening
    plates[i][j].position.set(p[0]-(2*i-1)*.015,y,p[2])
   }
  }
 }
}
function seal(s,arms){
 const spun=chrome(),lacquer=metalFinish(material(0x037c93,.34,.35,{side:T.DoubleSide}),`float hole=1.-smoothstep(-.01,-.001,pLocal.z);float blocked=(1.-smoothstep(.165,.25,motion.x))*.92;
   float spec=.11*exp(-pow(abs((pLocal.x+.022)*340.),2.))+.09*exp(-pow(abs((pLocal.x-.028)*450.),2.));
   outgoingLight=outgoingLight*(1.+spec*hole*5.)*(1.-hole*blocked);`)
 const rig=material(0x525f63,.62,.28)
 box(s,rig,0,.013,0,.198,.026,.189)
 box(s,silver,0,.032,0,.185,.013,.178)
 cyl(s,rig,0,.045,0,.055,.014)
 lathe(s,spun,[[0,.05],[.042,.05],[.043,.052],[.043,.139],[.042,.14],[.0362,.141],[.035792,.1415],[.035792,.1635],[.037,.164],[.042,.1645],[.043,.165],[.043,.1725],[.0428,.174],[.0284,.222],[.027,.223],[0,.223]])
 shadow(s,0,.0005,0,.39,.365,.4)
 let sleeve=new T.Group();s.add(sleeve)
 lathe(sleeve,lacquer,[[.044,0],[.052,0],[.052,.009],[.05,.011],[.05,.083],[.044,.083],[.044,0]],0,0,0,true)
 lathe(sleeve,lacquer,[[.0505,0],[.0505,-.00085],[.0516,-.00085],[.052,-.0004],[.052,0]],0,0,0,true)
 cyl(sleeve,rig,0,.086,0,.0505,.006)
 cyl(sleeve,rig,0,.105,0,.029,.037)
 for(let i of [-1,1])box(sleeve,silver,.034*i,.106,0,.008,.036,.017)
 let ring=obj(s,new T.TorusGeometry(1,.1,24,96),metalFinish(material(0xf88058,.06,.46),`float underside=1.-smoothstep(-.9,.12,normal.y);
   float highlight=exp(-pow(abs((normal.y-.53)*5.),2.));
   outgoingLight=(outgoingLight+vec3(.10,.09,.08)*highlight)*(1.-.36*underside);`))
 ring.frustumCulled=false
 return (x,t,ps,stats)=>{
   sleeve.position.y=x[48][1];spun.userData.motion.set(x[48][1],stats[3],0);lacquer.userData.motion.set(x[48][1],stats[3],0)
   ring.geometry.dispose()
   ring.geometry=sweep(x.slice(0,48),.00627,24,true)
 }
}
function hose(s,arms){
 const base=material(0x839c9b,.22,.4),bright=material(0xe3e4e6,.15,.44),rails=material(0x33464b,.40,.31)
 box(s,base,-.089,.0885,0,.236,.177,.245)
 box(s,bright,-.067,.186,0,.25,.012,.307)
 for(const a of [-1,1])for(const b of [-1,1])cyl(s,steel,-.067+a*.083,.19225,b*.128,.0036,.001)
 box(s,base,.132,.105,0,.043,.21,.058)
 box(s,base,.132,.213,0,.044,.043,.062)
 box(s,material(0x314045),.132,.01,0,.088,.02,.112)
 shadow(s,-.089,.0003,0,.57,.45,.51);shadow(s,-.05,.19215,0,.465,.112,.69)
 const brass=metalFinish(material(0xe5ac66,.65,.325),`float shine=exp(-pow(abs((normal.y-.18)*9.),2.))+.42*exp(-pow(abs((normal.y+.45)*24.),2.));
 float occlusion=.60*(exp(-pow(abs((pLocal.y-.0745)*1370.),2.))+exp(-pow(abs((pLocal.y-.0889)*1370.),2.)));
 outgoingLight=(outgoingLight*.91+vec3(.45,.40,.24)*shine)*(1.-occlusion);`)
 let barb=lathe(s,brass,[[0,.060],[.0075,.060],[.0108,.0734],[.0071,.0747],[.0075,.0748],[.0108,.0876],[.0071,.0889],[.0071,.098],[.016,.098],[.016,.103],[.017,.104],[.017,.116],[0,.116]],0,.206,0)
 barb.rotation.z=-PI/2
 let nut=cyl(s,brass,.107,.206,0,.017,.008,.017,10);nut.rotation.z=-PI/2
 const outside=material(0x68b5b2,.16,.39,{side:T.DoubleSide})
 const inside=metalFinish(material(0x265c60,.22,.37,{side:T.DoubleSide}),`float halo=exp(-pow(abs((normal.y-.12)*5.),2.));
 outgoingLight=outgoingLight*.88+vec3(.081,.103,.098)*halo;`)
 const wall=material(0x83cfcd,.17,.40,{side:T.DoubleSide})
 let tube=new T.Group();s.add(tube)
 tube.position.y=.206;tube.rotation.z=-PI/2
 let inner=obj(tube,new T.BufferGeometry(),inside),outer=obj(tube,new T.BufferGeometry(),outside)
 let rim=obj(tube,new T.BufferGeometry(),wall)
 let sides=[1,-1].map(v=>{let o=obj(tube,new T.BufferGeometry(),wall);o.scale.x=v;return o})
 const swap=(o,g)=>{o.geometry.dispose();o.geometry=g;o.frustumCulled=false}
 const fingers=arms.map((arm,i)=>{
   arm.links[9].visible=false;arm.links[10].visible=false
   let g=new T.Group();s.add(g)
   const jaws=[-1,1].map(k=>{
    let f=new T.Group();g.add(f)
    const pad=material(0xc4bbb5,.27,.43)
    box(f,pad,0,.0035,0,.0217,.008,.005)
    box(f,pad,0,-.0131,-k*.006,.0217,.0044,.009)
    joint(f,rails,[0,-.0131,-k*.006],[(i*2-1)*.0312,.031,k*.001],.00155)
    joint(f,rails,[0,.003,0],[(i*2-1)*.0298,.031,k*.004],.00155)
    box(f,pad,0,.015,-k*.011,.0217,.0032,.006)
    joint(f,rails,[0,.014,-k*.011],[(i*2-1)*.0312,.05,k*.004],.0014)
    box(f,material(0xe1dcd6,.32,.49),(i*2-1)*.0322,.036,k*.003,.018,.016,.016).rotation.z=-(i*2-1)*.57
    box(f,white,(i*2-1)*.04,.052,k*.004,.023,.041,.021).rotation.z=-(i*2-1)*.53
    return f
   })
   const mark=shadow(s,0,.1924,0,.105,.140,.63)
   return {g,jaws,mark}
 })
 return (x,t,ps,stats)=>{
  const outerPath=x.map(([u,r])=>new T.Vector2(.0043+r,u)),innerPath=x.map(([u,r])=>new T.Vector2(r,u))
  swap(outer,new T.LatheGeometry(outerPath.reverse(),36,PI/2,PI))
  swap(inner,new T.LatheGeometry(innerPath,36,PI/2,PI))
  swap(rim,new T.LatheGeometry([innerPath[0],outerPath.at(-1)],36,PI/2,PI))
  for(let o of sides)swap(o,new T.ShapeGeometry(new T.Shape([...innerPath,...outerPath])))
  for(let i of [0,1]){
   const {g,jaws}=fingers[i],hold=stats[10]
   g.position.set(...ps[i])
   fingers[i].mark.position.x=ps[i][0];fingers[i].mark.material.opacity=.58*(1.-hold*.82)
   for(let j of [0,1])jaws[j].position.z=(2*j-1)*stats[11]
  }
 }
}
const cache={}
function instance(n,alt){
 let id=''+n+alt
 if(cache[id])return cache[id]
 let d=window.input[id],s=room(n)
 platform(s,d.arms,n)
 let arms=d.arms.map(a=>robot(s,a)),upd=({4:wire,5:cloth,6:seal,7:hose})[n](s,arms)
 const state={s,d,seek(index){
   const clock=index*d.stride
   state.x=d.x[index]
   state.q=d.stats[clock]
   state.clock=clock
   const ps=arms.map(a=>a.run(index))
   upd(state.x,state.q[8],ps,state.q)
   return state
 }}
 return cache[id]=state
}


const fg='#f2f5f4', muted='#c3d1d0',warm='#debd91', aqua='#87cfc1'
function text(label,x,y,size,bold=false,col=fg,align='left'){
 c.save(); c.letterSpacing=(size>=22?'.4px':'.08px');c.fillStyle=col;c.font=(bold?'700 ':'400 ')+size+'px Panels';c.textAlign=align;c.fillText(label,x,y);c.restore()
}
function tag(name,x,y,w){
 c.beginPath();c.roundRect(x,y,w,31,5);c.fillStyle='rgba(11,24,25,.94)';c.fill()
 text(name,x+10,y+20,15.5,true)
}
function line(x,y,w,h,col){c.fillStyle=col;c.fillRect(x,y,w,h)}
function dot(x,y,r,col){c.fillStyle=col;c.beginPath();c.arc(x,y,r,0,2*PI);c.fill()}
function path(a,col,width){
 c.beginPath();c.strokeStyle=col;c.lineWidth=width;c.lineCap='round';c.lineJoin='round'
 for(let p of a)c.lineTo(...p)
 c.stroke()
}
function cablePanel(state){
 text('Guide contact force',940,77,21,true)
 for(let i=0;i<3;i++){
  const y=125+i*68,force=state.q[4+i]
  text('Guide '+(i+1),940,y,17)
  text(force.toFixed(2)+' N',1250,y,17,false,warm,'right')
  line(940,y+14,311,4.5,'#536462');line(940,y+14,min(311,51.8*force),4.5,aqua)
 }
 text('Front view of cable',940,323,18,true)
 line(940,341,311,236,'#1d3037')
 for(let i=0;i<13;i++)line(944+i*25,342,.5,234,'#35434b')
 for(let j=0;j<10;j++)line(940,365+j*25,311,.5,'#35434b')
 for(let i=0;i<3;i++){
  let x=1022+580*.126*i,y=440+580*(i===1?.04:0)
  dot(x,y,20,'#9ab1b4');text(String(i+1),x,y+4,12,true,'#1b2b2b','center')
 }
 c.save();c.beginPath();c.rect(940,341,311,236);c.clip()
 let points=state.x.map(p=>[1022+p[0]*580,440+(.47-p[1])*580])
 path(points,'#f18b4d',3.7);for(let p of [points[0],points.at(-1)])dot(...p,3.5,fg)
 c.restore()
}
function ringPanel(state){
 const {d,q,clock}=state
 text('Ring elongation',860,312,20,true)
 text(q[9].toFixed(2)+'%',860,347,21,false,warm)
 for(let y of [387,538])line(860,y,381,1,'#506661')
 const series=[]
 for(let j=0;j<=clock;j++) {
   const sample=d.stats[j]
   series.push([860+381*sample[8]/3,538-151*sample[9]/21])
 }
 path(series,'#e7b983',2.2);dot(...series.at(-1),3.45,fg)
 text('Sleeve force: '+q[1].toFixed(2)+' N',860,598,18,false,'#8fc6be')
}
function caption(n){
 const a=instance(n,0).q,b=(n===5||n===7)?instance(n,1).q:null,t=a[8]
 let desc
 if(n===4)desc='Guides in contact: '+a[0]+' / 3   |   Cable tension: '+a[2].toFixed(2)+' N'
 if(n===5)desc='Area within 2 mm of the mold: '+[a,b].map(j=>j[1].toFixed(2)+'%').join(' / ')
 if(n===6){
   desc=(a[10]>=0?'Fully seated at: '+a[10].toFixed(3)+' s  |  ':'')+a[5]+' / 48 sections in groove'
 }
 if(n===7){
   desc='Barbs cleared: '+a[7]+' / '+b[7]+'   |   '+(a[10]?'Maximum gap since release: ':'Stop gap: ')+[a,b].map(j=>j[a[10]?9:0].toFixed(2)).join(' / ')+' mm'
 }
 line(0,632,1280,88,'#1b2b2b')
 line(0,692,1280,28,'#1e2f2f')
 const title={4:'Dual-arm cable routing',5:'Carbon-fiber cloth draping',6:'O-ring installation',7:'Coolant hose assembly'}[n]
 text('0'+n+'  '+title,17,658,23,true)
 text(desc,17,681,16.5,false,'#ced9d7')
 text('0'+t.toFixed(2)+' s   |   Replay '+(n===4?'1x':'0.75x'),1263,658,16,false,fg,'right')
 text('Calibrated dynamics  |  Deformable parts',17,710,15.5,false,'#c2aa86')
}
window.draw=k=>{
 let n=k<1862?4:k<2069?5:k<2226?6:7
 let start=[1616,1862,2069,2226][n-4]
 const u=min(window.input[''+n+0].x.length-1,max(0,k-start-12))
 line(0,0,1280,720,'#1b2b2b')
 if(n===4){
   let state=instance(4,0).seek(u)
   view(state.s,[7,0,892,632],[540,486,466,.11,.5],['#aeb0b1','#bfc3c4','#c2c7c8'])
   tag('Dual-arm workcell',16,8,178)
   cablePanel(state)
 }else if(n===5){
  for(let j of [0,1]){
   const dx=j*640,state=instance(n,j).seek(u)
   text(j?'Center first, then each side':'Lower both sides together',16+dx,28,20,true)
   view(state.s,[25+dx,43,587,277],[296,293,221,.053,.367],['#4d5b60','#aab5b7','#bcc7c9','#c3ccce'])
   view(state.s,[55+dx,324,527,308],[836,263,386,.072,.36],['#b5c0c4','#c5cfd1'])
  }
 }else if(n===6){
   let state=instance(n,0).seek(u)
   view(state.s,[0,7,836,618],[3450,418,904,.015,.168],['#95a2a6','#aab5b7','#b3bdbf'])
   view(state.s,[844,4,436,263],[301,280,248,.447,.257],['#182629','#667377','#bbc7c9'])
   tag('Assembly cutaway',8,16,181);tag('Workcell view',852,12,157)
   ringPanel(state)
 }else{
  for(let j of [0,1]){
   let dx=j*640,state=instance(n,j).seek(u)
   const grip=Math.round((state.d.x[0][0][0]-state.d.stats[0][15])*1000)
   text((j?'Far':'Near')+' grip: '+grip+' mm',16+dx,28,20,true)
   view(state.s,[15+dx,43,606,277],[306,301,238,.052,.228],studioBg)
   view(state.s,[dx,324,637,308],[2505,319,648,0,.275],['#c2ced0','#c8d0d0'])
   tag('Cutaway',8+dx,332,94)
  }
 }
 caption(n)
}
let coder,queue=[],failed
window.start=async()=>{
 let options={codec:'avc1.64002A',width:1280,height:720,bitrate:14500000,framerate:30,
  hardwareAcceleration:'prefer-hardware',avc:{format:'annexb'},latencyMode:'realtime'}
 if(!(await VideoEncoder.isConfigSupported(options)).supported)options.hardwareAcceleration='no-preference'
 coder=new VideoEncoder({output:chunk=>{const b=new Uint8Array(chunk.byteLength);chunk.copyTo(b);queue.push(b)},error:e=>failed=e})
 coder.configure(options)
}
window.capture=async(a,b)=>{
 for(let k=a;k<b;k++){
   window.draw(k)
   let frame=new VideoFrame(out,{timestamp:Math.round((k-1616)*1e6/30),duration:33333})
   coder.encode(frame,{keyFrame:(k-1616)%60===0||[1862,2069,2226].includes(k)});frame.close()
   while(coder.encodeQueueSize>6)await new Promise(r=>setTimeout(r,1))
   if(failed)throw failed
 }
 await coder.flush()
 let binary=''
 for(let p of queue)for(let i=0;i<p.length;i+=16384)binary+=String.fromCharCode(...p.subarray(i,i+16384))
 let n=queue.length;queue=[];return [n,btoa(binary)]
}
