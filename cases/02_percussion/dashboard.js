import * as T from '../../vendor/three.module.min.js'
import data from './signals.json'
import {surface,unpack,frameOf,diverge,lut,palette,gradientStop,N} from './fields.js'

// A separate 3D grip diagram. The four zones show the estimated distribution,
// not measured finger pressures. Geometry and color are both drawn locally.
function coupling(env){
  const scene=new T.Scene(),camera=new T.OrthographicCamera(-2,2,1,-1,.001,20)
  const hand=new T.Group()
  scene.add(hand);scene.environment=env;scene.environmentIntensity=.68
  const V=(...a)=>new T.Vector3(...a)
  const material=c=>new T.MeshStandardMaterial({color:c,roughness:.48,metalness:.38})
  const zones=Array.from({length:4},()=>material(0x4699d0)),wood=material(0xb07637),dark=material(0x17242f)
  const lamps=new T.DirectionalLight(0xfffaff,2.15)
  lamps.position.set(-2,4,6);scene.add(lamps,new T.HemisphereLight(0xe1f6ff,0x8fa0bf,.87))
  const join=(mat,g,p)=>{let m=new T.Mesh(g,mat);m.position.copy(p);hand.add(m);return m}
  const bar=(mat,a,b,r,radial=false)=>{
    const p=V(...a),q=V(...b),d=q.clone().sub(p)
    const g=radial?new T.CylinderGeometry(r,r,d.length(),32):new T.BoxGeometry(r*1.74,d.length(),r*1.89,3,3,3)
    if(!radial){
      const a=g.attributes.position,n=g.attributes.normal,v=V(),u=V()
      const lim=V(r*.69,Math.max(.001,d.length()*.5-r*.18),r*.76),neg=lim.clone().negate()
      for(let i=0;i<a.count;i++){
        v.fromBufferAttribute(a,i);u.copy(v).clamp(neg,lim);v.sub(u).normalize()
        n.setXYZ(i,v.x,v.y,v.z);v.multiplyScalar(r*.18).add(u);a.setXYZ(i,v.x,v.y,v.z)
      }
    }
    const m=join(mat,g,p.clone().lerp(q,.5))
    m.quaternion.setFromUnitVectors(V(0,1,0),d.normalize())
    return m
  }
  const joint=(mat,x,y,z,r)=>{
    let m=join(mat,new T.CylinderGeometry(r,r,r*1.8,22),V(x,y,z))
    m.rotation.z=Math.PI/2
  }
  bar(wood,[-1.57,0,0],[1.79,0,0],.113,true)
  bar(dark,[-1.17,0,0],[.13,0,0],.124,true)
  const palm=zones[0]
  bar(palm,[-1.12,-.47,0],[.04,-.47,0],.241)
  for(const x of [-1.075,-.04]){
    bar(palm,[x,-.42,0],[x,-.12,-.06],.18)
    joint(palm,x,-.455,0,.179)
  }
  for(let j=0;j<4;j++){
    const x=-.07-j*.277,m=zones[j<2?2:3]
    const a=[x,-.38,-.18],b=[x,.32,-.226],c=[x,.371,.191],d=[x,.143,.32],e=[x,-.235,.25]
    bar(m,a,b,.132);bar(m,b,c,.132);bar(m,c,d,.12);bar(m,d,e,.109)
    ;[b,c,d].forEach(p=>joint(m,...p,.136))
  }
  const m=zones[1]
  bar(m,[-.69,-.481,.23],[-.591,-.022,.437],.166)
  bar(m,[-.591,-.022,.437],[-.962,.285,.347],.169)
  bar(m,[-.962,.285,.347],[-1.235,.278,.147],.137)
  joint(m,-.591,-.022,.437,.16);joint(m,-.962,.285,.347,.15)
  const table=palette(lut)
  camera.position.set(-3.8,2.45,6.7);camera.lookAt(0,-.06,0)
  hand.rotation.z=-.113;hand.scale.set(1.08,1.20,1.12);hand.rotation.x=-.11
  return {scene,camera,update(loads){
    zones.forEach((m,i)=>{
      const c=table[Math.min(255,Math.round(255*Math.min(1,loads[i]/120)))]
      m.color.setRGB(c[0]/255,c[1]/255,c[2]/255,T.SRGBColorSpace)
    })
  }}
}

export function dashboard(renderer,c,env){
 const white='#e6f1f7',muted='#96a8b6',teal='#84e9e5',gold='#e8c494',border='#1d3140',base='#06121e',card='#091d2a'
 const text=(msg,x,y,size=11,color=muted,weight=400,family='Verdana')=>{
   c.font=weight+' '+size+'px "'+family+'",Arial,sans-serif'
   c.fillStyle=color;c.fillText(msg,x,y)
 }
 const line=(x1,y1,x2,y2,color=border,w=1)=>{
   c.beginPath();c.moveTo(x1,y1);c.lineTo(x2,y2);c.lineWidth=w;c.strokeStyle=color;c.stroke()
 }
 const dot=(x,y,color)=>{c.beginPath();c.arc(x,y,2.7,0,Math.PI*2);c.fillStyle=color;c.fill()}
 const box=(x,y,w,h,color=card,r=9,outline=false)=>{
   c.beginPath();c.roundRect(x,y,w,h,r);c.fillStyle=color;c.fill()
   if(outline){c.lineWidth=1;c.strokeStyle=border;c.stroke()}
 }
 const band=(x,y,w,h=5,colors=lut,kind="linear")=>{
   const g=c.createLinearGradient(x,y,x+w,y)
   colors.forEach((v,i)=>g.addColorStop(gradientStop(i,colors.length,kind),v))
   c.fillStyle=g;c.fillRect(x,y,w,h)
 }
 function colors(w,h){
   const a=document.createElement('canvas');a.width=w;a.height=h
   const p=a.getContext('2d')
   const img=p.createImageData(w,h)
   return {a,paint(fn,grad){
     let d=img.data
     for(let i=0;i<w*h;i++){
       const f=Math.max(0,Math.min(255,Math.round(fn(i)*255))),v=grad[f]
       d[i*4]=v[0];d[i*4+1]=v[1];d[i*4+2]=v[2];d[i*4+3]=255
     }
     p.putImageData(img,0,0)
   }}
 }
 const spectra=colors(920,120)
 const s=unpack(data.spectro)
 spectra.paint(i=>s[i]/255,palette(['#010106','#190728','#45155d','#942d6f','#da4864','#ff9e69','#f9e8b6']))
 const transfer=colors(data.nx,data.ny),air=palette(diverge,"sound"),re=new Float32Array(unpack(data.pressureRe).buffer),im=new Float32Array(unpack(data.pressureIm).buffer)
 const ch=['Contact Excitation','Two-Way Coupling','Structural Modes','Vibration Response','Acoustic Radiation']
 const tags=['CONTACT','FEEDBACK','MODES','VIBRATION','ACOUSTICS']
 const grip=coupling(env)
 const contact=unpack(data.slow,true),modes=data.modes.map(([f,v,state])=>[f,unpack(v,true),state])
 const scene=new T.Scene(),view=new T.OrthographicCamera(-256,256,360,-360,.01,2000)
 view.position.set(0,0,600)
 const disks=[surface(false,true),surface(false,true),surface(true,true),surface(true,true)]
 disks.forEach(m=>{m.rotation.x=.456;scene.add(m)})
 function disk(j,x,y,r){
   const d=disks[j];d.visible=true;d.position.set(x-1024,360-y,0)
   d.scale.setScalar(r);return d
 }
 function renderDisks(){
   renderer.setViewport(0,0,512,720)
   renderer.render(scene,view)
   c.drawImage(renderer.domElement,0,0,512,720,768,0,512,720)
 }
 function graph(arrays,x,y,w,h,scale,f,colors){
   for(const a of [0,.5,1])line(x,y+a*h,x+w,y+a*h,'#203440',.85)
   const i=f*(arrays[0].length-1)
   line(x+w*f,y,x+w*f,y+h,'#bdcdd8',.8)
   arrays.forEach((a,k)=>{
     c.beginPath()
     a.forEach((v,j)=>c.lineTo(x+w*j/(a.length-1),y+h-h*v/scale))
     c.lineWidth=.94;c.strokeStyle=colors[k];c.stroke()
     dot(x+w*f,y+h-h*a[Math.round(i)]/scale,'#e9f8ff')
   })
 }
 const peak=Math.max(...data.force)
 // Full trajectory of the actual first left-stick contact.
 const displayForce=data.force
 function excitation(i){
   box(792.5,161.5,463,216,card,9,true)
   text('Stick Tip–Surface Contact',806,189,15.8,white)
   text('Displacement · mm',1050,192,11)
   band(820,348,407,5,lut,"amplitude");text('0',820,365,9);text(data.slowPeak.toFixed(2)+' mm',1199,365,9)
   // The source playhead sweeps the middle 34% of its force plot.
   const phase=i/239,pos=phase*(contact.length/N-1.000001),j=Math.floor(pos),w=pos-j
   const q=new Float32Array(N)
   for(let m=0;m<N;m++)q[m]=contact[j*N+m]*(1-w)+contact[(j+1)*N+m]*w
   disk(0,1022,274,86).setSignal(q,1/127,0,false,.165)
   renderDisks()
   text('Contact Force',806,411,16.4,white)
   text('Rebound detail · Slow motion',1051,410,10.2)
   const upper=Math.ceil(peak/5)*5; text(upper+' N',796,438,9)
   graph([displayForce],820,441,412,107,upper,data.cursor[i],[gold])
   text(data.startMs.toFixed(0),810,567,10);text((120+data.startMs).toFixed(0)+' ms',1202,567,10)
   text(peak.toFixed(1)+' N',806,607,21,gold);text('Peak Contact Force',955,606,12.4)
 }
 function feedback(i){
   const a=(i-240)/239
   box(792.5,161.5,463,244,card,9,true)
   text('Hand–Stick Force Exchange',806,189,15.8,white)
   const loads=data.loads[Math.round(a*(data.loads.length-1))]
   grip.update(loads)
   renderer.setViewport(0,0,368,184);renderer.render(grip.scene,grip.camera)
   c.drawImage(renderer.domElement,0,536,368,184,844,194,368,184)
   text('Slow motion · 16.7×',806,393,10)
   text('Grip spring loads',1011,389,9.3)
   band(1126,382,114);text('0',1126,399,9);text('120 N',1211,399,9)
   ;['Palm','Thumb','Index','Middle'].forEach((tag,k)=>{
     const x=804+116*k
     text(tag,x,436,11.6);text(loads[k].toFixed(1),x,461,16.5,teal)
     text('N',x+55,461,10)
     line(x,474,x+97,474,'#27414d',3)
     line(x,474,x+97*loads[k]/160,474,teal,3)
   })
   text('Contact / Palm / Wrist',804,504,14.5,white)
   graph(data.curves,813,532,418,67,220,a,[teal,gold])
   text('Hand resultant',813,615,9.5,teal);text('Wrist reaction',964,615,9.5,gold);text('0–220 N',1146,615,9.5)
   text('0',813,632,9);text('240 ms',1193,632,9)
 }
 function modal(i){
   text('Membrane & Cymbal Modes',793,178,15.5,white)
   modes.forEach(([freq,shape,state],j)=>{
     const x=792+238*(j%2),y=196+199*(j>>1)
     box(x+.5,y+.5,224,186,card,8,true)
     text(j<2?'Drumhead':'Cymbal',x+11,y+22,12.4)
     text(freq.toFixed(1)+' Hz',x+11,y+50,17.5,gold)
     const q=state[i-480]
     disk(j,x+112,y+127,95).setSignal(shape,q/127,0,true,j<2?.013:.065)
   })
   renderDisks()
   text('Simulated modal coordinates · Slow motion',796,623,11.6)
 }
 function vibration(i){
   ;['snare','ride'].forEach((key,j)=>{
     const v=frameOf(key,i),y=161+224*j
     box(792.5,y+.5,463,210,card,9,true)
     text(j?'Cymbal':'Drumhead',806,y+27,16.1,white)
     text(v.peak.toFixed(2)+' mm',1107,y+27,15.8,teal)
     band(807,y+178,430,5,lut,"amplitude");text('0',807,y+195,9.3)
     text(v.scale+' mm',1194,y+195,9.3)
     disk(j?2:0,1024,y+106,j?104:98).setFrame(key,i,1)
   })
   renderDisks()
   text('Modal displacement envelope · Fixed scales',796,625,11.4)
 }
 function acoustic(i){
   text('Two-Sided Sound Radiation',792,181,15,white)
   text((data.pressureHz/1000).toFixed(2)+' kHz · Phase slowed',1104,180,10.2)
   const p=data.pressurePhase[i-960], cs=Math.cos(p), sn=Math.sin(p)
   transfer.paint(j=>.5+.5*(re[j]*cs-im[j]*sn)/data.pressureScale,air)
   c.save();c.beginPath();c.roundRect(793,195,461,257,6);c.clip()
   c.drawImage(transfer.a,793,195,461,257)
   text('Upper Air Domain',804,216,11.5,'#10151c')
   text('Lower Air Domain',804,438,11.5,'#10151c')
   c.beginPath()
   const meta=data.pressureMeta
   for(let j=-100;j<=100;j++){
     const r=Math.abs(j/100)
     c.lineTo(1023.5+(j/100)*meta.radiusM*461/meta.widthM,323.5-257*(.006*(1-r)+.025*Math.exp(-70*r*r))/meta.heightM)
   }
   c.lineWidth=6;c.strokeStyle='#02101a';c.stroke()
   c.lineWidth=1.2;c.strokeStyle='#ebebed';c.stroke()
   c.restore()
   text('Unit-acceleration transfer field',796,470,10.5)
   band(1053,462,188,5,diverge,"sound")
   text('−'+data.pressureScale.toFixed(2)+' mPa',1052,480,8.5)
   text('0',1145,480,8.5);text('+'+data.pressureScale.toFixed(2),1208,480,8.5)
   text('Sound Spectrogram',793,514,15.6,white);text('0–10 kHz',1160,514,10.7)
   c.drawImage(spectra.a,793,531,461,88)
   line(793+461*i/1680,531,793+461*i/1680,619,'#eceef2',.86)
   text('0 s',793,632,9.2);text('28 s',1218,632,9.2)
 }
 return i=>{
   const j=i<240?0:i<480?1:i<690?2:i<960?3:4
   c.fillStyle=base;c.fillRect(768,0,512,720);line(768,0,768,720,'#273342',1.35)
   text('PERCUSSION ANALYSIS',792,34,11.4,teal)
   text('0'+(j+1),1212,50,21,'#526a77')
   text(ch[j],792,76,25,white,700)
   line(792,97,1256,97)
   tags.forEach((t,k)=>{
     const x=793+94*k;line(x,115.5,x+83,115.5,k===j?teal:'#2c3c48',1.8)
     text(t,x,135.5,9.5,k===j?white:muted)
   })
   disks.forEach(d=>d.visible=false)
   ;[excitation,feedback,modal,vibration,acoustic][j](i)
   line(792,652.5,1256,652.5)
   text('PERFORMANCE AUDIO',793,670,10.1)
   text((i/60).toFixed(2).padStart(5,'0')+' s',1193,670,10.5,teal)
   const u=i/1680,L=793+461*u
   line(793,693.5,1254,693.5,'#263948')
   for(let j=0;j<960;j++){
     let x=793+461*j/960,h=15*data.wave[j]
     line(x,693.5-h,x,693.5+h,x<L?teal:'#324959',.7)
   }
   line(793,714.5,1255,714.5,'#314552',1)
   line(793,714.5,L,714.5,teal,1.2)
   box(14,670.5,740,36,'rgba(3,13,22,.88)',4)
   const fields=i>=660&&i<1440
   text(i<660?'LIVE PERFORMANCE':fields?'VIBRATION FIELD':'RESONANCE DECAY',28,693.5,12.8,white,700)
   text(i<660?'Contact-driven motion':fields?'Modal displacement envelope':'Natural release',fields?190:229,693.5,fields?9.8:11.3)
   if(fields)['Snare','Ride','Kick'].forEach((tag,k)=>{
     const x=395+127*k
     text(tag,x-38,688,8.7,white);band(x,680,69,5,lut,"amplitude")
     text('0',x,697,9);text([data.scales.snare,data.scales.ride,data.scales.kick][k]+' mm',x+28,697,9)
   })
 }
}
