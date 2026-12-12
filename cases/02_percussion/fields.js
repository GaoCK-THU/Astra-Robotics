import * as T from '../../vendor/three.module.min.js'
import data from './signals.json'
export const unpack=(encoded,signed=false)=>{const a=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0));return signed?new Int8Array(a.buffer):a}
export const lut=['#32143d','#4b53cb','#349cfd','#0ad6df','#35ef84','#b6f950','#f8d83e','#f58218','#ed3710','#910006']
export const diverge=['#092246','#176ba7','#a1d0e9','#f8f9fa','#fac2a7','#ce442f','#6a0015']
// Non-uniform colour stops give small vibrations contrast on a linear
// SI scale. Use the identical lookup in the surface and in the scale bar.
export function gradientStop(i,n,kind){
  const x=i/(n-1)
  if(kind==='amplitude')return x**2.6
  if(kind==='sound')return .5+.5*Math.sign(2*x-1)*(2*x-1)**2
  return x
}
export function palette(colors,kind='linear'){
 const colors3=colors.map(c=>new T.Color(c).convertLinearToSRGB())
 return Array.from({length:256},(_,i)=>{
    const n=colors3.length, x=i/255
    let j=0
    while(j<n-2 && x>gradientStop(j+1,n,kind))j++
    const a=gradientStop(j,n,kind),b=gradientStop(j+1,n,kind)
    const u=j+(x-a)/(b-a)
    return colors3[j].clone().lerp(colors3[j+1],u-j).multiplyScalar(255).toArray().map(Math.round)
 })
}
const color=palette(lut,"amplitude"),red=palette(diverge)
export const nr=data.nr,na=data.na,N=nr*na
const fieldMap=Object.fromEntries(Object.entries(data.fields).map(([k,v])=>[k,unpack(v)]))
const scales=data.scales
export function frameOf(name,frame){
 const i=Math.max(0,Math.min(779,frame-660)),peak=data.peaks[name][i]
 return {raw:fieldMap[name].subarray(i*N,(i+1)*N),peak,scale:scales[name]}
}
export function surface(metal,lines=false){
 const verts=new Float32Array(N*3),colors=new Uint8Array(N*3),uv=new Float32Array(N*2),idx=[]
 for(let i=0;i<nr;i++)for(let j=0;j<na;j++){
   const k=i*na+j,a=2*Math.PI*j/na,r=i/(nr-1),n=i*na+(j+1)%na
   verts[3*k]=r*Math.cos(a);verts[3*k+2]=r*Math.sin(a)
   verts[3*k+1]=metal?.144*Math.exp(-100*r*r)+.048*(1-r)-.014*r:0
   uv[2*k]=r*na;uv[2*k+1]=a
   if(i)idx.push(k,n,k-na,n,n-na,k-na)
 }
 const g=new T.BufferGeometry()
 const att=new T.BufferAttribute(colors,3,true)
 g.setAttribute('position',new T.BufferAttribute(verts.slice(),3))
 g.setAttribute('color',att);g.setIndex(idx)
 const m=new T.Mesh(g,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide,toneMapped:false}))
 if(lines){
   const mesh=new T.BufferGeometry(),idx=[]
   for(let i=1;i<nr;i++)for(let j=0;j<na;j++){
    const k=i*na+j
    idx.push(k,i*na+(j+1)%na,k,k-na)
   }
   mesh.setAttribute('position',g.attributes.position);mesh.setIndex(idx)
   const wire=new T.LineSegments(mesh,new T.LineBasicMaterial({transparent:true,opacity:.18,color:0x13202b,depthWrite:false}))
   wire.position.y=.002
   m.add(wire)
 }
 const linear=new T.Color()
 const tables=[color,red].map(c=>c.map(v=>linear.setRGB(...v.map(x=>x/255)).convertSRGBToLinear().toArray().map(x=>Math.round(255*x))))
 m.setSignal=(values,amplitude,phase=0,bipolar=false,deform=0)=>{
    const grad=tables[+bipolar]
    for(let i=0;i<N;i++){
      let v=values[i]*amplitude, x=bipolar?.5+v*.5:Math.abs(v)
      const rgb=grad[Math.min(255,Math.max(0,Math.round(x*255)))]
      colors[3*i]=rgb[0];colors[3*i+1]=rgb[1];colors[3*i+2]=rgb[2]
      if(deform||lines)g.attributes.position.array[3*i+1]=verts[3*i+1]+v*deform
    }
    att.needsUpdate=true;if(deform||lines)g.attributes.position.needsUpdate=true
 }
 m.setFrame=(name,f,gain=1)=>{const v=frameOf(name,f);m.setSignal(v.raw,gain*v.peak/v.scale/255)}
 return m
}

// Signed instantaneous displacement drives geometry. Its modal quadratures drive the envelope display.
export function membrane(parent,source,radius,material,y,plate=false){
 const m=surface(plate),g=m.geometry
 const overlay=m.material
 const base=material.clone()
 base.onBeforeCompile=material.onBeforeCompile
 base.side=T.DoubleSide
 const pos=g.attributes.position,initial=new Float32Array(N)
 const uv=new Float32Array(N*2)
 for(let j=0;j<N;j++){
   const r=Math.floor(j/na)/(nr-1)
   const h=plate?.006*(1-r)+.025*Math.exp(-70*r*r):0
   pos.setXYZ(j,pos.getX(j)*radius,h,pos.getZ(j)*radius)
   initial[j]=h;uv[2*j+1]=r
 }
 g.setAttribute('uv',new T.BufferAttribute(uv,2))
 const [indices,spans,encoded]=data.signed[source]
 const raw=unpack(encoded,true),rows=new Int16Array(1680).fill(-1)
 indices.forEach((f,k)=>rows[f]=k)
 m.position.y=y;m.castShadow=true;m.receiveShadow=true
 parent.add(m)
 m.deform=f=>{
   let k=rows[f],dir=source==='kick'?1:-1
   for(let i=0;i<N;i++)pos.setY(i,initial[i]+(k>=0?dir*raw[k*N+i]*spans[k]/127:0))
   pos.needsUpdate=true
   const mode=f>=660&&f<1440
   m.material=mode?overlay:base
   if(mode)m.setFrame(source,f)
   else g.computeVertexNormals()
 }
 return m
}
