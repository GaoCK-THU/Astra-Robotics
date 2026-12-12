import {beverage,watch} from './glass.js'
import * as T from '../../../vendor/three.module.min.js'

const frames=[],drops=[]
export function unpack(d,jet){
 decode(d,frames);decode(jet,drops)
 if(drops.length!==877||frames.length!==877)throw Error("Incomplete solver cache")
}
function decode(d,frames){
 const b=new Uint8Array(d.length)
 for(let i=0;i<b.length;i++) b[i]=d.charCodeAt(i)
 const view=new DataView(b.buffer)
 for(let offset=0;offset<b.length;){
  let n=view.getUint32(offset,true),m=view.getUint32(offset+4,true);offset+=8
  const src=new Int16Array(b.buffer,offset,3*n);offset+=6*n
  const idx=new Uint16Array(b.buffer,offset,m);offset+=2*m
  frames.push({src,idx})
 }
}
export function liquid(p){
 const fluid=beverage()
 const jet=new T.Mesh(new T.BufferGeometry(),beverage(true))
 watch(jet)
 p.add(jet);jet.renderOrder=2;jet.frustumCulled=false;jet.visible=false
 const mesh=new T.Mesh(new T.BufferGeometry(),fluid)
 watch(mesh);p.add(mesh);mesh.renderOrder=1;mesh.frustumCulled=false
 let prev=-1
 return f=>{
  const k=Math.round(f)
  mesh.visible=k>=0
  if(k<0||prev===Math.min(876,k))return
  prev=Math.min(876,k)
  jet.visible=drops[prev].idx.length>0
  if(jet.visible)replaceMesh(jet,drops,prev)
  replaceMesh(mesh,frames,prev)
 }
}
function replaceMesh(mesh,frames,prev){
  const {src,idx}=frames[prev]
  mesh.geometry.dispose()
  let g=mesh.geometry=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(Float32Array.from(src,v=>v*.00001),3))
  if(!frames[prev].windingConverted){for(let j=0;j<idx.length;j+=3){let v=idx[j];idx[j]=idx[j+1];idx[j+1]=v} frames[prev].windingConverted=true}
  g.setIndex(new T.BufferAttribute(idx,1))
  g.computeVertexNormals()
  // Limit curvature noise in the pool to the optical footprint of the
  // particle kernel. Keep silhouettes, volume and all disconnected drops.
  if(mesh.material.uniforms.stream.value===0){
    const n=g.attributes.normal.array,work=new Float32Array(n.length)
    const xyz=g.attributes.position.array
    const den=new Float32Array(n.length/3)
    for(let pass=0;pass<3;pass++){
      work.fill(0);den.fill(0)
      for(let i=0;i<idx.length;i++){
        const j=idx[i],a=3*j
        if(xyz[a]<.064||xyz[a+1]>.086)continue
        const b=3*idx[i%3===2?i-2:i+1]
        const w=Math.max(0,n[a]*n[b]+n[a+1]*n[b+1]+n[a+2]*n[b+2])
        work[a]+=w*n[b];work[a+1]+=w*n[b+1];work[a+2]+=w*n[b+2];den[j]+=w
      }
      for(let j=0;j<den.length;j++)if(den[j]>.02){
        const i=j*3
        const x=work[i]+n[i]*.38*den[j],y=work[i+1]+n[i+1]*.38*den[j],z=work[i+2]+n[i+2]*.38*den[j]
        const w=1/Math.sqrt(x*x+y*y+z*z)
        n[i]=x*w;n[i+1]=y*w;n[i+2]=z*w
      }
    }
    g.attributes.normal.needsUpdate=true
  }
}
