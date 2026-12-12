import * as T from '../../../vendor/three.module.min.js'
import links from '../../../vendor/panda.json'

const mats=new Map(), blend=(a,b,w)=>a*(1-w)+b*w
function mat(c,m=.12,r=.42){
 if(c?.isMaterial)return c
 let id=c+'_'+m+'_'+r
 if(!mats.has(id))mats.set(id,new T.MeshStandardMaterial({color:c,metalness:m,roughness:r}))
 return mats.get(id)
}
function mesh(s,g,c,x=0,y=0,z=0){
 const m=new T.Mesh(g,mat(c));m.position.set(x,y,z);m.receiveShadow=m.castShadow=true;s.add(m);return m
}
function decode(b64,cls){let b=atob(b64),u=new Uint8Array(b.length);for(let i=0;i<u.length;i++)u[i]=b.charCodeAt(i);return new cls(u.buffer)}
let geos
export function panda(scene,arm){
 if(!geos)geos=links.map(l=>{
  const g=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(decode(l.pos,Float32Array),3))
  g.setIndex(new T.BufferAttribute(decode(l.idx,Uint16Array),1));g.computeVertexNormals();return g
 })
 const a=Array.from({length:11},(_,i)=>{let q=new T.Group();q.name='Panda_'+i;scene.add(q);return q})
 const colors=[0xf3f5f6,0xdce6ea,0x282d34,0x39dfb4,0x318abf]
 links.forEach((l,i)=>{let m=mesh(a[l.b-1],geos[i],mat(colors[l.m],.17,.32),...l.xyz);m.quaternion.fromArray(l.rot)})
 const q=new T.Quaternion(),p=new T.Vector3()
 return t=>{
  let v=Math.max(0,Math.min(t*(arm.fps||30),arm.frames.length-1)),k=v|0,f=v-k
  let x=arm.frames[k],y=arm.frames[Math.min(arm.frames.length-1,k+1)]
  a.forEach((o,i)=>{o.position.fromArray(x.b[i]).lerp(p.fromArray(y.b[i]),f);o.quaternion.fromArray(x.b[i],3).slerp(q.fromArray(y.b[i],3),f)})
  return x.p.map((v,i)=>blend(v,y.p[i],f))
 }
}
