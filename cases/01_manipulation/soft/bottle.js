import * as T from '../../../vendor/three.module.min.js'

// Coordinates are local to the driven bottle. Its mouth is 97 mm above the origin.
// The wall follows the moulded exterior of the eight collider frusta. The support
// rings at the heel and shoulder carry the load outside the grip zone.
export const bandBottom=-.006, bandTop=.018
const section=[
  [0,-.077],[.031,-.077],[.033,-.076],[.0358,-.071],[.0363,-.068],
  [.0363,-.065],[.0361,-.064],[.0362,-.063],[.03595,-.061],
  [.0347,-.035],[.0346,-.030],[.03475,-.025],[.035,-.018],
  [.03528,-.012],[.03536,-.009],[.0355,bandBottom],[.0356,-.003],
  [.0357,0],[.0358,.003],[.03595,.006],[.03605,.009],
  [.03615,.012],[.03628,.015],[.0364,bandTop],[.0365,.020],
  [.0369,.024],[.0374,.030],[.0378,.036],[.0382,.043],
  [.03835,.047],[.03835,.051],[.038,.053],[.0372,.056],
  [.0362,.059],[.033,.064],[.030,.068],[.028,.070],[.0252,.072],
  [.022,.074],[.0192,.076],[.0164,.078],[.0141,.080],
  [.014,.084],[.014,.097],[.0138,.099],[.012,.099],[.012,.094]]
const first=section.findIndex(p=>p[1]===bandBottom)
const last=section.findIndex(p=>p[1]===bandTop)
const segments=96, tau=2*Math.PI
function smooth(x){
  x=Math.max(0,Math.min(x,1))
  return x*x*(3-2*x)
}
// The 96 simulated radial offsets are taken at the loaded section. The contact
// patch ends above the liquid while upright. Fade into the stiffer lower rib.
function compliance(y){
  return smooth((y+.010)/.015)*(1-smooth((y-.012)/.026))
}
function labelMap(){
  const c=document.createElement('canvas')
  c.width=2048;c.height=220
  const ctx=c.getContext('2d')
  ctx.fillStyle='#b32923'
  ctx.fillRect(0,0,c.width,c.height)
  ctx.fillStyle='#ffefda'
  ctx.fillRect(0,8,c.width,4)
  ctx.fillRect(0,208,c.width,4)
  ctx.textBaseline='middle';ctx.textAlign='center'
  ctx.font='114px Bold'
  for(let x=0;x<=c.width;x+=c.width/4)ctx.fillText('COLA',x,115,394)
  const texture=new T.CanvasTexture(c)
  texture.colorSpace=T.SRGBColorSpace
  texture.wrapS=T.RepeatWrapping
  texture.anisotropy=8
  return texture
}
export function bottleWall(parent,pet,closePet){
  // The printed area and clear PET use the SAME indexed sidewall. The material
  // changes only at two circumferential edges. There are no label end faces.
  const count=section.length
  const vertices=new Float32Array((segments+1)*count*3)
  const uv=new Float32Array((segments+1)*count*2)
  const faces=[[],[]]
  for(let i=0;i<=segments;i++){
    for(let j=0;j<count;j++){
      const a=i*count+j
      uv[2*a]=i/segments-.019
      uv[2*a+1]=(section[j][1]-bandBottom)/(bandTop-bandBottom)
      if(i===segments||j===count-1)continue
      const b=a+count
      faces[+(j>=first&&j<last)].push(a,b,a+1,b,b+1,a+1)
    }
  }
  const g=new T.BufferGeometry()
  const pos=new T.BufferAttribute(vertices,3)
  g.setAttribute('position',pos)
  g.setAttribute('uv',new T.BufferAttribute(uv,2))
  g.setIndex([...faces[0],...faces[1]])
  g.addGroup(0,faces[0].length,0)
  g.addGroup(faces[0].length,faces[1].length,1)
  const ink=new T.MeshStandardMaterial({color:0xffffff,map:labelMap(),roughness:.44,
    metalness:.035,emissive:0x210604,side:T.FrontSide})
  const wall=new T.Mesh(g,[pet,ink])
  wall.name='PET bottle and printed wrap'
  wall.receiveShadow=true
  wall.frustumCulled=false
  parent.add(wall)
  const angles=Array.from({length:segments+1},(_,i)=>{
    const a=(i%segments)*tau/segments
    return [Math.sin(a),Math.cos(a),(segments+segments/4-i)%segments]
  })
  const weights=section.map(p=>compliance(p[1]))
  function update(dent,macro){
    wall.material[0]=macro?closePet:pet
    for(let i=0;i<=segments;i++){
      const [s,c,k]=angles[i]
      for(let j=0;j<count;j++){
        const [r,y]=section[j],d=r+weights[j]*dent[k]
        pos.setXYZ(i*count+j,d*s,y,d*c)
      }
    }
    pos.needsUpdate=true
    g.computeVertexNormals()
    const n=g.getAttribute('normal')
    for(let j=0;j<count;j++){
      const k=segments*count+j
      const v=new T.Vector3().fromBufferAttribute(n,j).add(new T.Vector3().fromBufferAttribute(n,k)).normalize()
      n.setXYZ(j,v.x,v.y,v.z);n.setXYZ(k,v.x,v.y,v.z)
    }
    n.needsUpdate=true
  }
  // Sweep each spherical pad inwards until first contact with the loaded
  // wall. At a fixed height and azimuth the contact bound is a quadratic.
  function support(y,angle,pad){
    let outer=0
    const ux=Math.cos(angle),uz=Math.sin(angle)
    for(let i=0;i<segments;i++)for(let j=1;j<count;j++){
      if(Math.abs(section[j][1]-y)>pad+.013)continue
      const a=i*count+j,b=a-1
      for(let k=0;k<=6;k++){
        const w=k/6
        const x=pos.getX(a)*w+(1-w)*pos.getX(b)
        const z=pos.getZ(a)*w+(1-w)*pos.getZ(b)
        const dy=pos.getY(a)*w+(1-w)*pos.getY(b)-y
        const cross=x*uz-z*ux
        const d=pad*pad-dy*dy-cross*cross
        if(d>=0)outer=Math.max(outer,x*ux+z*uz+Math.sqrt(d))
      }
    }
    return outer
  }
  return {wall,update,support}
}

export function radiusAt(y){
  const j=section.findIndex(q=>q[1]>=y)
  if(j<=0)throw Error('Surface detail outside the bottle profile')
  const [a,b]=section[j-1],[c,d]=section[j]
  return a+(c-a)*(y-b)/(d-b)
}
