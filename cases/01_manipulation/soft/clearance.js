// Bundled after geometry.js by check_clearance.py. No pixels enter the checks.
// The stub only supplies the canvas methods used to initialize surface materials.
;(()=>{
globalThis.document={createElement(){return {getContext(){return {createRadialGradient(){return {addColorStop(){}}},fillRect(){},createImageData(w,h){return {data:new Uint8ClampedArray(w*h*4)}},putImageData(){}}}}}}
const parent=new T.Group(),live=travel(parent)
const {tip,pull,bottle,spread,teeth,teethHead,baseTooth,sides,slider}=globalThis.testMeshes
const worst={},cache=new Map()
let f=0
function requireTest(condition,name){
 if(!condition)throw Error(name+' at frame '+f)
}
requireTest(globalThis.handleParts.length===2&&sides.length===2&&spread.length===2,'Missing geometry')

// Minimum squared distance between triangles. Check edge crossings before
// reducing to vertex-face and constrained edge-edge distances.
const pt=V(),ray=new T.Ray(),nearest=V()
function dtri(a,b,upper){
 const a0=[a.a,a.b,a.c],b0=[b.a,b.b,b.c]
 let best=upper
 for(const p of a0)best=min(best,b.closestPointToPoint(p,pt).distanceToSquared(p))
 for(const p of b0)best=min(best,a.closestPointToPoint(p,pt).distanceToSquared(p))
 for(let r=0;r<=1;r++){
  const v=r?b0:a0,t=r?a:b
  for(let j=0;j<3;j++){
   const v0=v[j],v1=v[(j+1)%3],len2=v0.distanceToSquared(v1)
   if(len2<1e-20)continue
   ray.origin.copy(v0);ray.direction.subVectors(v1,v0).normalize()
   if(ray.intersectTriangle(t.a,t.b,t.c,false,pt)&&pt.distanceToSquared(v0)<=len2)return 0
   if(!r)for(let k=0;k<3;k++){
    const d=ray.distanceSqToSegment(b0[k],b0[(k+1)%3],nearest)
    if(d<best&&nearest.distanceToSquared(v0)<=len2)best=max(0,d)
   }
  }
 }
 return best
}
// Cache a bounding volume hierarchy for each rigid mesh. World transforms
// are evaluated again after advancing the scene to each exposure.
function tree(tris){
 const root={box:new T.Box3(),count:tris.length}
 for(const t of tris)root.box.union(t.box)
 if(tris.length<=5){root.tris=tris;return root}
 const size=root.box.getSize(V())
 const axis=size.x>=size.y&&size.x>=size.z?'x':size.y>=size.z?'y':'z'
 tris.sort((a,b)=>a.center[axis]-b.center[axis])
 const n=tris.length>>1
 root.children=[tree(tris.slice(0,n)),tree(tris.slice(n))]
 return root
}
function prepare(g){
 if(cache.has(g))return cache.get(g)
 const p=g.attributes.position,ii=g.index?.array
 const verts=Array.from({length:p.count},(_,j)=>V().fromBufferAttribute(p,j)),tris=[]
 for(let i=0;i<(ii?.length||p.count);i+=3){
  const t=new T.Triangle(verts[ii?.[i]??i],verts[ii?.[i+1]??(i+1)],verts[ii?.[i+2]??(i+2)])
  if(t.getArea()<1e-16)continue
  t.box=new T.Box3().setFromPoints([t.a,t.b,t.c]);t.center=t.getMidpoint(V());tris.push(t)
 }
 const b=tree(tris);cache.set(g,b);return b
}
function world(b,m){
 return {box:b.box.clone().applyMatrix4(m),count:b.count,
   kids(){return this.k??=(b.children?.map(d=>world(d,m)))},
   faces(){return this.t??=b.tris.map(q=>new T.Triangle(q.a.clone().applyMatrix4(m),q.b.clone().applyMatrix4(m),q.c.clone().applyMatrix4(m)))},tris:!!b.tris}
}
function dbox(a,b){
 let d=0
 for(const key of ['x','y','z'])d+=max(0,a.min[key]-b.max[key],b.min[key]-a.max[key])**2
 return d
}
function dist(a,b,best){
 if(dbox(a.box,b.box)>=best)return best
 if(a.tris&&b.tris){
  for(const p of a.faces())for(const q of b.faces()){
    best=dtri(p,q,best)
    if(best===0)return best
  }
  return best
 }
 if(a.tris||(!b.tris&&a.count<b.count))return dist(b,a,best)
 let [l,r]=a.kids()
 if(dbox(l.box,b.box)>dbox(r.box,b.box))[l,r]=[r,l]
 return dist(r,b,dist(l,b,best))
}
function groupMeshes(q){
 const objs=[]
 for(const item of q)item.traverse(o=>{if(o.geometry)objs.push(world(prepare(o.geometry),o.matrixWorld))})
 return objs
}

function check(key,a,b){
 requireTest(a.length&&b.length,'Empty mesh group')
 let best=worst[key]?.d??Infinity
 for(const p of a)for(const q of b)best=dist(p,q,best)
 requireTest(Number.isFinite(best)&&best>1e-14,'Contact detected in '+key)
 if(!worst[key]||best<worst[key].d)worst[key]={f,d:best}
}

// Conservative box tests for thin moving surfaces and hardware. The
// spreading pads intentionally touch teeth, with 5 micrometres of tolerance.
function meshBox(o){
 const g=o.geometry
 if(!g.boundingBox)g.computeBoundingBox()
 return g.boundingBox.clone().applyMatrix4(o.matrixWorld)
}
function preciseBox(o){return new T.Box3().setFromObject(o,true)}
function separationBox(a,b){
 return Math.max(a.min.x-b.max.x,b.min.x-a.max.x,a.min.y-b.max.y,b.min.y-a.max.y,a.min.z-b.max.z,b.min.z-a.max.z)
}
function localMesh(o) {
 const raw=o.geometry.attributes.position
 const verts=Array.from({length:raw.count},(_,i)=>V().fromBufferAttribute(raw,i).applyMatrix4(o.matrixWorld))
 return {verts,indices:o.geometry.index?.array,bounds:new T.Box3().setFromPoints(verts)}
}
function sceneBoxes(o){
 const list=[]
 o.traverse(q=>{if(q.geometry)list.push({key:q,box:meshBox(q)})})
 return list
}
const TTest=new T.Triangle()
function interferes(geom,box,transform=null){
 if(separationBox(geom.bounds,box)>0 && !transform)return false
 const v=transform?geom.verts.map(q=>q.clone().applyMatrix4(transform)):geom.verts
 const ii=geom.indices
 for(let i=0;i<(ii?.length||v.length);i+=3){
   TTest.a=v[ii?.[i]??i]
   TTest.b=v[ii?.[i+1]??(i+1)]
   TTest.c=v[ii?.[i+2]??(i+2)]
   if(TTest.intersectsBox(box))return true
 }
 return false
}
function testBrushBox(geom,brush,key){
 const dist=separationBox(geom.bounds,brush.box)
 if(dist>0)return
 const q=brush.key
 const penetration=interferes(geom,q.geometry.boundingBox.clone().expandByScalar(-.000005),q.matrixWorld.clone().invert())
 requireTest(!penetration,key)
}

function localBoxTest(geom,tester,transform){
 const raw=geom.attributes.position,ii=geom.index?.array
 const q=[V(),V(),V()]
 for(let i=0;i<(ii?.length||raw.count);i+=3){
   for(let j=0;j<3;j++)q[j].fromBufferAttribute(raw,ii?.[i+j]??(i+j)).applyMatrix4(transform)
   if(tester.intersectsTriangle(TTest.set(q[0],q[1],q[2])))return true
 }
 return false
}
function testZipper(){
 const u=zippers.bag[f][0]
 requireTest(slider.children.length>=7,'Missing slider bodies')
 for(const t of [teethHead,teeth,baseTooth]){
  for(let i=Math.max(0,Math.round(u*102)-5);i<=Math.min(102,Math.round(u*102)+5);i++){
   const mT=new T.Matrix4()
   t.getMatrixAt(i,mT)
   for(const shoe of slider.children.slice(0,7)){
     if(!shoe.geometry.boundingBox)shoe.geometry.computeBoundingBox()
     const m=shoe.matrixWorld.clone().invert().multiply(mT)
     const box=shoe.geometry.boundingBox.clone().expandByScalar(-.000005)
     requireTest(!localBoxTest(t.geometry,box,m),'Chain crossing slider')
   }
  }
 }
}

let handles,minDesk=Infinity
for(f=0;f<523;f++){
 live.update(f/30)
 parent.updateMatrixWorld(true)
 testZipper()
 if(pull.visible)pull.traverseVisible(o=>{
    if(o.isMesh)minDesk=min(minDesk,preciseBox(o).min.y-.0005)
 })
 requireTest(minDesk>0,'Wrist touching table')
 if(f<184||f>333)continue
 const grip=groupMeshes([tip]),vial=groupMeshes([bottle])
 handles??=globalThis.handleParts.map(g=>groupMeshes(g))
 const phase=f<=271?'approach':f<276?'release':'withdrawal'
 for(const handle of handles){
   check(phase+' vial to handles',vial,handle)
   check(phase+' gripper to handles',grip,handle)
 }
 const pads=groupMeshes(spread)
 check('vial to paddles',vial,pads)
 check('gripper to paddles',grip,pads)
 const padMeshes=spread.map(localMesh)
 for(const bank of [teeth,teethHead,baseTooth]){
    const block=[]
    requireTest(bank.count===103,'Unexpected tooth count')
    for(let k=0;k<bank.count;k++){
      const m=new T.Matrix4()
      bank.getMatrixAt(k,m)
      const tooth=world(prepare(bank.geometry),m)
      block.push(tooth)
      for(const pad of padMeshes)if(pad.bounds.intersectsBox(tooth.box)){
        requireTest(!interferes(pad,tooth.box.clone().expandByScalar(-.000005)),'Paddle crossing tooth')
      }
    }
    check('vial to teeth',vial,block)
    check('gripper to teeth',grip,block)
 }
 const boxes=sceneBoxes(tip).concat(sceneBoxes(bottle))
 for(const side of sides)for(const key of ['skin','inside','zipBand','band','edge']){
   const g=localMesh(side[key])
   for(const b of boxes)testBrushBox(g,b,'Overlap with '+key)
   for(const pad of padMeshes){
     const nose=pad.bounds.clone()
     nose.max.x=nose.min.x+.0265
     nose.max.y=nose.min.y+.015
     requireTest(!interferes(g,nose),'Paddle nose crossing '+key)
   }
 }
}
requireTest(Object.keys(worst).length===10&&Number.isFinite(minDesk),'Incomplete check')
console.log('523 zipper frames and 150 loading frames passed.')
console.log('Minimum wrist clearance above the table', (1000*minDesk).toFixed(2),'mm')
for(const [key,value] of Object.entries(worst)){
 console.log(key,(1000*sqrt(value.d)).toFixed(2),'mm at frame',value.f)
}
})()
