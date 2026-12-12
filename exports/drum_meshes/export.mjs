/** Export the procedural player and kit with the release's rigid-body animation. */
import { readFileSync, writeFileSync } from 'node:fs'
import { execFileSync } from 'node:child_process'
import { fileURLToPath } from 'node:url'
import assert from 'node:assert/strict'

const here = import.meta.url
const kit = new URL('../../cases/02_percussion/', here)
const three = new URL('../../vendor/three.module.min.js', here).href
const T = await import(three)
const read = file => readFileSync(new URL(file,kit), 'utf8')
const moduleURL = text => 'data:text/javascript;base64,' + Buffer.from(text).toString('base64')
const frames = 1680
const source = fileURLToPath(new URL('../02_percussion/trajectory.npz', here))
const q = JSON.parse(execFileSync(process.env.PYTHON || 'python3', ['-c',
  'import numpy as np, sys, json; print(json.dumps(np.load(sys.argv[1],allow_pickle=False)["frame_qpos"].tolist()))',
  source], {encoding:'utf8', maxBuffer:2**21}))
assert.equal(q.length,frames)

// Build the world-space quaternion rows consumed by scene.js, as in perform.py.
const motion = {frames:q.map(row => {
  const quat = i => new T.Quaternion(...row.slice(i+1,i+4),row[i]).normalize()
  const waist = quat(0), a = waist.toArray()
  for (const i of [4,13]) {
    const upper = waist.clone().multiply(quat(i))
    const lower = upper.clone().multiply(new T.Quaternion().setFromAxisAngle(new T.Vector3(1,0,0),row[i+4]))
    a.push(...upper.toArray(),...lower.toArray(),...lower.clone().multiply(quat(i+5)).toArray())
  }
  return [...a,row[22]]
})}

// Adapt the renderer in memory. Keep the original surface topology at rest.
const fields = read('fields.js').replace("'../../vendor/three.module.min.js'", JSON.stringify(three))
  .replace("import data from './signals.json'", 'const data={nr:24,na:64,fields:{},signed:{}}')
  .replace('data.signed[source]', '[[],[],""]')
let src = read('scene.js')
function change(pattern,replacement) {
  const next = src.replace(pattern,replacement)
  assert.notEqual(next,src,'Scene layout changed at ' + pattern)
  src = next
}
change("import stageFit from './stage_fit.json'", 'const stageFit='+read('stage_fit.json'))
change("import motion from './coupled/motion.json'", 'const motion='+JSON.stringify(motion))
change("'./fields.js'",JSON.stringify(moduleURL(fields)))
change("'../../vendor/three.module.min.js'",JSON.stringify(three))
change(/  \/\/ Slatted oak[\s\S]*?(?=  \/\/ Drum centerlines)/, '')
change('for(const mesh of fields)mesh.deform(frame)', 'if(frame===0)for(const mesh of fields)mesh.deform(0)')
change('[fixed,head,body,pedal,beater].forEach(bake)', '[head,body,pedal,beater].forEach(bake)')
change('mount.rotation.x=tilt;', 'mount.rotation.x=tilt;mount.name=name+" shell";')
change('face.rotation.x=tilt;', 'face.rotation.x=tilt;face.name=name+" head";')
change('const hub=node(root,x,y,z);', 'const hub=node(root,x,y,z);hub.name=name+" cymbal";')
change('lower.rotation.z=pi;', 'lower.rotation.z=pi;lower.name="hat lower cymbal";')
change('const base=node(fixed,x,0,z);','const base=node(fixed,x,0,z);base.name="Stand";')
change('return {update,body,hands,fields}', 'return {update,body,hands,fields,head,pedal,beater,fixed,root}')
const {createTask} = await import(moduleURL(src))
const scene = new T.Scene(), task = createTask(scene)
task.update(0)
task.root.name='Percussion'
task.fixed.name='Mounts, shells and seated lower body'
const links = [task.head,task.body,task.pedal,task.beater]
;['Head','Torso','Kick pedal','Beater'].forEach((name,i)=>links[i].name=name)
for (const side of ['R','L']) for (const key of ['socket','upper','elbow','fore','hand']) {
  const part=task.hands[side][key]
  part.name=side+' '+({socket:'shoulder',upper:'upper arm',elbow:'elbow',fore:'forearm',hand:'hand and stick'})[key]
  links.push(part)
}

// Self-contained glTF 2.0 buffer with shared geometry and PBR materials.
const doc={asset:{version:'2.0'},scene:0,scenes:[{nodes:[0]}],nodes:[],meshes:[],
           materials:[],accessors:[],bufferViews:[],buffers:[],animations:[]}
const chunks=[]
let size=0
function accessor(array,type,target=0,bounds=false) {
  const width={VEC3:3,VEC4:4,SCALAR:1}[type]
  const componentType = array instanceof Float32Array ? 5126 : array instanceof Uint32Array ? 5125 : 5123
  const bytes=Buffer.from(array.buffer,array.byteOffset,array.byteLength)
  const view={buffer:0,byteOffset:size,byteLength:bytes.length}
  if(target) view.target=target
  chunks.push(bytes,Buffer.alloc((-bytes.length)&3))
  size+=(bytes.length+3)&~3
  const a={bufferView:doc.bufferViews.push(view)-1,componentType,count:array.length/width,type}
  assert(Number.isInteger(a.count) && a.count>0 && array.every(Number.isFinite))
  if(bounds) {
    a.min=Array.from(array.slice(0,width)); a.max=a.min.slice()
    array.forEach((v,i)=>{const k=i%width;a.min[k]=Math.min(a.min[k],v);a.max[k]=Math.max(a.max[k],v)})
  }
  return doc.accessors.push(a)-1
}
const materials=new Map(),geometry=new Map(),meshes=new Map(),ids=new Map()
function mesh(obj) {
  const g=obj.geometry,m=obj.material
  if(!materials.has(m)){
    const pbrMetallicRoughness={baseColorFactor:[...m.color.toArray(),1],
      metallicFactor:m.metalness??0,roughnessFactor:m.roughness??1}
    materials.set(m,doc.materials.push({pbrMetallicRoughness,doubleSided:m.side===T.DoubleSide})-1)
  }
  const key=g.id+'/'+m.id
  if(!geometry.has(g)){
    const p=g.attributes.position,n=g.attributes.normal
    const normals=Float32Array.from(n.array)
    for(let i=0;i<normals.length;i+=3){
      const length=Math.hypot(normals[i],normals[i+1],normals[i+2])
      if(length<1e-7) normals.set([0,1,0],i)
      else for(let j=0;j<3;j++)normals[i+j]/=length
    }
    assert.equal(n.count,p.count)
    assert(g.index.array.every(v=>v<p.count))
    geometry.set(g,{attributes:{POSITION:accessor(p.array,'VEC3',34962,true),
        NORMAL:accessor(normals,'VEC3',34962)},indices:accessor(g.index.array,'SCALAR',34963)})
  }
  if(!meshes.has(key))meshes.set(key,doc.meshes.push({primitives:[{...geometry.get(g),material:materials.get(m)}]})-1)
  return meshes.get(key)
}
function add(obj){
  const node={},i=doc.nodes.push(node)-1
  ids.set(obj,i)
  if(obj.name)node.name=obj.name
  if(obj.isMesh) node.mesh=mesh(obj)
  if(obj.position.lengthSq())node.translation=obj.position.toArray()
  if(obj.quaternion.w!==1)node.rotation=obj.quaternion.toArray()
  if(obj.scale.toArray().some(x=>x!==1))node.scale=obj.scale.toArray()
  const children=obj.children.filter(o=>o.visible)
  if(children.length)node.children=children.map(add)
  return i
}
add(task.root)

// Preserve all 60 Hz poses. Hold the final pose to the end of the last frame.
const anim={name:'Performance',channels:[],samplers:[]}
const time=accessor(Float32Array.from({length:frames+1},(_,i)=>i/60),'SCALAR',0,true)
const tracks=links.flatMap(obj=>['translation','rotation'].map(path=>({obj,path,values:[]})))
for(let i=0;i<=frames;i++){
  task.update(Math.min(i,frames-1))
  for(const {obj,path,values} of tracks){
    const v=(path==='translation'?obj.position:obj.quaternion).toArray()
    if(v.length===4 && i && v.reduce((a,x,j)=>a+x*values[values.length-4+j],0)<0)
      v.forEach((x,j)=>v[j]=-x)
    values.push(...v)
  }
}
for(const {obj,path,values} of tracks){
  const n=path==='translation'?3:4
  if(values.every((x,i)=>x===values[i%n]))continue
  const output=accessor(Float32Array.from(values),n===3?'VEC3':'VEC4')
  const sampler=anim.samplers.push({input:time,output,interpolation:'LINEAR'})-1
  anim.channels.push({sampler,target:{node:ids.get(obj),path}})
}
doc.animations.push(anim)
doc.buffers.push({byteLength:size})
const json=Buffer.from(JSON.stringify(doc))
const meta=Buffer.concat([json,Buffer.alloc((-json.length)&3,32)])
const header=(...words)=>Buffer.from(new Uint32Array(words).buffer)
const out=Buffer.concat([header(0x46546c67,2,28+meta.length+size,meta.length,0x4e4f534a),
                         meta,header(size,0x004e4942),...chunks])
assert.equal(out.length,out.readUInt32LE(8))
writeFileSync(process.argv[2] || new URL('percussion.glb',here),out)
console.log(out.length,'bytes,',doc.nodes.length,'nodes,',anim.channels.length,'animated channels')
