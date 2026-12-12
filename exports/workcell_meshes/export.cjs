/* Export the actual scene graph at selected frames without a GPU or browser. */
const fs = require('node:fs')
const path = require('node:path')
const {execFileSync} = require('node:child_process')
const os = require('node:os')
const root = path.resolve(__dirname, '../..')
const soft = path.join(root, 'cases/01_manipulation/soft')
const local = path.join(root, 'node_modules/.bin/esbuild')

// Insert labels only in the in-memory bundle. A missing marker means the scene changed.
function load() {
  let code = fs.readFileSync(path.join(soft,'geometry.js'), 'utf8')
  function patch(marker, replacement) {
    if (code.split(marker).length !== 2) throw Error('Scene marker changed: ' + marker)
    code = code.replace(marker, () => replacement)
  }
  function label(marker, names) {
    const tags = Object.entries(names).map(([variable, label]) => variable + '.name=' + JSON.stringify(label)).join(';')
    patch(marker, tags + ';' + marker)
  }
  patch('const surface=liquid(p),wallLens=refractingWall(c)', 'const surface=()=>{},wallLens={}')
  label('return {camera:[-.456,.602,.559]', {
    desk:'Table', dock:'Dock', firings:'Bottom seam', front:'Front panel', pouch:'Pocket',
    teeth:'Zipper teeth', teethHead:'Tooth heads', baseTooth:'Tooth bases', stitches:'Stitches',
    slider:'Zipper slider', pull:'Slider gripper', fork:'Bag spreader', tip:'Vial gripper', bottle:'Vial'
  })
  label('function macroView(active)', {b:'Bottle', c:'Glass',hold:'Bottle gripper',cap:'Cap',pinch:'Cap gripper'})
  label('return {inspection:active', {base:'Board', latch:'Latch', cable:'Flat cable',left:'Cable gripper',right:'Latch tool'})
  label('const lowerSeam=tube(p', {nut:'Threaded nut'})
  label('const sr=row(zippers.zip', {slider:'Seal slider', tool:'Seal tool', g:'Nut gripper'})
  patch('const lowerSeam=tube(p', 'for (const part of sheets) {part.body.name=part.s>0?"Front sheet":"Back sheet";part.tape.name="Tape";for (const [,rib] of part.ribs) rib.name="Interlock"}\n  const lowerSeam=tube(p')
  label('function read(t){', {cart:'Carriage', cable:'Service loop'})
  // Extract just the workpiece constructors from the assembly renderer.
  // Exclude the browser setup, camera passes, robot model and overlays.
  const assembly=fs.readFileSync(path.join(soft,'../assembly/scene.js'),'utf8')
  function section(first, last) {
    const start=assembly.indexOf(first), end=assembly.indexOf(last,start)
    if (start<0 || end<=start) throw Error('Missing assembly section '+first)
    return assembly.slice(start,end)
  }
  code += '\nexport function workpiece(s,data) {\n' +
          section('const PI=Math.PI','const out=window.out') +
          section('function material(', 'function room(') +
          section('function sweep(', 'function decode(') +
          section('function wire(s,arms)', 'const cache={}') +
          'const build=({4:wire,5:cloth,6:seal,7:hose})[data.scene]\n' +
          'const arms=data.tips.map(()=>({links:Array.from({length:11},()=>({}))}))\n' +
          'const update=build(s,arms)\n' +
          'update(data.position,data.seconds,data.tips,{3:data.height,11:data.offset})\n}\n'
  label('line.frustumCulled=false', {line:'Routed cable',holes:'Mounting holes'})
  label('textile.frustumCulled=false', {textile:'Draped cloth',ball:'Mold'})
  label('ring.frustumCulled=false', {ring:'O-ring',sleeve:'Sleeve'})
  label('const fingers=arms.map', {tube:'Hose',barb:'Barbed connector',nut:'Lock nut'})
  const file = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'workcells-')), 'bundle.cjs')
  try {
    execFileSync(process.env.ESBUILD || (fs.existsSync(local) ? local : 'esbuild'),
      ['--bundle','--platform=node','--log-level=error','--loader=js','--outfile='+file],
      {cwd:soft, input:code+'\nexport {T}\n'})
    return require(file)
  } finally {
    fs.rmSync(path.dirname(file),{recursive:true,force:true})
  }
}

globalThis.document = {createElement:()=>({getContext:()=>({
  createRadialGradient:()=>({addColorStop(){}}), fillRect(){}, fillText(){}, putImageData(){},
  createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)})
})})}
const {T,createSoft,workpiece} = load()

function writeGlb(scene, frame, filename) {
  const d = {asset:{version:'2.0',generator:'Workcell mesh exporter'},scene:0,
    scenes:[{name:scene.name,nodes:[],extras:{frame,fps:30}}],nodes:[],materials:[],
    meshes:[],buffers:[],bufferViews:[],accessors:[]}
  const chunks = [], meshes = new Map(), materials = new Map()
  let total = 0
  function array(data, width, position=false) {
    const bytes = Buffer.from(data.buffer,data.byteOffset,data.byteLength)
    const pad = (4-bytes.length%4)%4
    chunks.push(bytes, Buffer.alloc(pad))
    const view = {buffer:0,byteOffset:total,byteLength:bytes.length,target:width===1?34963:34962}
    total += bytes.length+pad
    const a = {bufferView:d.bufferViews.push(view)-1,componentType:data instanceof Float32Array?5126:
      data instanceof Uint16Array?5123:5125,count:data.length/width,type:width===1?'SCALAR':'VEC3'}
    if (position) {
      a.min=[Infinity,Infinity,Infinity];a.max=[-Infinity,-Infinity,-Infinity]
      data.forEach((x,i)=>{a.min[i%3]=Math.min(a.min[i%3],x);a.max[i%3]=Math.max(a.max[i%3],x)})
    }
    if (!data.every(Number.isFinite)) throw Error('Nonfinite vertex attribute')
    return d.accessors.push(a)-1
  }
  function material(m) {
    const color = m.isShaderMaterial ? new T.Color(0x89baba) :
      m.map && m.map.image?.width===2048 ? new T.Color(0xb32923) : m.color
    const alpha = m.isShaderMaterial ? .34 : m.transparent ? Math.max(.22,m.opacity) : 1
    const entry = {pbrMetallicRoughness:{baseColorFactor:[...color.toArray(),alpha],
      metallicFactor:m.metalness??0,roughnessFactor:m.roughness??.28}, doubleSided:true}
    if (alpha < 1) entry.alphaMode='BLEND'
    const key = JSON.stringify(entry)
    if (!materials.has(key)) materials.set(key,d.materials.push(entry)-1)
    return materials.get(key)
  }
  function mesh(o) {
    const g=o.geometry
    const mats=Array.isArray(o.material)?o.material:[o.material]
    const key=[g.id,...mats.map(m=>m.id)].join(',')
    if (meshes.has(key)) return meshes.get(key)
    const xyz=g.attributes.position
    if (!g.attributes.normal) g.computeVertexNormals()
    const norm=g.attributes.normal.clone()
    const v=new T.Vector3()
    for (let i=0;i<xyz.count;i++) {
      v.fromBufferAttribute(norm,i).normalize()
      if (!v.lengthSq()) v.set(0,1,0)
      norm.setXYZ(i,v.x,v.y,v.z)
    }
    const attrs={POSITION:array(xyz.array,3,true), NORMAL:array(norm.array,3)}
    if(g.attributes.color) attrs.COLOR_0=array(g.attributes.color.array,3)
    const indices=g.index?.array ?? Uint32Array.from({length:xyz.count},(_,i)=>i)
    const groups=mats.length>1?g.groups:[{start:0,count:indices.length,materialIndex:0}]
    const primitives=groups.map(({start,count,materialIndex})=>{
      const ids=indices.slice(start,start+count)
      if (!ids.length || ids.length%3 || ids.some(i=>i>=xyz.count)) throw Error('Invalid triangle')
      return {attributes:attrs,indices:array(xyz.count<65536?new Uint16Array(ids):new Uint32Array(ids),1),
        material:material(mats[materialIndex])}
    })
    const idx=d.meshes.push({primitives})-1
    meshes.set(key,idx)
    return idx
  }
  function visit(o) {
    if (!o.visible || o.material?.isShadowMaterial || o.material?.isShaderMaterial ||
        (o.material?.map?.isTexture && o.name!=='Draped cloth') || o.name.startsWith('Panda_')) return null
    const node={name:o.name || (o.isMesh? 'Part ':'Group ')+d.nodes.length}
    if (o.isMesh && !o.isInstancedMesh) node.mesh=mesh(o)
    const children=[]
    if(o.isInstancedMesh) {
      const mat=new T.Matrix4()
      for(let i=0;i<o.count;i++) {
        o.getMatrixAt(i,mat)
        if (Math.abs(mat.determinant())<1e-18) continue
        children.push(d.nodes.push({name:o.name+' '+i,mesh:mesh(o),matrix:mat.toArray()})-1)
      }
    }
    for(const child of o.children) {
      const k=visit(child)
      if(k!==null) children.push(k)
    }
    if(children.length) node.children=children
    else if(node.mesh===undefined) return null
    if(!o.matrix.equals(new T.Matrix4())) node.matrix=o.matrix.toArray()
    if(node.matrix && !node.matrix.every(Number.isFinite)) throw Error(node.name)
    return d.nodes.push(node)-1
  }
  scene.updateMatrixWorld(true)
  d.scenes[0].nodes.push(visit(scene))
  d.buffers.push({byteLength:total})
  const meta=Buffer.from(JSON.stringify(d))
  const bytes=Buffer.concat([meta,Buffer.alloc((4-meta.length%4)%4,32)])
  const header=Buffer.alloc(20), bin=Buffer.alloc(8)
  header.write('glTF'); header.writeUInt32LE(2,4);header.writeUInt32LE(28+bytes.length+total,8)
  header.writeUInt32LE(bytes.length,12);header.write('JSON',16)
  bin.writeUInt32LE(total);bin.write('BIN\0',4)
  fs.writeFileSync(filename,Buffer.concat([header,bytes,bin,...chunks]))
  console.log(path.basename(filename),d.nodes.length,'nodes,',d.meshes.length,'meshes')
}

const folder=path.resolve(process.argv[2] || 'rebuilt-workcells')
fs.mkdirSync(folder,{recursive:true})
const shots=[[1,510,'bag_only'],[1,235,'travel_bag'],[1,418,'zipper'],[2,612,'bottle'],[2,976,'pour'],
             [1,195,'vial_only'],[2,1370,'bottle_only'],[3,1518,'gantry'],[8,2436,'connector'],[9,2675,'zip_seal']]
for (const [n,frame,name] of shots) {
  const group=new T.Group()
  group.name=name
  createSoft(group,n).update(frame/30)
  if (name==='bottle_only') {
    for (const obj of group.children) obj.visible=['Bottle','Cap'].includes(obj.name)
    group.getObjectByName('Bottle gripper').visible=false
  }
  if (name==='vial_only') {
    for (const obj of group.children) obj.visible=obj.name==='Vial'
  }
  if (name==='bag_only') {
    for (const label of ['Table','Vial','Slider gripper','Bag spreader','Vial gripper']) {
      group.getObjectByName(label).visible=false
    }
  }
  writeGlb(group,frame,path.join(folder,name+'_'+frame+'.glb'))
}

const samples=JSON.parse(execFileSync(process.env.PYTHON || 'python3',[path.join(__dirname,'samples.py')]))
if(samples.length!==6) throw Error('Incomplete assembly frame map')
for (const data of samples) {
  const group=new T.Group()
  group.name=data.name
  workpiece(group,data)
  writeGlb(group,data.frame,path.join(folder,data.name+'_'+data.frame+'.glb'))
}
