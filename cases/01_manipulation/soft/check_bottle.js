// Run with node check_bottle.js. Set LIQUID_DIR to the folder containing liquid.bin.
// ESBUILD overrides the local installation or the executable on PATH.
const fs = require('node:fs')
const path = require('node:path')
const os = require('node:os')
const {execFileSync} = require('node:child_process')
const {dent} = require('./state.json')
const trace = require('./volume.json')

function loadWall() {
  const local = path.resolve(__dirname, '../../../node_modules/.bin/esbuild')
  const tool = process.env.ESBUILD || (fs.existsSync(local) ? local : 'esbuild')
  const exe = fs.existsSync(tool) ? path.resolve(tool) : tool
  const folder = fs.mkdtempSync(path.join(os.tmpdir(), 'bottle-'))
  const bundle = path.join(folder, 'wall.js')
  try {
    execFileSync(exe, ['--bundle', '--platform=node', '--log-level=error',
      '--outfile=' + bundle], {
      cwd: __dirname,
      input: "export * from './bottle.js'; export * as T from '../../../vendor/three.module.min.js'"
    })
    return require(bundle)
  } finally {
    fs.rmSync(folder, {recursive:true, force:true})
  }
}

const {T, bottleWall, bandBottom, bandTop} = loadWall()
const words = []
global.document = {createElement:()=>({getContext:()=>({
  fillRect(){}, fillText(text){words.push(text)}
})})}

const parent = new T.Group()
const wide = new T.MeshStandardMaterial({transparent:true})
const close = new T.ShaderMaterial({transparent:true})
const {wall, update} = bottleWall(parent, wide, close)
const ink = wall.material[1], g = wall.geometry
const {position:p, uv} = g.attributes
const segments = dent[0].length, stride = p.count / (segments+1)
const step = 2*Math.PI / segments
const heights = []
let frame = 523

function check(ok, message) {
  if (!ok) throw Error('Frame ' + frame + ' — ' + message)
}

// Check the actual material index lists against the whole grid. Adjacent
// clear and printed cells must share vertex indices on both boundary rings.
function topology() {
  check(Number.isInteger(stride) && bandBottom < bandTop, 'invalid section')
  check(words.includes('COLA') && ink.map?.wrapS === T.RepeatWrapping, 'missing wrap artwork')
  heights.length = 0
  const lists = [[], []]
  for (let j=0; j<stride; j++) heights.push(p.getY(j))
  const bottom = heights.findIndex(y=>Math.abs(y-bandBottom)<1e-8)
  const top = heights.findIndex(y=>Math.abs(y-bandTop)<1e-8)
  check(bottom>0 && top>bottom && top<stride-1, 'missing boundary rings')
  for (let i=0; i<segments; i++) {
    for (let j=0; j<stride-1; j++) {
      const a = i*stride+j, b = a+stride
      const printed = j>=bottom && j<top
      if (printed) check(heights[j+1]>heights[j], 'horizontal label face')
      lists[+printed].push(a,b,a+1,b,b+1,a+1)
    }
  }
  let offset = 0
  check(g.groups.length===2 && g.groups[0].materialIndex===0 &&
    g.groups[1].materialIndex===1, 'unexpected material groups')
  for (const group of g.groups) {
    const list = lists[group.materialIndex]
    check(group.start===offset && group.count===list.length &&
      list.every((v,k)=>v===g.index.getX(offset+k)), 'incomplete or disconnected wrap')
    offset += group.count
  }
  check(g.index.count===offset, 'unexpected end faces')
}

function inspect(macro) {
  check(parent.children.length===1 && wall.parent===parent && wall.visible &&
    wall.material[0]===(macro ? close : wide) && wall.material[1]===ink,
    'unexpected wall or material switch')
  const n = g.attributes.normal
  for (let j=0; j<stride; j++) {
    const end = segments*stride+j
    for (const attr of [p,n]) {
      check(attr.getX(j)===attr.getX(end) && attr.getY(j)===attr.getY(end) &&
        attr.getZ(j)===attr.getZ(end), 'open position or normal seam')
    }
  }
  for (let i=0; i<=segments; i++) {
    const s = Math.sin(i*step), c = Math.cos(i*step)
    for (let j=0; j<stride; j++) {
      if (heights[j]<-.046 || heights[j]>.025) continue
      const a = i*stride+j, x = p.getX(a), z = p.getZ(a)
      check(p.getY(a)===heights[j] && x*s+z*c>.02 && Math.abs(x*c-z*s)<1e-8,
        'tilted or collapsed wall section')
      check(Math.abs(uv.getX(a)-uv.getX(0)-i/segments)<1e-6 &&
        Math.abs(uv.getY(a)-(heights[j]-bandBottom)/(bandTop-bandBottom))<1e-6,
        'misaligned label coordinates')
    }
  }
}

// Intersect the radial ray with the two rendered triangles of its grid cell.
// A smooth radius interpolant would miss the inward chord between angular nodes.
const ray = new T.Ray(), hit = new T.Vector3()
const A = new T.Vector3(), B = new T.Vector3(), C = new T.Vector3(), D = new T.Vector3()
function clearance(x,y,z,r) {
  const angle = Math.atan2(x,z)
  const i = Math.min(segments-1, Math.floor((angle<0 ? angle+2*Math.PI : angle)/step))
  let j=1
  while (heights[j]<y) j++
  ray.origin.set(0,y,0)
  ray.direction.set(x/r,0,z/r)
  // Float32 rounding can place a shared edge just across the nominal angle.
  for (const delta of [0,1,-1]) {
    const a=((i+delta+segments)%segments)*stride+j-1, b=a+stride
    A.fromBufferAttribute(p,a)
    B.fromBufferAttribute(p,b)
    C.fromBufferAttribute(p,a+1)
    D.fromBufferAttribute(p,b+1)
    if (ray.intersectTriangle(A,B,C,false,hit) || ray.intersectTriangle(B,D,C,false,hit)) {
      return Math.hypot(hit.x,hit.z)-r
    }
  }
  check(false, 'ray missed bottle wall')
}

function run() {
  const cache = fs.readFileSync(path.join(process.env.LIQUID_DIR || __dirname,'liquid.bin'))
  check(trace.length===877 && dent.length===877, 'incomplete motion data')
  let offset=0, minimum=Infinity, worst, samples=0
  for (frame=523; frame<=1399; frame++) {
    const k=frame-523, macro=frame>=931 && frame<1086
    update(dent[k],macro)
    if (!k || frame===931 || frame===1086) topology()
    inspect(macro)
    const n=cache.readUInt32LE(offset), m=cache.readUInt32LE(offset+4)
    const xyz=new Int16Array(cache.buffer,cache.byteOffset+offset+8,3*n)
    offset += 8+6*n+2*m
    const [,bx,by,bz,s,c] = trace[k]
    let count=0
    for (let v=0; v<xyz.length; v+=3) {
      const dx=xyz[v]*1e-5-bx, dy=xyz[v+1]*1e-5-by
      const y=dx*s+dy*c+.097
      if (y<-.045 || y>.024) continue
      const x=dx*c-dy*s, z=xyz[v+2]*1e-5-bz, r=Math.hypot(x,z)
      // The same buffer contains a disconnected surface in the receiving glass.
      if (r>.075 || r===0) continue
      const gap=clearance(x,y,z,r)
      if (gap<minimum) { minimum=gap; worst=frame }
      count++
    }
    check(count>0, 'no liquid samples inside the tested height range')
    samples+=count
  }
  check(offset===cache.length, 'cache length mismatch')
  const result='minimum radial clearance '+(minimum*1000).toFixed(4)+' mm at frame '+worst
  if (!(minimum>0)) throw Error(result)
  console.log('877 frames, '+samples+' liquid vertices, '+result)
}
try { run() } catch(error) { console.error(error.message); process.exitCode=1 }
