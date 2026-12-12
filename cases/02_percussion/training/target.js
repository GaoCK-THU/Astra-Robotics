// Convert synchronous pose observations into reference geometry in SI units.
import {createTask} from './kinematics.js'
import fs from 'node:fs'
const x=createTask()
let r=x.rig,rows=[]
for(let j=0;j<=14000;j++){
 x.update(j/500)
 const row=[...r.body.quaternion.toArray()]
 for(let k of ['R','L']){
  const h=r.hands[k]
  for(let b of [h.socket,h.elbow,h.hand])row.push(...b.position.toArray())
  row.push(...h.hand.quaternion.toArray())
 }
 row.push(r.beater.rotation.x);rows.push(row)
}
fs.writeFileSync('reference.bin',new Uint8Array(new Float64Array(rows.flat()).buffer))
