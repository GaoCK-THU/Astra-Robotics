import zippers from './zippers.json'
import locks from './lock.json'
const sat=x=>Math.max(0,Math.min(1,x))
const ease=x=>sat(x)**2*(3-2*sat(x))
// Same 51 catches and moving slider as the outside model, viewed from the back.
// A bottom crown fits in the waist between its neighbouring upper teeth.
export function drawTeeth(c,f){
 const row=zippers.bag[f],u=row[0],latched=locks.bag[f]
 const pitch=41,throat=51*u-.5
 const at=j=>(throat-j)*pitch,idx=x=>throat-x/pitch
 const near=Math.min(u,1-u)
 const bend=Math.sin(Math.PI*ease((.34-near)/.34))
 const residual=1-ease(near/.175)
 const seamX=u>.5?.25:-.20
 const spine=x=>{
  const dir=u>.5?1:-1
  return bend*(.0016*x*x-seamX*x-9)+residual*(.00048*x*x-.112*x*dir-2)+2.8*Math.sin(.017*x+u*13)
 }
 const slope=x=>Math.atan((spine(x+1)-spine(x-1))*.5)
 // Normal to each side of the continuous tape. A latched crown stays seated.
 const offset=latched.map((locked,i)=>locked?0:
    15.1+5.1*sat((row[5+i]-.0013)/.0117))
 const gap=x=>{
   let j=Math.max(0,Math.min(50,idx(x))),k=j|0
   return offset[k]+ease(j-k)*(offset[Math.min(k+1,50)]-offset[k])
 }
 const anchor=x=>spine(x)
 c.save()
 c.translate(252,135)
 c.fillStyle='#0c0a09';c.fillRect(-260,-109,520,223)
 const inLeft=at(50)-34,inRight=at(0)+34
 for(let h of [-1,1]){
  let g=c.createLinearGradient(0,0,0,h*127)
  g.addColorStop(0,'#3a302a');g.addColorStop(.52,'#685c54');g.addColorStop(1,'#85796e')
  const edge=x=>{
    const blend=ease(Math.min(x-inLeft+22,inRight+22-x)/27)
    return anchor(x)+h*(blend*(20+gap(x))-(1-blend)*2)
  }
  c.beginPath();c.moveTo(-270,h*280)
  for(let x=-270;x<=270;x+=2)c.lineTo(x,edge(x))
  c.lineTo(270,h*280);c.closePath();c.fillStyle=g;c.fill()
  c.save();c.clip()
  for(let x=-266;x<266;x+=2){
   c.fillStyle=x%4?'#2117111b':'#e9e1cd18';c.fillRect(x,-150,1,300)
  }
  c.strokeStyle='#d7cbbf';c.lineWidth=1.07;c.setLineDash([12,9]);c.beginPath()
  for(let x=-264;x<=264;x+=3)c.lineTo(x,edge(x)+h*50)
  c.stroke();c.restore()
 }
 // Mirrored profiles. The locking interval uses a complementary pair of
 // widths whose sum is half a pitch less the running clearance.
 function tooth(x,h,d){
  if(Math.abs(x)>284)return
  c.save();c.translate(x,anchor(x)+h*d);c.rotate(slope(x));c.scale(1,-h)
  const w=y=>9.98+4.50*Math.sin(Math.PI*y/17.2)
  c.beginPath();c.moveTo(-14.7,-25);c.quadraticCurveTo(-16,-25,-16,-23)
  c.lineTo(-16,-18);c.quadraticCurveTo(-15,-15,-w(-14),-14)
  for(let y=-14;y<=11;y++)c.lineTo(-w(y),y)
  c.bezierCurveTo(-12,13.5,-6.8,14.7,0,14.7)
  c.bezierCurveTo(6.8,14.7,12,13.5,w(11),11)
  for(let y=11;y>=-14;y--)c.lineTo(w(y),y)
  c.quadraticCurveTo(15,-15,16,-18);c.lineTo(16,-23)
  c.quadraticCurveTo(16,-25,14.7,-25);c.closePath()
  const paint=c.createLinearGradient(0,-25,0,15)
  const colors=h>0?['#926e40','#ffeac3','#b3945a','#f8dfa8','#e7c990','#705737']:['#86b5b0','#c5f8f2','#648e8b','#9dd4cb','#75a9a5','#294b49']
  colors.forEach((col,i)=>paint.addColorStop(i/5,col))
  c.fillStyle=paint;c.shadowColor='#000a';c.shadowBlur=3;c.shadowOffsetY=2;c.fill()
  c.shadowBlur=0;c.shadowOffsetY=0;c.strokeStyle='#20161090';c.lineWidth=.68;c.stroke()
  c.clip();let gl=c.createLinearGradient(-16,1,16,1)
  gl.addColorStop(0,'#13191875');gl.addColorStop(.19,'#fffceb7a');gl.addColorStop(.46,'#fff0');gl.addColorStop(.96,'#1616126b')
  c.fillStyle=gl;c.fillRect(-17,-26,34,46);c.restore()
 }
 for(let j=0;j<=51;j++){
  const x=at(j-.5)
  const d=j===0?offset[0]:j===51?offset[50]:Math.min(offset[j-1],offset[j])
  tooth(x,-1,d)
 }
 for(let j=0;j<51;j++)tooth(at(j),1,offset[j])
 // Captive starter box and stop travel with the tape ends.
 for(let [x,atStart]of [[inLeft-14,true],[inRight+16,false]]){
  if(Math.abs(x)>284)continue
  c.save();c.translate(x,anchor(x));c.rotate(slope(x))
  const g=c.createLinearGradient(-12,0,12,0)
  for(const [k,col]of [[0,'#906535'],[.5,'#e9bc74'],[1,'#573e24']])g.addColorStop(k,col)
  c.fillStyle=g;c.beginPath();c.roundRect(-15,-26,30,52,6);c.fill()
  if(atStart){
   c.fillStyle='#9d8061';c.fillRect(12,-14,25,28)
   c.fillStyle='#587775';c.fillRect(11,-13,20,7)
   c.fillStyle='#c5ab82';c.fillRect(11,6,20,7)
  }
  c.restore()
 }
 // Guide cheeks stay centred on the rail as it bends around a corner.
 c.save();c.translate(0,anchor(0));c.rotate(.62*slope(0))
 for(let side of [-1,1]){
  c.save();c.scale(1,side)
  let g=c.createLinearGradient(0,25,0,69);g.addColorStop(0,'#ede8e1');g.addColorStop(1,'#948f8d')
  c.fillStyle=g;c.shadowColor='#000a';c.shadowBlur=5;c.shadowOffsetY=3
  c.beginPath();c.moveTo(-76,25);c.lineTo(-16,25);c.bezierCurveTo(19,25,40,43,100,50);c.lineTo(100,73)
  c.bezierCurveTo(37,64,9,48,-16,48);c.lineTo(-76,48);c.closePath();c.fill();c.restore()
 }
 const wedge=c.createLinearGradient(0,-13,0,13);wedge.addColorStop(0,'#454441');wedge.addColorStop(.45,'#b4afab');wedge.addColorStop(1,'#44413e')
 if(inRight>14){c.beginPath();c.rect(0,-50,Math.min(100,inRight-1),100);c.clip()}else c.globalAlpha=0
 c.fillStyle=wedge;c.beginPath();c.moveTo(12,0);c.bezierCurveTo(46,-15,77,-14,92,0);c.bezierCurveTo(86,14,44,16,12,0);c.fill()
 c.restore();c.restore()
}
