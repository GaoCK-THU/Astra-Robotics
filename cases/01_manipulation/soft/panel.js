import {drawTeeth} from './cutaway.js'
import locks from './lock.json'
import state from './state.json'
import zippers from './zippers.json'
import fit from './connector.json'
import volume from './volume.json'
function label(c,str,x,y,size=16,col='#d4dfde',bold=false,align='left',width=0){
 c.fillStyle=col;c.textAlign=align;c.font=size+'px '+(bold?'Bold':'Body')
 if(width){
  c.save();c.translate(x,y);c.scale(width/c.measureText(str).width,1);c.fillText(str,0,0);c.restore()
 }else c.fillText(str,x,y)
}
const taskTitle={1:'Travel bag: unzip, load and close',2:'Bimanual bottle opening and pouring',3:'Gantry cable motion',8:'Flexible flat cable insertion',9:'Zip-seal bag: loading and closure'}
const sub={0:'Grasp the zipper pull',18:'Unzip the bag',142:'Release the pull and move clear',152:'Position both arms for loading',184:'Lower the open gripper',192:'Grip the cap',197:'Lift the bottle',209:'Carry the bottle to the bag',224:'Spread the opening with the second arm',241:'Hold the opening and insert the bottle',275:'Release the bottle and withdraw the gripper',288:'Withdraw the spreader',313:'Return to the zipper',359:'Zip the bag closed',484:'Release the pull',494:'Bag closed with the bottle inside',523:'Grasp the bottle',556:'Lift the bottle',577:'Squeeze the bottle wall',625:'Ease the grip',645:'Grip the cap',668:'Unscrew the cap',792:'Lift the cap',825:'Move the bottle to the glass',858:'Pour into the glass',1064:'Return the bottle upright',1086:'Bring the bottle back',1124:'Align the cap',1172:'Grip the cap',1195:'Tighten the cap',1297:'Release the cap',1316:'Set down the bottle',1339:'Release the bottle'}
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x))
const sample=(a,f,k=0)=>a[f][k]
const rbox=(c,x,y,w,h,r=6,bg='#142321')=>{c.fillStyle=bg;c.beginPath();c.roundRect(x,y,w,h,r);c.fill()}
function tag(c,text,x,y,w){
 rbox(c,x,y,w,31,5,'rgba(11,25,25,.90)');label(c,text,x+10,y+21,15,'#eaf2ee',true,'left',w-20)
}
function inset(c,f){
 const n=locks.bag[f].reduce((a,b)=>a+b,0)
 c.save();c.translate(755,376)
 rbox(c,0,0,508,242,7,'#7faaa0');rbox(c,2,2,504,238,6,'#142221')
 label(c,(f<145?f>122?'Dock at the starter box':'Teeth disengaging':f<360?'Slider at the starter box':f<378?'Leave the starter box':'Teeth interlocking')+'  |  Cutaway',12,22,15,'#eef6ee',true)
 label(c,n+' / 51',496,22,15,'#cbe2de',false,'right')
 c.beginPath();c.rect(4,33,500,205);c.clip();drawTeeth(c,f);c.restore()
}
function squeeze(c,f){
 const w=state.dent[f-523]
 rbox(c,986,47,215,211,7)
 label(c,'Bottle wall section',999,73,15,'#f6f6f4',true)
 for(let j=0;j<2;j++){
  c.beginPath();c.strokeStyle=j?'#9addd3':'#cea275';c.lineWidth=j?2.4:1.25;c.setLineDash(j?[]:[6,4])
  for(let k=0;k<=96;k++){
   const a=k*Math.PI/48,r=58*(1+(j?w[k%96]/.035:0))
   c.lineTo(1090+r*Math.cos(a),149+r*Math.sin(a))
  }
  c.stroke()
 }
 label(c,'Rest',1001,218,14,'#d7b690');label(c,'Current',1066,218,14,'#91d2c8')
 label(c,'Dent: '+(-Math.min(...w)*1000).toFixed(1)+' mm',1001,244,16)
}
export function panel(c,f,n){
 const times={1:[0,16.2,1],2:[523,28,1],3:[1400,6,1],8:[2373,2.95,.75],9:[2528,8,1]}
 const [from,duration,speed]=times[n]
 const note=sub[Object.keys(sub).filter(k=>+k<=f).at(-1)]
 let desc=''
 if(n===1){
  if((f>=35&&f<145)||(f>=355&&f<469))inset(c,f)
  desc=note+'  |  103 teeth, '+locks.bag[f].reduce((a,b)=>a+b,0)+' / 51 sites closed'
 }else if(n===2){
  if(f>=575&&f<645)squeeze(c,f)
  desc=note+'  |  Cup: '+volume[f-523][0].toFixed(1)+' mL  |  Deformable shell and simulated liquid'
 }else if(n===3)desc='Carriage travel: '+(Math.abs(state.cord[f-1400][84]-state.cord[0][84])*1000).toFixed(1)+' mm  |  Flexible cable'
 else if(n===8){
  tag(c,'Bimanual workcell',11,8,179);tag(c,'Cable and connector',852,17,192)
  label(c,'Latch angle',860,312,20,'#f3f6f4',true)
  const now=sample(fit.ffc,(f-2373),1)
  label(c,now.toFixed(2)+' deg',860,348,22,'#e1be8c')
  c.fillStyle='#5c7070';for(const y of [387,537])c.fillRect(860,y,381,1)
  c.strokeStyle='#e0bd87';c.lineWidth=2.6;c.beginPath();let x=860,y=388
  for(let i=2385;i<=Math.max(2385,Math.min(f,2503));i++){
   x=860+(i-2385)*380/118;y=538-sample(fit.ffc,(i-2373),1)*150/55;c.lineTo(x,y)
  }
  c.stroke();c.fillStyle='white';c.beginPath();c.arc(x,y,3.4,0,Math.PI*2);c.fill()
  desc='Insertion depth: '+fit.sides_mm[f-2373][0].toFixed(2)+' / '+fit.sides_mm[f-2373][1].toFixed(2)+' mm  |  Pullback after latching: '+fit.pullback_running[f-2373].toFixed(2)+' mm'
 }else if(n===9){
  tag(c,'Flexible zip-seal bag',174,8,198)
  desc='Insert the nut, release the gripper and slide the seal closed  |  '+locks.zip[f-2528].reduce((a,b)=>a+b,0)+' / 23 sites closed'
 }
 c.fillStyle='#1b2b2b';c.fillRect(0,632,1280,60);c.fillStyle='#1e2f2f';c.fillRect(0,692,1280,28)
 label(c,'0'+n+'  '+taskTitle[n],17,658,23,'#f3f6f4',true)
 label(c,desc,17,681,16.5,'#cad8d6')
 label(c,({1:'Rigid-body contacts  |  Deformable bag and zipper',2:'Fluid dynamics  |  48,000 liquid particles at 600 Hz',9:'Rigid-body contacts  |  Flexible seal and slider'})[n]||'Calibrated dynamics  |  Deformable cable',17,709,16,'#c9ae8a')
 const time=(n===8?fit.time_s[f-2373]:(f-from)/30).toFixed(2).padStart(5,'0')
 label(c,time+' s   |   Replay '+speed+'x',1263,658,16,'#edf6f4',false,'right')
}
