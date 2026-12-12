// Reference kinematics used to prepare the 500 Hz input to policy training.
// This code is not used by the video renderer.
import policy from './performance.json'
import * as T from '../../../vendor/three.module.min.js'
import onsets from '../drum.json'
export function createTask(){
  const V=(x=0,y=0,z=0)=>new T.Vector3(x,y,z), Y=V(0,1,0);
  const pi=Math.PI, tau=pi*2, cos=Math.cos, sin=Math.sin;
  const clamp=x=>Math.max(0,Math.min(1,x));
  const ease=x=>(1-cos(pi*clamp(x)))/2;
  const mix=(a,b,u)=>a+(b-a)*u;

  const body=new T.Group(), beater=new T.Group()
  body.position.set(0,.603,-.461)
  const upperLength=.276, lowerLength=.301, stickLength=.271
  const hands={}
  for (const [key,side] of [['R',-1],['L',1]]) {
    hands[key]={side,socket:new T.Group(),upper:new T.Group(),elbow:new T.Group(),fore:new T.Group(),hand:new T.Group()}
  }
  const strokes=onsets.filter(e=>e.R)
  const performed=policy.strokes
  function travel(t,hand){
    let value=0
    for(const a of performed){
      if(a.hand!==hand)continue
      const u=t-a.t
      if(u < -a.duration || u>.126)continue
      if(u>0){
        // Nominal recovery for the training reference. The final solver handles physical rebound.
        const f=u/.126
        value=Math.max(value, (1-f)**2 * (1+f*.52))
      }else{
        const f=(u+a.duration)/policy.step,i=Math.max(0,Math.floor(f))
        const v=a.positions
        const alpha=(i+2>=v.length)?(f-i)/Math.max(.000001,a.duration/policy.step-i):f-i
        value=Math.max(value,mix(v[i]??1,v[i+1]??1,Math.min(1,alpha)))
      }
    }
    return Math.min(1,value)
  }
  function strike(t,events,down,up){
    let onset=0;
    for(const e of events){
      const x=t-e.t;
      if(x < -down) break;
      if(x>up)continue;
      // Finite speed at first contact, then immediate rebound.
      const u=x<0?-x/down:x/up;
      onset=Math.max(onset,1-sin(pi*.5*u));
      if(x<0)onset=Math.max(onset,(1-u)**1.55);
    }
    return onset;
  }
  // Rest and contact poses. Wrist orientation determines the stick butt as
  // well as the tip, so the stick cannot change length to reach another drum.
  const presets={
    ride:  [-.423,.986,.071,.163,-.42, .30,.063],
    floor: [-.465,.706,-.084,.186,-.56,.23,.056],
    left:  [.046,.693,.001,-.714,-.523,.19,.034],
    right: [-.039,.693,.003,.722,-.515,.25,.038],
    hat:   [.427,.863,-.043,.515,-.448,.25,.054]
  };
  function pose(a,b,k){return a.map((v,i)=>mix(v,b[i],k))}
  function moveHand(h,t,contact){
    const s=h.side, first=ease((t-18.205)/.245),final=ease((t-19.225)/.425);
    const b=s<0?pose(pose(presets.ride,presets.floor,first),presets.right,final):pose(presets.left,presets.hat,final);
    const [x,y,z,lateral,theta,rest,dh]=b;
    function axis(angle){return V(lateral*cos(angle),sin(angle),Math.sqrt(1-lateral*lateral)*cos(angle))}
    const at=V(x,y,z),wrist=at.clone().addScaledVector(axis(theta),-stickLength);
    const lift=1-contact;
    const finish=ease((t-22.52)/1.36);
    wrist.y+=lift*(dh+.009*sin(6.08*t+s)-.036*finish);
    wrist.x+=lift*s*(.016+.006*sin(3.05*t)+.041*finish);
    wrist.z-=lift*(.025+.009*cos(3.05*t-s));
    const shaft=axis(mix(theta,rest+.044*sin(5.9*t+s)-.216*finish,lift));
    const tip=wrist.clone().addScaledVector(shaft,stickLength);
    const shoulder=V(s*.186,.377,0).applyQuaternion(body.quaternion).add(body.position);
    const delta=wrist.clone().sub(shoulder),dist=delta.length(),direction=delta.divideScalar(dist);
    // Analytic sphere/sphere intersection, elbow on the outward/downward half.
    const along=(upperLength**2-lowerLength**2+dist**2)/(2*dist);
    const pole=V(.66*s,-1,-.74);
    pole.addScaledVector(direction,-pole.dot(direction)).normalize();
    const elbow=shoulder.clone().addScaledVector(direction,along).addScaledVector(pole,Math.sqrt(Math.max(0,upperLength**2-along**2)));
    h.socket.position.copy(shoulder);h.elbow.position.copy(elbow);
    h.upper.position.copy(shoulder);h.fore.position.copy(elbow);
    h.upper.quaternion.setFromUnitVectors(Y,elbow.clone().sub(shoulder).normalize());
    h.fore.quaternion.setFromUnitVectors(Y,wrist.clone().sub(elbow).normalize());
    h.hand.position.copy(wrist);
    const across=Y.clone().cross(shaft).normalize();
    h.hand.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(across,shaft,across.clone().cross(shaft)));
    return tip.toArray();
  }
  function update(t){
    const impact=strike(t,strokes,.158,.186);
    const level=ease((t-19.18)/.47);
    body.rotation.set(.059+.025*impact+.008*sin(6.08*t),-.081+.174*level+.018*sin(3.04*t),.011*sin(3.04*t));

    beater.rotation.x=-.61*(1-travel(t,'kick'))-.026
    return [moveHand(hands.R,t,travel(t,'R')),moveHand(hands.L,t,travel(t,'L'))]
  }
  return {rig:{body,hands,beater},update}
}
