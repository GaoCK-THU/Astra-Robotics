import stageFit from './stage_fit.json'
import motion from './coupled/motion.json'
import {membrane as physicalSurface} from './fields.js'
import * as T from '../../vendor/three.module.min.js';


// Spatial convention: the seated player looks along +Z. Left hand = +X.
// All motion is a function of source time. No state to rewind when scrubbing.
export function createTask(scene,reference=false) {
  const V=(x=0,y=0,z=0)=>new T.Vector3(x,y,z), Y=V(0,1,0);
  const pi=Math.PI, tau=pi*2, cos=Math.cos, sin=Math.sin;
  const clamp=x=>Math.max(0,Math.min(1,x));
  const ease=x=>(1-cos(pi*clamp(x)))/2;
  const mix=(a,b,u)=>a+(b-a)*u;
  const mat=(color,metalness=.1,roughness=.48,props={})=>
    new T.MeshStandardMaterial({color,metalness,roughness,...props});
  const enamel=mat(0xc6cacf,.12,.49), pearl=mat(0xbcc1c9,.12,.43),
    cuff=mat(0x515965,.18,.45), black=mat(0x12161d,.32,.46),
    visor=mat(0x3e4c53,.27,.32), rubber=mat(0x11151c,.04,.78),
    silver=mat(0xa5acb8,.45,.34), steel=mat(0x6b7986,.52,.32),
    blue=mat(0x14596b,.23,.30), darkBlue=mat(0x08354c,.41,.33),
    wood=mat(0xeab471,.06,.41), edge=mat(0x967149,.14,.45),
    brass=mat(0xd6a249,.90,.275,{side:T.DoubleSide}),
    gold=mat(0xffdb84,.48,.27), bronze=mat(0xb57828,.53,.36),
    skin=mat(0xe7e7e1,.05,.58), fabric=mat(0x252933,.04,.94),
    ebony=mat(0x2a313b,.02,.70), light=new T.MeshBasicMaterial({color:0x80e2f7}),
    warm=new T.MeshBasicMaterial({color:0xf0b560});
  function node(p,x=0,y=0,z=0){
    const a=new T.Group(); p.add(a); a.position.set(x,y,z); return a;
  }
  const root=node(scene), fixed=node(root);
  const cache=new Map();
  function mesh(p,g,m,x=0,y=0,z=0){
    const a=new T.Mesh(g,m);
    a.castShadow=!m.isMeshBasicMaterial; a.receiveShadow=true;
    p.add(a); a.position.set(x,y,z);return a;
  }
  function geo(key,fn){if(!cache.has(key)) cache.set(key,fn());return cache.get(key)}
  function tube(p,m,x,y,z,r,h,rTop=r,n=32){
    const g=geo(['c',r,h,rTop,n].join(),()=>new T.CylinderGeometry(rTop,r,h,n));
    return mesh(p,g,m,x,y,z)
  }
  function ball(p,m,x,y,z,rx,ry=rx,rz=rx){
    const a=mesh(p,geo('s',()=>new T.SphereGeometry(1,24,16)),m,x,y,z);
    a.scale.set(rx,ry,rz); return a
  }
  function box(p,m,x,y,z,w,h,d){
    const a=mesh(p,geo('b',()=>new T.BoxGeometry()),m,x,y,z);
    a.scale.set(w,h,d);return a;
  }
  function ring(p,m,x,y,z,r,w,n=56){
    const g=geo(['r',r,w,n].join(),()=>new T.TorusGeometry(r,w,8,n));
    const a=mesh(p,g,m,x,y,z); a.rotation.x=pi/2;return a;
  }
  function rod(p,m,a,b,r,rt=r,n=16){
    const u=b.clone().sub(a), c=a.clone().lerp(b,.5);
    const q=tube(p,m,...c.toArray(),r,u.length(),rt,n);
    q.quaternion.setFromUnitVectors(Y,u.normalize()); return q;
  }
  function turn(p,m,profile,n=56){
    return mesh(p,new T.LatheGeometry(profile.map(([x,y])=>new T.Vector2(x,y)),n),m);
  }
  // Formed shells. Each row is height, half-width, half-depth and fore/aft offset.
  function shell(p,m,rows,segments=48){
    const xyz=[],indices=[];
    for(let j=0;j<rows.length;j++){
      const [y,rx,rz,z0=0]=rows[j];
      for(let i=0;i<segments;i++){
        const a=tau*i/segments;
        xyz.push(rx*sin(a),y,z0+rz*cos(a));
        if(j){
          const b=(j-1)*segments+i,c=(j-1)*segments+(i+1)%segments;
          indices.push(b,c,b+segments,c,c+segments,b+segments);
        }
      }
    }
    const g=new T.BufferGeometry();
    g.setAttribute('position',new T.Float32BufferAttribute(xyz,3));
    g.setIndex(indices);g.computeVertexNormals();
    return mesh(p,g,m);
  }

  // Slatted oak acoustic rear wall, bass traps, stage and overhead booms.
  const carpet=mat(0x030404,.001,1), panels=mat(0x090d15,.001,1),iron=mat(0x010205,.4,.81)
  const oak=[0x714331,0x663923,0x73432b,0x673820,0x77482e].map(c=>mat(c,.01,.59))
  const seam=mat(0x533527,.16,.70), edgeGlow=new T.MeshBasicMaterial({color:0xffdd89})
  for(const m of [carpet,panels,iron])m.envMapIntensity=.005;carpet.roughness=.86;carpet.metalness=.78
  box(fixed,carpet,0,-.075,0,9,.09,8)
  for(let i=-11;i<=11;i++)box(fixed,seam,.246*i,-.029,0,.0016,.003,5.5)
  for(let i=-3;i<=3;i++)box(fixed,seam,0,-.029,1.03*i,5,.003,.003)
  box(fixed,carpet,0,-.016,0,2.69,.03,2.45)
  box(fixed,iron,0,1.66,-1.84,5.5,3.4,.08)
  const oakEdge=mat(0xa7704d,.016,.57),oakSide=mat(0x301b12,.018,.93)
  for(let i=-26;i<=26;i++){
    box(fixed,oakSide,i*.0575,1.65,-1.73,.032,3.3,.098)
    box(fixed,oak[Math.abs(i*3)%5],i*.0575,1.65,-1.676,.032,3.3,.011)
    box(fixed,oakEdge,i*.0575+.0095,1.65,-1.67,.009,3.3,.002)
  }
  for(const s of [-1,1]){
    box(fixed,edgeGlow,1.555*s,1.65,-1.698,.014,3.3,.015)
    box(fixed,iron,2.475*s,1.65,-1.72,1.811,3.3,.16)
    box(fixed,iron,3.18*s,1.68,0,.15,3.4,5)
    for(let i=-2;i<=2;i++)box(fixed,panels,3.071*s,1.63,i*.67,.112,1.46,.51)
    for(let i=0;i<2;i++)tube(fixed,steel,1.88*s,1.47,-1.66+.17*i,.008,2.95)
    for(let i=0;i<10;i++)rod(fixed,steel,V(1.88*s,i*.3,-1.66),V(1.88*s,i*.3+.3,-1.49),.003)
    const sp=node(fixed,s*stageFit.speaker[0],0,stageFit.speaker[2]);sp.rotation.y=-s*.06;sp.scale.set(.95,stageFit.speaker[1]/1.092,1.01)
    box(sp,iron,0,.041,0,.63,.082,.62)
    box(sp,iron,0,.45,0,.406,.82,.38)
    for(let i=-9;i<=9;i++)box(sp,panels,.021*i,.45,.19,.010,.82,.024)
    box(sp,panels,0,1.252,0,.413,.787,.392)
    for(const [r,y] of [[.153,1.092],[.085,1.426]]){
      const cone=node(sp,0,y,.201);cone.rotation.x=pi/2
      tube(cone,iron,0,.002,0,r,.013)
      ring(cone,black,0,.006,0,r*.93,.009);ring(cone,iron,0,.019,0,r*.73,.009)
      tube(cone,panels,0,.005,0,r*.71,.012,r*.23)
      ball(cone,iron,0,.011,0,r*.32,.016,r*.32)
    }
    for(let j=0;j<5;j++)box(sp,edgeGlow,j*.032-.06,.914,.201,.024,.008,.008)
    const p=s>0?V(.031,1.892,-.140):V(-.23,2.038,.385)
    const q=s>0?V(.021,1.747,-.096):V(-.188,1.905,.434)
    const r=s>0?V(.014,1.708,-.09):V(-.177,1.87,.453)
    const g=s>0?V(1.382,2.163,-1.45):V(-2.95,2.64,1.82)
    rod(fixed,iron,g,p,.011)
    rod(fixed,black,g.clone().add(V(0,.038,0)),p.clone().add(V(0,.018,0)),.004)
    if(s>0)rod(fixed,black,g,V(g.x,.013,g.z),.009)
    rod(fixed,black,p,q,.021);rod(fixed,silver,q,r,.019)
  }


  // Drum centerlines and nominal striking surfaces in metres.
  const drums={}, cymbals={}, fields=[];
  function stand(x,z,h,rad=.22){
    const base=node(fixed,x,0,z);
    tube(base,silver,0,h*.31,0,.012,h*.57);
    tube(base,silver,0,h*.77,0,.007,h*.465);
    for(const y of [.085,.199,h*.59]){
      tube(base,steel,0,y,0,.017,.023);
      rod(base,silver,V(.011,y,0),V(.032,y,0),.003);
      box(base,silver,.032,y,0,.004,.009,.017);
    }
    for(let i=0;i<3;i++){
      const limb=node(base);limb.rotation.y=tau*i/3+.27;
      rod(limb,silver,V(0,.207,0),V(0,.014,rad),.007);
      rod(limb,steel,V(0,.087,0),V(0,.087,rad*.63),.004);
      ball(limb,rubber,0,.012,rad,.014,.012,.022);
    }
    return base;
  }
  function drum(name,x,y,z,r,d,tilt=0,bass=false){
    const mount=node(fixed,x,y,z);mount.rotation.x=tilt;
    const shellMat=bass?darkBlue:blue;
    const active=['snare','floor'].includes(name)
    if(active||bass)mesh(mount,new T.CylinderGeometry(r,r,d,72,1,true),shellMat,0,-d/2,0)
    else tube(mount,shellMat,0,-d/2,0,r,d,r,72);
    for(const h of [-d,0]){
      turn(mount,steel,[[r-.004,h-.006],[r+.004,h-.006],[r+.004,h+.006],[r-.004,h+.006],[r-.004,h-.006]],72);
      ring(mount,silver,0,h+.006,0,r+.002,.00175);
      ring(mount,silver,0,h-.006,0,r+.002,.0015);
      ring(mount,steel,0,h===0?-.024:-d+.024,0,r,.00055);
    }
    const count=bass?8:8;
    for(let i=0;i<count;i++) {
      const lug=node(mount); lug.rotation.y=tau*(i+.5)/count;
      tube(lug,pearl,0,-d/2,r+.011,.007,d*.64,.007,12);
      for(const q of [0,-d]){
        const k=q===0?-1:1;
        
        
        tube(lug,silver,0,q,r+.011,.004,.021,.004,8);
        tube(lug,cuff,0,q-k*.011,r+.011,.004,.004,.004,6);
      }
    }
    const face=node(root,x,y,z);face.rotation.x=tilt;
    const membrane=active?physicalSurface(face,name,r,skin,0):tube(face,bass?ebony:skin,0,.005,0,r-.003,.003,r-.003,72)
    if(active)fields.push(membrane)
    drums[name]={membrane,face};
    if(bass) {
      fields.push(physicalSurface(face,name,r,skin,-d));

      for(const s of [-1,1]){
        rod(mount,silver,V(.24*s,-.107,.089),V(.352*s,-.045,.303),.008);
        ball(mount,rubber,.352*s,-.045,.303,.015,.015,.012);
      }
    } else tube(mount,skin,0,-d,0,r-.002,.002);
  }
  drum('kick',0,.313,.647,.293,.43,pi/2,true);
  drum('tom1',...stageFit.tom1,.152,.210,-.138);
  drum('tom2',...stageFit.tom2,.14,.189,-.148);
  rod(fixed,silver,V(0,.58,.419),V(0,.754,.419),.016);
  rod(fixed,steel,V(-.12,.742,.419),V(.13,.742,.419),.009);
  drum('snare',0,.679,-.003,.163,.126);
  stand(0,-.003,.549,.135);
  drum('floor',-.475,.692,-.069,.184,.337);
  for(let i=0;i<3;i++){
    const a=tau*i/3+1.09,x=-.475+sin(a)*.194,z=-.069+cos(a)*.194;
    tube(fixed,silver,x,.262,z,.007,.51);ball(fixed,rubber,x,.013,z,.013);
  }
  function cymbal(name,x,y,z,r,hat=false){
    if(name==='crash'){
      stand(-.524,z,y-.082,.213);
      rod(fixed,silver,V(-.524,y-.104,z),V(x,y-.036,z),.008);
      rod(fixed,silver,V(x,y-.036,z),V(x,y+.034,z),.006);
    }else stand(x,z,y+.032,hat?.182:.236);
    const hub=node(root,x,y,z);if(name==='splash')hub.rotation.x=-.112;if(name==='crash')hub.rotation.set(-.195,0,-.077,'ZXY')
    if(name==='ride')hub.rotation.set(-.12,0,-.062,'ZXY');
    const profile=[[.007,.029],[.02,.028],[.031,.021],[.042,.011],[r*.48,.006],[r*.78,.001],[r,-.009]];
    // The spun metal grooves are a radial texture. Mipmaps keep them stable
    // at overview scales and reveal fine rings when zooming in.
    const samples=512, texels=new Uint8Array(4*samples);
    for(let i=0;i<samples;i++){
      const q=Math.round(227+14*cos(i*.79)+7*sin(i*2.11)+6*cos(i*.114));
      texels.set([q,q,q,255],i*4);
    }
    const texture=new T.DataTexture(texels,1,samples);
    texture.magFilter=T.LinearFilter; texture.generateMipmaps=true;
    texture.minFilter=T.LinearMipMapLinearFilter; texture.needsUpdate=true;
    const plate=brass.clone();plate.map=texture;plate.color.setHex(0xb27f32);
    // Spun bronze has a preferred tangent direction. The wide reflections
    // represent two soft boxes; lathing marks are sampled in millimetres.
    plate.onBeforeCompile=shader=>{
      shader.vertexShader='varying vec3 pointLocal;varying vec3 eyeLocal;varying vec3 bowNormal;\n'+shader.vertexShader
      shader.vertexShader=shader.vertexShader.replace('#include <begin_vertex>',`
        #include <begin_vertex>
        pointLocal=position;bowNormal=normal;
        eyeLocal=(inverse(modelMatrix)*vec4(cameraPosition,1.)).xyz;
      `)
      shader.fragmentShader='varying vec3 pointLocal;varying vec3 eyeLocal;varying vec3 bowNormal;\n'+shader.fragmentShader
      shader.fragmentShader=shader.fragmentShader.replace('#include <opaque_fragment>',`
        float rr=length(pointLocal.xz);
        vec2 rv=pointLocal.xz/max(rr,.00001);
        vec2 eye=normalize(eyeLocal.xz);
        float radDot=dot(eye,rv);
        float tangent=dot(vec2(-eye.y,eye.x),rv);
        // Specular lobe deflects by twice the local surface angle.
        vec3 Nbow=normalize(bowNormal);
        float slope=dot(Nbow.xz,vec2(-rv.y,rv.x))*sign(Nbow.y);
        float angle=atan(tangent,radDot)+2.*atan(slope);
        float softFront=exp(-10.*pow(abs(angle-.18),2.));
        float rimFront=exp(-15.*pow(abs(angle+1.04),2.));
        float glancing=exp(-7.*pow(abs(abs(angle)-2.7),2.));
        float marks=cos(rr*1320.)*.054+cos(rr*917.+tangent)*.038;
        float scatter=smoothstep(.015,.184,rr);
        float rough=1.+marks*(1.-smoothstep(.001,.006,fwidth(rr)));
        vec3 gold=vec3(.80,.472,.095);
        vec3 shade=vec3(.021,.013,.007);
        vec3 edge=vec3(1.,.86,.41);
        vec3 brush=shade+.039*gold+(.06+.94*scatter)*
          (edge*(softFront*.96+rimFront*.72)+gold*(glancing*.39+.05));
        brush+=vec3(.135,.043,.003)*exp(-4.*pow(abs(angle-1.54),2.));
        float goldMix=.64*smoothstep(.014,.054,rr);
        outgoingLight=mix(outgoingLight,brush,goldMix)*rough;
        #include <opaque_fragment>
      `)
    }
    const disc=turn(hub,plate,profile,120);
    const coords=disc.geometry.attributes.position,uv=disc.geometry.attributes.uv;
    for(let i=0;i<coords.count;i++)uv.setY(i,Math.hypot(coords.getX(i),coords.getZ(i))/r);
    if(!['ride','hat'].includes(name))ring(hub,bronze,0,-.009,0,r,.0008,96);
    const collar=name==='crash'?.022:name==='ride'?.009:0
    tube(hub,rubber,0,.031+collar*.5,0,.015,.013+collar);
    tube(hub,pearl,0,.039+collar,0,.018,.006);
    tube(hub,pearl,0,.045+collar,0,.005,.012);
    if(hat){
      const lower=node(fixed,x,y-.018,z);lower.rotation.z=pi;
      turn(lower,brass,profile,80);
    }
    if(['ride','hat'].includes(name)){
      disc.visible=false
      fields.push(physicalSurface(hub,name,r,plate,0,true))
    }
    cymbals[name]=hub;
  }
  cymbal('ride',-.576,1.00411,.243,.245);
  cymbal('crash',-.374,1.094,.550,.256);
  cymbal('hat',.498,.849,.018,.174,true);
  cymbal('splash',stageFit.splash[0]+.042,stageFit.splash[1]+.007,stageFit.splash[2]+.028,.207);

  // Throne, legs, a hinged kick pedal and felt beater.
  stand(0,-.484,.401,.219);
  tube(fixed,rubber,0,.425,-.484,.183,.058);
  ring(fixed,cuff,0,.446,-.484,.18,.003);
  tube(fixed,mat(0x363841,.14,.71),0,.014,-.445,.29,.035,.29,12)
  box(fixed,black,-.132,.013,.028,.109,.025,.343);
  const pedal=node(root,-.132,.034,-.125);
  box(pedal,steel,0,0,.151,.096,.016,.303);
  for(let j=0;j<6;j++) box(pedal,rubber,0,.01,.08+.036*j,.081,.006,.009);
  const beater=node(root,-.132,.121,.196);
  rod(beater,silver,V(),V(0,.211,0),.005);
  ball(beater,mat(0xc4baa7,.02,.87),0,.217,0,.025,.025,.025);
  for(const s of [-1,1]){
    rod(fixed,silver,V(-.132+s*.048,.022,.188),V(-.132+s*.048,.121,.196),.007);
  }
  rod(fixed,steel,V(-.192,.121,.196),V(-.072,.121,.196),.012);
  rod(fixed,silver,V(-.132,.121,.196),V(-.132,.042,.166),.005);
  function joint(p,x,y,z,r,side){
    const a=node(p,x,y,z);a.rotation.z=-side*pi/2;
    tube(a,cuff,0,0,0,r,r*1.39);
    tube(a,pearl,0,r*.645,0,r*.919,r*.328,r*.847);
    tube(a,enamel,0,r*.792,0,r*.71,r*.066);
    tube(a,steel,0,r*.847,0,r*.267,r*.055);
    tube(a,black,0,r*.895,0,r*.118,r*.028);
    return a
  }
  for(const s of [-1,1]){
    const hip=V(s*.096,.55,-.435),knee=V(s*.183,.411,-.097),ankle=V(s*.148,.102,-.128);
    // Revolute hubs and moulded shells. The heel pivots with the pedal.
    const thigh=node(fixed,...hip.toArray()),shin=node(fixed,...knee.toArray())
    const upperAxis=knee.clone().sub(hip),lowerAxis=ankle.clone().sub(knee)
    thigh.quaternion.setFromUnitVectors(Y,upperAxis.clone().normalize())
    shin.quaternion.setFromUnitVectors(Y,lowerAxis.clone().normalize())
    thigh.scale.y=upperAxis.length()/.39;shin.scale.y=lowerAxis.length()/.33
    shell(thigh,enamel,[[0,.022,.025],[.018,.054,.058],[.061,.061,.062],[.196,.063,.066],
      [.281,.057,.058],[.328,.054,.053],[.363,.046,.044],[.373,.031,.031]])
    ball(fixed,pearl,...knee.toArray(),.058,.058,.061)
    const axle=node(fixed,...knee.toArray());axle.rotation.z=-s*pi/2
    tube(axle,cuff,0,0,0,.049,.102)
    tube(axle,pearl,0,.049,0,.046,.017)
    tube(axle,enamel,0,.059,0,.043,.008,.039)
    ring(axle,steel,0,.059,0,.044,.00095)
    shell(shin,pearl,[[0,.043,.037],[.033,.047,.041],[.09,.043,.044],[.18,.036,.04],[.256,.023,.024],[.315,.017,.018]])
    const flanges=node(shin,.003*s,0,-.008)
    shell(flanges,enamel,[[.009,.042,.039],[.046,.045,.042],[.105,.043,.043],[.166,.037,.04],[.20,.031,.035],[.222,.025,.028]])
    for(const shift of [.085,.168]){
      const port=node(shin,s*.026,shift,.038)
      port.rotation.z=pi/2
      tube(port,cuff,0,0,0,.027,.029)
      for(const q of [-1,1])tube(port,pearl,0,.016*q,0,.025,.008)
    }
    for(let shift of [-1,1]){
      const rail=shift*.017
      rod(shin,cuff,V(rail,.17,.027),V(rail,.323,.008),.006,.005)
      rod(shin,steel,V(rail,.217,.031),V(rail,.307,.019),.0028)
    }
    ball(fixed,pearl,...ankle.toArray(),.028,.026,.028)
    const heel=node(fixed,...ankle.toArray());heel.rotation.z=-s*pi/2
    tube(heel,cuff,0,0,0,.019,.061)
    tube(heel,pearl,0,.032,0,.017,.006)
    ring(heel,steel,0,.036,0,.012,.0012)
    const shoe=node(s<0?pedal:fixed,s<0?0:s*.154,s<0?.023:.035,s<0?.103:-.014)
    const sole=node(shoe);sole.scale.z=2.55
    shell(sole,cuff,[[-.012,.047,.047],[-.008,.054,.054],[.001,.055,.055],[.009,.052,.052]])
    shell(sole,enamel,[[.006,.054,.054],[.012,.055,.055],[.022,.054,.054],[.03,.05,.049],[.035,.043,.043],[.037,0,0]])
    ball(shoe,pearl,0,.032,-.053,.044,.028,.068)
    ball(shoe,enamel,0,.034,.035,.04,.015,.066)
  }

  // Seated humanoid. Shoulder sockets are attached to a common moving chest.
  const zHip=-.461,yHip=.603;
  shell(node(fixed,0,.541,zHip),pearl,[[-.092,.012,.018],[-.077,.062,.063],[-.023,.104,.079],[.017,.116,.084],[.046,.097,.075],[.051,.078,.074],[.055,.045,.056]])
  tube(fixed,cuff,0,.592,zHip,.060,.031)
  tube(fixed,pearl,0,.603,zHip,.074,.021)
  const body=node(root,0,yHip,zHip);
  tube(body,cuff,0,.032,0,.057,.066)
  tube(body,pearl,0,.029,0,.062,.054)
  ring(body,steel,0,.043,0,.062,.0013)
  // Single continuous moulding with a shallow sternum and rounded, tapered waist.
  shell(body,enamel,[[.047,.038,.05,.006],[.055,.056,.061,.008],[.073,.073,.07,.009],
    [.112,.089,.081,.010],[.167,.103,.085,.012],[.222,.108,.088,.012],[.271,.111,.09,.011],
    [.298,.116,.093,.012],[.34,.118,.095,.013],[.388,.124,.096,.009],[.407,.124,.091,.007],
    [.423,.121,.084,.004],[.433,.101,.078,.002],[.447,.08,.065],[.463,.058,.054],[.475,.048,.048],[.48,.039,.043],[.48,.007,.007]])
  rod(body,pearl,V(-.178,.377,0),V(.178,.377,0),.034)
  for(const sign of [-1,1]){
    ball(body,pearl,.122*sign,.374,-.001,.04,.053,.048)
    ball(body,cuff,.141*sign,.373,.002,.034,.042,.046)
  }
  tube(body,pearl,0,.492,0,.042,.053,.034)
  ring(body,cuff,0,.495,0,.042,.0011)
  for(let j=0;j<6;j++)box(body,cuff,0,.264+j*.01,-.081,.079,.0028,.007)
  const head=node(root)
  // The helmet has a wider crown than cheeks. The visor rim consists of
  // nested closed outlines with depth variation, not flat decal geometry.
  shell(head,enamel,[[-.015,.018,.038,.014],[-.008,.031,.051,.010],
    [.018,.041,.062,.004],[.048,.049,.069,-.001],[.078,.054,.076,-.005],
    [.096,.065,.082,-.008],[.109,.075,.089,-.011],[.119,.079,.092,-.012],
    [.130,.075,.086,-.013],[.143,.068,.080,-.014],[.154,.058,.069,-.015],
    [.163,.047,.057,-.015],[.171,.03,.039,-.016],[.176,.016,.023,-.016],[.178,0,0,-.016]],64)
  const outline=[[-.050,.124],[-.063,.115],[-.062,.087],[-.054,.052],[-.043,.021],[-.028,.001],
   [-.013,-.007],[0,-.009],[.013,-.007],[.028,.001],[.043,.021],[.054,.052],[.062,.087],[.063,.115],[.05,.124],[.025,.128],[0,.129],[-.025,.128]]
  const samples=new T.CatmullRomCurve3(outline.map(([x,y])=>V(x,y,.0)),true).getSpacedPoints(72)
  function bezel(mat,rows){
    let p=[],index=[]
    for(let i=0;i<rows.length;i++){
      const [sx,sy,d,shift=0]=rows[i]
      for(let j=0;j<72;j++){
        const a=samples[j],x=sx*a.x,y=.056+sy*(a.y-.056)+shift
        p.push(x,y,.084+d-3*x*x-1.32*(y-.058)**2+.064*(y-.058))
        if(i){let b=(i-1)*72+j,c=(i-1)*72+(j+1)%72;index.push(b,c,b+72,c,c+72,b+72)}
      }
    }
    const g=new T.BufferGeometry();g.setIndex(index)
    g.setAttribute('position',new T.Float32BufferAttribute(p,3));g.computeVertexNormals()
    const m=mat.clone();m.side=T.DoubleSide;mesh(head,g,m)
  }
  bezel(pearl,[[1.09,1.02,-.035],[1.10,1.02,-.01],[1.056,1.005,.001],[1,1,.004]])
  bezel(cuff,[[1,.997,.003],[.974,.97,.004]])
  bezel(enamel,[[.978,.976,.003],[.925,.918,.007],[.844,.858,.009],[.787,.726,.010,-.003],[.745,.642,.007,-.005]])
  bezel(pearl,[[.75,.65,.007,-.005],[.696,.602,.002,-.005],[.669,.575,.001,-.005]])
  bezel(visor,[[.68,.59,.001,-.005],[.646,.555,.003,-.005],[.584,.481,.004,-.005],[.37,.31,.006,-.005],[.001,.001,.007,-.005]])
  head.scale.set(.848,.805,.827)
  const upperLength=.276, lowerLength=.301, stickLength=.271;
  const hands={};
  for(const [key,side] of [['R',-1],['L',1]]){
    const socket=node(root), upper=node(root), elbow=node(root), fore=node(root), hand=node(root);
    hands[key]={socket,upper,elbow,fore,hand,side};
    ball(socket,pearl,0,0,0,.047);
    const cap=node(socket,0,.012,0);
    cap.scale.set(.83,.84,.855);cap.rotation.z=side*.24;
    shell(cap,enamel,[[-.031,.071,.069],[-.014,.074,.073],[.013,.07,.07],[.036,.061,.061],[.053,.042,.043],[.063,0,0]]);
    const a=upperLength,b=lowerLength;
    tube(upper,pearl,0,a*.49,0,.033,a*.875,.026);
    shell(upper,enamel,[[.018,.038,.038],[.036,.046,.047],[.072,.043,.044],
      [.097,.041,.042],[.112,.04,.04]])
    tube(upper,cuff,0,.112,0,.039,.003)
    shell(upper,pearl,[[.115,.039,.04],[.124,.039,.04],[.154,.036,.037],[.193,.031,.032],[.222,.027,.029],[.247,.026,.027]])
    joint(elbow,0,0,0,.037,side)
    tube(fore,pearl,0,b*.45,0,.028,b*.89,.022)
    shell(fore,enamel,[[.023,.028,.028],[.042,.034,.036],[.074,.036,.038],
      [.119,.033,.034],[.146,.031,.032],[.166,.03,.03]])
    tube(fore,cuff,0,.167,0,.029,.003)
    tube(fore,enamel,0,.18,0,.031,.022,.03)
    tube(fore,cuff,0,.193,0,.029,.004)
    shell(fore,pearl,[[.195,.031,.030],[.226,.028,.028],[.245,.022,.023],[.272,.019,.023]])
    ball(fore,enamel,0,.261,0,.028,.032,.028)
    tube(fore,cuff,0,.285,0,.022,.018,.02)
    for(const sign of [-1,1]){
      const cap=node(fore,.027*sign,.081,0);cap.rotation.z=-sign*pi*.5
      tube(cap,pearl,0,.003,0,.026,.012)
      ring(cap,steel,0,.01,0,.019,.001)
      tube(cap,enamel,0,.01,0,.018,.004)
    }
    // Four curled fingers, an opposed thumb, an actual tapered wooden stick.
    ball(hand,cuff,0,-.006,-.017,.04,.056,.036);
    box(hand,cuff,0,-.004,-.033,.051,.078,.018);
    for(let i=0;i<4;i++){
      const y=.029-i*.018;
      const p=V(-side*.025,y,-.018),q=V(-side*.024,y,.013),r=V(side*.005,y,.02),s=V(side*.021,y,.009);
      rod(hand,cuff,p,q,.01,.009,10);rod(hand,steel,q,r,.0087,.008,10);rod(hand,cuff,r,s,.008,.006,10);
      ball(hand,black,...q.toArray(),.009)
      box(hand,cuff,-side*.022,y,-.004,.016,.0165,.047)
      box(hand,cuff,-side*.01,y,.018,.032,.0165,.018)
    }
    rod(hand,cuff,V(.029*side,.004,-.014),V(.023*side,.046,.004),.012,.011,12);
    rod(hand,steel,V(.023*side,.046,.004),V(.001*side,.051,.009),.011,.008,12);
    tube(hand,wood,0,.049,0,.0082,.306,.0072,20);
    tube(hand,wood,0,.233,0,.0072,.063,.004,20);
    ball(hand,wood,0,.271,0,.008,.013,.008);
    ball(hand,wood,0,-.104,0,.0082,.005,.0082);
    for(const y of [-.095,-.091,.068,.076])tube(hand,edge,0,y,0,.00835,.002,.00835,20);
  }

  // Batch static parts by material, keeping indexed geometry. This includes
  // separate rigid groups on the moving links but never combines two links.
  function bake(group){
    const batches=new Map();
    group.updateWorldMatrix(true,true);
    const inv=group.matrixWorld.clone().invert();
    group.traverse(o=>{
      if(!o.isMesh)return;
      let b=batches.get(o.material);
      if(!b){b={pieces:[],nv:0,ni:0};batches.set(o.material,b)}
      b.pieces.push(o);b.nv+=o.geometry.attributes.position.count;
      b.ni+=o.geometry.index?.count??o.geometry.attributes.position.count;
    });
    group.clear();
    const v=V(),norm=new T.Matrix3(),transform=new T.Matrix4();
    for(const [m,b] of batches){
      const p=new Float32Array(b.nv*3),n=new Float32Array(b.nv*3);
      const indices=b.nv>65535?new Uint32Array(b.ni):new Uint16Array(b.ni);
      let offset=0,ii=0;
      for(const o of b.pieces){
        transform.multiplyMatrices(inv,o.matrixWorld);norm.getNormalMatrix(transform);
        const f=o.geometry.index, a=o.geometry.attributes;
        for(let i=0;i<a.position.count;i++){
          v.fromBufferAttribute(a.position,i).applyMatrix4(transform).toArray(p,(offset+i)*3);
          v.fromBufferAttribute(a.normal,i).applyNormalMatrix(norm).toArray(n,(offset+i)*3);
        }
        for(let i=0;i<(f?.count??a.position.count);i++)indices[ii++]=offset+(f?f.getX(i):i);
        offset+=a.position.count;
      }
      const g=new T.BufferGeometry();
      g.setAttribute('position',new T.BufferAttribute(p,3));
      g.setAttribute('normal',new T.BufferAttribute(n,3));
      g.setIndex(new T.BufferAttribute(indices,1));
      mesh(group,g,m);
    }
  }
  [fixed,head,body,pedal,beater].forEach(bake);
  for(const h of Object.values(hands)) [h.socket,h.upper,h.elbow,h.fore,h.hand].forEach(bake);
  cache.clear();

  // Physical playback uses the 18 DoF closed-loop concert trajectory.
  // Direct world orientations logged on every 3200th 192 kHz microstep.
  function physics(frame){
    const row=motion.frames[frame]
    const Q=m=>new T.Quaternion().fromArray(row,m)
    body.quaternion.copy(Q(0));body.scale.set(.97,1,.954)
    head.position.copy(V(0,.498,.004).applyQuaternion(body.quaternion).add(body.position))
    const tips=['R','L'].map((key,index)=>{
      const h=hands[key],start=4+index*12
      h.socket.position.copy(V(h.side*.186,.377,0).applyQuaternion(body.quaternion).add(body.position))
      h.upper.position.copy(h.socket.position);h.upper.quaternion.copy(Q(start))
      h.elbow.position.copy(V(0,.276,0).applyQuaternion(h.upper.quaternion).add(h.socket.position))
      h.fore.position.copy(h.elbow.position);h.fore.quaternion.copy(Q(start+4))
      h.hand.position.copy(V(0,.301,0).applyQuaternion(h.fore.quaternion).add(h.elbow.position))
      h.hand.quaternion.copy(Q(start+8))
      return V(0,.271,0).applyQuaternion(h.hand.quaternion).add(h.hand.position).toArray()
    })
    beater.rotation.x=row[28]
    pedal.rotation.x=.26*(beater.rotation.x+.026)
    return tips
  }
  function update(frame){
    let t=frame/60
    physics(frame)
    head.quaternion.copy(body.quaternion)
    for(const mesh of fields)mesh.deform(frame)
  }
  return {update,body,hands,fields}
}
