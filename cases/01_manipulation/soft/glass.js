import * as T from '../../../vendor/three.module.min.js'
// Separate exit depth of liquid and opaque backdrop. Exit distance is in metres.
const inner=new T.Scene()
const exit=new T.WebGLRenderTarget(1124,632,{type:T.HalfFloatType,minFilter:T.NearestFilter,magFilter:T.NearestFilter})
const backdrop=new T.WebGLRenderTarget(1124,632,{type:T.HalfFloatType})
const objects=[]
const transmitted=new T.WebGLRenderTarget(1124,632,{type:T.HalfFloatType})
let glassWall=null
const vert=`
varying vec3 N,P,W;
void main(){
  vec4 view=modelViewMatrix*vec4(position,1.);
  N=normalize(normalMatrix*normal);
  P=view.xyz;W=(modelMatrix*vec4(position,1.)).xyz;
  gl_Position=projectionMatrix*view;
}`
const depth=new T.ShaderMaterial({vertexShader:vert,fragmentShader:`varying vec3 P;void main(){gl_FragColor=vec4(-P.z,0.,0.,1.);}`,side:T.BackSide})
export function beverage(stream=false){
 return new T.ShaderMaterial({
  uniforms:{exitZ:{value:exit.texture},behind:{value:backdrop.texture},stream:{value:+stream}},
  vertexShader:vert,fragmentShader:`
   varying vec3 N,P,W;
   uniform sampler2D exitZ,behind;
   uniform float stream;
   void main(){
    vec3 n=normalize(N),v=-normalize(P);
    float c=max(0.,dot(n,v));
    vec2 uv=gl_FragCoord.xy/vec2(1124.,632.);
    float end=texture2D(exitZ,uv).r;
    float travel=clamp((end+P.z)/max(.8,v.z),.00025,mix(.1,.015,stream));
    vec3 T=refract(-v,n,1./1.337);
    vec3 r=reflect(-v,n);
    vec4 b=texture2D(behind,clamp(uv+vec2(.75,1.2)*T.xy*travel,vec2(.002),vec2(.998)));
    vec3 sky=vec3(.61,.641,.591);
    vec3 src=mix(sky,b.rgb,clamp(b.a,0.,1.));
    // Multiple scattering floor, exponential optical attenuation and Schlick term.
    vec3 transmittance=exp(-vec3(52.,127.,189.)*travel);
    vec3 col=src*transmittance+vec3(.068,.051,.047)*(1.-transmittance);
    float f=.022+.978*pow(1.-c,5.);
    float strip=pow(max(0.,1.-abs(r.x-.52)*1.7),17.);
    float box=pow(max(0.,dot(r,normalize(vec3(-.52,.74,.44)))),20.);
    float soft=pow(max(0.,dot(r,normalize(vec3(.5,.67,-.24)))),11.);
    float glow=.22+.32*max(r.y,0.)+3.9*strip+4.6*box+1.9*soft;
    col=mix(col,vec3(glow),min(.84,f));
    col+=vec3(.13,.108,.093)*(strip+box*1.75+soft);
    float glint=pow(max(0.,1.-abs(r.x+.77)*1.4),15.)+pow(max(0.,1.-abs(r.x-.168)),160.);
    float meniscus=pow(1.-c,2.);
    if(stream>.5){
      col*=1.-.63*smoothstep(.083,.101,W.y);
      col*=1.137;
      float crown=smoothstep(.080,.092,W.y);
      col+=vec3(.25,.12,.04)*crown*pow(max(0.,r.z),5.);
      col*=mix(vec3(1.),vec3(.88,.70,.61),crown);
      col*=.55+.41*smoothstep(-.35,.37,n.x);
      col+=vec3(.63,.65,.64)*glint;
      col+=vec3(.15,.15,.14)*strip*pow(max(0.,r.z),2.);
      // White strip lights flanked by a dark card are reflected by the jet.
      float above=smoothstep(.056,.091,W.y);
      float streak=exp(-abs(r.x-.49)*21.)+.32*exp(-abs(r.x+.63)*42.);
      float flag=exp(-abs(r.x+.25)*3.7)*above;
      col=mix(col,vec3(.024,.007,.003),.80*flag);
      col*=mix(vec3(1.11,1.08,1.046),vec3(1.0,.77,.62),above);
      col+=vec3(1.,.96,.91)*streak*(.07+above*.94);
      col+=vec3(.27,.167,.084)*smoothstep(.56,.93,n.x)*above;
      col*=1.-.46*above*smoothstep(.72,.97,-n.x);
      float card=exp(-abs(r.x+.57)*5.)*above;
      col=mix(col,vec3(.023,.006,.003),.93*card);
      col+=vec3(.14,.10,.087)*exp(-abs(r.x+.72)*22.)*above;
      col+=vec3(.03,.032,.037)*(1.-above);
      col+=vec3(.119,.113,.109)*above*(.33+.67*max(0.,n.x));
      col+=vec3(.789,.86,.87)*exp(-abs(r.x-.57)*23.)*above;
      col*=1.-.25*above*smoothstep(.13,.80,n.x);
    }else{
      float band=pow(max(0.,1.-abs(r.y-.55)*1.6),16.);
      float panel=smoothstep(.40,.415,r.y)*(1.-smoothstep(.58,.595,r.y))*(1.-smoothstep(.73,.74,abs(r.x)));
      float bank=smoothstep(-.45,-.41,r.x)*(1.-smoothstep(-.21,-.17,r.x))*max(0.,r.y);
      col+=vec3(.24,.175,.135)*band+vec3(.3,.28,.25)*bank;
      if(W.y>.093)col+=vec3(.24,.23,.24)*panel;
      if(W.y<.083 && W.x>.064){
        // The neutral floor and dark rig reflect on opposite slopes. The
        // front wall attenuates red transmission in the long optical path.
        float rr=length(W.xz-vec2(.111,0.));
        float wall=smoothstep(.037,.041,rr);
        float skyBand=smoothstep(.14,.45,r.y);
        float ambient=clamp(.35+skyBand*.64+smoothstep(.09,.22,r.z)*.12,.18,1.);
        col=mix(col,vec3(.283,.082,.034),.153);
        col*=vec3(.96,.89,.84)*(.62+.46*ambient);
        col=mix(col,vec3(.097,.065,.051),.21);
        col*=.90;
        col+=vec3(.079,.021,.011)*pow(max(0.,dot(r,normalize(vec3(.37,.31,.64)))),15.);
        col+=vec3(.21,.165,.142)*panel+.16*vec3(.8,.9,1.)*glint*skyBand;
        col+=vec3(.067,.038,.019)*pow(1.-abs(dot(v,n)),3.);
        col=mix(col,vec3(.026,.024,.026),.29*wall);
        col+=vec3(.029,.003,.001)*sin(r.z*9.)*skyBand;
        // Soft-box highlights are clipped by the black cards around the set.
        float shine=smoothstep(.107,.32,col.g);
        col*=1.-.382*shine;
        float rowLight=exp(-abs(r.x-.03)*43.)*smoothstep(.1,.48,r.z);
        col+=vec3(.65,.49,.39)*rowLight;
        float kicker=smoothstep(.25,.45,-r.z)*smoothstep(.25,.72,abs(r.x));
        col+=vec3(.104,.036,.008)*kicker;
        col*=mix(vec3(1.),vec3(.62,.72,.82),.74*wall);
        float roof=exp(-abs(r.x+.28)*18.)*smoothstep(-.63,-.19,r.y)*(1.-smoothstep(.58,.67,r.y));
        float seam=smoothstep(.085,.25,n.y)*smoothstep(.001,.017,travel);
        col+=vec3(.36,.17,.095)*roof*seam;
        col*=1.-.24*smoothstep(.42,.92,n.y)*smoothstep(.02,.045,travel);
        float cap=smoothstep(.12,.36,n.y);
        float reflectBand=smoothstep(.34,.41,r.y)*(1.-smoothstep(.70,.735,r.y));
        float sideLamp=pow(max(0.,dot(r,normalize(vec3(.36,.90,-.42)))),9.);
        col*=vec3(.95,.85,.79)*(1.-.3*reflectBand*cap);
        col+=cap*(vec3(.54,.22,.097)*sideLamp+vec3(.25,.23,.19)*reflectBand*pow(max(r.x,0.),2.));
        col+=vec3(.13,.024,.009)*smoothstep(.026,.044,rr)*cap;
        float deep=smoothstep(.014,.043,travel);
        float glancing=pow(clamp(1.-abs(dot(v,n)),0.,1.),3.);
        float softBox=smoothstep(.6,.72,r.y)*(1.-smoothstep(.78,.84,r.y));
        vec3 dark=vec3(.093,.069,.059)+vec3(.103,.015,.004)*sideLamp;
        col=mix(col,dark,(.32+.32*deep)*cap);
        col+=cap*(.07*softBox+vec3(.075,.006,.002)*kicker);
        col+=vec3(.46,.245,.12)*exp(-abs(r.x-.44)*14.)*cap*glancing;
        col+=vec3(.075,.087,.088)*(1.-cap)*(.72+.28*wall);
        col+=vec3(.062,.049,.040)*cap;
        col+=vec3(.41,.416,.38)*step(.68,r.y)*smoothstep(.32,.52,-r.x)*cap;
      }
      // Separate bulk liquid inside the bottle from the receiving glass.
      // Use optical path length for the dark body and the thin amber edges.
      if(W.x<.064 || W.y>.093){
        vec3 tr=exp(-vec3(91.,184.,268.)*travel);
        vec3 cola=src*tr+vec3(.0048,.0016,.0011)*(1.-tr);
        float viewF=.022+.978*pow(1.-clamp(c,0.,1.),5.);
        vec3 cards=vec3(.056,.059,.061)+vec3(.51,.49,.47)*smoothstep(-.22,.91,r.y);
        cards+=vec3(1.,.96,.94)*(.96*box+.57*strip+.68*soft+.39*glint);
        col=mix(cola,cards,min(.84,viewF));
      }
    }
    vec3 outColor=pow(clamp(col,0.,1.),vec3(.45455));
    gl_FragColor=vec4(outColor,1.);
   }`
 })
}
export function watch(m){
 const proxy=new T.Mesh(m.geometry,depth);inner.add(proxy)
 proxy.matrixAutoUpdate=false;proxy.frustumCulled=false;objects.push([m,proxy])
}
export function transmit(R,scene,camera){
 if(!objects.length)return
 scene.updateMatrixWorld()
 let count=0
 const rayPass=glassWall?.visible
 if(rayPass)glassWall.visible=false
 for(let [m,b]of objects){
  b.visible=m.visible;b.geometry=m.geometry
  b.matrix.copy(m.matrixWorld);b.matrixWorldNeedsUpdate=true
  if(m.visible)count++
  m.visible=false
 }
 if(count){
  R.setRenderTarget(exit);R.clear();R.render(inner,camera)
  R.setRenderTarget(backdrop);R.clear();R.render(scene,camera)
  R.setRenderTarget(null)
 }
 for(let [m,b]of objects)m.visible=b.visible
 if(rayPass){
  R.setRenderTarget(transmitted);R.clear();R.render(scene,camera)
  R.setRenderTarget(null);glassWall.visible=true
 }
}

// Short refracted rays through the side wall and thick base. Source is
// the same exposure, rendered without the glass interface above it.
export function refractingWall(parent){
 const m=new T.ShaderMaterial({
  transparent:true,side:T.FrontSide,depthWrite:false,
  uniforms:{inside:{value:transmitted.texture}},
  vertexShader:vert,fragmentShader:`
    varying vec3 N,P,W;
    uniform sampler2D inside;
    void main(){
      vec3 v=-normalize(P),n=normalize(N);
      vec2 uv=gl_FragCoord.xy/vec2(1124.,632.);
      float cosine=max(.0,dot(n,v));
      float base=1.-smoothstep(.009,.0155,W.y);
      float border=pow(1.-cosine,2.4);
      vec3 ray=refract(-v,n,1./1.50);
      float offset=.003+.011*base+.002*border;
      vec2 q=uv+ray.xy*offset*vec2(3.46,6.0)/max(.67,abs(ray.z));
      // Effective inner-wall divergence through the concave glass-air exit.
      float field=smoothstep(.044,.059,W.y)*(1.-smoothstep(.084,.088,W.y));
      float bore=field*(1.-smoothstep(.54,.90,abs(n.x)));
      q.x+=.0185*n.x*bore;
      // Internal reflection at the air interface below the thick base.
      vec4 solid=texture2D(inside,q);
      vec4 floorRay=texture2D(inside,vec2(q.x,uv.y+.05*(1.-W.y/.016)));
      vec4 layer=mix(solid,floorRay,.65*base);
      vec3 glass=mix(vec3(.742,.75,.729),layer.rgb/max(.1,layer.a),min(1.,layer.a));
      float f=.04+.94*border;
      float side=pow(max(0.,(1.-abs(n.x+.84)*2.85)),7.);
      float rim=pow(max(0.,(1.-abs(n.x-.825)*4.6)),9.);
      float front=smoothstep(.0016,.004,W.y)*(1.-smoothstep(.085,.0872,W.y));
      vec3 reflected=vec3(.039,.08,.088)+.045*base;
      glass=mix(glass,reflected,.095+.13*base+.52*f);
      float edge=smoothstep(.789,.995,-n.x)*smoothstep(.066,.073,W.y);
      glass=mix(glass,vec3(.014,.114,.117),.93*edge);
      glass+=vec3(.18,.21,.204)*base;
      glass+=vec3(.31,.315,.30)*(.87*side+rim)*(.31+.55*base);
      glass+=vec3(.036,.059,.055)*pow(max(0.,n.y),.5);
      float opacity=clamp((.24+.41*base+.44*border+.68*edge)*front,0.,.92);
      gl_FragColor=vec4(glass,mix(opacity,.96,bore));
    }`
 })
 const wall=new T.Mesh(new T.CylinderGeometry(.04501,.04301,.096,160,1,true),m)
 wall.position.y=.050;wall.renderOrder=9;parent.add(wall);glassWall=wall
 return wall
}
