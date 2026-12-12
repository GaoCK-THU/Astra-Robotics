#include <cmath>
#include <algorithm>
#include <vector>
using namespace std;
struct V {
  float x,y,z;
  V operator+(V v)const{return {x+v.x,y+v.y,z+v.z};}
  V operator-(V v)const{return {x-v.x,y-v.y,z-v.z};}
  V operator*(float s)const{return {x*s,y*s,z*s};}
  float dot(V b)const{return x*b.x+y*b.y+z*b.z;}
  V cross(V b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
  V unit()const{return *this*(1.f/sqrtf(dot(*this)+1e-18f));}
};
static unsigned char* img; static float* depth;static int W,H,K;
static float F;
V rgb(int c){return {float(c>>16&255),float(c>>8&255),float(c&255)};}
V pin(V p){return {(p.x*F/(F+p.z)+304)*K,(p.y*F/(F+p.z)+171)*K,p.z};}
V lift(float x,float y,float z){return {(x-304)*(1+z/F),(y-171)*(1+z/F),z};}
V shade(V n,V col,float shiny){
 if(shiny<0)return col;
 if(n.z>.0f)n=n*(-1);
 float l=n.dot({-.35f,-.86f,-.36f}),rim=n.dot({.67f,-.58f,.46f});
 float s=.68f+.34f*l+.21f*max(rim,0.f);
 if(col.x>230 && col.y>230 && col.z>228) s=.855f+.168f*l+.12f*max(rim,0.f);
 float sp=powf(max(0.f,n.dot({-.22f,-.64f,-.735f})),20.f)+.52f*powf(max(0.f,n.dot({.79f,-.36f,-.49f})),28.f);
 return col*s+V{.92f,.94f,1.f}*(sp*shiny);
}
void tri(V a,V b,V c,V ca,V cb,V cc){
 a=pin(a);b=pin(b);c=pin(c);
 int x0=max(0,int(min({a.x,b.x,c.x}))), y0=max(0,int(min({a.y,b.y,c.y})));
 int x1=min(W-1,int(max({a.x,b.x,c.x}))), y1=min(H-1,int(max({a.y,b.y,c.y})));
 if(x1<x0||y1<y0)return;
 b=b-a;c=c-a;cb=cb-ca;cc=cc-ca;
 float z=b.x*c.y-c.x*b.y;if(fabsf(z)<1e-7f)return;
 float u=c.y/z,v=-c.x/z,t=-b.y/z,s=b.x/z;
 for(int y=y0;y<=y1;y++) {
 float r=(x0+.5f-a.x)*u+(y+.5f-a.y)*v, q=(x0+.5f-a.x)*t+(y+.5f-a.y)*s;
 for(int x=x0;x<=x1;x++,r+=u,q+=t)if(r>=-.0001f&&q>=-.0001f&&q+r<=1.0001f){
  int i=y*W+x;float zz=a.z+r*b.z+q*c.z;
  if(zz>depth[i])continue; depth[i]=zz;
  V h=ca+cb*r+cc*q; unsigned char *o=img+i*3;
  o[0]=clamp(h.x,0.f,255.f);o[1]=clamp(h.y,0.f,255.f);o[2]=clamp(h.z,0.f,255.f);
 }}
}
void quad(V a,V b,V c,V d,int color,float shiny=0){
 V col=shade((b-a).cross(c-a).unit(),rgb(color),shiny);
 tri(a,b,c,col,col,col);tri(a,d,c,col,col,col);
}
void box(V o,V x,V y,V z,int color,float shiny=0){
 x=x*.5f;y=y*.5f;z=z*.5f;
 for(int i=0;i<3;i++){
  for(int j=-1;j<=1;j+=2){
   V p=o+z*j;quad(p-x-y,p+x-y,p+x+y,p-x+y,color,shiny);}
  V a=x;x=y;y=z;z=a;
 }
}
void cone(V a,V b,float r,float R,int color,float shiny=20,int n=22){
 V z=(b-a).unit(),x=z.cross(fabsf(z.y)>.9?V{1,0,0}:V{0,1,0}).unit(),y=z.cross(x),p=x;
 V col=rgb(color),k=z*((r-R)/sqrtf((b-a).dot(b-a)+.0001f));
 V cb=shade(z,col,shiny),cp=shade((p+k).unit(),col,shiny);
 for(int i=1;i<=n;i++){
  float t=6.2831853f*i/n; V q=x*cosf(t)+y*sinf(t),cq=shade((q+k).unit(),col,shiny);
  tri(a+p*r,a+q*r,b+q*R,cp,cq,cq);tri(a+p*r,b+p*R,b+q*R,cp,cp,cq);
  tri(a,a+p*r,a+q*r,cb,cb,cb);tri(b,b+p*R,b+q*R,cb,cb,cb);
  cp=cq;p=q;
 }
}
void segment(V a,V b,float r,int c,float shine=24,int n=18){
 cone(a,b,r,r,c,shine,n);
}
void curve(V a,V b,V c,V d,float r,int color,float shiny=32){
 V p=a;
 for(int i=1;i<=18;i++){
  float u=i/18.f,v=1-u;V q=a*(v*v*v)+b*(3*v*v*u)+c*(3*v*u*u)+d*(u*u*u);
  segment(p,q+(q-p)*.06f,r,color,shiny,10);p=q;
 }
}
extern "C" void setup(unsigned char* a,float* z,int k,float f){
 img=a;depth=z;K=k;F=f;W=608*k;H=342*k;
}
extern "C" void prism(V *p,int c){quad(p[0],p[1],p[2],p[3],c,-1);}
extern "C" void wire(V *p,int n,float r,int color,float sh){
 for(int i=1;i<n;i++)segment(p[i-1],p[i],r,color,sh,12);
}
extern "C" void cable(V *p,int real){
 float rr=real?2.03f:3.04f;
 V prev=p[0];
 for(int i=0;i<9;i++){
 V a=p[max(0,i-1)],b=p[i],c=p[i+1],d=p[min(9,i+2)];
 for(int j=1;j<=14;j++){
 float u=j/14.f,v=1-u;
 V q=b*(1-3*u*u+2*u*u*u)+c*(3*u*u-2*u*u*u)+(c-a)*(.5f*u*v*v)-(d-b)*(.5f*u*u*v);
 bool dot=j<=1||j>=14;
 segment(prev,q+(q-prev)*.07f,dot?rr+.6f:rr,dot?0xf5f5f1:(real?0x19181d:0x09090c),real?40:9,12);
 prev=q;
 }}
}
struct Fixture{
 V o,x,y,z;
 V at(float i,float j,float k){return o+x*i+y*j+z*k;}
 void block(float i,float j,float k,float a,float b,float c,int color,float sh=0){
 box(at(i,j,k),x*a,y*b,z*c,color,sh);}
 void axle(float a,float b,float r,float R,int c,float shine=45){
 cone(at(a,0,0),at(b,0,0),r,R,c,shine,38);}
};
// Exact attachment and joint coordinates used by the renderer.
static V joints[8];
extern "C" void kinematics(float* result){
 for(int i=0;i<8;++i){result[3*i]=joints[i].x;result[3*i+1]=joints[i].y;result[3*i+2]=joints[i].z;}
}
extern "C" void handle(float x,float y,float z,float a,float tilt,float roll,int real){
 V q={cosf(a),sinf(a),0},r={-sinf(a),cosf(a),0};
 V u=q*cosf(tilt)+V{0,0,sinf(tilt)},v=r*cosf(roll)+u.cross(r)*sinf(roll);
 float sc=real?.82f:.94f;
 Fixture m={lift(x,y,z),u*sc,v*sc,u.cross(v)*sc};
 joints[0]=m.at(real?23.5f:32.5f,0,0);
 joints[1]=m.at(0,0,0);
 int col=real?0xf0ff32:0xe3f421;
 m.block(0,0,0,real?47:65,real?16:11,real?26:24,col,14);
 if(!real)m.block(0,0,-12.1,65,10,1,0xc9da1a,10);
 if(!real)m.block(0,0,-11.1f,66,.9f,.4f,0xaab020);
 for(int j:{-1,1})for(int i:{-1,1}){
   if(!real)m.block(i*20,j*8,0,22,5,18,0x16151e,11);
   else if(i==1)m.block(i*14,j*11,0,13,6,18,0x25252b,23);
 }
}
extern "C" void wrist2(float x,float y,float z,float a,float inclination,float roll,float size,float elbow,float yaw){
 V u={cosf(a)*cosf(inclination),-sinf(a)*cosf(inclination),sinf(inclination)};
 V n={sinf(a),cosf(a),0},v=n*cosf(roll)+u.cross(n)*sinf(roll),w=u.cross(v);
 float sc=size;
 Fixture m={lift(x,y,z)-u*(23*sc),u*sc,v*sc,w*sc};
 auto p=[&](float i,float j,float k){return m.at(i,j,k);};
 auto rod=[&](V a,V b,float r,int c){segment(a,b,r*sc,c,40,14);};
 // Machined wrist, coupler, sensor, opposing gripper jaws.
 m.axle(-152,-137,37*sc,36*sc,0xf8f8ff,78);
 m.axle(-137,-119,36*sc,35*sc,0xbfc0c9,90);
 m.axle(-119,-116,35*sc,36*sc,0x393842);
 m.axle(-116,-66,34*sc,33*sc,0x191a20,42);
 m.axle(-111,-75,34.4f*sc,33.6f*sc,0x171820,51);
 m.axle(-69,-65,36*sc,36*sc,0x383941);
 m.axle(-65,-61,35*sc,35*sc,0x0f1119);
 m.block(-62,0,0,12,65,51,0x151620,25);
 for(int j:{-1,1}){
  m.block(-64,j*44,0,16,39,21,0x1b1b23,36);
  m.block(-65,j*42,-10,12,31,3,0x111117,32);
  m.block(-66,j*32,-9,22,5,5,0x484856,23);
  m.block(-61,j*63,0,17,7,22,0x222431,67);
  m.block(-45,j*12,0,26,18,46,0x15151b,36);
  m.block(-32,j*17,0,27,8,36,0x8d91a3,39);
  quad(p(-48,j*22,-18),p(-48,j*22,17),p(19,j*15,9),p(19,j*15,-10),0xb4b7c7,16);
  // Detachable jaws with webbed gussets.
  for(int s:{-1,1}){
   quad(p(-53,j*21,s*18),p(-31,j*21,s*18),p(24,j*15,s*10),p(-19,j*9,s*14),0x292833,12);
   for(int k=0;k<3;k++)rod(p(-47+k*9,j*19,s*18),p(-24,j*9,s*16),1.5f,0x7d7e8b);
  }
  quad(p(-53,j*21,-18),p(-53,j*21,18),p(23,j*14,10),p(23,j*14,-10),0xc1c4d3,38);
  m.block(5,j*11,0,44,5,19,0x343640,22);
  for(int k=0;k<3;k++)rod(p(-62+k*6,j*23,-26),p(-62+k*6,j*23,-28),1.9f,0xc5c5cb);
 }
 // Satin steel clamping saddle with rolled lip and triangulated struts.
 V h0=p(-48,-16,-21),h1=p(-41,-19,-23),h2=p(18,-10,-16),h3=p(-4,-11,-20);
 quad(h0,h1,h2,h3,0xbec1cd,-1);
 quad(h1,p(-35,-25,-8),p(20,-16,-7),h2,0xc3c5d3,-1);
 quad(h1,p(-44,-17,-20),p(13,-9,-17),h2,0xa1a3b0,-1);
 rod(h0,h3,1.3f,0x595965);
 rod(h3,h2,.9f,0x73747b);
 for(int k=0;k<3;k++){
    rod(p(-37,-2,-21+k),p(-34+k*13,-13,-22+k),1.2f,0xb1b1bd);
    rod(p(-36,6,-22),p(-25+k*12,12,-19+k),.94f,0x999ba8);
 }
 for(int j=0;j<9;j++){
  float b=j*.698f;float yy=cosf(b),zz=sinf(b);
  rod(p(-127,yy*35,zz*35),p(-127,yy*37,zz*37),3.2f,0x9c9ba1);
  rod(p(-127,yy*37,zz*37),p(-127,yy*37.6f,zz*37.6f),1.35f,0x51525b);
 }
 for(int j:{-1,1})segment(p(-96,-2+j*3,-33),p(-96,-2+j*3,-34),sc*(j<0?2.3f:1.1f),0x51ff35,-1,12);
 m.block(-99,-35,7,21,23,34,0x272736,60);
 m.block(-105,-45,8,34,16,23,0x2e303e,55);
 m.block(-119,-48,3,18,6,15,0x318eb2);
 m.block(-119,-52,3,10,2,7,0xf29342);
 m.block(-119,-53,3,5,1,3,0x429cc4);
 m.block(-109,-34,-7,5,4,12,0x111116);
 rod(p(-107,-36,-18),p(-108,-43,-17),3.4f,0x393940);
 curve(p(-119,-50,7),p(-149,-53,3),p(-161,-66,4),p(-145,-21,0),1.15f*sc,0x17191d,47);
 curve(p(-101,-29,-12),p(-81,-108,-17),p(-197,-89,23),p(-160,-31,0),3.3f*sc,0x202129,45);
 curve(p(-125,-25,-20),p(-148,-84,-16),p(-180,-55,5),p(-169,-28,11),1.25f*sc,0x44434c);
 rod(p(-125,-30,-20),p(-128,-38,-20),4.2f,0x12151f);
 // White composite forearm and recessed rotary elbow cap.
 m.axle(-159,-150,36*sc,37.3f*sc,0xffffff,51);
 m.axle(-183,-157,42*sc,36*sc,0xffffff,55);
 m.axle(-203,-181,43*sc,42*sc,0xffffff,56);
 m.axle(-215,-202,40*sc,43*sc,0xfffeff,48);
 V g0=p(-210,0,0);
 // Independent elbow bend with a circular hub in the articulated shell.
 V out=V{cosf(a+elbow),-sinf(a+elbow),.14f+yaw}.unit();
 V g1=g0-out*(270*sc);
 V shell=g0-out*(81*sc);
 joints[2]=p(23,0,0);
 joints[3]=p(-96,0,0);
 joints[4]=g0;
 joints[5]=shell;
 joints[6]=p(-64,63,0);
 joints[7]=g1;
 cone(g1,shell,54*sc,49*sc,0xf9f9ff,46,44);
 cone(shell,g0,49*sc,42*sc,0xfafaff,48,44);
 V lip=g0-out*(41*sc);
 cone(lip-out*sc,lip,46*sc,46*sc,0xd6d7e0,38);
 cone(g0-out*(67*sc),g0-out*(50*sc),48*sc,47*sc,0xf7f7ff,42);
 for(int i=-1;i<=1;i+=2){
   V side=g0+n*(34*sc*i);
   cone(side-out*(91*sc),side-out*(7*sc),12*sc,8*sc,0xf6f6fd,37,18);
 }
 V g2=g0;
 
 g1.y-=10.f;
 
 m.axle(-231,-210,42*sc,40*sc,0xf3f3ff,50);
 for(int j:{-1,1}) {
   rod(p(-196,j*30,0),p(-224,j*29,0),12,0xf7f7ff);
 }
 rod(p(-228,0,-25),p(-180,0,-25),21,0xefedf6);
 rod(p(-202,0,-20),p(-202,0,-30),39,0xf8f8ff);
 cone(p(-202,0,-30),p(-202,0,-39),39*sc,35*sc,0xfcfcff,58);
 rod(p(-202,0,-39),p(-202,0,-41),35,0xfafaff);
 cone(p(-202,0,-41),p(-202,0,-44),32*sc,29*sc,0xececf7,48);
 cone(p(-202,0,-44),p(-202,0,-47),29*sc,23*sc,0xfefeff,48);
 cone(p(-202,0,-47),p(-202,0,-48),23*sc,20*sc,0xffffff,26);
 rod(p(-202,0,-48),p(-202,0,-48.8),17,0xf9f9ff);
 rod(p(-202,0,-48.8),p(-202,0,-49.4),14,0xfcfcff);
 for(int i=0;i<8;i++){
  float b=i*.785398f;float yy=sinf(b)*30,xx=cosf(b)*30;
  rod(p(-202+xx,yy,-41),p(-202+xx,yy,-42),1.6f,0x898995);
  rod(p(-168,yy*1.28f,xx*1.28f),p(-168,yy*1.334f,xx*1.334f),2.35f,0xa1a1a9);
 }
}

extern "C" void wrist(float x,float y,float z,float a,float foreshorten,float roll,float size){
 wrist2(x,y,z,a,acosf(foreshorten),roll,size,0,0);
}
