// Small, self-contained compliant dynamics solvers. SI units; Y up.
// The only time-dependent input is the pair of commanded tool centres.
// Constraint multipliers are accumulated per step, not per solver iteration.
#include <cmath>
#include <algorithm>
#include <vector>
#include <array>
using namespace std;
const double pi=acos(-1.);
struct V {
 double x=0,y=0,z=0;
 V operator+(const V&b)const{return {x+b.x,y+b.y,z+b.z};}
 V operator-(const V&b)const{return {x-b.x,y-b.y,z-b.z};}
 V operator*(double a)const{return {x*a,y*a,z*a};}
 V& operator+=(const V&b){return *this=*this+b;}
 V& operator-=(const V&b){return *this=*this-b;}
 double dot(const V&b)const{return x*b.x+y*b.y+z*b.z;}
 double norm()const{return sqrt(dot(*this));}
 V unit()const{return *this*(1./max(norm(),1e-12));}
 V cross(const V&b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
};
struct P {
 V x,v,old; double w=1; // inverse mass
 void predict(double dt,double damping,double gravity=9.81){
  old=x; v.y-=gravity*dt; x+=v*(dt*exp(-damping*dt));
 }
 void finish(double dt){v=(x-old)*(1./dt);}
 // Push-out with a Coulomb friction correction, relative to a moving obstacle.
 double collide(V normal,double depth,double mu,V shift={}){
  if(depth<=0||w==0)return 0;
  V r=x-old-shift; V slip=r-normal*normal.dot(r);
  x+=normal*depth-slip*min(1.,mu*depth/max(slip.norm(),1.e-13));
  return depth/w;
 }
};
struct Spring {
 int a,b; double L,alpha; double lambda=0;
 void solve(vector<P>&p){
  P &A=p[a], &B=p[b];V d=A.x-B.x;double l=d.norm();
  double dl=(L-l-alpha*lambda)/max(A.w+B.w+alpha,1e-12);
  lambda+=dl; d=d*(dl/max(l,1e-12)); A.x+=d*A.w;B.x-=d*B.w;
 }
};
struct Bend{
 int a,b,c;double alpha;V lambda={};
 void solve(vector<P>&p){
  auto&A=p[a];auto&B=p[b];auto&C=p[c];
  V r=A.x+C.x-B.x*2.+lambda*alpha;
  V dl=r*(-1./(A.w+4*B.w+C.w+alpha));
  lambda+=dl;A.x+=dl*A.w;B.x-=dl*(2*B.w);C.x+=dl*C.w;
 }
};
struct Input {
 int steps,stride,it;double dt;const double*tool,*param;double*pts,*stats;
 V target(int s,int arm=0)const{auto*a=tool+6*s+3*arm;return {a[0],a[1],a[2]};}
 void save(int s,const vector<P>&p,initializer_list<double> m,int aux=0)const{
  int k=s/stride;auto*y=pts+k*(p.size()+aux)*3;
  for(auto&v:p){*y++=v.x.x;*y++=v.x.y;*y++=v.x.z;}
  auto*r=stats+18*k;
  copy(m.begin(),m.end(),r); r[8]=s*dt;
  copy(tool+6*s,tool+6*s+6,r+12);
 }
};
static void route(const Input&in){
 const int N=65;auto f=in.param;
 double dt=in.dt,EA=f[0],rho=f[1],mu=f[2],pretension=f[3],bend=f[4];
 vector<P> p(N);vector<Spring>ax;vector<Bend>cv;
 V a=in.target(0),b=in.target(0,1);
 V post[]={{0,.47,-.22},{.126,.430,-.22},{.252,.47,-.22}};
 double length=(a-b).norm()/(1+pretension/EA), tension=pretension;
 const double R=.033+.0046;
 for(int i=0;i<N;i++){
  p[i].x=a+(b-a)*(i/double(N-1));
  if(i)ax.push_back({i-1,i,0,0});
  if(i>=2)cv.push_back({i-2,i-1,i,0});
 }
 double force[3]={},total[3]={}; int n=0;
 for(int s=0;s<=in.steps;s++){
  if(s){
   double u=clamp((s*dt-f[7])/f[8],0.,1.);
        double v=clamp((s*dt-3.84)/.78,0.,1.);
        double lift=clamp((s*dt-f[13])/.55,0.,1.);
        double route=clamp((s*dt-2.14)/.74,0.,1.);
        double engage=.31+(f[3]-.31)*lift*lift*(3-2*lift);
        double cruise=engage+(f[9]-engage)*route*route*(3-2*route);
        double feed=cruise+(f[10]-cruise)*v*v*(3-2*v);
        pretension=feed+(f[6]-feed)*u*u*(3-2*u);
        // Torque-limited reel. Redistribute rest length along the line, no stored path.
   length=clamp(length+dt*clamp(f[5]*(tension-pretension),-.11,.28),.32,.96);
   double dl=length/(N-1);
   for(auto&v:p){v.w=1/(dl*rho);v.predict(dt,6.);}
   p.front().w=p.back().w=0;
   p.front().x=in.target(s);p.back().x=in.target(s,1);
   for(auto&e:ax){e.L=dl;e.alpha=dl/(EA*dt*dt);e.lambda=0;}
   for(auto&e:cv){e.alpha=dl*dl*dl/(bend*dt*dt);e.lambda={};}
   for(int k=0;k<in.it;k++){
    if((k+s)&1){for(auto&e:ax)e.solve(p);}
    else for(auto i=ax.rbegin();i!=ax.rend();++i)i->solve(p);
    for(auto&e:cv)e.solve(p);
    for(int j=0;j<3;j++)for(int i=1;i<N-1;i++){
     V d=p[i].x-post[j];
     if(d.dot(d)<R*R)force[j]+=p[i].collide(d.unit(),R-d.norm(),mu)/(dt*dt);
    }
   }
   double sum=0;for(auto&e:ax)sum-=e.lambda/(dt*dt);
   double measured=max(0.,sum/(N-1));
   tension+=(measured-tension)*(1.-exp(-dt/.018));
   for(auto&v:p)v.finish(dt);
   for(int j=0;j<3;j++){total[j]+=force[j];force[j]=0;}n++;
  }
  if(s%in.stride==0){
   // Detect side and proximity independently of expected motion timing.
   int valid=0;double peak=0,penetration=0;
   for(int j=0;j<3;j++){
    V best{2,0,0};
    for(int i=0;i<N-1;i++){
     V v=p[i+1].x-p[i].x,r=p[i].x-post[j];
     V near=r+v*clamp(-v.dot(r)/max(v.dot(v),1e-15),0.,1.);
     if(near.norm()<best.norm())best=near;
    }
    penetration=max(penetration,R-best.norm());
    total[j]/=max(n,1);peak=max(peak,total[j]);
    if(best.norm()<R+.002&&best.y*(j==1?-1:1)>.35*R&&total[j]>.03)valid++;
   }
   in.save(s,p,{double(valid),peak,tension,length,total[0],total[1],total[2],penetration});
   auto*r=in.stats+18*(s/in.stride);
   r[9]=pretension;r[11]=.0053;
   n=0;fill(total,total+3,0.);
  }
 }
}
static void cloth(const Input&in){
 const int X=31,Z=13,N=X*Z;
 auto f=in.param;double dt=in.dt,dx=f[0]/(X-1),dz=f[1]/(Z-1),rho=f[2],stiff=f[3],shear=f[4],bend=f[5],mu=f[6],release=f[7];
 V center{0,.131,0};double R=.18,gap=.001;
 vector<P>p(N);vector<Spring> ax;vector<Bend> cv;
 for(int j=0;j<Z;j++)for(int i=0;i<X;i++){
  int a=j*X+i;p[a].x={(i-X/2)*dx,in.target(0).y,(j-Z/2)*dz};
  auto add=[&](int b,double stiffness){ax.push_back({a,b,(p[a].x-p[b].x).norm(),1/(stiffness*dt*dt)});};
  if(i)add(a-1,stiff*dz/dx);
  if(j)add(a-X,stiff*dx/dz);
  if(i&&j){add(a-X-1,shear);ax.push_back({a-1,a-X,hypot(dx,dz),1/(shear*dt*dt)});}
  if(i>=2)cv.push_back({a-2,a-1,a,dx*dx*dx/(bend*dz*dt*dt)});
  if(j>=2)cv.push_back({a-X*2,a-X,a,dz*dz*dz/(bend*dx*dt*dt)});
 }
 double load=0;int n=0;
 for(int s=0;s<=in.steps;s++){
  if(s){
   for(auto&v:p){v.w=1./(rho*dx*dz);v.predict(dt,in.param[8]);}
   if(s*dt<release)for(int j=0;j<Z;j++)if(abs(j-Z/2)*dz<.052)for(int side=0;side<2;side++){
    auto&v=p[j*X+side*(X-1)];v.w=0;v.x=in.target(s,side);v.x.z=(j-Z/2)*dz;
   }
   for(auto&e:ax)e.lambda=0;
   for(auto&e:cv)e.lambda={};
   for(int k=0;k<in.it;k++){
    if((s+k)&1)for(auto&e:ax)e.solve(p);else for(auto i=ax.rbegin();i!=ax.rend();++i)i->solve(p);
    for(auto&e:cv)e.solve(p);
    for(auto&v:p){
     V d=v.x-center;double l=d.norm();
     if(l<R+gap)load+=v.collide(d.unit(),R+gap-l,mu)/(dt*dt);
     if(abs(d.x)<.195&&abs(d.z)<.195)v.collide({0,1,0},gap-d.y,mu);
     v.collide({0,1,0},gap-v.x.y,mu);
    }
   }
   for(auto&v:p)v.finish(dt);
   n++;
  }
  if(s%in.stride==0){
   double area=0,contacted=0,maxstrain=0,minH=1,minGap=1;
   V cog{};
   auto tri=[&](int i,int j,int k){
    V a=p[i].x-center,b=p[j].x-center,c=p[k].x-center;
    double wa=(a.norm()-R-gap<.002),wb=(b.norm()-R-gap<.002),wc=(c.norm()-R-gap<.002);
    double w=(wa+wb+wc)/3.;contacted+=w;
    a=a.unit();b=b.unit();c=c.unit();
    area+=w*2*atan2(abs(a.dot(b.cross(c))),1+a.dot(b)+b.dot(c)+c.dot(a));
   };
   for(int j=0;j<Z;j++)for(int i=0;i<X;i++){
    int a=j*X+i;auto v=p[a].x;cog+=v*(1./N);minH=min(minH,v.y);minGap=min(minGap,(v-center).norm()-R-gap);
    if(i&&j){tri(a,a-X,a-1);tri(a-X-1,a-1,a-X);}
   }
   for(auto&e:ax)if(abs(e.b-e.a)==1||abs(e.b-e.a)==X)maxstrain=max(maxstrain,(p[e.a].x-p[e.b].x).norm()/e.L-1.);
   in.save(s,p,{100*area/(2*pi),100*contacted/(2*(X-1)*(Z-1)),load/max(n,1),cog.x,cog.z,minH,maxstrain,minGap});auto*r=in.stats+18*(s/in.stride);
   r[10]=double(s*dt>=release);
   double opening=clamp((s*dt-release)/.24,0.,1.);
   r[11]=.006+.031*opening*opening*(3.-2.*opening);
   n=0;load=0;
  }
 }
}
static void ring(const Input&);
static void hose(const Input&);
extern "C" void step_task(int task,int steps,int stride,int it,double dt,const double*tool,const double*param,double*pts,double*stats){
 Input in{steps,stride,it,dt,tool,param,pts,stats};
 if(task==4)route(in);else if(task==5)cloth(in);else if(task==6)ring(in);else hose(in);
}
// Signed nearest distance in the meridional section of the spindle. Ordered
// vertices include both retaining shoulders. Their corner normals are radial.
struct Hit { V normal; double gap; };
static Hit spindle(double r,double y){
 const V outline[]={{.043,.055},{.043,.1414},{.035792,.1414},{.035792,.165},{.043,.165},{.043,.173},{.028,.223},{0,.223}};
 V offset{},normal{};double best=1.;
 for(int i=0;i<7;i++){
  V d=outline[i+1]-outline[i],z=V{r,y}-outline[i];
  z-=d*clamp(z.dot(d)/d.dot(d),0.,1.);
  if(z.dot(z)<best){
   best=z.dot(z);offset=z;normal=V{d.y,-d.x}.unit();
  }
 }
 double dir=normal.dot(offset)<0?-1:1;
 return {best>1e-16?offset.unit()*dir:normal,dir*sqrt(best)};
}
static void ring(const Input&in){
 const int N=48;
 const double radius=.041,wire=.00627,step=radius*2*sin(pi/N);
 const auto f=in.param;double dt=in.dt,EA=f[0],rho=f[1],mu=f[2],mass=f[3],K=f[4],D=f[5];
 vector<P> p(N);
 vector<Spring>ax;
 vector<V>rad(N);
 double firstSeat=-1;
 double u=in.target(0).y-.125, du=0,load=0; int n=0;
 for(int i=0;i<N;i++){
  double a=2*pi*i/N;rad[i]={cos(a),0,sin(a)};
  p[i].x=rad[i]*radius+V{0,.217+.00036*sin(a),0};
  p[i].w=1/(rho*step);ax.push_back({i,(i+1)%N,step,step/(EA*dt*dt)});
 }
 for(int s=0;s<=in.steps;s++){
  if(s){
   // Feedforward gravity compensation on a finite-impedance axial servo.
   double command=in.target(s).y-.125, speed=(in.target(s).y-in.target(s-1).y)/dt;
   double old=u;
   du=(mass*du+dt*(K*(command-u)+D*speed))/(mass+D*dt+K*dt*dt);
   u+=dt*du;
   for(auto&v:p)v.predict(dt,24.);
   for(auto&e:ax)e.lambda=0;
   for(int iter=0;iter<in.it;iter++){
    if((iter+s)&1)for(auto&e:ax)e.solve(p);else for(auto i=ax.rbegin();i!=ax.rend();++i)i->solve(p);
    for(int j=0;j<N;j++){
     P&v=p[j];V d=rad[j];
     double r=v.x.dot(d);
     // Keep angular sectors ordered. Radial and vertical motion remain free.
     v.x=d*r+V{0,v.x.y};
     auto h=spindle(r,v.x.y);
     if(h.gap<wire)v.collide(d*h.normal.x+V{0,h.normal.y},wire-h.gap,mu);
     // Annular pusher, flat underside and rounded contact at the inner rim.
     r=v.x.dot(d);
     V delta=d*(r-clamp(r,.044,.052))+V{0,min(0.,v.x.y-u)};
     double L=delta.norm();
     if(L<wire){
      V normal=L>1e-12?delta*(1/L):V{0,-1};
      double dl=(wire-L)/(v.w+normal.y*normal.y/mass);
      v.x+=normal*(dl*v.w);u-=normal.y*dl/mass;
      load+=(-normal.y)*dl/(dt*dt);
     }
    }
   }
   du=(u-old)/dt;
   for(auto&v:p)v.finish(dt);
   n++;
  }
  if(firstSeat<0){
   bool seated=true;
   for(int j=0;j<N;++j){
    V a=p[j].x;
    if(a.y<.1468||a.y>.1552||a.dot(rad[j])>=.045){seated=false;break;}
   }
   if(seated)firstSeat=s*dt;
  }
  if(s%in.stride==0){
   double circumference=0;
   double tension=0,r=0,y=0,mingap=1,seat=0,peak=0;
   for(int j=0;j<N;j++){
    auto v=p[j].x;
    double seg=(v-p[(j+1)%N].x).norm();
    circumference+=seg;
    double t=EA*(seg/step-1.);
    double a=v.dot(rad[j]);r+=a;y+=v.y;tension+=max(0.,t);peak=max(peak,t);
    mingap=min(mingap,spindle(a,v.y).gap-wire);
    if(v.y>=.1468&&v.y<=.1552&&a<.045)seat++;
   }
   in.save(s,p,{tension/N,load/max(n,1),r/N,y/N,u,seat,mingap,peak},1);
   auto*m=in.stats+(s/in.stride)*18;
   m[9]=100*(circumference/(step*N)-1);
   m[10]=firstSeat;m[11]=.022;
   auto*q=in.pts+(s/in.stride*(N+1)+N)*3;
   q[0]=0;q[1]=u;q[2]=0;n=0;load=0;
  }
 }
}
// Thick-walled hose discretized as 121 deformable, axisymmetric cuffs. Each
// cuff has axial and radial inertia. Inter-cuff springs transfer axial load.
static void hose(const Input&in){
 const int N=121;
 const double dl=in.param[5]/(N-1),r0=.00835,h=.0043,area=pi*(.01265*.01265-.00835*.00835);
 const auto f=in.param;double E=f[0],rho=f[1],mu=f[2],kg=f[3],limit=f[4],dt=in.dt;
 double kx=area*E/dl,kr=2*pi*E*h*dl/r0,wx=1/(rho*area*dl);
 vector<P>p(N);vector<double>lambda(N),hoop(N);double grips[2]={};
 int index[2]={};
 double offset[2]={};
 for(int i=0;i<N;i++){p[i].x={.0635-i*dl,r0,0};p[i].w=wx;}
 for(int j=0;j<2;j++){
  index[j]=int(round((.0635-in.target(0,j).x)/dl));
  offset[j]=p[index[j]].x.x-in.target(0,j).x;
 }
 double releasedPeak=0,force=0,normalSum=0,slip=0;int n=0;
 for(int s=0;s<=in.steps;s++){
  if(s){
   for(auto&v:p)v.predict(dt,65.,0.);
   fill(lambda.begin(),lambda.end(),0.);
   fill(hoop.begin(),hoop.end(),0.);grips[0]=grips[1]=0;
   const double ax=1/(kx*dt*dt),ar=1/(kr*dt*dt),ag=1/(kg*dt*dt);
   bool grasp=s*dt<f[7];
   for(int iter=0;iter<in.it;iter++){
    for(int k=1;k<N;k++){
     int i=(iter+s)%2?k:N-k;double r=p[i-1].x.x-p[i].x.x-dl;
     double d=-(r+ax*lambda[i])/(2*wx+ax);
     lambda[i]+=d;p[i-1].x.x+=wx*d;p[i].x.x-=wx*d;
    }
    if(grasp)for(int j=0;j<2;j++){
     double&x=p[index[j]].x.x;
     double d=-(x-in.target(s,j).x-offset[j]+ag*grips[j])/(wx+ag);
     d=clamp(grips[j]+d,-dt*dt*limit,dt*dt*limit)-grips[j];
     grips[j]+=d;x+=wx*d;
    }
    for(int i=0;i<N;i++){
     auto&v=p[i];
     double d=-(v.x.y-r0+ar*hoop[i])/(wx+ar);hoop[i]+=d;v.x.y+=d*wx;
     if(v.x.x<.060)continue;
     // Two lead-in ramps. A short back bevel regularizes each sharp shoulder.
     double x=v.x.x,barb=.0071,slope=0;
     for(auto pair:{array<double,2>{.060,.0734},array<double,2>{.0748,.0876}}){
      double a=pair[0],b=pair[1];
      if(x>=a&&x<=b){slope=.0033/(b-a);barb=.0075+(x-a)*slope;}
      else if(x>b&&x<b+.0013){slope=-.0037/.0013;barb=.0108+(x-b)*slope;}
     }
     double g=sqrt(1+slope*slope);
     normalSum+=v.collide(V{-slope/g,1/g,0},(barb-v.x.y)/g,mu)/(dt*dt);
     v.collide({-1,0,0},v.x.x-f[6],0.);
    }
   }
   for(auto&v:p)v.finish(dt);
   if(!grasp)releasedPeak=max(releasedPeak,1000*(f[6]-p[0].x.x));
   if(grasp)slip=max(slip,abs(p[index[1]].x.x-in.target(s,1).x-offset[1]));
   force+=(grips[0]+grips[1])/(dt*dt);n++;
  }
  if(s%in.stride==0){
   double strain=0,rad=0;
   for(int i=1;i<N;i++)strain=max(strain,1-(p[i-1].x.x-p[i].x.x)/dl);
   for(auto&v:p)rad=max(rad,v.x.y);
   double x=p[0].x.x;
   in.save(s,p,{(f[6]-x)*1000.,force/max(n,1),x,rad,strain,normalSum/max(n,1),slip,double((x>=.0734)+(x>=.0876))});
   auto*m=in.stats+(s/in.stride)*18;
   m[9]=releasedPeak;
   m[10]=double(s*dt>=f[7]);
   double opening=clamp((s*dt-f[7])/.15,0.,1.);
   m[11]=.013+.021*opening*opening*(3.-2.*opening);
   n=0;force=normalSum=0;
  }
 }
}
