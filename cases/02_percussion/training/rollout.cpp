// MuJoCo rigid-body dynamics + feedback. Independent contact gates in world Y and Z.
#include <mujoco/mujoco.h>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <vector>
#include <cstring>
using namespace std;
static mjModel* m=nullptr;
constexpr int Q=23,D=18,N=14001,S=21;
constexpr double dt=.002;
struct Ref{double q[Q],v[D],a[D];};
static Ref pathRef[N]; static double notes[S][7], J[S][2][3][7];
static int tips[3],faces[5];static double origin[S][3][3];
const double kp[D]={1450,1450,1450,680,680,680,410,89,89,89,680,680,680,410,89,89,89,91};
const double kd[D]={85,85,85,36,36,36,15,1.18,1.18,1.18,36,36,36,15,1.18,1.18,1.18,1.95};
const double lim[D]={135,135,135,80,80,80,50,11,11,11,80,80,80,50,11,11,11,22};
extern "C" int setup(double *q,double *s){
 char err[2048]={};m=mj_loadXML("player.xml",nullptr,err,2048);if(!m){puts(err);return -1;}
 if(m->nv!=D||m->nq!=Q)return -2;
 memcpy(notes,s,sizeof notes);auto d=mj_makeData(m);
 const char* names[]={"tipR","tipL","mallet","ride","snare","floor","hat","kick"};
 for(int i=0;i<8;i++)(i<3?tips[i]:faces[i-3])=mj_name2id(m,mjOBJ_GEOM,names[i]);
 for(int k=0;k<N;k++){
  auto&r=pathRef[k];mju_copy(r.q,q+k*Q,Q);
  if(k>0&&k<N-1)mj_differentiatePos(m,r.v,2*dt,q+(k-1)*Q,q+(k+1)*Q);
 }
 for(int k=1;k<N-1;k++)for(int j=0;j<D;j++)pathRef[k].a[j]=(pathRef[k+1].v[j]-pathRef[k-1].v[j])/(2*dt);
 for(int e=0;e<S;e++){
  int k=round(notes[e][0]/dt);mju_copy(d->qpos,pathRef[k].q,Q);mj_forward(m,d);
  for(int h=0;h<3;h++){
   auto &p=origin[e][h];mju_copy(p,d->geom_xpos+3*tips[h],3);
   if(h==2)continue;
   double a[3*D],G[9]={},Gi[9]={};mj_jacGeom(m,d,a,nullptr,tips[h]);
   int l=3+h*7;
   for(int i=0;i<3;i++)for(int j=0;j<3;j++){
    for(int u=0;u<7;u++)G[3*i+j]+=a[i*D+l+u]*a[j*D+l+u];
    if(i==j)G[3*i+j]+=.001;
   }
   mju_cholFactor(G,3,1e-10);
   for(int i=0;i<3;i++){
    double v[3]={};v[i]=1;mju_cholSolve(Gi+3*i,G,v,3);
    for(int u=0;u<7;u++)for(int j=0;j<3;j++)J[e][h][i][u]+=a[j*D+l+u]*Gi[3*i+j];
   }
  }
 }
 mj_deleteData(d);return 0;
}
static void perform(mjData* d,int ev,const double* actions,double* result,double* log,double gain,double delay){
 const int start=ev<0?0:round(notes[ev][0]/dt)-69;
 const int end=ev<0?N-1:start+110;
 auto&r=pathRef[start]; mj_resetData(m,d);mju_copy(d->qpos,r.q,Q);mju_copy(d->qvel,r.v,D);
 int e=max(0,ev);
 for(int k=start;k<end;k++){
  if(ev<0&&e+1<S&&dt*k>(notes[e][0]+notes[e+1][0])*.5)e++;
  const auto* a=actions+(ev<0?e*10:0);auto &g=notes[e];double t=k*dt-g[0];
  double qa[Q],delta[D]={},vel[D]={},acc[D]={},ff[D],error[D],dq[D];
  const auto& r=pathRef[k];mju_copy(qa,r.q,Q);mju_copy(vel,r.v,D);mju_copy(acc,r.a,D);
  if(abs(t)<.122)for(int h=0;h<3;h++){
   if(g[h*2+1]<0)continue;
   double u=t-delay;
   const double off=a[h*4+1]*.022;
   double sample=min(double(N-2),max(0.,k-(off+delay)/dt));
   int i=int(sample),l=h==2?17:3+h*7,b=h==2?22:4+h*9,w=h==2?1:7;
   auto &x=pathRef[i],&y=pathRef[i+1];
   double alpha=sample-i;
   double cut=clamp((.12-abs(t))/.037,0.,1.);
   cut=cut*cut*(3-2*cut);
   mj_differentiatePos(m,dq,1,r.q,x.q);
   const double sig=.037,du=u-off,gauss=exp(-.5*du*du/(sig*sig)),gp=-du/(sig*sig);
   for(int j=0;j<w;j++){
    int z=l+j;
    double q=h==2?(.091+.151*a[8]):((-0.020-.032*a[4*h])*J[e][h][1][j]+.019*a[4*h+2]*J[e][h][0][j]+.019*a[4*h+3]*J[e][h][2][j]);
    delta[z]=cut*(dq[z]+alpha*dt*x.v[z]+gauss*q);
    vel[z]+=cut*((1-alpha)*x.v[z]+alpha*y.v[z]-vel[z]+gp*gauss*q);
    acc[z]+=cut*((1-alpha)*x.a[z]+alpha*y.a[z]-acc[z]+(gp*gp-1/(sig*sig))*gauss*q);
   }
  }
  mj_integratePos(m,qa,delta,1);mj_differentiatePos(m,error,1,d->qpos,qa);
  mj_step1(m,d);mj_mulM(m,d,ff,acc);
  for(int j=0;j<D;j++){
   const double u=ff[j]*.68+d->qfrc_bias[j]-d->qfrc_passive[j]+gain*(kp[j]*error[j]+kd[j]*(vel[j]-d->qvel[j]));
   d->qfrc_applied[j]=clamp(u,-lim[j],lim[j]);
  }
  if(log){
   double* p=log+k*(Q+2*D+9);mju_copy(p,d->qpos,Q);mju_copy(p+Q,d->qvel,D);mju_copy(p+Q+D,d->qfrc_applied,D);
   for(int h=0;h<3;h++)mju_copy(p+Q+2*D+3*h,d->geom_xpos+3*tips[h],3);
  }
  double* o=result+(ev<0?e*18:0);
  if(abs(t)<.064)for(int z=0;z<d->ncon;z++){
   auto&c=d->contact[z];int h=-1,f=-1;
   for(int j=0;j<3;j++)if(c.geom[0]==tips[j]||c.geom[1]==tips[j])h=j;
   for(int j=0;j<5;j++)if(c.geom[0]==faces[j]||c.geom[1]==faces[j])f=j;
   if(h<0||f<0)continue;
   auto* row=o+h*6;if(row[0]!=0)continue;
   double v[6];mj_objectVelocity(m,d,mjOBJ_GEOM,tips[h],v,0);
   double speed=h==2?v[5]:-v[4]; if(speed<.05)continue;
   double* p=d->geom_xpos+3*tips[h];
   row[0]=f+1;row[1]=t+c.dist/speed;row[2]=speed;for(int b=0;b<3;b++)row[3+b]=p[b]+v[b+3]*c.dist/speed;
  }
  mj_step2(m,d);
 }
}
extern "C" void sim(int n,int* which,double *actions,double* result,double* params){
 #pragma omp parallel num_threads(5)
 {
  auto d=mj_makeData(m);
  #pragma omp for schedule(static)
  for(int i=0;i<n;i++)perform(d,which[i],actions+10*i,result+18*i,nullptr,params[i*2],params[i*2+1]);
  mj_deleteData(d);
 }
}
extern "C" void play(double *actions,double* result,double* log){
 auto d=mj_makeData(m);perform(d,-1,actions,result,log,1,0);mj_deleteData(d);
}
