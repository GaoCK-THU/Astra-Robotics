// Single continuous simulation. All 18 DoF and five resonators advance
// together at every microstep. No score labels enter this time loop.
#include "rowtypes.hpp"
constexpr int VOICES=5;
const char* surface[]={"ride","snare","floor","hat","kick"};
const char* tool[]={"tipR","tipL","mallet"};

#include "grip.hpp"
#include "microphone.hpp"
struct Kit{
  Grip grip;
  double center[3],rot[9];
  void project(const double *p,double *x){
    double d[3];mju_sub3(d,p,center);mju_mulMatTVec3(x,rot,d);
  }
  Instrument inst[VOICES];
  double energy[VOICES]={};
  int Id[VOICES],tip[B];
  void load(istream& source,mjModel* m,double dt){
    ifstream rig("mount.bin",ios::binary);
    rig.read(reinterpret_cast<char*>(center),sizeof(center));
    rig.read(reinterpret_cast<char*>(rot),sizeof(rot));
    if(!rig)throw runtime_error("missing ride mount");
    for(int h=0;h<B;h++)tip[h]=mj_name2id(m,mjOBJ_GEOM,tool[h]);
    for(int k=0;k<VOICES;k++){
      Id[k]=mj_name2id(m,mjOBJ_GEOM,surface[k]);
      inst[k].read(source,dt);
    }
  }
  struct Signals {float p[VOICES][3];};
  // Broad phase is independent of the score and the original contact labels.
  // Resolve face-on impacts on all modeled instruments compatible with a tool.
  int detect(mjModel* m,mjData* d,int hand){
    const double *p=d->geom_xpos+3*tip[hand];
    const bool pedal=hand==2;
    int axis=pedal?2:1,second=pedal?1:2;
    int best=-1;
    double closest=.095;
    for(int k=0;k<VOICES;k++){
      if((k==4)!=pedal)continue;
      if(k==0){
        double q[3];project(p,q);
        const double gap=m->geom_size[3*tip[hand]]-q[1];
        if(gap>=-.013 && abs(gap)<=closest && hypot(q[0],q[2])<inst[k].radius){closest=abs(gap);best=k;}
        continue;
      }
      int id=Id[k];
      const double *c=d->geom_xpos+3*id;
      const double x=(p[axis]-c[axis])*(pedal?1.:-1.)+m->geom_size[3*tip[hand]]+m->geom_size[3*id+1];
      if(x<-.013 || abs(x)>closest)continue;
      if(hypot(p[0]-c[0],p[second]-c[second])>=m->geom_size[3*id])continue;
      best=k;closest=abs(x);
    }
    return best;
  }
  double impulseError=0,powerError=0,maxTau=0;
  int saturation=0;
  double correction[D]={},command[D]={};
  double trigger[B]={-10.,-10.,-10.};
  double lift=0.,hold=.012,fade=.024,kick=5.;
  int triggers=0; double base[D]={};bool skin[3]={};
  // Clocked state feedback around the original rollout. Do not overwrite q or v.
  void controller(mjModel* m,mjData* d,const Frame& goal,double omega){
    const double lim[D]={135,135,135,80,80,80,50,11,11,11,80,80,80,50,11,11,11,22};
    V error{},target{};
    mj_differentiatePos(m,error.data(),1.,d->qpos,goal.pos);
    for(int i=0;i<D;i++)
       target[i]=omega*omega*error[i]+1.86*omega*(goal.vel[i]-d->qvel[i]);
    mj_mulM(m,d,correction,target.data());
    for(int j=0;j<D;j++)base[j]=goal.applied[j]+correction[j];
  }
  void liftControl(mjModel* m,mjData* d){
    const double lim[D]={135,135,135,80,80,80,50,11,11,11,80,80,80,50,11,11,11,22};
    for(int j=0;j<D;j++)correction[j]=0;
    // On a 4 kHz sensor tick after real contact, retract the captured tool. This
    // correction needs only the contact time and the current Jacobian.
    for(int h=0;h<B;h++){
        double age=d->time-trigger[h];
        // Arrest the initial lift on the ride before returning to the
        // performance trajectory. Use the actual stick pose and speed along
        // the stand normal. The fabric/skin and pedal loops are independent.
        if(h==0 && !skin[h] && age>.005 && age<.084){
            double vel[6]={},x[3],u[3],delta[3];
            mj_objectVelocity(m,d,mjOBJ_GEOM,tip[h],vel,0);
            project(d->geom_xpos+3*tip[h],x);
            mju_mulMatTVec3(u,rot,vel+3);
            const double gap=x[1]-m->geom_size[3*tip[h]];
            const double normalForce=clamp(1700.*(.008-gap)-24.*u[1],-28.,32.);
            for(int a=0;a<3;a++)delta[a]=rot[3*a+1]*normalForce;
            V added{};
            mj_applyFT(m,d,delta,nullptr,d->geom_xpos+3*tip[h],m->geom_bodyid[tip[h]],added.data());
            double blend=.5+.5*cos(PI*clamp((age-.052)/.032,0.,1.));
            for(int j=3;j<10;j++)correction[j]+=blend*(added[j]+d->qfrc_bias[j]-d->qfrc_passive[j]-.032*d->qvel[j]-base[j]);
            continue;
        }
        // Short, damped follow-through after the initial bounce. Trigger from sensed load only.
        if(h==1 && d->time<3.1 && age>0. && age<.079 && getenv("PRESS")){
          static double wait,load,damp,release,fall,brake,boost,centre,width;
          static int parsed=sscanf(getenv("PRESS"),"%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",&wait,&load,&damp,&release,&fall,&brake,&boost,&centre,&width);
          if(parsed!=9) abort();
          double ms=age*1000;
          {
            double t=clamp((ms-release)/fall,0.,1.);
            double push=load*max(.52*(1.-t),1.-1.33*t)+boost*exp(-pow((ms-centre)/width,2));
            double vel[6]={};
            mj_objectVelocity(m,d,mjOBJ_GEOM,tip[h],vel,0);
            double delta[3]={0.,ms<wait?brake:clamp(-push-vel[4]*damp,-38.,38.),0.};
            // Two-stage rebound brake plus a controlled release of the preload.
            if(getenv("REBOUND")){
                static double extra,engage,startLift,liftN;
                static int count=sscanf(getenv("REBOUND"),"%lf,%lf,%lf,%lf",&extra,&engage,&startLift,&liftN);
                if(count!=4)abort();
                if(ms>=engage && ms<wait)delta[1]+=extra;
                delta[1]+=liftN*clamp((ms-startLift)/3.,0.,1.);
            }
            V added{};
            mj_applyFT(m,d,delta,nullptr,d->geom_xpos+3*tip[h],m->geom_bodyid[tip[h]],added.data());
            double w=.5+.5*cos(PI*clamp((ms-48.6)/30.4,0.,1.));
            for(int j=10;j<17;j++)correction[j]+=w*(added[j]+d->qfrc_bias[j]-d->qfrc_passive[j]-.008*d->qvel[j]-base[j]);
            continue;
          }
        }
        double plateau=skin[h]?.012:hold,decay=skin[h]?.024:fade;
        if(age<0. || age>plateau+decay)continue;
        double scale=age<=plateau ? 1.: .5*(1+cos(PI*(age-plateau)/decay));
        double delta[3]={0.,h==2?0.:scale*(skin[h]?40.:lift),h==2?-kick*scale:0.};
        V added{};
        mj_applyFT(m,d,delta,nullptr,d->geom_xpos+3*tip[h],m->geom_bodyid[tip[h]],added.data());
        for(int j=3;j<D;j++)correction[j]+=added[j];
    }
    for(int i=0;i<D;i++){
        double u=base[i]+correction[i];
        command[i]=clamp(u,-lim[i],lim[i]);
        saturation+=abs(u)>lim[i];
    }
  }
  // One sample advances each instrument exactly once, even in the rests.
  void sample(mjModel* m,mjData* d,int n,const Frame* f,FILE* rows,
              FILE* contacts,FILE* audio,double dt,int ratio,double omega){
    Signals s{};double drive[VOICES]{};
    RowData log{};
    signed char instrument[B]={-1,-1,-1};
    bool held[VOICES]={};
    if(d){
      log.time=n*dt;
      mj_step1(m,d);
      if(d->ncon)throw runtime_error("native collision was not disabled");
      mju_copy(log.q,d->qpos,Q);mju_copy(log.vel,d->qvel,D);if(n%ratio==0)controller(m,d,*f,omega);
      if(n%(ratio/8)==0)liftControl(m,d);
      mju_copy(log.input,command,D);
      V returned{}; double power=0;
      const int wrists[]={7,14,17};
      for(int h=0;h<B;h++){
        const int head=tip[h];
        const double *p=d->geom_xpos+head*3;
        mju_copy(log.position[h],p,3);
        const int k=detect(m,d,h);
        instrument[h]=k;
        if(k<0)continue;
        if(held[k])throw runtime_error("two sticks on one surface in the same microstep");
        held[k]=true;
        const int id=Id[k],axis=h==2?2:1,second=h==2?1:2;
        const double sign=h==2?1.:-1.;
        const double *c=d->geom_xpos+id*3;
        double twist[6]={};
        mj_objectVelocity(m,d,mjOBJ_GEOM,head,twist,0);
        const double *v=twist+3;
        const double x=(p[axis]-c[axis])*sign+m->geom_size[3*head]+m->geom_size[3*id+1];
        auto& a=log.hit[h];
        if(k==0){
          double local[3],vel[3];project(p,local);mju_mulMatTVec3(vel,rot,v);
          a=inst[0].advance(local[0],local[2],m->geom_size[3*head]-local[1],vel[0],vel[2],-vel[1],true);
        }else a=inst[k].advance(p[0]-c[0],p[second]-c[second],x,v[0],v[second],v[axis]*sign,true);
        if(!isfinite(a.energy)||a.energy>1000||a.F>1e5)throw runtime_error("excessive load");
        if(a.F>=1. && d->time-trigger[h]>.080){
          trigger[h]=d->time;skin[h]=h<2 && !inst[k].plate;
          triggers++;
        }
        energy[k]=a.energy;
        drive[k]=a.F;
        auto& vec=log.reaction[h];
        vec[axis]=-sign*a.F;vec[0]=a.F*a.du;vec[second]=a.F*a.dv;
        if(k==0){
          double local[3]={a.F*a.du,a.F,a.F*a.dv};
          mju_mulMatVec3(vec,rot,local);
        }
        V tau{};
        mj_applyFT(m,d,vec,nullptr,p,m->geom_bodyid[head],tau.data());
        log.wrist[h]=h==2?tau[17]:mju_norm(tau.data()+wrists[h],3);
        for(int j=0;j<D;j++)returned[j]+=tau[j];
        power+=a.F*(a.w+a.dotGap);
        s.p[k][0]=a.L;s.p[k][1]=a.R;s.p[k][2]=a.wireFlow;
      }
      log.powerError=abs(mju_dot(returned.data(),d->qvel,D)+power);
      for(int j=0;j<D;j++){
        log.returned[j]=returned[j];maxTau=max(maxTau,abs(returned[j]));
        d->qfrc_applied[j]=log.input[j]+log.returned[j];
      }
      mj_step2(m,d);
      if(audio && n>=518400 && n<583680)grip.advance(m,d,tip[1],log,dt,n);
      V dv{},dp{};
      for(int j=0;j<D;j++)dv[j]=d->qvel[j]-log.vel[j];
      mj_mulM(m,d,dp.data(),dv.data());
      for(int j=0;j<D;j++){
        double rhs=d->qfrc_applied[j]+d->qfrc_passive[j]+d->qfrc_constraint[j]-d->qfrc_bias[j];
        log.impulseError=max(log.impulseError,abs(dp[j]-dt*rhs));
      }
      impulseError=max(impulseError,log.impulseError);
      powerError=max(powerError,log.powerError);
      if(n%ratio==0)fwrite(&log,sizeof(log),1,rows);
      for(int h=0;h<B;h++){
        const auto& e=log.hit[h];
        if(e.F>0.000001){
          double block[]={log.time,double(h),double(instrument[h]),e.F,e.x,e.u,e.y,e.w,
            e.wireF,e.wireCount,log.wrist[h],log.position[h][0],log.position[h][1],log.position[h][2],
            e.dotGap,e.energy};
          fwrite(block,sizeof(block),1,contacts);
        }
      }
    }
    for(int k=0;k<VOICES;k++)if(!held[k] && energy[k]>0.){
      auto a=inst[k].advance(0,0,0,0,0,0,false);
      if(!isfinite(a.energy)||a.energy>1000)throw runtime_error("unstable mode");
      energy[k]=a.energy;
      s.p[k][0]=a.L;s.p[k][1]=a.R;s.p[k][2]=a.wireFlow;
    }
    if(audio){
      static Microphone mic;
      mic.step(n,s.p,drive,audio);
    }
  }
};
int main(int argc,char** argv){
  if(argc!=9){cerr<<"need xml file, rate, omega, render\n";return 2;}
  int rate=atoi(argv[2]);double omega=atof(argv[3]);int ratio=rate/500;
  if(rate%500||rate<96000)return 2;
  const double dt=1./rate;
  char err[2048]={};
  auto m=mj_loadXML(argv[1],nullptr,err,2048);
  if(!m || m->nq!=Q || m->nv!=D){cerr<<err<<'\n';return 3;}
  m->opt.disableflags|=mjDSBL_CONTACT|mjDSBL_EULERDAMP;
  m->opt.integrator=mjINT_EULER;m->opt.timestep=dt;
  auto d=mj_makeData(m);
  ifstream in("mode.dat");
  Kit kit;kit.load(in,m,dt);
  kit.inst[1].hertz=atof(getenv("CONTACT_K"));kit.inst[1].loss=atof(getenv("CONTACT_LOSS"));
  kit.lift=atof(argv[5]);kit.hold=atof(argv[6]);kit.fade=atof(argv[7]);kit.kick=atof(argv[8]);
  vector<Frame> source(14000);
  ifstream input("concert.bin",ios::binary);
  input.read((char*)source.data(),sizeof(Frame)*source.size());
  if(!input||!in)return 2;
  FILE *rows=fopen("rows.bin","wb"),*hits=fopen("contacts.bin","wb");
  FILE *audio=atoi(argv[4])?fopen("sound.bin","wb"):nullptr;
  // The only writes to the generalized state come at t=0.
  mju_copy(d->qpos,source[0].pos,Q);mju_copy(d->qvel,source[0].vel,D);
  auto probes=fopen("modal.bin","wb");
  auto slow=fopen("slow.bin","wb");
  int begin=0;
  if(getenv("WARM")&&getenv("PILOT")){
    auto file=fopen("warm.bin","rb");
    fread(d->qpos,8,Q,file);fread(d->qvel,8,D,file);fclose(file);
    begin=545280;d->time=begin*dt;
  }
  for(int i=begin;i<28*rate;i++){
    if(getenv("PILOT") && i>=2.971*rate) return 0;
    if(i%(rate/60)==0){
        static auto angles=fopen("frames.bin","wb");
        fwrite(d->qpos,8,Q,angles);
    }
    if(i%(rate/60)==0)for(auto& voice:kit.inst){
        fwrite(voice.q.data(),8,M,probes);fwrite(voice.v.data(),8,M,probes);
    }
    if(i>=545280 && i<553920 && i%8==0){
        static auto view=fopen("modes.bin","wb");
        for(int j=0;j<2;++j)fwrite(kit.inst[j].q.data(),8,M,view);
    }
    if(i>=int(17.57*rate) && i<int(17.59*rate) && i%4==0){
        static auto air=fopen("air.bin","wb");
        fwrite(kit.inst[0].acc.data(),8,M,air);
    }
    if(i>=542400 && i<571200 && (i-542400)%8==0)
        fwrite(kit.inst[1].q.data(),8,M,slow);

    kit.sample(m,d,i,&source[i/ratio],rows,hits,audio,dt,ratio,omega);
    if((i+1)%(rate*2)==0){
      cout<<(i+1)/rate<<" s, accumulated contacts: "<<ftell(hits)/(16*sizeof(double))<<endl;
      fflush(rows);fflush(hits);
    }
  }
  if(abs(d->time-28.)>1e-6)throw runtime_error("simulation clock discontinuity");
  cout<<"lift starts "<<kit.triggers<<endl;
  ofstream checked("checks.txt");
  checked.precision(16);
  checked<<d->time<<" "<<kit.saturation<<" "<<kit.impulseError<<" "<<kit.powerError<<" "<<kit.maxTau<<endl;
  fclose(rows);fclose(hits);if(audio)fclose(audio);
  mj_deleteData(d);mj_deleteModel(m);
}
