// Pouring with PhysX 5.6.1 GPU PBD. Input is the commanded servo pose
// of the bottle lip. There is no mass/velocity injection and no flux target.
#include "PxPhysicsAPI.h"
#include "extensions/PxCudaHelpersExt.h"
#include "extensions/PxParticleExt.h"
#include <vector>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <chrono>
using namespace physx;
using std::vector;
constexpr float S=10.f;  // length = 1 decimetre, time = 1 s, mass = 1 kg
struct Pose {float x,y,z,s,c;
 PxTransform transform()const{return PxTransform(PxVec3(x,y,z)*S,PxQuat(-atan2f(s,c),PxVec3(0,0,1)));}};
static float param(const char* name,float fallback){return getenv(name)?atof(getenv(name)):fallback;}
int main(int argc,char** argv){
 if(argc<3)return 2;
 setvbuf(stdout,0,_IOLBF,0);
 const int n=param("N",48000),hz=param("HZ",600),iters=param("IT",5),sides=param("SIDES",32);
 if(hz%30||hz<30||n<1000)return 2;
 const auto start=std::chrono::steady_clock::now();
 float dx=cbrtf(.000345f/n)*S*param("DX",1.f),mouth=param("MOUTH",12)*.001f;
 vector<Pose> drive(877*(hz/30));FILE* f=fopen(argv[1],"rb");if(!f||fread(drive.data(),sizeof(Pose),drive.size(),f)!=drive.size())return 3;fclose(f);
 PxDefaultAllocator allocator;PxDefaultErrorCallback errors;
 auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,allocator,errors);
 auto* physics=PxCreatePhysics(PX_PHYSICS_VERSION,*foundation,PxTolerancesScale());
 PxCudaContextManagerDesc cd;
 auto* cm=PxCreateCudaContextManager(*foundation,cd,PxGetProfilerCallback());
 if(!cm||!cm->contextIsValid()){fprintf(stderr,"No valid PhysX GPU context\n");return 4;}
 printf("%s  particles %d hz %d iters %d dx_mm %.6f\n",cm->getDeviceName(),n,hz,iters,dx*1000/S);
 auto* dispatcher=PxDefaultCpuDispatcherCreate(2);
 PxSceneDesc sd(physics->getTolerancesScale());
 sd.gravity=PxVec3(0,-9.81f*S,0);
 sd.cpuDispatcher=dispatcher;sd.filterShader=PxDefaultSimulationFilterShader;
 sd.cudaContextManager=cm;sd.flags|=PxSceneFlag::eENABLE_GPU_DYNAMICS;
 sd.flags|=PxSceneFlag::eENABLE_PCM;
 sd.broadPhaseType=PxBroadPhaseType::eGPU;sd.solverType=PxSolverType::eTGS;
 // Only this liquid and two rigid actors occupy the scene.
 auto& gpu=sd.gpuDynamicsConfig;
 gpu.maxDeformableVolumeContacts=gpu.maxDeformableSurfaceContacts=2048;
 gpu.maxRigidPatchCount=8192;gpu.maxRigidContactCount=32768;
 gpu.maxParticleContacts=524288;gpu.collisionStackSize=16*1024*1024;
 PxScene* scene=physics->createScene(sd);
 if(!scene||!scene->getCudaContextManager())return 5;
 auto* glass=physics->createMaterial(.05f,.04f,.01f);
 auto* bottle=physics->createRigidDynamic(drive[0].transform());
 bottle->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
 auto* cup=physics->createRigidStatic(PxTransform(PxVec3(.111f*S,0,0)));
 auto box=[&](PxRigidActor* body,PxVec3 half,PxVec3 centre,PxQuat q=PxQuat(PxIdentity)){
   auto* shape=PxRigidActorExt::createExclusiveShape(*body,PxBoxGeometry(half*S),*glass);
   shape->setLocalPose(PxTransform(centre*S,q));shape->setContactOffset(.00035f*S);
 };
 // Each wall facet lies tangent to the measured inner surface. The wall
 // has a positive thickness and an open top, including at the bottle lip.
 auto band=[&](PxRigidActor* body,float y0,float r0,float y1,float r1,float th){
  float a=atan2f(r1-r0,y1-y0),h=hypotf(y1-y0,r1-r0);
  for(int k=0;k<sides;k++){
   PxQuat rot(PxTwoPi*k/sides,PxVec3(0,1,0)),tilt(-a,PxVec3(0,0,1));
   PxVec3 c=PxVec3(.5f*(r0+r1),.5f*(y0+y1),0)+tilt.rotate(PxVec3(th*.5f,0,0));
   box(body,{th*.5f,h*.5f+.00006f,(std::max(r0,r1)+th)*tanf(PxPi/sides)},rot.rotate(c),rot*tilt);
  }
 };
 const float yy[]={-.172f,-.165f,-.127f,-.077f,-.050f,-.039f,-.029f,-.019f,0};
 const float rr[]={.031f,.034f,.032f,.034f,.036f,.034f,.027f,mouth,mouth};
 for(int j=0;j<8;j++)band(bottle,yy[j],rr[j],yy[j+1],rr[j+1],.002f);
 box(bottle,{.032f,.002f,.032f},{0,-.174f,0});
 band(cup,.012f,.042f,.087f,.042f,.002f);
 const float floor=param("FLOOR",.01825f);
 box(cup,{.043f,.5f*floor,.043f},{0,.5f*floor,0});
 box(cup,{4.f,.01f,4.f},{0,-.01f,0});
 scene->addActor(*cup);scene->addActor(*bottle);
 auto* mat=physics->createPBDMaterial(param("FRIC",.028),param("DAMP",.015),param("ADH",0),
    param("VISC",.5),param("VORT",.5),param("TENS",.32),param("COH",80.),0,0);
 auto* ps=physics->createPBDParticleSystem(*cm,96);
 const float rest=dx*param("REST",.53);
 ps->setRestOffset(rest);ps->setContactOffset(dx*1.10f);
 ps->setParticleContactOffset(dx/.6f*.5f);ps->setSolidRestOffset(dx/.6f*.5f);ps->setFluidRestOffset(dx*.5f);
 ps->setParticleFlag(PxParticleFlag::eENABLE_SPECULATIVE_CCD,true);
 ps->setMaxVelocity(2.95f*S);ps->setMaxDepenetrationVelocity(1.8f*S);
 ps->setSolverIterationCounts(iters,1);scene->addActor(*ps);
 PxU32 phaseID=ps->createPhase(mat,PxParticlePhaseFlags(PxParticlePhaseFlag::eParticlePhaseFluid|PxParticlePhaseFlag::eParticlePhaseSelfCollide));
 auto* phases=PX_EXT_PINNED_MEMORY_ALLOC(PxU32,*cm,n);
 auto* pos=PX_EXT_PINNED_MEMORY_ALLOC(PxVec4,*cm,n);
 auto* vel=PX_EXT_PINNED_MEMORY_ALLOC(PxVec4,*cm,n);
 int count=0;const float delta=dx/S;
 for(float y=yy[0]+rest/S;y<-.019f&&count<n;y+=delta){
  int j=1;while(yy[j]<y)j++;float r=rr[j-1]+(rr[j]-rr[j-1])*(y-yy[j-1])/(yy[j]-yy[j-1])-rest/S;
  int bound=ceilf(r/delta);
  for(int x=-bound;x<=bound&&count<n;x++)for(int z=-bound;z<=bound&&count<n;z++){
   if((x*x+z*z)*delta*delta>r*r)continue;
   pos[count]=PxVec4(drive[0].transform().transform(PxVec3(x*delta,y,z*delta)*S),float(n)/.345f);
   vel[count]=PxVec4(0.f);phases[count++]=phaseID;
  }
 }
 if(count!=n)return 6;
 ExtGpu::PxParticleBufferDesc desc;desc.maxParticles=desc.numActiveParticles=n;
 desc.positions=pos;desc.velocities=vel;desc.phases=phases;
 auto* buf=ExtGpu::PxCreateAndPopulateParticleBuffer(desc,cm);ps->addParticleBuffer(buf);
 FILE* out=fopen(argv[2],"wb");if(!out)return 7;
 vector<PxVec3> p(n);
 for(int step=-hz/3;step<877*(hz/30);step++){
    auto pose=drive[std::max(0,step)].transform();
    bottle->setKinematicTarget(pose);
    scene->simulate(1.f/hz);scene->fetchResults(true);scene->fetchResultsParticleSystem();
    if(step<0||step%(hz/30))continue;
    pose=bottle->getGlobalPose();
    Ext::PxCudaHelpersExt::copyDToH(*cm,pos,buf->getPositionInvMasses(),n);
    int cupN=0,leak=0,inside=0;
    for(int i=0;i<n;i++){
      PxVec3 v=pos[i].getXYZ(); if(!v.isFinite())return 8;
      auto u=pose.transformInv(v)/S;p[i]=v/S;
      float x=p[i].x-.111f,y=p[i].y,z=p[i].z;
      if(y<-.0001f)leak++;
      if(y<.087f&&x*x+z*z<.042f*.042f&&y>floor)cupN++;
      if(u.y<0&&u.y>=-.172f&&u.x*u.x+u.z*u.z<.036f*.036f)inside++;
    }
    if(!getenv("TEST")&&fwrite(p.data(),sizeof(PxVec3),n,out)!=size_t(n))return 9;
    if(!getenv("TEST")){
       auto dir=pose.q.rotate(PxVec3(0,1,0));
       auto ctr=pose.p/S;
       Pose measured={ctr.x,ctr.y,ctr.z,dir.x,dir.y};
       if(fwrite(&measured,sizeof(Pose),1,out)!=1)return 10;
    }
    printf("%d %.5f %.5f %d\n",step/(hz/30)+523,345.f*cupN/n,345.f*inside/n,leak);
 }
 fclose(out);printf("seconds %.3f\n",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count());
 PX_EXT_PINNED_MEMORY_FREE(*cm,phases);PX_EXT_PINNED_MEMORY_FREE(*cm,pos);PX_EXT_PINNED_MEMORY_FREE(*cm,vel);
 ps->removeParticleBuffer(buf);buf->release();ps->release();bottle->release();cup->release();scene->release();dispatcher->release();
 physics->release();cm->release();foundation->release();
}
