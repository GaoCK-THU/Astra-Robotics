// SI units, Y up. Independent of the camera, source HUD and interior markers.
// CLI: cable boundary.txt raw.txt [subdivisions scale EI drag substeps [gravity [EA moving fixed bendDamping]]]
#include "PxPhysicsAPI.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace physx;
using std::vector;

struct Terminal { PxVec3 p, tangent; };
struct Drive { int reset; Terminal a,b; float travel[2]; };
struct Material {
    int subdivision;
    float scale, EI, drag;
    int substeps;
    float gravity=9.81f,EA=190.0f,moving=.30f,fixed=.18f,bendDamping=.00008f;
};
PxVec3 blend(const PxVec3& x, const PxVec3& y, float t) {return x + (y-x)*t;}
PxQuat along(const PxVec3& d) {
    const PxVec3 u=d.getNormalized();
    if (u.x < -0.99999f) return PxQuat(PxPi,PxVec3(0,1,0));
    return PxQuat(0,-u.z,u.y,1+u.x).getNormalized();
}
PxTransform interpolate(const Terminal& a,const Terminal& b,float t) {
    return PxTransform(blend(a.p,b.p,t),along(blend(a.tangent,b.tangent,t)));
}
static PxRigidDynamic* body(PxPhysics& px, PxScene& scene,const PxTransform& pose,float L=0) {
    auto* b=px.createRigidDynamic(pose);
    if (!b) throw std::runtime_error("rigid body creation failed");
    if (L == 0) {
        b->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
    } else {
        // Circular sections, linear density 43 g/m. The cable is in free space,
        // so the rigid bodies only need inertia and joint frames, no mesh.
        float r=.0045f, m=.043f*L, transverse=m*(L*L+3*r*r)/12;
        b->setMass(m);
        b->setMassSpaceInertiaTensor(PxVec3(.5f*m*r*r,transverse,transverse));
        b->setMaxAngularVelocity(160);
        b->setSleepThreshold(0);
        b->setSolverIterationCounts(12,2);
    }
    scene.addActor(*b);
    return b;
}
static void run(PxPhysics& px, PxCpuDispatcher& cpu,const vector<Drive>& path,
                const float rest[9], Material config,std::ostream& out) {
    if (config.subdivision<1 || config.subdivision>8 || config.substeps<1 ||
        config.scale<=0 || config.EI<=0 || config.drag<0) throw std::runtime_error("invalid settings");
    auto desc=PxSceneDesc(px.getTolerancesScale());
    desc.gravity=PxVec3(0,-config.gravity,0);
    desc.cpuDispatcher=&cpu;
    desc.filterShader=PxDefaultSimulationFilterShader;
    desc.solverType=PxSolverType::eTGS;
    auto* scene=px.createScene(desc);
    if (!scene) throw std::runtime_error("scene creation failed");
    const int n=9*config.subdivision;
    vector<float> length(n+2,0);
    for (int j=1;j<=n;j++) length[j]=config.scale*rest[(j-1)/config.subdivision]/config.subdivision;
    vector<PxRigidDynamic*> links(n+2,nullptr);
    vector<PxD6Joint*> joints;
    auto reset=[&]() {
        for (auto* j:joints) j->release();
        joints.clear();
        for (auto*& l:links) {if (l) l->release(); l=nullptr;}
    };
    for (size_t i=0;i<path.size();i++) {
        const auto& d=path[i];
        if (d.reset) {
            reset();
            links[0]=body(px,*scene,interpolate(d.a,d.a,0));
            links[n+1]=body(px,*scene,interpolate(d.b,d.b,0));
            // Cubic initial guess determined entirely by terminal states.
            auto arc=[&](float t){
                float u=1-t;
                return blend(d.a.p,d.b.p,t*t*(3-2*t))
                       + (d.a.tangent*u-d.b.tangent*t)*(0.49f*u*t);
            };
            for (int j=1;j<=n;j++) {
                PxVec3 p=arc(float(j-1)/n), q=arc(float(j)/n);
                auto* link=body(px,*scene,PxTransform((p+q)*.5f,along(q-p)),length[j]);
                link->setLinearDamping(config.drag);
                link->setAngularDamping(2*config.drag+1);
                links[j]=link;
            }
            for (int j=0;j<=n;j++) {
                auto* joint=PxD6JointCreate(px,links[j],PxTransform(PxVec3(length[j]/2,0,0)),
                    links[j+1],PxTransform(PxVec3(-length[j+1]/2,0,0)));
                if (!joint) throw std::runtime_error("D6 joint creation failed");
                joints.push_back(joint);
                // Six independent freedoms. Three compliant linear drives allow
                // stretch and shear, two bending axes resist a change in tangent,
                // and axial spin remains free for a circular cable.
                for (int a=0;a<6;a++) joint->setMotion(PxD6Axis::Enum(a),PxD6Motion::eFREE);
                float h=(length[j]+length[j+1])*.5f;
                float k=j==0?config.moving:(j==n?config.fixed:config.EI/h);
                for (int a=0;a<3;a++) joint->setDrive(PxD6Drive::Enum(a),PxD6JointDrive(config.EA/h,.85f,PX_MAX_F32));
                joint->setDrive(PxD6Drive::eSWING,PxD6JointDrive(k,config.bendDamping,PX_MAX_F32));
            }
        }
        auto& prev=path[d.reset?i:i-1];
        const int steps=config.substeps*(d.reset?20:1);
        const float dt=.04f/config.substeps;
        for (int s=1;s<=steps;s++) {
            float f=float(s)/steps;
            links[0]->setKinematicTarget(interpolate(prev.a,d.a,f));
            links[n+1]->setKinematicTarget(interpolate(prev.b,d.b,f));
            // Axial actuator targets at the two compliant sleeves, in metres.
            for (int side=0;side<2;side++) {
                float travel=prev.travel[side]+f*(d.travel[side]-prev.travel[side]);
                joints[side?n:0]->setDrivePosition(PxTransform(PxVec3(travel,0,0)));
            }
            scene->simulate(dt);
            if (!scene->fetchResults(true)) throw std::runtime_error("integration failed");
        }
        // A marker sits at the midpoint of the two compliant joint anchors.
        for (int m=0;m<=9;m++) {
            int j=m*config.subdivision;
            PxVec3 p=links[j]->getGlobalPose().transform(PxVec3(length[j]/2,0,0));
            PxVec3 q=links[j+1]->getGlobalPose().transform(PxVec3(-length[j+1]/2,0,0));
            PxVec3 x=m==0?d.a.p:(m==9?d.b.p:(p+q)*.5f);
            if (!x.isFinite() || x.magnitude()>3) throw std::runtime_error("diverged");
            out<<x.x<<' '<<x.y<<' '<<x.z<<(m==9?'\n':' ');
        }
    }
    reset();
    scene->release();
}
int main(int argc,char** argv) try {
    if (argc!=3 && argc!=8 && argc!=9 && argc!=13) throw std::runtime_error("usage: cable boundary.txt raw.txt [subdivisions scale EI drag substeps [gravity [EA moving fixed bendDamping]]]");
    std::ifstream in(argv[1]);
    std::ofstream out(argv[2]);
    float rest[9];
    for (auto& v:rest) if (!(in>>v) || !(v>0)) throw std::runtime_error("invalid rest lengths");
    vector<Drive> path;
    Drive d;
    while (in>>d.reset) {
        for (auto* x:{&d.a.p,&d.b.p,&d.a.tangent,&d.b.tangent})
            if (!(in>>x->x>>x->y>>x->z) || !x->isFinite()) throw std::runtime_error("invalid drive input");
        if (!(in>>d.travel[0]>>d.travel[1]) || std::abs(d.travel[0])>.01001f || std::abs(d.travel[1])>.01001f) throw std::runtime_error("bad sleeve travel");
        path.push_back(d);
    }
    if (!in.eof() || path.empty() || !path[0].reset || !out) throw std::runtime_error("invalid I/O");
    Material config{1,1,.0012f,3,10};
    if (argc>=8) config={std::stoi(argv[3]),std::stof(argv[4]),std::stof(argv[5]),std::stof(argv[6]),std::stoi(argv[7])};
    if (argc>=9) config.gravity=std::stof(argv[8]);
    if (argc==13) {
      config.EA=std::stof(argv[9]);
      config.moving=std::stof(argv[10]);
      config.fixed=std::stof(argv[11]);
      config.bendDamping=std::stof(argv[12]);
    }
    PxDefaultAllocator alloc;
    PxDefaultErrorCallback errors;
    auto* foundation=PxCreateFoundation(PX_PHYSICS_VERSION,alloc,errors);
    if (!foundation) throw std::runtime_error("foundation creation failed");
    auto* px=PxCreatePhysics(PX_PHYSICS_VERSION,*foundation,PxTolerancesScale());
    if (!px || !PxInitExtensions(*px,nullptr)) throw std::runtime_error("physics initialization failed");
    auto* cpu=PxDefaultCpuDispatcherCreate(0);
    if (!cpu) throw std::runtime_error("dispatcher creation failed");
    out<<std::setprecision(9);
    run(*px,*cpu,path,rest,config,out);
    out.close();
    if (!out) throw std::runtime_error("failed to save results");
    cpu->release();
    PxCloseExtensions();
    px->release();
    foundation->release();
    std::cout<<"PhysX "<<PX_PHYSICS_VERSION_MAJOR<<"."<<PX_PHYSICS_VERSION_MINOR<<"."<<PX_PHYSICS_VERSION_BUGFIX
             <<" CPU: "<<path.size()<<" frames, "<<config.subdivision*9<<" links, "<<config.substeps<<" substeps\n";
    return 0;
} catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
