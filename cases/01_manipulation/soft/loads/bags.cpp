// Standalone PhysX 5 CPU replay. SI units, Y up. No pose resets or height clamps.
#include "PxPhysicsAPI.h"
#include "extensions/PxDefaultAllocator.h"
#include "extensions/PxDefaultCpuDispatcher.h"
#include "extensions/PxDefaultErrorCallback.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace physx;
using V = PxVec3;
using Q = PxQuat;
using X = PxTransform;

struct Command { int frame; V p; float angle, gap; };
struct Config {
    int hz = 1440;
    float restitution = .441f, seamAngle = .338f, seamHeight = .0191f;
    double releaseVial = 273.575, releaseNut = 2607.67, shotRate = 1.;
};
static PxFilterFlags filter(PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes,
                            PxFilterData, PxPairFlags& flags, const void*, PxU32) {
    flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_TOUCH_FOUND
          | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    return PxFilterFlag::eDEFAULT;
}
struct Contacts final : PxSimulationEventCallback {
    PxActor* floor = nullptr;
    PxActor* lip[2]{};
    float bottom, mouth, other, separation;
    void reset() { bottom = mouth = other = separation = 0; }
    void onContact(const PxContactPairHeader& h, const PxContactPair* pairs, PxU32 n) override {
        auto includes = [&](PxActor* a){ return h.actors[0] == a || h.actors[1] == a; };
        float& impulse = includes(floor) ? bottom :
                          includes(lip[0]) || includes(lip[1]) ? mouth : other;
        PxContactPairPoint pts[64];
        for (PxU32 i = 0; i < n; ++i) {
            const PxU32 num = pairs[i].extractContacts(pts, 64);
            for (PxU32 j = 0; j < num; ++j) {
                impulse += pts[j].impulse.magnitude();
                separation = std::min(separation, pts[j].separation);
            }
        }
    }
    void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
    void onWake(PxActor**, PxU32) override {}
    void onSleep(PxActor**, PxU32) override {}
    void onTrigger(PxTriggerPair*, PxU32) override {}
    void onAdvance(const PxRigidBody* const*, const X*, PxU32) override {}
};
static void attach(PxPhysics& p, PxRigidActor& a, PxMaterial& m, const PxGeometry& shape) {
    PxShape* s = p.createShape(shape, m, true);
    if (!s) throw std::runtime_error("shape creation failed");
    s->setRestOffset(0);
    s->setContactOffset(.00012f);
    if (!a.attachShape(*s)) throw std::runtime_error("shape attach failed");
    s->release();
}
// Outer support envelopes. The nut hole cannot be reached by planar contacts.
static void hull(PxPhysics& p, PxRigidActor& a, PxMaterial& m, bool vial) {
    std::vector<V> points;
    if (vial) {
        for (V ring : {V(.01685f,-.036f,0), V(.018f,-.021f,0),
                       V(.018f,.011f,0), V(.0155f,.040f,0)}) {
            for (int j = 0; j < 16; ++j) {
                const float t = PxTwoPi*j/16;
                points.emplace_back(ring.x*std::cos(t), ring.y, ring.x*std::sin(t));
            }
        }
    } else {
        for (float z : {-.005f, .005f}) for (int j = 0; j < 6; ++j) {
            const float t = PxTwoPi*j/6;
            points.emplace_back(.016f*std::cos(t),.016f*std::sin(t),z);
        }
    }
    PxConvexMeshDesc d;
    d.points.count = PxU32(points.size());
    d.points.stride = sizeof(V);
    d.points.data = points.data();
    d.flags = PxConvexFlag::eCOMPUTE_CONVEX;
    PxCookingParams params(p.getTolerancesScale());
    auto* mesh = PxCreateConvexMesh(params, d, p.getPhysicsInsertionCallback());
    if (!mesh) throw std::runtime_error("convex hull failed");
    attach(p, a, m, PxConvexMeshGeometry(mesh));
    mesh->release();
    if (vial) {
        // A flat support patch inscribed in the 16.85 mm circular foot.
        // This gives the box liner a stable four-point manifold.
        auto* base = p.createShape(PxBoxGeometry(.0119f,.001f,.0119f),m,true);
        base->setLocalPose(X(V(0,-.037f,0)));
        base->setContactOffset(.00012f);
        a.attachShape(*base);
        base->release();
    }
}
static V limit(V a, float bound) {
    float len = a.magnitude();
    return len > bound ? a * (bound / len) : a;
}
// Each soft pad bears on a knurled cap, 33 mm above the body origin.
// The two normal forces come from the actual tool clearance. A Coulomb
// bound limits tangential traction and the torsional moment of the patch.
static float ramp(double f, double a, double b) {
    float x=std::max(0.f,std::min(1.f,float((f-a)/(b-a))));
    return x*x*(3.f-2.f*x);
}
static float aperture(double f, double release) {
    const float shut = std::getenv("NO_PINCH") ? .0235f : .01540f;
    return .0235f + (shut-.0235f)*ramp(f,192,195)
         + (.0186f-shut)*ramp(f,release-.24,release+.84);
}
struct Grip {
    float half=.0235f, neg=0, pos=0, shear=0, slip=0;
    bool held() const {return neg>0 && pos>0;}
};
static Grip pinch(PxRigidDynamic& load, const V& base, float angle,
                  V vbase, V omega, float half) {
    Grip state; state.half=half;
    X pose=load.getGlobalPose();
    const Q goal(angle,V(0,0,1));
    const V r=pose.q.rotate(V(0,.033f,0)), arm=goal.rotate(V(0,.033f,0));
    const V delta=base+arm-(pose.p+r);
    const V vel=vbase+omega.cross(arm)-load.getLinearVelocity()-load.getAngularVelocity().cross(r);
    V tangent(delta.x,delta.y,0);
    state.slip=tangent.magnitude();
    if(state.slip>.008f || std::abs(delta.z)>.004f) return state;
    const float depth=.0158f-half;
    const float k=11800.f;
    // A pad can push but cannot pull. Clearance > 0 means zero normal load.
    if(depth+delta.z>0) state.neg=std::max(0.f,k*(depth+delta.z)+4.f*vel.z);
    if(depth-delta.z>0) state.pos=std::max(0.f,k*(depth-delta.z)-4.f*vel.z);
    if(!(state.pos+state.neg>0)) return state;
    float capacity=.72f*2*std::min(state.neg,state.pos);
    V friction=limit(tangent*1400.f+V(vel.x,vel.y,0)*10.f,capacity);
    state.shear=friction.magnitude();
    V force=friction+V(0,0,state.neg-state.pos);
    Q dq=goal*pose.q.getConjugate();
    V rotation=V(dq.x,dq.y,dq.z)*(dq.w<0?-2.f:2.f);
    V elastic=rotation*.82f+(omega-load.getAngularVelocity())*.008f;
    // The resultant is applied at the grip, not at the centre of mass.
    load.addForce(force);
    load.addTorque(r.cross(force)+limit(elastic,capacity*.0042f));
    return state;
}
static void simulate(const Config& c, PxPhysics& p, PxCpuDispatcher& cpu, bool vial,
                     const std::vector<Command>& input, std::ostream& out) {
    Contacts hit;
    PxSceneDesc d(p.getTolerancesScale());
    d.gravity = V(0,-9.81f,0);
    d.cpuDispatcher = &cpu;
    d.filterShader = filter;
    d.simulationEventCallback = &hit;
    d.solverType = PxSolverType::ePGS;
    d.bounceThresholdVelocity = vial ? .36f : .12f;
    auto* scene = p.createScene(d);
    if (!scene) throw std::runtime_error("scene creation failed");
    auto* material = p.createMaterial(vial ? .24f : .78f, vial ? .18f : .60f, vial ? c.restitution : .035f);
    std::vector<PxRigidStatic*> statics;
    auto box = [&](X pose, V half) {
        auto* a = p.createRigidStatic(pose);
        attach(p,*a,*material,PxBoxGeometry(half));
        scene->addActor(*a);
        statics.push_back(a);
        return a;
    };
    if (vial) {
        box(X(V(-.157f, .00325f, -.2098f)), V(.049f,.00325f,.049f));
        hit.floor = box(X(V(0,.028f,0)), V(.198f,.006f,.077f));
    } else {
        // A folded seam with a finite incline lets the arriving hexagon rock
        // onto its lower edge. Its final rotation is determined by contacts.
        Q slope(c.seamAngle, V(1,0,0));
        hit.floor = box(X(V(0,c.seamHeight,0)+slope.rotate(V(0,-.003f,0)),slope),
                        V(.109f,.003f,.014f));
        for(int s : {-1,1}) box(X(V(0,.042f,s*.014f)),V(.109f,.025f,.001f));
    }
    // Only the short portion of each rail straddling the insertion is needed.
    auto lipPose = [&](int side, float gap) {
        return X(V(vial ? -.058f : .0184f, vial ? .278f : .193f,
                   (side ? 1.f : -1.f) * (gap + .002f)));
    };
    PxRigidDynamic* lips[2];
    for(int j : {0,1}) {
        lips[j] = p.createRigidDynamic(lipPose(j,input[0].gap));
        hit.lip[j] = lips[j];
        attach(p,*lips[j],*material,PxBoxGeometry(.036f,.0035f,.002f));
        lips[j]->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
        scene->addActor(*lips[j]);
    }
    float mass = vial ? .049f : .024f;
    auto* body = p.createRigidDynamic(X(vial ? V(-.157f,.0445f,-.2098f) : input[0].p-V(0,mass*9.81f/480.f,0)));
    hull(p,*body,*material,vial);
    body->setMass(mass);
    // Solid cylinder and annular prism inertia estimates about the local origin.
    float r2 = vial ? .017f*.017f : .015f*.015f+.006f*.006f;
    float length = vial ? .078f : .010f;
    float axial = .5f*mass*r2, transverse = mass*(3*r2+length*length)/12;
    body->setMassSpaceInertiaTensor(vial ? V(transverse,axial,transverse)
                                         : V(transverse,transverse,axial));
    body->setAngularDamping(vial ? 32.f : 1.5f);
    body->setLinearDamping(0);
    body->setSolverIterationCounts(12,24);
    body->setSleepThreshold(1.e-6f);
    scene->addActor(*body);
    hit.reset();
    const float dt = 1.f/c.hz;
    const double release = vial ? c.releaseVial : c.releaseNut;
    Grip contact;
    int elapsed = 0;
    auto record = [&](double f) {
        X a = body->getGlobalPose();
        V v = body->getLinearVelocity(), w = body->getAngularVelocity();
        if (!a.isValid() || !v.isFinite() || !w.isFinite()) throw std::runtime_error("invalid pose");
        out << (vial?1:9) << ',' << f << ',' << double(elapsed)/c.hz << ','
            << a.p.x << ',' << a.p.y << ',' << a.p.z << ','
            << a.q.x << ',' << a.q.y << ',' << a.q.z << ',' << a.q.w << ','
            << v.x << ',' << v.y << ',' << v.z << ','
            << w.x << ',' << w.y << ',' << w.z << ','
            << hit.bottom << ',' << hit.mouth << ',' << hit.other << ','
            << hit.separation << ',' << int(vial?contact.held():f < release) << ',' << int(body->isSleeping())
            << ',' << contact.half << ',' << contact.neg << ',' << contact.pos << ',' << contact.shear << ',' << contact.slip << '\n';
    };
    record(input.front().frame);
    for(size_t i = 1; i < input.size(); ++i) {
        auto& a = input[i-1]; auto& b = input[i];
        if (b.frame != a.frame+1) throw std::runtime_error("missing drive frame");
        double rate = 1.;
        int steps = int(std::lround(rate*c.hz/30.));
        V targetSpeed = (b.p-a.p)/(dt*steps);
        V targetOmega(0,0,(b.angle-a.angle)/(dt*steps));
        for(int j=1; j<=steps; ++j) {
            double f = a.frame + double(j)/steps;
            float u = float(j)/steps;
            float gap = a.gap + (b.gap-a.gap)*u;
            if (b.gap != a.gap) for (int side : {0,1})
                lips[side]->setKinematicTarget(lipPose(side,gap));
            // A finite impedance gripper. Once released, only gravity, damping
            // and the rigid contacts act on the load.
            if(vial){
                // Cubic Hermite interpolation retains all actuator samples
                // and eliminates the speed jumps of piecewise linear motion.
                const auto& prev=input[i>1?i-2:0];
                const auto& next=input[std::min(i+1,input.size()-1)];
                const V m0=(b.p-prev.p)*.5f, m1=(next.p-a.p)*.5f;
                float t=u-1.f/steps;
                V target=a.p+(b.p-a.p)*(t*t*(3-2*t))+m0*(t*(1-t)*(1-t))+m1*(t*t*(t-1));
                V speed=((b.p-a.p)*(6*t*(1-t))+m0*(1-4*t+3*t*t)+m1*(3*t*t-2*t))/(dt*steps);
                contact=pinch(*body,target,a.angle+(b.angle-a.angle)*t,speed,targetOmega,aperture(f,release));
            }else if (a.frame + (j-.5)/steps < release) {
                X pose = body->getGlobalPose();
                V err = (a.p+(b.p-a.p)*(u-1.f/steps))-pose.p;
                V force = err*480.f+(targetSpeed-body->getLinearVelocity())*6.9f;
                body->addForce(limit(force,3.f));
                Q goal(a.angle+(b.angle-a.angle)*(u-1.f/steps),V(0,0,1));
                Q dq = goal*pose.q.getConjugate();
                V angularErr = V(dq.x,dq.y,dq.z)*(dq.w < 0 ? -2.f : 2.f);
                V alpha = angularErr*10000.f+(targetOmega-body->getAngularVelocity())*176.f;
                body->addTorque(limit(alpha,2000.f),PxForceMode::eACCELERATION);
            }
            hit.reset();
            scene->simulate(dt);
            if (!scene->fetchResults(true)) throw std::runtime_error("simulate failed");
            ++elapsed;
            record(f);
        }
    }
    body->release();
    for(auto* lip : lips) lip->release();
    for(auto* a : statics) a->release();
    scene->release();
    material->release();
}
int main(int argc, char** argv) try {
    if (argc<3 || argc>10) {
        std::cerr<<"bags drive.txt trace.csv [Hz [vial_e [seam_rad [seam_m [vial_rate [release1 [release9]]]]]]]\n";
        return 2;
    }
    Config c;
    if (argc>=4) c.hz = std::stoi(argv[3]);
    if (argc>=5) c.restitution = std::stof(argv[4]);
    if (argc>=6) c.seamAngle = std::stof(argv[5]);
    if (argc>=7) c.seamHeight = std::stof(argv[6]);
    if(argc>=8 && std::stod(argv[7])!=1.) throw std::runtime_error("fixed clock only");
    if (argc>=9) c.releaseVial = std::stod(argv[8]);
    if (argc>=10) c.releaseNut = std::stod(argv[9]);
    if (c.hz<360 || c.hz%30 || !(c.shotRate>=.5 && c.shotRate<=3) ||
        !(c.restitution>=0 && c.restitution<1)) throw std::runtime_error("invalid parameters");
    std::ifstream in(argv[1]);
    std::ofstream out(argv[2]);
    if (!in || !out) throw std::runtime_error("file open failed");
    std::vector<Command> bag, seal;
    Command a; int n;
    while(in >> n >> a.frame >> a.p.x >> a.p.y >> a.p.z >> a.angle >> a.gap) {
        if ((n!=1 && n!=9) || !a.p.isFinite() || !(a.gap>0)) throw std::runtime_error("drive data");
        (n==1 ? bag : seal).push_back(a);
    }
    if (bag.size()!=523 || seal.size()!=278 || !in.eof()) throw std::runtime_error("drive length");
    PxDefaultAllocator alloc; PxDefaultErrorCallback errors;
    auto* foundation = PxCreateFoundation(PX_PHYSICS_VERSION,alloc,errors);
    if (!foundation) throw std::runtime_error("foundation creation failed");
    PxTolerancesScale scale; scale.length = .1f; scale.speed = 1.f;
    auto* physics = PxCreatePhysics(PX_PHYSICS_VERSION,*foundation,scale);
    auto* cpu = PxDefaultCpuDispatcherCreate(1);
    if (!physics || !cpu) throw std::runtime_error("physics init failed");
    std::cout << "PhysX " << PX_PHYSICS_VERSION_MAJOR << "." << PX_PHYSICS_VERSION_MINOR
              << "." << PX_PHYSICS_VERSION_BUGFIX << " CPU PGS " << c.hz << " Hz\n";
    out << "id,frame,sim_s,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,floor_Ns,lip_Ns,other_Ns,min_sep_m,held,sleep,pad_half_m,normal_minus_N,normal_plus_N,shear_N,offset_m\n"
        << std::setprecision(12);
    simulate(c,*physics,*cpu,true,bag,out);
    simulate(c,*physics,*cpu,false,seal,out);
    cpu->release(); physics->release(); foundation->release();
    return out.good() ? 0 : 1;
} catch(const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
