// Two separate driven articulations collide in each peer's world.
// Same inputs and construction; only speculative simulation history differs.
// No Unity, inference, or transport is involved. --floating adds free bases and ground.
#include "PxwAPIs.h"
#include "PxwUndpwr.h"
#include "data/SmplHumanoidFixture.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <stdexcept>

using namespace physx;
using namespace pxw;
namespace {
using Snapshot = std::vector<PxU8>;
float dt = 1.0f/60;
constexpr int maxLinks = smpl_fixture::bodyCount;
int linkCount = 5;
bool humanoid=false, noSelfCollision=false;
float spacing=0.45f, approachSpeed=1.0f;
float humanoidFriction=0.0f;
bool trace=false;
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
struct ContactProbe : PxSimulationEventCallback {
    struct Point { int a,b,la,lb; PxVec3 p,n,impulse; float separation; };
    PxArticulationReducedCoordinate* arts[2]{};
    std::vector<Point> points;
    PxSimulationEventCallback* downstream=nullptr;
    bool contact=false;
    void onContact(const PxContactPairHeader& header,const PxContactPair* pairs,PxU32 count) override {
        auto a=header.actors[0]->is<PxArticulationLink>();
        auto b=header.actors[1]->is<PxArticulationLink>();
        if(a && b && &a->getArticulation()!=&b->getArticulation())
            for(PxU32 i=0;i<count;++i)
                contact |= bool(pairs[i].events & (PxPairFlag::eNOTIFY_TOUCH_FOUND|PxPairFlag::eNOTIFY_TOUCH_PERSISTS));
        if(trace) for(PxU32 i=0;i<count;++i) {
            PxContactPairPoint pts[64];
            auto n=pairs[i].extractContacts(pts,64);
            for(PxU32 j=0;j<n;++j) points.push_back({a ? (&a->getArticulation()==arts[0] ? 0:1):-1,
                b ? (&b->getArticulation()==arts[0] ? 0:1):-1,a ? int(a->getLinkIndex()):-1,
                b ? int(b->getLinkIndex()):-1,pts[j].position,pts[j].normal,pts[j].impulse,pts[j].separation});
        }
        if(downstream) downstream->onContact(header,pairs,count);
    }
    void onConstraintBreak(PxConstraintInfo* p,PxU32 n) override {if(downstream) downstream->onConstraintBreak(p,n);}
    void onWake(PxActor** p,PxU32 n) override {if(downstream) downstream->onWake(p,n);}
    void onSleep(PxActor** p,PxU32 n) override {if(downstream) downstream->onSleep(p,n);}
    void onTrigger(PxTriggerPair* p,PxU32 n) override {if(downstream) downstream->onTrigger(p,n);}
    void onAdvance(const PxRigidBody*const* p,const PxTransform* t,PxU32 n) override {if(downstream) downstream->onAdvance(p,t,n);}
};
struct World {
    PxwWorld* world = nullptr;
    PxArticulationReducedCoordinate* arts[2]{};
    PxArticulationLink* links[2][maxLinks]{};
    int firstContact = -1;
    int contactSteps = 0;
    ContactProbe probe;
    std::vector<float> before;
    Snapshot restored;
    ~World() { if(world) PxwWorldDestroy(world); }
    void build(bool tgs, bool pcm, bool floating) {
        PxwSceneDesc desc{};
        desc.gravity=humanoid ? PxVec3(0,0,-9.81f) : PxVec3(0,-9.81f,0);
        desc.flags=PxwSceneFlag::eENABLE_ENHANCED_DETERMINISM | PxwSceneFlag::eDISABLE_PVD;
        if(pcm) desc.flags |= PxwSceneFlag::eENABLE_PCM;
        desc.pruningStructureType=PxPruningStructureType::eDYNAMIC_AABB_TREE;
        desc.solverType=tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
        desc.broadPhaseType=-1;
        desc.bounceThresholdVelocity=0.2f;
        desc.frictionOffsetThreshold=0.04f;
        desc.ccdMaxPasses=1;
        world=PxwWorldCreate(&desc);
        require(world!=nullptr,"create world");
        auto scene=PxwWorldGetScene(world);
        probe.downstream=scene->getSimulationEventCallback();
        scene->setSimulationEventCallback(&probe);
        PxwWorldSetSleepParams(world,0,0,0);
        auto physics=GetGlobalPhysXWrapper().GetPhysics();
        auto material=physics->createMaterial(humanoid ? humanoidFriction:0.6f,humanoid ? humanoidFriction:0.5f,0);
        if(floating) {
            auto ground=physics->createRigidStatic(PxTransform(humanoid ? PxVec3(0,0,-0.5f):PxVec3(0,-0.5f,0)));
            auto groundMaterial=physics->createMaterial(1,1,0);
            auto shape=physics->createShape(humanoid ? PxBoxGeometry(20,20,0.5f):PxBoxGeometry(20,0.5f,20),
                humanoid ? *groundMaterial:*material,true);
            ground->attachShape(*shape); shape->release();
            groundMaterial->release();
            require(PxwWorldRegister(world,1,ground,PxwHandleKind::eRIGID_STATIC)==0,"register ground");
        }
        for(int a=0;a<2;++a) {
            auto art=arts[a]=physics->createArticulationReducedCoordinate();
            probe.arts[a]=art;
            art->setArticulationFlag(PxArticulationFlag::eFIX_BASE,!floating);
            art->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION,
                !humanoid || noSelfCollision || !smpl_fixture::selfCollision);
            art->setSolverIterationCounts(humanoid ? smpl_fixture::iterations:8,humanoid ? smpl_fixture::iterations:2);
            art->setSleepThreshold(0);
            if(humanoid) {
                buildHumanoid(a,*physics,*material);
                require(PxwWorldRegister(world,10+a,art,PxwHandleKind::eARTICULATION)==0,"register humanoid");
                continue;
            }
            for(int l=0;l<linkCount;++l) {
                auto link=links[a][l]=art->createLink(l ? links[a][l-1] : nullptr,
                    PxTransform(PxVec3(a ? 0.4f : -0.4f,2.5f-0.34f*l,0)));
                auto shape=physics->createShape(PxCapsuleGeometry(0.10f,0.12f),*material,true);
                shape->setLocalPose(PxTransform(PxQuat(PxHalfPi,PxVec3(0,0,1))));
                SetShapeSimulationFilterData(shape,7+a,0,0,0);
                link->attachShape(*shape); shape->release();
                PxRigidBodyExt::updateMassAndInertia(*link,500.0f);
                if(l) {
                    auto joint=link->getInboundJoint();
                    joint->setJointType(PxArticulationJointType::eSPHERICAL);
                    joint->setParentPose(PxTransform(PxVec3(0,-0.17f,0)));
                    joint->setChildPose(PxTransform(PxVec3(0,0.17f,0)));
                    for(auto axis : {PxArticulationAxis::eTWIST,PxArticulationAxis::eSWING1,PxArticulationAxis::eSWING2}) {
                        joint->setMotion(axis,PxArticulationMotion::eFREE);
                        joint->setDriveParams(axis,PxArticulationDrive(80,8,1000,PxArticulationDriveType::eFORCE));
                    }
                }
            }
            require(PxwWorldRegister(world,10+a,art,PxwHandleKind::eARTICULATION)==0,"register articulation");
        }
        material->release();
        PxwWorldCommitPending(world);
        if(floating) for(int a=0;a<2;++a)
            arts[a]->setRootLinearVelocity(PxVec3((a ? -1.0f : 1.0f)*(humanoid ? approachSpeed:0.35f),0,0));
        if(humanoid) for(auto art:arts) require(art->getDofs()==69,"humanoid must have 69 DOFs");
    }
    static PxVec3 vec(const float* p) { return PxVec3(p[0],p[1],p[2]); }
    static PxTransform pose(const float* p) { return PxTransform(vec(p),PxQuat(p[3],p[4],p[5],p[6]).getNormalized()); }
    void buildHumanoid(int a,PxPhysics& physics,PxMaterial& material) {
        for(int l=0;l<linkCount;++l) {
            const auto& desc=smpl_fixture::bodies[l];
            auto parent=desc.parent<0 ? nullptr:links[a][desc.parent];
            auto worldPose=parent ? parent->getGlobalPose()*pose(desc.pose)
                : PxTransform(PxVec3(a ? spacing:-spacing,0,0.98f),PxQuat(a ? PxPi:0,PxVec3(0,0,1)));
            auto link=links[a][l]=arts[a]->createLink(parent,worldPose);
            for(int s=0;s<desc.shapeCount;++s) {
                const auto& sd=smpl_fixture::shapes[desc.shapeStart+s];
                PxShape* shape=nullptr;
                if(sd.kind==0) shape=physics.createShape(PxBoxGeometry(vec(sd.size)),material,true);
                else if(sd.kind==1) shape=physics.createShape(PxCapsuleGeometry(sd.size[0],sd.size[1]),material,true);
                else shape=physics.createShape(PxSphereGeometry(sd.size[0]),material,true);
                require(shape!=nullptr,"create humanoid shape");
                shape->setLocalPose(pose(sd.pose));
                SetShapeSimulationFilterData(shape,7+a,0,0,0);
                link->attachShape(*shape); shape->release();
            }
            require(PxRigidBodyExt::setMassAndUpdateInertia(*link,desc.mass),"humanoid mass/inertia");
            link->setLinearDamping(desc.linearDamping); link->setAngularDamping(desc.angularDamping);
            if(parent) {
                auto joint=link->getInboundJoint();
                joint->setJointType(PxArticulationJointType::eSPHERICAL);
                joint->setParentPose(PxTransform(vec(desc.parentAnchor)));
                joint->setChildPose(PxTransform(vec(desc.childAnchor)));
                for(int axis=0;axis<3;++axis) {
                    auto dof=static_cast<PxArticulationAxis::Enum>(axis);
                    joint->setMotion(dof,static_cast<PxArticulationMotion::Enum>(desc.motion[axis]));
                    joint->setArmature(dof,desc.armature);
                    joint->setDriveParams(dof,PxArticulationDrive(desc.drives[axis][0],desc.drives[axis][1],
                        desc.drives[axis][2],static_cast<PxArticulationDriveType::Enum>(int(desc.drives[axis][3]))));
                }
            }
        }
    }
    Snapshot capture() {
        Snapshot result(PxwWorldStateSize(world));
        auto size=PxwWorldCaptureState(world,result.data(),(PxU32)result.size(),nullptr);
        require(size!=0,"capture"); result.resize(size); return result;
    }
    Snapshot tick(const Snapshot& start,int tickIndex,bool wrongPrediction=false) {
        require(PxwWorldRestoreState(world,start.data(),(PxU32)start.size())==0,"restore");
        for(int a=0;a<2;++a) for(int l=1;l<linkCount;++l) {
            auto joint=links[a][l]->getInboundJoint();
            const float sign=(a ? -1.0f : 1.0f)*(wrongPrediction ? -1.0f : 1.0f);
            if(humanoid) {
                const int policyTick=(tickIndex/4)*4;
                for(int axis=0;axis<3;++axis)
                    joint->setDriveTarget(static_cast<PxArticulationAxis::Enum>(axis),
                        sign*0.18f*PxSin(policyTick*0.025f+l*0.7f+axis),false);
                continue;
            }
            // Smooth, deterministic repeated approach/separation and tangential motion.
            joint->setDriveTarget(PxArticulationAxis::eSWING2,
                sign*(0.30f+0.25f*PxSin(tickIndex*0.035f)),false);
            joint->setDriveTarget(PxArticulationAxis::eSWING1,
                0.08f*PxSin(tickIndex*0.047f+l),false);
            joint->setDriveTarget(PxArticulationAxis::eTWIST,0,false);
        }
        probe.contact=false;
        probe.points.clear();
        if(trace) {
            restored=capture(); before.clear();
            for(auto& articulationLinks : links) for(int l=0;l<linkCount;++l) {
                auto link=articulationLinks[l];
                auto p=link->getGlobalPose(); auto v=link->getLinearVelocity(),w=link->getAngularVelocity();
                before.insert(before.end(),{p.p.x,p.p.y,p.p.z,p.q.x,p.q.y,p.q.z,p.q.w,v.x,v.y,v.z,w.x,w.y,w.z});
            }
        }
        PxwWorldStep(world,dt);
        if(probe.contact) { if(firstContact<0) firstContact=tickIndex; ++contactSteps; }
        return capture();
    }
};
void diagnose(World& a,World& b,const Snapshot& sa,const Snapshot& sb,int tick) {
    if(trace) {
        std::printf("PRE restoredSnapshotsEqual=%d linkStateEqual=%d contactsA=%zu contactsB=%zu\n",
            a.restored==b.restored,a.before==b.before,a.probe.points.size(),b.probe.points.size());
        for(size_t i=0;i<a.before.size();++i) if(a.before[i]!=b.before[i])
            std::printf("PRE link=%zu field=%zu a=%a b=%a\n",i/13,i%13,a.before[i],b.before[i]);
        for(auto world : {&a,&b}) for(auto& c:world->probe.points)
            std::printf("CONTACT peer=%c pair=%d:%d/%d:%d p=%a,%a,%a n=%a,%a,%a sep=%a impulse=%a,%a,%a\n",
                world==&a?'A':'B',c.a,c.la,c.b,c.lb,c.p.x,c.p.y,c.p.z,c.n.x,c.n.y,c.n.z,c.separation,
                c.impulse.x,c.impulse.y,c.impulse.z);
    }
    size_t offset=0;
    while(offset<sa.size() && offset<sb.size() && sa[offset]==sb[offset]) ++offset;
    float position=0,velocity=0;
    int worstArt=-1,worstLink=-1;
    for(int art=0;art<2;++art) for(int l=0;l<linkCount;++l) {
        float error=(a.links[art][l]->getGlobalPose().p-b.links[art][l]->getGlobalPose().p).magnitude();
        if(error>position) {position=error;worstArt=art;worstLink=l;}
        velocity=PxMax(velocity,(a.links[art][l]->getLinearVelocity()-b.links[art][l]->getLinearVelocity()).magnitude());
    }
    std::printf("DESYNC tick=%d firstByte=%zu hashA=%llu hashB=%llu maxPosition=%g art=%d link=%d maxVelocity=%g\n",
        tick,offset,(unsigned long long)PxwHashBuffer(sa.data(),(PxU32)sa.size()),
        (unsigned long long)PxwHashBuffer(sb.data(),(PxU32)sb.size()),position,worstArt,worstLink,velocity);
    if(humanoid && worstLink>=0) std::printf("BODY %s\n",smpl_fixture::bodies[worstLink].name);
    if(humanoid) {
        int differences=0;
        for(int art=0;art<2;++art) for(int l=1;l<linkCount;++l) for(int axis=0;axis<3;++axis) {
            auto ja=a.links[art][l]->getInboundJoint(),jb=b.links[art][l]->getInboundJoint();
            auto dof=static_cast<PxArticulationAxis::Enum>(axis);
            float qa=ja->getJointPosition(dof),qb=jb->getJointPosition(dof);
            float va=ja->getJointVelocity(dof),vb=jb->getJointVelocity(dof);
            if((qa!=qb || va!=vb) && differences++<8)
                std::printf("JOINT art=%d body=%s axis=%d positionA=%a positionB=%a velocityA=%a velocityB=%a\n",
                    art,smpl_fixture::bodies[l].name,axis,qa,qb,va,vb);
        }
    }
}
bool run(bool tgs,bool pcm,bool floating,bool collision,bool wrongPrediction,int leadA,int leadB,int frames) {
    std::printf("CASE solver=%s pcm=%d floating=%d collision=%d wrongPrediction=%d leadA=%d leadB=%d frames=%d dt=%g\n",
        tgs?"TGS":"PGS",pcm,floating,collision,wrongPrediction,leadA,leadB,frames,dt);
    SetGroupCollisionFlag(7,8,collision);
    if(humanoid) std::printf("HUMANOID bodies=24 dofs=69 selfCollision=%d iterations=%d spacing=%g speed=%g friction=%g\n",
        !noSelfCollision && smpl_fixture::selfCollision,smpl_fixture::iterations,spacing,approachSpeed,humanoidFriction);
    World a,b; a.build(tgs,pcm,floating); b.build(tgs,pcm,floating);
    Snapshot sa=a.capture(),sb=b.capture();
    require(sa==sb,"initial snapshots differ");
    bool matched=true;
    for(int tick=0;tick<frames;++tick) {
        sa=a.tick(sa,tick); sb=b.tick(sb,tick);
        if(sa!=sb) {diagnose(a,b,sa,sb,tick);matched=false;break;}
        // Discard future predictions. On the next frame each peer restores its
        // confirmed snapshot, after having explored a different future horizon.
        auto predictedA=sa,predictedB=sb;
        for(int ahead=1;ahead<=leadA;++ahead) predictedA=a.tick(predictedA,tick+ahead);
        for(int ahead=1;ahead<=leadB;++ahead) predictedB=b.tick(predictedB,tick+ahead,wrongPrediction);
    }
    std::printf("RESULT %s firstContactA=%d firstContactB=%d contactStepsA=%d contactStepsB=%d\n",
        matched?"MATCH":"DESYNC",a.firstContact,b.firstContact,a.contactSteps,b.contactSteps);
    require(!collision || (a.firstContact>=0 && b.firstContact>=0),"interaction case made no contacts");
    require(collision || (a.contactSteps==0 && b.contactSteps==0),"disabled pair still contacted");
    return matched;
}
}
int main(int argc,char** argv) {
    std::setvbuf(stdout,nullptr,_IONBF,0);
    bool tgs=false,pcm=false,floating=false,collision=true,wrongPrediction=false;
    int leadA=0,leadB=0,frames=300;
    int hz=60;
    for(int i=1;i<argc;++i) {
        if(!std::strcmp(argv[i],"--tgs")) tgs=true;
        else if(!std::strcmp(argv[i],"--trace")) trace=true;
        else if(!std::strcmp(argv[i],"--humanoid")) humanoid=true;
        else if(!std::strcmp(argv[i],"--no-self-collision")) noSelfCollision=true;
        else if(!std::strcmp(argv[i],"--spacing") && i+1<argc) spacing=float(std::atof(argv[++i]));
        else if(!std::strcmp(argv[i],"--speed") && i+1<argc) approachSpeed=float(std::atof(argv[++i]));
        else if(!std::strcmp(argv[i],"--friction") && i+1<argc) humanoidFriction=float(std::atof(argv[++i]));
        else if(!std::strcmp(argv[i],"--pcm")) pcm=true;
        else if(!std::strcmp(argv[i],"--floating")) floating=true;
        else if(!std::strcmp(argv[i],"--wrong-prediction")) wrongPrediction=true;
        else if(!std::strcmp(argv[i],"--no-collision")) collision=false;
        else if(!std::strcmp(argv[i],"--lead-a") && i+1<argc) leadA=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--lead-b") && i+1<argc) leadB=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--frames") && i+1<argc) frames=std::atoi(argv[++i]);
        else if(!std::strcmp(argv[i],"--hz") && i+1<argc) hz=std::atoi(argv[++i]);
        else {std::printf("Unknown/incomplete option: %s\n",argv[i]);return 2;}
    }
    if(leadA<0 || leadB<0 || frames<1 || hz<1 || !PxIsFinite(spacing) || spacing<=0 ||
        !PxIsFinite(approachSpeed) || !PxIsFinite(humanoidFriction) || humanoidFriction<0) return 2;
    dt=1.0f/hz;
    if(humanoid) {linkCount=smpl_fixture::bodyCount;floating=true;}
    if(!InitializePhysX()) return 2;
    int result=2;
    try {result=run(tgs,pcm,floating,collision,wrongPrediction,leadA,leadB,frames)?0:1;}
    catch(const std::exception& error) {std::printf("FIXTURE ERROR: %s\n",error.what());}
    ResetGroupCollisionFlags(); ReleasePhysX();
    return result;
}
