// TD-1 physical readback and capsule frame contract, without presentation updates.
#include "PxwAPIs.h"
#include "PxwUndpwr.h"
#include <cstdio>
#include <vector>
#include <cstring>
using namespace physx;
using namespace pxw;
namespace {
int failures = 0;
void check(bool ok, const char* message) {
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", message);
    if (!ok) ++failures;
}
bool near(PxVec3 a, PxVec3 b) { return (a-b).magnitude() < 0.0001f; }
PxwSceneDesc sceneDesc() {
    PxwSceneDesc desc{};
    desc.gravity=PxVec3(0,-9.81f,0);
    desc.flags=PxwSceneFlag::eENABLE_ENHANCED_DETERMINISM | PxwSceneFlag::eDISABLE_PVD;
    desc.pruningStructureType=PxPruningStructureType::eDYNAMIC_AABB_TREE;
    desc.solverType=PxSolverType::ePGS; desc.broadPhaseType=-1;
    desc.bounceThresholdVelocity=0.2f; desc.frictionOffsetThreshold=0.04f; desc.ccdMaxPasses=1;
    return desc;
}
struct Read {
    PxwPose pose; PxVec3 linear, angular; PxwMassProperties mass;
    Read(PxRigidActor* actor) {
        PxwBodyGetPose(actor, &pose);
        PxwBodyGetLinearVelocity(actor, &linear);
        PxwBodyGetAngularVelocity(actor, &angular);
        if (auto body = actor->is<PxRigidBody>()) {
            check(PxwGetMassProperties(body, &mass) == 0, "mass/COM read succeeds for rigid body or link");
            check(PxwBodyGetMass(actor) == body->getMass(), "type-safe body mass matches native");
        } else check(PxwBodyGetMass(actor) == 0 && linear.isZero() && angular.isZero(), "static has zero mass sentinel and velocity");
    }
};
void readback() {
    PxwSceneDesc desc=sceneDesc();
    desc.gravity = PxVec3(0); desc.cpuWorkerThreads = 0; desc.useGpu = false;
    desc.flags = PxwSceneFlag::eENABLE_ENHANCED_DETERMINISM | PxwSceneFlag::eDISABLE_PVD;
    auto world = PxwWorldCreate(&desc);
    auto physics = GetGlobalPhysXWrapper().GetPhysics();
    auto material = physics->createMaterial(0.5f, 0.5f, 0);
    std::vector<PxRigidActor*> actors;
    for (int kind = 0; kind < 3; ++kind) {
        PxRigidActor* actor = kind == 1 ? static_cast<PxRigidActor*>(physics->createRigidStatic(PxTransform(PxVec3(10.0f*kind, 0, 0))))
            : static_cast<PxRigidActor*>(physics->createRigidDynamic(PxTransform(PxVec3(10.0f*kind, 0, 0))));
        auto shape = physics->createShape(PxBoxGeometry(0.2f,0.3f,0.4f), *material, true);
        shape->setLocalPose(PxTransform(PxVec3(0.3f,0.7f,0.1f)));
        actor->attachShape(*shape); shape->release();
        if (auto body = actor->is<PxRigidDynamic>()) {
            body->setCMassLocalPose(PxTransform(PxVec3(0.1f,0.2f,0.3f)));
            body->setMass(3.0f);
            if (kind == 2) body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
        }
        check(PxwWorldRegister(world, kind+1, actor, kind) == 0, "register rigid actor");
        actors.push_back(actor);
    }
    auto articulation = physics->createArticulationReducedCoordinate();
    articulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
    PxArticulationLink* parent = nullptr;
    for (int i=0; i<2; ++i) {
        auto link = articulation->createLink(parent, PxTransform(PxVec3(40.0f+i,0,0)));
        auto shape = physics->createShape(PxSphereGeometry(0.2f), *material, true);
        shape->setLocalPose(PxTransform(PxVec3(0.2f,0.1f,0)));
        link->attachShape(*shape); shape->release();
        link->setCMassLocalPose(PxTransform(PxVec3(0.1f,0.05f,0)));
        link->setMass(2);
        if (parent) {
            auto joint = link->getInboundJoint();
            joint->setJointType(PxArticulationJointType::eREVOLUTE);
            joint->setMotion(PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE);
            joint->setParentPose(PxTransform(PxVec3(1,0,0)));
            joint->setJointVelocity(PxArticulationAxis::eTWIST, 0.5f);
        }
        actors.push_back(link); parent = link;
    }
    PxwWorldRegister(world, 4, articulation, PxwHandleKind::eARTICULATION);
    PxwWorldCommitPending(world);
    auto dynamic = actors[0]->is<PxRigidDynamic>();
    dynamic->setLinearVelocity(PxVec3(1,2,3)); dynamic->setAngularVelocity(PxVec3(0,0,2));
    articulation->setRootLinearVelocity(PxVec3(0.3f,0.2f,0.1f));
    auto kinematic = actors[2]->is<PxRigidDynamic>();
    kinematic->setKinematicTarget(PxTransform(PxVec3(21,0,0)));
    check(kinematic->getLinearVelocity().isZero(), "kinematic target does not immediately change velocity");
    PxwWorldStep(world, 0.1f);
    check(PxAbs(kinematic->getLinearVelocity().x - 10) < 0.001f, "kinematic velocity becomes current after simulate/fetch");
    std::vector<PxU8> snapshot(PxwWorldStateSize(world));
    auto size = PxwWorldCaptureState(world, snapshot.data(), (PxU32)snapshot.size(), nullptr);
    // Canonical restore establishes the same reference state as replay.
    PxwWorldRestoreState(world, snapshot.data(), size);
    std::vector<Read> expected;
    for (auto actor : actors) expected.emplace_back(actor);
    for (int i=0; i<4; ++i) PxwWorldStep(world, 0.1f);
    check(PxwWorldRestoreState(world, snapshot.data(), size) == 0, "restore succeeds");
    for (size_t i=0; i<actors.size(); ++i) {
        Read actual(actors[i]);
        check(near(actual.pose.ToPxTransform().p, expected[i].pose.ToPxTransform().p), "actor/link pose immediately restored");
        check(near(actual.linear, expected[i].linear) && near(actual.angular, expected[i].angular), "actor/link velocities immediately restored");
        PxShape* shape; actors[i]->getShapes(&shape,1);
        PxwTransformData local; GetShapeLocalPose(shape, &local);
        if (auto body = actors[i]->is<PxRigidBody>()) {
            auto center = actors[i]->getGlobalPose().transform(shape->getLocalPose().p);
            auto com = actors[i]->getGlobalPose().transform(actual.mass.cMassLocalPose.ToPxTransform().p);
            check(near(actual.linear + actual.angular.cross(center-com), PxRigidBodyExt::getVelocityAtPos(*body, center)), "offset-center velocity uses real nonzero COM");
        }
    }
    PxwWorldDestroy(world); material->release();
}
void capsules() {
    auto physics = GetGlobalPhysXWrapper().GetPhysics();
    auto material = physics->createMaterial(0.5f,0.5f,0);
    const PxQuat directions[] = {PxQuat(PxIdentity), PxQuat(PxHalfPi,PxVec3(0,0,1)), PxQuat(-PxHalfPi,PxVec3(0,1,0))};
    const PxVec3 axes[] = {PxVec3(1,0,0), PxVec3(0,1,0), PxVec3(0,0,1)};
    for (int axis=0; axis<3; ++axis) {
        auto shape = physics->createShape(PxCapsuleGeometry(0.25f,1), *material, false);
        const PxTransform child(PxVec3(0.2f,0.3f,0.4f), PxQuat(0.6f,PxVec3(0,0,1)));
        const PxTransform parent(PxVec3(1,2,3), PxQuat(0.4f,PxVec3(0,1,0)));
        auto local = child * PxTransform(directions[axis]);
        PxwTransformData pose(local); SetShapeLocalPose(shape, &pose);
        const auto& geometry = static_cast<const PxCapsuleGeometry&>(shape->getGeometry());
        const auto frame = parent * shape->getLocalPose();
        check(geometry.radius == 0.25f && geometry.halfHeight == 1, "capsule cylinder length and radius are native dimensions");
        check(near(frame.transform(PxVec3(1,0,0)), (parent*child).transform(axes[axis])), "native capsule endpoint agrees with composed authored axis");
        shape->release();
    }
    material->release();
}
std::vector<PxU8> capture(PxwWorld* world) {
    std::vector<PxU8> bytes(PxwWorldStateSize(world));
    auto count = PxwWorldCaptureState(world, bytes.data(), (PxU32)bytes.size(), nullptr);
    check(count != 0, "kinematic capture succeeds");
    bytes.resize(count); return bytes;
}
void kinematicRollback() {
    auto physics = GetGlobalPhysXWrapper().GetPhysics();
    auto material = physics->createMaterial(0.5f,0.5f,0);
    for (int phase=0; phase<6; ++phase) {
        std::printf("Kinematic phase %d\n", phase);
        PxwSceneDesc desc=sceneDesc(); desc.gravity=PxVec3(0); desc.cpuWorkerThreads=0;
        desc.flags=PxwSceneFlag::eENABLE_ENHANCED_DETERMINISM | PxwSceneFlag::eDISABLE_PVD;
        auto world = PxwWorldCreate(&desc);
        auto body = physics->createRigidDynamic(PxTransform(PxVec3(1,2,3)));
        body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
        body->setCMassLocalPose(PxTransform(PxVec3(0.2f,0.3f,0.4f),PxQuat(0.2f,PxVec3(1,0,0))));
        auto shape = physics->createShape(PxBoxGeometry(1,0.2f,1),*material,true);
        body->attachShape(*shape); shape->release();
        PxwWorldRegister(world,1,body,PxwHandleKind::eRIGID_KINEMATIC);
        PxwWorldCommitPending(world);
        if (phase>0) body->setKinematicTarget(PxTransform(PxVec3(2,3,4),PxQuat(0.3f,PxVec3(0,1,0))));
        for(int step=1;step<phase && phase<5;++step) PxwWorldStep(world,0.1f);
        if(phase==5) PxwWorldSetEntryEnabled(world,1,false);
        auto baseline=capture(world);
        for(int cycle=0;cycle<3;++cycle) {
            check(PxwWorldRestoreState(world,baseline.data(),(PxU32)baseline.size())==0,"kinematic restore succeeds for every movement/park phase");
            check(capture(world)==baseline,"kinematic capture/restore is byte stable");
        }
        std::vector<std::vector<PxU8>> future;
        for(int tick=0;tick<5;++tick) {
            PxwWorldStep(world,0.1f); future.push_back(capture(world));
        }
        auto rebuiltWorld=PxwWorldCreate(&desc);
        auto rebuiltBody=physics->createRigidDynamic(PxTransform(PxVec3(1,2,3)));
        rebuiltBody->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
        rebuiltBody->setCMassLocalPose(PxTransform(PxVec3(0.2f,0.3f,0.4f),PxQuat(0.2f,PxVec3(1,0,0))));
        auto rebuiltShape=physics->createShape(PxBoxGeometry(1,0.2f,1),*material,true);
        rebuiltBody->attachShape(*rebuiltShape); rebuiltShape->release();
        PxwWorldRegister(rebuiltWorld,1,rebuiltBody,PxwHandleKind::eRIGID_KINEMATIC);
        PxwWorldCommitPending(rebuiltWorld);
        check(PxwWorldRestoreState(rebuiltWorld,baseline.data(),(PxU32)baseline.size())==0,"restore into reconstructed kinematic world");
        check(capture(rebuiltWorld)==baseline,"reconstructed kinematic readback and state match");
        for(int tick=0;tick<5;++tick) {
            PxwWorldStep(rebuiltWorld,0.1f);
            check(capture(rebuiltWorld)==future[tick],"reconstructed kinematic replay matches original");
        }
        PxwWorldDestroy(rebuiltWorld);
        if(phase==5) PxwWorldSetEntryEnabled(world,1,true);
        // A pending future target must not leak backwards across restore.
        body->setKinematicTarget(PxTransform(PxVec3(90,80,70)));
        check(PxwWorldRestoreState(world,baseline.data(),(PxU32)baseline.size())==0,"restore replaces future pending target");
        for(int tick=0;tick<5;++tick) {
            PxwWorldStep(world,0.1f);
            check(capture(world)==future[tick],"kinematic replay preserves target, velocities and sleep phase");
        }
        // Version 3 must fail explicitly rather than reinterpret its shorter payload.
        auto old=baseline; reinterpret_cast<PxU32*>(old.data())[1]=3;
        check(PxwWorldRestoreState(world,old.data(),(PxU32)old.size())==PxwResult::eVERSION_MISMATCH,"old snapshot version rejected explicitly");
        PxwWorldDestroy(world);
    }
    material->release();
}

void kinematicContactReplay() {
    auto physics = GetGlobalPhysXWrapper().GetPhysics();
    auto material = physics->createMaterial(0,0,0);
    PxwSceneDesc desc=sceneDesc(); desc.gravity=PxVec3(0); desc.cpuWorkerThreads=0;
    PxRigidDynamic* pushers[2];
    PxRigidDynamic* bodies[2];
    PxwWorld* worlds[2];
    for(int index=0;index<2;++index) {
        worlds[index]=PxwWorldCreate(&desc);
        pushers[index]=physics->createRigidDynamic(PxTransform(PxIdentity));
        pushers[index]->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC,true);
        // Start inside the contact offset so the pending movement participates
        // in the first solve, before the pusher begins settling.
        bodies[index]=physics->createRigidDynamic(PxTransform(PxVec3(1.01f,0,0)));
        for(auto body : {pushers[index],bodies[index]}) {
            auto shape=physics->createShape(PxBoxGeometry(0.5f,0.5f,0.5f),*material,true);
            body->attachShape(*shape); shape->release();
        }
        PxwWorldRegister(worlds[index],1,pushers[index],PxwHandleKind::eRIGID_KINEMATIC);
        PxwWorldRegister(worlds[index],2,bodies[index],PxwHandleKind::eRIGID_DYNAMIC);
        PxwWorldCommitPending(worlds[index]);
    }
    pushers[0]->setKinematicTarget(PxTransform(PxVec3(0.2f,0,0)));
    auto baseline=capture(worlds[0]);
    // Both runs start with cold contact caches; persistent contact-cache rollback
    // remains governed by the existing world reset/reconstruction contract.
    for(auto world : worlds)
        check(PxwWorldRestoreState(world,baseline.data(),(PxU32)baseline.size())==0,
            "pending pusher target restores into contact scene");
    for(int tick=0;tick<10;++tick) {
        for(auto world : worlds) PxwWorldStep(world,1.0f/60);
        check(capture(worlds[0])==capture(worlds[1]),
            "kinematic contact replay matches reconstructed world");
    }
    check(bodies[0]->getGlobalPose().p.x>1.2f && bodies[0]->getLinearVelocity().x>0,
        "restored kinematic target physically pushes dynamic body");
    for(auto world : worlds) PxwWorldDestroy(world);
    material->release();
}

void rigidFiltering() {
    auto physics=GetGlobalPhysXWrapper().GetPhysics();
    auto material=physics->createMaterial(0.5f,0.5f,0);
    for(bool collides : {false,true}) {
        SetGroupCollisionFlag(5,6,collides);
        PxwSceneDesc desc=sceneDesc();
        auto world=PxwWorldCreate(&desc);
        auto ground=physics->createRigidStatic(PxTransform(PxVec3(0,-0.5f,0)));
        auto gs=physics->createShape(PxBoxGeometry(10,0.5f,10),*material,false);
        SetShapeSimulationFilterData(gs,5,0,0,0); ground->attachShape(*gs); gs->release();
        auto body=physics->createRigidDynamic(PxTransform(PxVec3(0,2,0)));
        auto bs=physics->createShape(PxSphereGeometry(0.25f),*material,true);
        SetShapeSimulationFilterData(bs,6,0,0,0); body->attachShape(*bs); bs->release();
        PxwWorldRegister(world,1,ground,PxwHandleKind::eRIGID_STATIC);
        PxwWorldRegister(world,2,body,PxwHandleKind::eRIGID_DYNAMIC);
        PxwWorldCommitPending(world);
        bool contact=false;
        for(int i=0;i<120;++i) {
            PxwWorldStep(world,1.0f/60);
            PxwContactEvent events[8];
            contact |= PxwWorldDrainContacts(world,events,8)>0;
        }
        check((body->getGlobalPose().p.y>0)==collides,"static/dynamic physical response obeys group pair");
        check(contact==collides,"static/dynamic contact reporting obeys group pair");
        PxwWorldDestroy(world);
        check(GetGroupCollisionFlag(5,6)==collides,"world teardown preserves global collision table");
    }
    ResetGroupCollisionFlags(); material->release();
}
}
int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    if (!InitializePhysX()) return 1;
    readback(); capsules(); kinematicRollback(); kinematicContactReplay(); rigidFiltering(); ReleasePhysX();
    std::printf("TD1: %d failures\n", failures);
    return failures ? 1 : 0;
}
