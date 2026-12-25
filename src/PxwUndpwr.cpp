// UNDPWR deterministic simulation support layer. See include/PxwUndpwr.h for the
// rationale behind the stable-ID registry and the contact cache reset.

#include "PxwUndpwr.h"
#include "VehicleHelper.h"
#include "VehicleModule.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>
#include <xmmintrin.h>

using namespace physx;

namespace pxw
{
	PxwLogSink gPxwLogSink = NULL;

	namespace
	{
		const PxU32 kStateMagic = 0x57444E55u;   // 'UNDW'
		// v3 adds the vehicle integrator payload (wheels + drivetrain) alongside the
		// chassis rigid body a vehicle already carried.
		// v4 adds pending kinematic targets and movement/sleep phase. v3 is rejected.
		// v7 adds Vehicle2's chassis cache to the vehicle payload. v5 and v6 were used by
		// builds that were never committed, so those numbers are skipped.
		const PxU32 kStateVersion = 7u;

		const PxU64 kFnvOffsetBasis = 0xcbf29ce484222325ULL;
		const PxU64 kFnvPrime = 0x100000001b3ULL;

		// The wake counter value that means "this body does not sleep".
		//
		// PhysX decays the counter by dt every step and only runs its sleep
		// bookkeeping once the counter has fallen below half the reset time. At this
		// magnitude the decay is far below one ulp, so subtracting dt returns the same
		// float: the counter is a fixed point rather than merely a large number, and a
		// body pinned here never reaches the sleep branch at all, for any timestep.
		const PxReal kNeverSleepWakeCounter = PX_MAX_F32;

		// The floating-point environment the solver runs in is inherited from whatever
		// thread calls the step. Unity's job system and Burst set flush-to-zero and
		// denormals-are-zero on the threads they touch, and nothing promises two processes
		// leave the stepping thread in the same mode. A mismatch changes how the solver
		// treats sub-normal values in a stiff contact, which surfaces as a physics-only
		// desync the instant two bodies press on a third -- with identical inputs, state
		// and registration order, on the same machine, with no rollback involved. So the
		// step pins a canonical mode (round to nearest, denormals kept) around the solve
		// and restores the caller's afterwards. See CrossPlatformDeterminism.md, step 4.
		const PxU32 kMxcsrFtz = 0x8000u;    // flush-to-zero
		const PxU32 kMxcsrDaz = 0x0040u;    // denormals-are-zero
		const PxU32 kMxcsrRcMask = 0x6000u; // rounding control (00 = round to nearest)

		// Steps for which the inherited MXCSR is logged, so two peers can be compared by
		// eye. Diagnostic only; costs nothing once it reaches zero.
		int gFpuDiagLogsLeft = 6;

		PxU32 ReadMxcsr()
		{
			return _mm_getcsr();
		}

		// Clears flush-to-zero, denormals-are-zero and any non-nearest rounding, and
		// returns the previous MXCSR so the caller's environment can be put back.
		PxU32 CanonicaliseFpu()
		{
			const PxU32 previous = _mm_getcsr();
			_mm_setcsr(previous & ~(kMxcsrFtz | kMxcsrDaz | kMxcsrRcMask));
			return previous;
		}

		void RestoreFpu(PxU32 previous)
		{
			_mm_setcsr(previous);
		}

		// Articulation cache subset that is both readable and writable. Link
		// velocities and accelerations are outputs and cannot be applied, so they are
		// deliberately excluded.
		const PxArticulationCacheFlags kArticulationCacheFlags =
			PxArticulationCacheFlag::ePOSITION |
			PxArticulationCacheFlag::eVELOCITY |
			PxArticulationCacheFlag::eFORCE;

		struct StateFlag
		{
			enum Enum : PxU32
			{
				eSLEEPING = 1u << 0,
				eDISABLED = 1u << 1
			};
		};

		struct StateHeader
		{
			PxU32 magic;
			PxU32 version;
			PxU32 entryCount;
			PxU32 totalBytes;
		};

		struct EntryHeader
		{
			PxU32 stableId;
			PxU32 kind;
			PxU32 payloadBytes;
			PxU32 reserved;
		};

		struct RigidPayload
		{
			PxwTransformData pose;
			PxVec3 linearVelocity;
			PxVec3 angularVelocity;
			PxReal wakeCounter;
			PxU32  flags;
			PxU32  restTicks;
		};

		struct KinematicPayload
		{
			RigidPayload body;
			PxKinematicRollbackState state;
		};

		struct ArticulationPayload
		{
			PxwTransformData rootPose;
			PxVec3 rootLinearVelocity;
			PxVec3 rootAngularVelocity;
			PxReal wakeCounter;
			PxU32  flags;
			PxU32  dofCount;
			PxU32  linkCount;
			PxU32  restTicks;
			// Followed by 3 * dofCount floats: joint positions, velocities, forces.
		};

		// A vehicle's chassis is captured as a RigidPayload, exactly as it was before
		// vehicles carried any drivetrain state. The counts that follow describe the
		// integrator blob appended after this header; PxwVehicleSnapshotSize turns them
		// back into a byte count on restore and hashing without touching the vehicle.
		struct VehiclePayload
		{
			RigidPayload chassis;
			PxU32 driveMode;
			PxU32 nbWheels;
			// Followed by PxwVehicleSnapshotSize(driveMode, nbWheels) bytes of
			// per-wheel and, for engine drive, drivetrain integrator state.
		};

		// Canonical form of a pose for snapshot purposes.
		//
		// PxRigidActor::setGlobalPose stores pose.getNormalized(), and normalisation is
		// not idempotent: for a quaternion whose magnitude is a hair below one it
		// scales up, and for the result, which is now a hair above one, it scales back
		// down. Capturing the raw pose therefore produces a two-cycle in which
		// capture/restore never settles, and any rollback replay diverges immediately.
		//
		// Normalising here breaks the cycle. The stored value becomes the fixed point
		// of capture, and the live state becomes the fixed point of restore, so a
		// resimulation starts from exactly the state the original simulation did.
		inline PxTransform CanonicalPose(const PxTransform& pose)
		{
			return pose.getNormalized();
		}

		// Reports a diagnostic through the installed sink, if any. Silent otherwise,
		// so a caller that has not opted in pays nothing.
		inline void PxwLog(PxI32 severity, const char* message)
		{
			const PxwLogSink sink = gPxwLogSink;
			if (sink != NULL)
			{
				sink(static_cast<int>(severity), message);
			}
		}

		inline PxU64 FnvAccumulate(PxU64 hash, const void* data, size_t byteCount)
		{
			const PxU8* bytes = static_cast<const PxU8*>(data);
			for (size_t i = 0; i < byteCount; ++i)
			{
				hash ^= static_cast<PxU64>(bytes[i]);
				hash *= kFnvPrime;
			}
			return hash;
		}

		void LogMessage(PxErrorCode::Enum code, const char* message)
		{
			PxGetFoundation().error(code, __FILE__, __LINE__, "%s", message);
		}
	}

	// A registry entry. Entries are kept sorted by stableId at all times so that
	// iteration order, scene insertion order and snapshot layout are all identical on
	// every peer.
	struct PxwWorldEntry
	{
		PxU32 stableId;
		PxU32 kind;
		void* handle;
		bool  inScene;
		bool  pendingAdd;
		bool  pendingRemove;
		bool  enabled;

		// Consecutive steps this body's speed has stayed below the world's sleep
		// thresholds. Drives framework sleeping, and is carried in the snapshot so the
		// decision replays. Meaningless for statics and kinematics.
		PxU32 restTicks;

		// Articulation bookkeeping, unused for other kinds.
		PxArticulationCache* cache;
		PxU32 dofCount;
		PxU32 linkCount;

		// Vehicle bookkeeping, cached at register time so the payload can be sized
		// without dereferencing the vehicle. Unused for other kinds.
		PxU32 nbWheels;
		PxU32 driveMode;

		PxwWorldEntry()
			: stableId(0), kind(0), handle(NULL), inScene(false), pendingAdd(false),
			  pendingRemove(false), enabled(true), restTicks(0), cache(NULL), dofCount(0), linkCount(0),
			  nbWheels(0), driveMode(0)
		{
		}
	};

	// Position of a shape in its actor's attach order, which peers that build the same
	// actor share. Pointers and PhysX's internal shape IDs differ between them.
	inline PxU32 ShapeIndex(const PxRigidActor& actor, const PxShape* shape)
	{
		const PxU32 count = actor.getNbShapes();
		for (PxU32 i = 0; i < count; ++i)
		{
			PxShape* candidate = NULL;
			if (actor.getShapes(&candidate, 1, i) == 1 && candidate == shape)
			{
				return i;
			}
		}
		return 0xFFFFFFFFu;
	}

	// An arbitrary total order on positions, to break ties the same way on every peer.
	inline bool VecLess(const PxVec3& a, const PxVec3& b)
	{
		if (a.x != b.x) { return a.x < b.x; }
		if (a.y != b.y) { return a.y < b.y; }
		return a.z < b.z;
	}

	// Collects the contact and trigger events a step produces. It only stores what PhysX
	// reported, keyed by actor pointer; resolution to stable IDs and the deterministic
	// ordering happen at drain time, because the raw report order follows PhysX's internal
	// pair bookkeeping and is not something a peer or a replay can reproduce. Cleared at the
	// start of each simulate, so it holds exactly one step's events when the drain runs.
	class WorldEventCallback : public PxSimulationEventCallback
	{
	public:
		struct RawContact
		{
			PxRigidActor* actor0;
			PxRigidActor* actor1;
			PxVec3 point;    // representative world-space point
			PxVec3 normal;   // as PhysX reports it: from actor1 toward actor0
			PxReal impulse;  // total normal impulse over the pair's points

			// For the link-resolving drain. Read while PhysX guarantees the shapes exist.
			PxU32 shape0;        // index of the shape on actor0, in attach order
			PxU32 shape1;
			PxVec3 deepPoint;    // the point with the least separation, and its normal
			PxVec3 deepNormal;
			PxReal separation;
		};
		struct RawTrigger
		{
			PxRigidActor* trigger;
			PxRigidActor* other;
			PxU32 status;    // a PxwTriggerStatus
		};

		std::vector<RawContact> contacts;
		std::vector<RawTrigger> triggers;

		void Clear()
		{
			contacts.clear();
			triggers.clear();
		}

		void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count) override
		{
			// A released actor leaves a header pointer that must not be dereferenced.
			if (header.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1))
			{
				return;
			}

			for (PxU32 i = 0; i < count; ++i)
			{
				const PxContactPair& pair = pairs[i];
				if (!(pair.events & (PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS)))
				{
					continue;
				}
				// A shape removed mid-step leaves an actor pointer that no longer resolves,
				// so there is nothing a peer could agree on; drop it.
				if (pair.flags & (PxContactPairFlag::eREMOVED_SHAPE_0 | PxContactPairFlag::eREMOVED_SHAPE_1))
				{
					continue;
				}

				RawContact rc;
				rc.actor0 = static_cast<PxRigidActor*>(header.actors[0]);
				rc.actor1 = static_cast<PxRigidActor*>(header.actors[1]);
				rc.point = PxVec3(0.0f);
				rc.normal = PxVec3(0.0f);
				rc.impulse = 0.0f;
				rc.shape0 = ShapeIndex(*rc.actor0, pair.shapes[0]);
				rc.shape1 = ShapeIndex(*rc.actor1, pair.shapes[1]);
				rc.deepPoint = PxVec3(0.0f);
				rc.deepNormal = PxVec3(0.0f);
				rc.separation = 0.0f;

				PxContactPairPoint points[64];
				const PxU32 n = pair.extractContacts(points, 64);
				if (n > 0)
				{
					rc.point = points[0].position;
					rc.normal = points[0].normal;
					PxReal imp = 0.0f;
					PxU32 deepest = 0;
					for (PxU32 p = 0; p < n; ++p)
					{
						if (points[p].separation < points[deepest].separation ||
							(points[p].separation == points[deepest].separation &&
							 VecLess(points[p].position, points[deepest].position)))
						{
							deepest = p;
						}
						// impulse is stored as normal * scalar, so the projection onto the
						// unit normal recovers the scalar normal impulse.
						imp += points[p].impulse.dot(points[p].normal);
					}
					rc.impulse = imp;
					rc.deepPoint = points[deepest].position;
					rc.deepNormal = points[deepest].normal;
					rc.separation = points[deepest].separation;
				}
				contacts.push_back(rc);
			}
		}

		void onTrigger(PxTriggerPair* pairs, PxU32 count) override
		{
			for (PxU32 i = 0; i < count; ++i)
			{
				const PxTriggerPair& tp = pairs[i];
				if (tp.flags & (PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER | PxTriggerPairFlag::eREMOVED_SHAPE_OTHER))
				{
					continue;
				}
				if (tp.status != PxPairFlag::eNOTIFY_TOUCH_FOUND && tp.status != PxPairFlag::eNOTIFY_TOUCH_LOST)
				{
					continue;
				}

				RawTrigger rt;
				rt.trigger = static_cast<PxRigidActor*>(tp.triggerActor);
				rt.other = static_cast<PxRigidActor*>(tp.otherActor);
				rt.status = (tp.status == PxPairFlag::eNOTIFY_TOUCH_FOUND)
					? (PxU32)PxwTriggerStatus::eFOUND : (PxU32)PxwTriggerStatus::eLOST;
				triggers.push_back(rt);
			}
		}

		void onConstraintBreak(PxConstraintInfo*, PxU32) override {}
		void onWake(PxActor**, PxU32) override {}
		void onSleep(PxActor**, PxU32) override {}
		void onAdvance(const PxRigidBody* const*, const PxTransform*, const PxU32) override {}
	};

	class PxwWorld
	{
	public:
		PxScene* scene;
		std::vector<PxwWorldEntry> entries;
		bool simulating;
		PxU32 savedFpu;   // caller's MXCSR, held across simulate->fetchResults and restored after
		std::vector<PxU8> scratch;
		WorldEventCallback events;

		// Reused resolve-and-sort buffers for the contact and trigger drains, so a drain
		// does not allocate on every step.
		std::vector<PxwContactEvent> contactScratch;
		std::vector<PxwLinkContactEvent> linkContactScratch;
		std::vector<PxwTriggerEvent> triggerScratch;

		// Framework sleep parameters. Thresholds are stored squared, to compare
		// against magnitudeSquared() without a root. sleepTicks of 0 disables
		// framework sleeping, so bodies stay awake and pinned; this is the default.
		PxReal sleepLinThresholdSq;
		PxReal sleepAngThresholdSq;
		PxU32 sleepTicks;

		// Reverse index from a scene actor pointer back to the identity every peer knows
		// it by. PhysX reports a scene-query hit as a PxRigidActor*, but the registry is
		// keyed by stable ID, so a query needs this to turn a hit into a stable ID and
		// drop hits on actors it does not own. Rebuilt from the committed entries on every
		// PxwWorldCommitPending; enabling or disabling an entry keeps the same actor
		// pointer, so it does not need rebuilding there. Kept sorted by pointer so a hit
		// resolves with a binary search rather than a scan of every registered body.
		struct ActorLookup
		{
			PxRigidActor* actor;
			PxU32 stableId;
			PxU32 kind;
		};
		std::vector<ActorLookup> actorLookup;

		// The same index for articulations, which actorLookup leaves out: PhysX reports
		// their links, not the articulation that was registered. Only the calls that
		// return a link index use it, so the others keep ignoring articulations.
		struct ArticulationLookup
		{
			PxArticulationReducedCoordinate* articulation;
			PxU32 stableId;
		};
		std::vector<ArticulationLookup> articulationLookup;

		PxwWorld()
			: scene(NULL), simulating(false), savedFpu(0u),
			  sleepLinThresholdSq(0.0f), sleepAngThresholdSq(0.0f), sleepTicks(0) {}

		// Resolves a scene actor to its stable ID and kind, or returns false when the
		// actor is not one this world registered.
		bool ResolveActor(PxRigidActor* actor, PxU32& stableId, PxU32& kind) const
		{
			size_t lo = 0;
			size_t hi = actorLookup.size();
			while (lo < hi)
			{
				size_t mid = lo + ((hi - lo) >> 1);
				if (actorLookup[mid].actor < actor)
				{
					lo = mid + 1;
				}
				else
				{
					hi = mid;
				}
			}
			if (lo < actorLookup.size() && actorLookup[lo].actor == actor)
			{
				stableId = actorLookup[lo].stableId;
				kind = actorLookup[lo].kind;
				return true;
			}
			return false;
		}

		// ResolveActor, plus any link of a registered articulation.
		bool ResolveBody(PxRigidActor* actor, PxU32& stableId, PxU32& kind, PxU32& link) const
		{
			link = kPxwNoLink;
			PxArticulationLink* articulationLink = actor->is<PxArticulationLink>();
			if (articulationLink == NULL)
			{
				return ResolveActor(actor, stableId, kind);
			}
			const PxArticulationReducedCoordinate* articulation = &articulationLink->getArticulation();
			const std::vector<ArticulationLookup>::const_iterator found = std::lower_bound(
				articulationLookup.begin(), articulationLookup.end(), articulation,
				[](const ArticulationLookup& record, const PxArticulationReducedCoordinate* key)
				{
					return record.articulation < key;
				});
			if (found == articulationLookup.end() || found->articulation != articulation)
			{
				return false;
			}
			stableId = found->stableId;
			kind = PxwHandleKind::eARTICULATION;
			link = articulationLink->getLinkIndex();
			return true;
		}

		// Index of stableId, or -1. Entries are sorted so this is a binary search.
		PxI32 Find(PxU32 stableId) const
		{
			size_t lo = 0;
			size_t hi = entries.size();
			while (lo < hi)
			{
				size_t mid = lo + ((hi - lo) >> 1);
				if (entries[mid].stableId < stableId)
				{
					lo = mid + 1;
				}
				else
				{
					hi = mid;
				}
			}
			if (lo < entries.size() && entries[lo].stableId == stableId)
			{
				return static_cast<PxI32>(lo);
			}
			return -1;
		}

		size_t LowerBound(PxU32 stableId) const
		{
			size_t lo = 0;
			size_t hi = entries.size();
			while (lo < hi)
			{
				size_t mid = lo + ((hi - lo) >> 1);
				if (entries[mid].stableId < stableId)
				{
					lo = mid + 1;
				}
				else
				{
					hi = mid;
				}
			}
			return lo;
		}
	};

	namespace
	{
		inline PxRigidDynamic* AsDynamic(const PxwWorldEntry& e)
		{
			if (e.kind == PxwHandleKind::eRIGID_DYNAMIC || e.kind == PxwHandleKind::eRIGID_KINEMATIC)
			{
				return static_cast<PxRigidDynamic*>(e.handle);
			}
			return NULL;
		}

		inline PxArticulationReducedCoordinate* AsArticulation(const PxwWorldEntry& e)
		{
			if (e.kind == PxwHandleKind::eARTICULATION)
			{
				return static_cast<PxArticulationReducedCoordinate*>(e.handle);
			}
			return NULL;
		}

		inline PxwVehicle* AsVehicle(const PxwWorldEntry& e)
		{
			if (e.kind == PxwHandleKind::eVEHICLE)
			{
				return static_cast<PxwVehicle*>(e.handle);
			}
			return NULL;
		}

		// Rigid body backing an entry, whatever kind it is. Vehicles resolve to their
		// chassis actor so their pose participates in snapshots and hashes.
		PxRigidActor* AsRigidActor(const PxwWorldEntry& e)
		{
			switch (e.kind)
			{
			case PxwHandleKind::eRIGID_DYNAMIC:
			case PxwHandleKind::eRIGID_KINEMATIC:
			case PxwHandleKind::eRIGID_STATIC:
				return static_cast<PxRigidActor*>(e.handle);
			case PxwHandleKind::eVEHICLE:
			{
				PxwVehicle* vehicle = static_cast<PxwVehicle*>(e.handle);
				return vehicle != NULL ? vehicle->GetActor() : NULL;
			}
			default:
				return NULL;
			}
		}

		// Rebuilds the actor-to-stable-ID reverse index from the entries currently in the
		// scene. Called after every commit, where the set of scene actors changes.
		void RebuildActorLookup(PxwWorld& world)
		{
			world.actorLookup.clear();
			world.articulationLookup.clear();
			for (size_t i = 0; i < world.entries.size(); ++i)
			{
				const PxwWorldEntry& e = world.entries[i];
				if (!e.inScene)
				{
					continue;
				}
				if (PxArticulationReducedCoordinate* articulation = AsArticulation(e))
				{
					PxwWorld::ArticulationLookup record;
					record.articulation = articulation;
					record.stableId = e.stableId;
					world.articulationLookup.push_back(record);
					continue;
				}
				PxRigidActor* actor = AsRigidActor(e);
				if (actor == NULL)
				{
					continue;
				}
				PxwWorld::ActorLookup record;
				record.actor = actor;
				record.stableId = e.stableId;
				record.kind = e.kind;
				world.actorLookup.push_back(record);
			}

			std::sort(world.actorLookup.begin(), world.actorLookup.end(),
				[](const PxwWorld::ActorLookup& a, const PxwWorld::ActorLookup& b)
				{
					return a.actor < b.actor;
				});
			std::sort(world.articulationLookup.begin(), world.articulationLookup.end(),
				[](const PxwWorld::ArticulationLookup& a, const PxwWorld::ArticulationLookup& b)
				{
					return a.articulation < b.articulation;
				});
		}

		// Largest number of touching hits a single query gathers before sorting and
		// truncating to the caller's capacity. Hits beyond this are dropped, which is a
		// deterministic outcome as long as every peer uses the same limit; it is set well
		// above anything a normal scene produces from one query.
		const PxU32 kMaxQueryTouches = 256u;

		// Maps a managed SimForceMode onto PxForceMode. The enums share values by design,
		// so this only clamps a malformed value onto eFORCE rather than translating.
		inline PxForceMode::Enum ToForceMode(PxU32 mode)
		{
			switch (mode)
			{
			case PxForceMode::eIMPULSE:         return PxForceMode::eIMPULSE;
			case PxForceMode::eVELOCITY_CHANGE: return PxForceMode::eVELOCITY_CHANGE;
			case PxForceMode::eACCELERATION:    return PxForceMode::eACCELERATION;
			case PxForceMode::eFORCE:
			default:                            return PxForceMode::eFORCE;
			}
		}

		// Builds the query geometry for an overlap or sweep from the managed shape enum.
		// Returns false for an unknown shape. PxwQueryShape mirrors SimQueryShape: 0 sphere,
		// 1 box, 2 capsule. A capsule's axis is PhysX's local X, as the SDK defines it.
		inline bool BuildQueryGeometry(PxU32 shape, const PxVec3& halfExtents, PxReal radius,
			PxSphereGeometry& sphere, PxBoxGeometry& box, PxCapsuleGeometry& capsule,
			PxGeometry** out)
		{
			switch (shape)
			{
			case 0u: // sphere
				sphere = PxSphereGeometry(radius);
				*out = &sphere;
				return true;
			case 1u: // box
				box = PxBoxGeometry(halfExtents.x, halfExtents.y, halfExtents.z);
				*out = &box;
				return true;
			case 2u: // capsule
				capsule = PxCapsuleGeometry(radius, halfExtents.y);
				*out = &capsule;
				return true;
			default:
				return false;
			}
		}

		// Static actors never move, so they are registered for identity resolution but
		// contribute nothing to snapshots. Excluding them keeps the rollback ring
		// buffer proportional to the number of moving bodies rather than level size.
		inline bool IsCaptured(const PxwWorldEntry& e)
		{
			return e.kind != PxwHandleKind::eRIGID_STATIC && e.handle != NULL;
		}

		PxU32 PayloadSize(const PxwWorldEntry& e)
		{
			switch (e.kind)
			{
			case PxwHandleKind::eRIGID_DYNAMIC:
				return static_cast<PxU32>(sizeof(RigidPayload));
			case PxwHandleKind::eRIGID_KINEMATIC:
				return static_cast<PxU32>(sizeof(KinematicPayload));
			case PxwHandleKind::eVEHICLE:
				return static_cast<PxU32>(sizeof(VehiclePayload)) +
					PxwVehicleSnapshotSize(static_cast<PxwVehicleDriveMode::Enum>(e.driveMode), e.nbWheels);
			case PxwHandleKind::eARTICULATION:
				return static_cast<PxU32>(sizeof(ArticulationPayload) + sizeof(PxReal) * 3 * e.dofCount);
			default:
				return 0;
			}
		}

		void EnsureArticulationCache(PxwWorldEntry& entry)
		{
			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL || entry.cache != NULL)
			{
				return;
			}
			entry.cache = articulation->createCache();
			entry.dofCount = articulation->getDofs();
			entry.linkCount = articulation->getNbLinks();
			if (entry.cache == NULL)
			{
				LogMessage(PxErrorCode::eINTERNAL_ERROR, "UNDPWR: failed to create an articulation cache; that articulation cannot be rolled back.\n");
			}
		}

		void ReleaseArticulationCache(PxwWorldEntry& entry)
		{
			if (entry.cache != NULL)
			{
				entry.cache->release();
				entry.cache = NULL;
			}
		}

		// Pins the wake counter of an awake body high, so PhysX's own sleep
		// bookkeeping -- the part that does not survive rollback -- never runs for it.
		// The framework decides sleeping instead, in UpdateSleepForWorld.
		//
		// A no-op for kinematics and statics, which have no wake counter that matters,
		// for parked entries, where PhysX rejects the call, and deliberately for a
		// sleeping body: pinning one would wake it, and whether a body sleeps is the
		// framework's decision to make, not a side effect of pinning.
		//
		// Has to be reapplied after anything that can lower the counter: on scene
		// entry, on unparking, on every restore of an awake body, and after PhysX
		// auto-wakes a sleeper. Setting it once is not enough.
		void PinWakeCounter(PxwWorldEntry& entry)
		{
			if (!entry.enabled)
			{
				return;
			}

			PxRigidActor* actor = AsRigidActor(entry);
			if (actor != NULL)
			{
				PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
				if (dynamic != NULL && !(dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC) &&
					dynamic->getScene() != NULL && !dynamic->isSleeping())
				{
					dynamic->setWakeCounter(kNeverSleepWakeCounter);
				}
				return;
			}

			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation != NULL && articulation->getScene() != NULL && !articulation->isSleeping())
			{
				articulation->setWakeCounter(kNeverSleepWakeCounter);
			}
		}

		// Whether a body's linear and angular speeds are both below the world's sleep
		// thresholds. A pure function of restored velocity, so it replays.
		bool BelowSleepThresholds(const PxVec3& linear, const PxVec3& angular, const PxwWorld& world)
		{
			return linear.magnitudeSquared() <= world.sleepLinThresholdSq
				&& angular.magnitudeSquared() <= world.sleepAngThresholdSq;
		}

		// Advances framework sleeping by one step. Called after fetchResults, so the
		// decision it makes is part of the state the next capture records.
		//
		// While a body is awake its wake counter is pinned, so PhysX never sleeps it
		// on its own. Once its speed has stayed below the thresholds for sleepTicks
		// steps the framework sleeps it. When PhysX later auto-wakes a sleeper on
		// contact, the rest counter is cleared and the pin restored. Every input --
		// velocity and the rest counter -- is snapshotted, so the decision replays.
		//
		// The one part that is PhysX's and not snapshotted is the tick at which a
		// sleeper is auto-woken by a new contact. Whether that replays is the property
		// TestFrameworkSleepReplays exists to hold.
		void UpdateSleepForWorld(PxwWorld& world)
		{
			if (world.sleepTicks == 0)
			{
				return;   // framework sleeping disabled; bodies stay awake and pinned
			}

			for (size_t i = 0; i < world.entries.size(); ++i)
			{
				PxwWorldEntry& entry = world.entries[i];
				if (!entry.inScene || !entry.enabled)
				{
					continue;
				}

				PxRigidActor* actor = AsRigidActor(entry);
				if (actor != NULL)
				{
					PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
					if (dynamic == NULL || (dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
					{
						continue;
					}
					if (dynamic->isSleeping())
					{
						continue;   // asleep: nothing to do until PhysX wakes it
					}
					if (entry.restTicks >= world.sleepTicks)
					{
						// Was asleep, and PhysX auto-woke it; the counter is stale.
						entry.restTicks = 0;
						PinWakeCounter(entry);
					}
					else if (BelowSleepThresholds(dynamic->getLinearVelocity(), dynamic->getAngularVelocity(), world))
					{
						if (++entry.restTicks >= world.sleepTicks)
						{
							dynamic->putToSleep();
						}
					}
					else
					{
						entry.restTicks = 0;
					}
					continue;
				}

				PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
				if (articulation != NULL)
				{
					if (articulation->isSleeping())
					{
						continue;
					}
					if (entry.restTicks >= world.sleepTicks)
					{
						entry.restTicks = 0;
						PinWakeCounter(entry);
					}
					else if (BelowSleepThresholds(articulation->getRootLinearVelocity(),
						articulation->getRootAngularVelocity(), world))
					{
						if (++entry.restTicks >= world.sleepTicks)
						{
							articulation->putToSleep();
						}
					}
					else
					{
						entry.restTicks = 0;
					}
				}
			}
		}

		void AddEntryToScene(PxScene* scene, PxwWorldEntry& entry)
		{
			switch (entry.kind)
			{
			case PxwHandleKind::eRIGID_DYNAMIC:
			case PxwHandleKind::eRIGID_KINEMATIC:
			case PxwHandleKind::eRIGID_STATIC:
				scene->addActor(*static_cast<PxActor*>(entry.handle));
				break;
			case PxwHandleKind::eARTICULATION:
				scene->addArticulation(*static_cast<PxArticulationReducedCoordinate*>(entry.handle));
				EnsureArticulationCache(entry);
				break;
			case PxwHandleKind::eVEHICLE:
			{
				PxwVehicle* vehicle = AsVehicle(entry);
				if (vehicle != NULL)
				{
					// A rollback rebuild replaces the owning PxScene while retaining the
					// vehicle handle. Point the vehicle at the replacement before adding
					// its chassis and registering it for Vehicle2 stepping.
					vehicle->SetScene(scene);
					vehicle->AddToScene();
					// Putting the chassis actor in the scene is not enough: a vehicle is
					// only advanced by VehicleStepScene, which iterates the per-scene step
					// list. Without this it sits inert. VehicleRegister is idempotent, so a
					// vehicle that also came through the legacy AddVehicleToScene path is
					// not double-registered.
					VehicleRegister(scene, vehicle);
				}
				break;
			}
			default:
				LogMessage(PxErrorCode::eINVALID_PARAMETER, "UNDPWR: cannot add an entry with an unknown handle kind.\n");
				return;
			}
			entry.inScene = true;
		}

		void RemoveEntryFromScene(PxScene* scene, PxwWorldEntry& entry)
		{
			if (!entry.inScene)
			{
				return;
			}
			switch (entry.kind)
			{
			case PxwHandleKind::eRIGID_DYNAMIC:
			case PxwHandleKind::eRIGID_KINEMATIC:
			case PxwHandleKind::eRIGID_STATIC:
				scene->removeActor(*static_cast<PxActor*>(entry.handle));
				break;
			case PxwHandleKind::eARTICULATION:
				ReleaseArticulationCache(entry);
				scene->removeArticulation(*static_cast<PxArticulationReducedCoordinate*>(entry.handle));
				break;
			case PxwHandleKind::eVEHICLE:
			{
				PxwVehicle* vehicle = AsVehicle(entry);
				if (vehicle != NULL)
				{
					VehicleUnregister(vehicle);
					vehicle->RemoveFromScene();
				}
				break;
			}
			default:
				break;
			}
			entry.inScene = false;
		}

		// True when a slot is parked: taken out of play by ApplyEnabled, which raises
		// PxActorFlag::eDISABLE_SIMULATION. That leaves the actor in the scene but tears
		// down the simulation object behind it, and every velocity, force and sleep call
		// on PxRigidDynamic is documented as illegal in that state -- only setGlobalPose
		// stays legal. The SDK enforces it with PX_CHECK_AND_RETURN, which a release
		// PhysX build compiles out, so an illegal call is not reported: it runs on and
		// writes through the torn-down sim's invalid node index. Both the plugin's own
		// bookkeeping and the flag are checked, so a world part-way through a rebuild is
		// covered either way.
		bool IsSimulationDisabled(const PxActor& actor)
		{
			return actor.getActorFlags().isSet(PxActorFlag::eDISABLE_SIMULATION);
		}

		bool IsParked(const PxwWorldEntry& entry, const PxActor& actor)
		{
			return !entry.enabled || IsSimulationDisabled(actor);
		}

		void CaptureRigid(const PxwWorldEntry& entry, RigidPayload& out)
		{
			std::memset(&out, 0, sizeof(out));

			PxRigidActor* actor = AsRigidActor(entry);
			if (actor == NULL)
			{
				return;
			}

			out.pose = PxwTransformData(CanonicalPose(actor->getGlobalPose()));
			out.restTicks = entry.restTicks;

			if (IsParked(entry, *actor))
			{
				// A parked slot has no simulation object, so its pose is the whole of the
				// state a restore is able to put back. Everything else is left zeroed to
				// keep capture and restore symmetric: a peer that rebuilt this slot from
				// the snapshot has to capture the same bytes as the peer that parked it,
				// or the two disagree on the next confirmed hash.
				out.flags |= StateFlag::eDISABLED;
				return;
			}

			PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
			if (dynamic != NULL)
			{
				const bool kinematic = (dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC);
				if (kinematic)
				{
					out.linearVelocity = dynamic->getLinearVelocity();
					out.angularVelocity = dynamic->getAngularVelocity();
				}
				else
				{
					out.wakeCounter = dynamic->getWakeCounter();
					if (dynamic->getScene() != NULL && dynamic->isSleeping())
					{
						// A sleeping body is at rest by definition, and the restore
						// path sleeps it, which zeroes its velocity. Capturing whatever
						// residual velocity PhysX still reports for a body kept in an
						// active island would make capture and restore disagree, so it
						// is left at zero to match.
						out.flags |= StateFlag::eSLEEPING;
					}
					else
					{
						out.linearVelocity = dynamic->getLinearVelocity();
						out.angularVelocity = dynamic->getAngularVelocity();
					}
				}
			}
		}

		void RestoreRigid(PxwWorldEntry& entry, const RigidPayload& in)
		{
			PxRigidActor* actor = AsRigidActor(entry);
			if (actor == NULL)
			{
				return;
			}

			// Legal on a parked slot, and the only part of its state that is.
			actor->setGlobalPose(in.pose.ToPxTransform(), false);
			entry.restTicks = in.restTicks;

			PxRigidDynamic* dynamic = actor->is<PxRigidDynamic>();
			if (dynamic == NULL)
			{
				return;
			}

			const bool kinematic = (dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC);
			if (kinematic)
			{
				return;
			}

			// Everything below drives the simulation object a parked slot does not have.
			// Capture zeroes the same fields for a parked slot, so skipping them here
			// loses nothing. Restoring a rolled-back tick while any pool slot sat unspawned
			// used to reach clearForce this way and take the process down.
			if (dynamic->getScene() == NULL || IsParked(entry, *dynamic))
			{
				return;
			}

			// autowake is false throughout: waking a body that was asleep in the
			// snapshot would silently change the simulation being restored.
			dynamic->setLinearVelocity(in.linearVelocity, false);
			dynamic->setAngularVelocity(in.angularVelocity, false);
			dynamic->clearForce(PxForceMode::eFORCE);
			dynamic->clearForce(PxForceMode::eIMPULSE);
			dynamic->clearTorque(PxForceMode::eFORCE);
			dynamic->clearTorque(PxForceMode::eIMPULSE);

			// The sleeping flag is snapshotted, so it is restored directly. An awake
			// body has its wake counter re-pinned rather than restored: the pin is a
			// constant of the world, not a value the snapshot has to carry, and it is
			// what keeps PhysX's own sleep bookkeeping from running.
			if (in.flags & StateFlag::eSLEEPING)
			{
				if (!dynamic->isSleeping())
				{
					dynamic->putToSleep();
				}
			}
			else
			{
				if (dynamic->isSleeping())
				{
					dynamic->wakeUp();
				}
				dynamic->setWakeCounter(kNeverSleepWakeCounter);
			}
		}

		bool CaptureKinematic(const PxwWorldEntry& entry, KinematicPayload& payload)
		{
			std::memset(&payload, 0, sizeof(payload));
			CaptureRigid(entry, payload.body);
			if (payload.body.flags & StateFlag::eDISABLED) return true;
			auto* body = AsRigidActor(entry)->is<PxRigidDynamic>();
			return body && PxCaptureKinematicRollbackState(*body, payload.state);
		}

		bool RestoreKinematic(PxwWorldEntry& entry, const KinematicPayload& payload)
		{
			RestoreRigid(entry, payload.body);
			if (payload.body.flags & StateFlag::eDISABLED) return true;
			auto* body = AsRigidActor(entry)->is<PxRigidDynamic>();
			return body && PxRestoreKinematicRollbackState(*body, payload.state);
		}

		void CaptureArticulation(const PxwWorldEntry& entry, ArticulationPayload& header, PxReal* joints)
		{
			std::memset(&header, 0, sizeof(header));

			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL)
			{
				return;
			}

			header.rootPose = PxwTransformData(CanonicalPose(articulation->getRootGlobalPose()));
			header.rootLinearVelocity = articulation->getRootLinearVelocity();
			header.rootAngularVelocity = articulation->getRootAngularVelocity();
			header.wakeCounter = articulation->getWakeCounter();
			header.dofCount = entry.dofCount;
			header.linkCount = entry.linkCount;
			header.restTicks = entry.restTicks;

			if (articulation->getScene() != NULL && articulation->isSleeping())
			{
				header.flags |= StateFlag::eSLEEPING;
			}
			if (!entry.enabled)
			{
				header.flags |= StateFlag::eDISABLED;
			}

			if (entry.cache == NULL || entry.dofCount == 0)
			{
				return;
			}

			articulation->copyInternalStateToCache(*entry.cache, kArticulationCacheFlags);

			const size_t dofBytes = sizeof(PxReal) * entry.dofCount;
			std::memcpy(joints, entry.cache->jointPosition, dofBytes);
			std::memcpy(joints + entry.dofCount, entry.cache->jointVelocity, dofBytes);
			std::memcpy(joints + entry.dofCount * 2, entry.cache->jointForce, dofBytes);
		}

		void RestoreArticulation(PxwWorldEntry& entry, const ArticulationPayload& header, const PxReal* joints)
		{
			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL)
			{
				return;
			}

			entry.restTicks = header.restTicks;

			// Order matters, and getting it wrong is invisible until an articulation is
			// driven. setRootGlobalPose recomputes every descendant link's world pose from
			// the joint positions via teleportRootLink, and that recompute rebuilds the link
			// spatial velocities as if the joints were momentarily at rest -- it discards the
			// joint velocities. So the root state has to be restored first and the joint cache
			// applied last, or applyCache's velocity propagation is immediately clobbered.
			//
			// With the calls in the other order a rewind silently drained joint velocity on
			// every restore. A passive chain froze in place; a stiffly driven joint was worse,
			// because the servo pumped the mismatch between the restored (near-zero) velocity
			// and its target back in as energy every cold step, and the sample's pendulum spun
			// up to many times its warm speed. Measured bit-transparent to a warm run under
			// both solvers once reordered (see TestDrivenArticulationColdStepTransparency).
			articulation->setRootGlobalPose(header.rootPose.ToPxTransform(), false);
			articulation->setRootLinearVelocity(header.rootLinearVelocity, false);
			articulation->setRootAngularVelocity(header.rootAngularVelocity, false);

			if (header.dofCount != entry.dofCount)
			{
				LogMessage(PxErrorCode::eINVALID_PARAMETER,
					"UNDPWR: articulation DOF count changed between capture and restore; skipping joint state.\n");
			}
			else if (entry.cache != NULL && entry.dofCount > 0)
			{
				const size_t dofBytes = sizeof(PxReal) * entry.dofCount;
				std::memcpy(entry.cache->jointPosition, joints, dofBytes);
				std::memcpy(entry.cache->jointVelocity, joints + entry.dofCount, dofBytes);
				std::memcpy(entry.cache->jointForce, joints + entry.dofCount * 2, dofBytes);
				articulation->applyCache(*entry.cache, kArticulationCacheFlags, false);
			}

			if (articulation->getScene() == NULL)
			{
				return;
			}

			// An articulation's links carry the same per-body sleep bookkeeping as a
			// free rigid body, so the same reasoning applies: the sleeping flag is
			// restored, and an awake articulation has its wake counter re-pinned.
			if (header.flags & StateFlag::eSLEEPING)
			{
				if (!articulation->isSleeping())
				{
					articulation->putToSleep();
				}
			}
			else
			{
				if (articulation->isSleeping())
				{
					articulation->wakeUp();
				}
				articulation->setWakeCounter(kNeverSleepWakeCounter);
			}
		}

		// A vehicle is its chassis rigid body plus the drivetrain state the SDK
		// integrates. The chassis reuses the rigid path so it round-trips exactly the
		// way it did before vehicles carried a payload; the drivetrain state is owned
		// by PxwVehicle, which serialises only integrator values (see CaptureSnapshot).
		void CaptureVehicle(const PxwWorldEntry& entry, VehiclePayload& header, void* blob)
		{
			std::memset(&header, 0, sizeof(header));
			CaptureRigid(entry, header.chassis);
			header.driveMode = entry.driveMode;
			header.nbWheels = entry.nbWheels;

			PxwVehicle* vehicle = AsVehicle(entry);
			if (vehicle != NULL)
			{
				vehicle->CaptureSnapshot(blob, PxwVehicleSnapshotSize(
					static_cast<PxwVehicleDriveMode::Enum>(entry.driveMode), entry.nbWheels));
			}
		}

		void RestoreVehicle(PxwWorldEntry& entry, const VehiclePayload& header, const void* blob)
		{
			RestoreRigid(entry, header.chassis);

			PxwVehicle* vehicle = AsVehicle(entry);
			if (vehicle == NULL)
			{
				return;
			}

			// A layout mismatch means the vehicle was reconfigured between capture and
			// restore, which a rollback must never do; skip the blob rather than read
			// it against the wrong shape, mirroring the articulation DOF-count guard.
			if (header.driveMode != entry.driveMode || header.nbWheels != entry.nbWheels)
			{
				LogMessage(PxErrorCode::eINVALID_PARAMETER,
					"UNDPWR: vehicle wheel count or drive mode changed between capture and restore; skipping drivetrain state.\n");
				return;
			}

			vehicle->RestoreSnapshot(blob, PxwVehicleSnapshotSize(
				static_cast<PxwVehicleDriveMode::Enum>(entry.driveMode), entry.nbWheels));
		}

		void ApplyEnabled(PxwWorldEntry& entry, bool enabled)
		{
			const bool wasEnabled = entry.enabled;
			entry.enabled = enabled;

			switch (entry.kind)
			{
			case PxwHandleKind::eRIGID_DYNAMIC:
			case PxwHandleKind::eRIGID_KINEMATIC:
			case PxwHandleKind::eRIGID_STATIC:
			{
				PxActor* actor = static_cast<PxActor*>(entry.handle);
				if (actor != NULL)
				{
					actor->setActorFlag(PxActorFlag::eDISABLE_SIMULATION, !enabled);
				}
				break;
			}
			case PxwHandleKind::eARTICULATION:
			{
				// PhysX has no per-articulation simulation switch, so a parked
				// articulation is put to sleep instead. Callers are expected to move it
				// out of play as well.
				PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
				if (articulation != NULL && articulation->getScene() != NULL)
				{
					if (!enabled)
					{
						articulation->putToSleep();
					}
					else
					{
						articulation->wakeUp();
					}
				}
				break;
			}
			case PxwHandleKind::eVEHICLE:
			{
				// A parked vehicle disables simulation on its chassis, the same as a
				// rigid body. The chassis flag is also the single source of truth
				// VehicleStepScene reads to skip a disabled vehicle, so nothing advances
				// its drivetrain while it is out of play.
				PxwVehicle* vehicle = AsVehicle(entry);
				PxRigidBody* chassis = vehicle != NULL ? vehicle->GetActor() : NULL;
				if (chassis != NULL)
				{
					chassis->setActorFlag(PxActorFlag::eDISABLE_SIMULATION, !enabled);
				}
				break;
			}
			default:
				break;
			}

			// Parking clears the wake counter, and PhysX refuses to set it while an
			// actor is parked, so the pin has to be reapplied on the way back in. The
			// rest counter is left as it was: it only advances in UpdateSleepForWorld
			// and is otherwise carried in the snapshot, so a restore's value must not
			// be overwritten here.
			if (enabled && !wasEnabled)
			{
				PinWakeCounter(entry);
			}
		}
	}
}

using namespace pxw;

// ------------------------------------------------------------------ logging ----

void PxwSetLogCallback(PxwLogCallbackFn callback)
{
	gPxwLogSink = reinterpret_cast<PxwLogSink>(callback);
}

// -------------------------------------------------------------------- scene ----

PxScene* PxwCreateSceneEx(const PxwSceneDesc* desc)
{
	if (desc == NULL)
	{
		return NULL;
	}
	return GetGlobalPhysXWrapper().CreateSceneEx(*desc);
}

void PxwSceneSimulate(PxScene* scene, PxReal dt)
{
	if (scene == NULL)
	{
		return;
	}
	VehicleStepScene(scene, dt);
	scene->simulate(dt);
}

void PxwSceneFetchResults(PxScene* scene)
{
	if (scene == NULL)
	{
		return;
	}
	scene->fetchResults(true);
	scene->fetchResultsParticleSystem();
}

void PxwSceneStep(PxScene* scene, PxReal dt)
{
	PxwSceneSimulate(scene, dt);
	PxwSceneFetchResults(scene);
}

void PxwSceneResetContactState(PxScene* scene)
{
	if (scene == NULL)
	{
		return;
	}

	// PxScene::flushSimulation is only memory housekeeping; it does not drop the
	// persistent contact manifolds. resetFiltering is the documented way to make
	// PhysX discard existing contact pairs and regenerate them from scratch, which is
	// what a resimulated tick needs in order to see the same contacts the original
	// tick saw.
	const PxU32 actorCount = scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC | PxActorTypeFlag::eRIGID_STATIC);
	if (actorCount == 0)
	{
		return;
	}

	std::vector<PxActor*> actors(actorCount);
	scene->getActors(PxActorTypeFlag::eRIGID_DYNAMIC | PxActorTypeFlag::eRIGID_STATIC, actors.data(), actorCount, 0);

	for (PxU32 i = 0; i < actorCount; ++i)
	{
		scene->resetFiltering(*actors[i]);
	}
}

// ------------------------------------------------------- rigid body extras ----

void PxwSetRigidDynamicSolverIterations(PxRigidDynamic* actor, PxU32 positionIters, PxU32 velocityIters)
{
	if (actor != NULL)
	{
		actor->setSolverIterationCounts(positionIters, velocityIters);
	}
}

void PxwSetRigidDynamicSleepThreshold(PxRigidDynamic* actor, PxReal threshold)
{
	if (actor != NULL)
	{
		actor->setSleepThreshold(threshold);
	}
}

PxReal PxwGetRigidDynamicSleepThreshold(PxRigidDynamic* actor)
{
	return actor != NULL ? actor->getSleepThreshold() : 0.0f;
}

void PxwSetRigidDynamicWakeCounter(PxRigidDynamic* actor, PxReal wakeCounter)
{
	if (actor != NULL && actor->getScene() != NULL)
	{
		actor->setWakeCounter(wakeCounter);
	}
}

PxReal PxwGetRigidDynamicWakeCounter(PxRigidDynamic* actor)
{
	return actor != NULL ? actor->getWakeCounter() : 0.0f;
}

bool PxwIsRigidDynamicSleeping(PxRigidDynamic* actor)
{
	return actor != NULL && actor->getScene() != NULL && actor->isSleeping();
}

void PxwSetRigidBodyMassSpaceInertiaTensor(PxRigidBody* actor, const PxVec3* inertia)
{
	if (actor != NULL && inertia != NULL)
	{
		actor->setMassSpaceInertiaTensor(*inertia);
	}
}

void PxwGetRigidBodyMassSpaceInertiaTensor(PxRigidBody* actor, PxVec3* outInertia)
{
	if (outInertia == NULL)
	{
		return;
	}
	*outInertia = actor != NULL ? actor->getMassSpaceInertiaTensor() : PxVec3(0.0f);
}

void PxwSetRigidBodyCMassLocalPose(PxRigidBody* actor, const PxwTransformData* pose)
{
	if (actor != NULL && pose != NULL)
	{
		actor->setCMassLocalPose(pose->ToPxTransform());
	}
}

void PxwSetActorSimulationEnabled(PxActor* actor, bool enabled)
{
	if (actor != NULL)
	{
		actor->setActorFlag(PxActorFlag::eDISABLE_SIMULATION, !enabled);
	}
}

void PxwApplyDeterministicRigidDefaults(PxRigidDynamic* actor, PxU32 positionIters, PxU32 velocityIters)
{
	if (actor == NULL)
	{
		return;
	}
	actor->setSolverIterationCounts(positionIters, velocityIters);

	// Speculative CCD changes contact generation based on velocity history, which
	// makes a restored state behave differently from the state it was captured from.
	actor->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, false);
	actor->setMaxDepenetrationVelocity(3.0f);
}

// -------------------------------------------------------- body gameplay I/O ----
//
// The reads and writes gameplay applies to a single body inside a step handler. They
// take a PxActor* directly, which is the handle the registry stored, and forward to
// the matching PxRigidBody / PxRigidActor call. See Documentation/NativeGameplayApi.md
// in the managed package for the contract. A force applied here is accumulated by
// PhysX and cleared on the next step, so a replayed step that applies the same force to
// the same restored state reproduces the original; nothing else is needed to make them
// deterministic, because the framework fixes the order the step handlers run in.

void PxwBodyAddForce(PxActor* actor, const PxVec3* force, PxU32 mode)
{
	if (actor == NULL || force == NULL)
	{
		return;
	}
	PxRigidBody* body = actor->is<PxRigidBody>();
	if (body == NULL || body->getScene() == NULL || IsSimulationDisabled(*body))
	{
		return;
	}
	if (body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
	{
		return;
	}
	body->addForce(*force, ToForceMode(mode));
}

void PxwBodyAddTorque(PxActor* actor, const PxVec3* torque, PxU32 mode)
{
	if (actor == NULL || torque == NULL)
	{
		return;
	}
	PxRigidBody* body = actor->is<PxRigidBody>();
	if (body == NULL || body->getScene() == NULL || IsSimulationDisabled(*body))
	{
		return;
	}
	if (body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
	{
		return;
	}
	body->addTorque(*torque, ToForceMode(mode));
}

void PxwBodyGetPose(PxActor* actor, PxwPose* outPose)
{
	if (outPose == NULL)
	{
		return;
	}
	PxRigidActor* rigid = actor != NULL ? actor->is<PxRigidActor>() : NULL;
	*outPose = PxwPose(rigid != NULL ? rigid->getGlobalPose() : PxTransform(PxIdentity));
}

void PxwBodyTeleport(PxActor* actor, const PxwPose* pose, const PxVec3* velocity, const PxVec3* angularVelocity)
{
	if (actor == NULL || pose == NULL)
	{
		return;
	}
	PxRigidActor* rigid = actor->is<PxRigidActor>();
	if (rigid == NULL)
	{
		return;
	}

	// A placement, not a physical move: the pose is set directly rather than integrated,
	// which is what bringing a pooled body into play needs.
	rigid->setGlobalPose(pose->ToPxTransform(), false);

	PxRigidDynamic* dynamic = rigid->is<PxRigidDynamic>();
	if (dynamic == NULL)
	{
		return;
	}
	if (dynamic->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
	{
		return;
	}

	// Velocity, the accumulators and the wake counter all drive the simulation object,
	// which a parked slot does not have. Placing a body that is still parked is
	// legitimate -- the pose above is the placement -- so the rest is simply skipped;
	// the caller enables the slot and the spawn state lands then.
	if (dynamic->getScene() == NULL || IsSimulationDisabled(*dynamic))
	{
		return;
	}

	dynamic->setLinearVelocity(velocity != NULL ? *velocity : PxVec3(0.0f), false);
	dynamic->setAngularVelocity(angularVelocity != NULL ? *angularVelocity : PxVec3(0.0f), false);
	dynamic->clearForce(PxForceMode::eFORCE);
	dynamic->clearForce(PxForceMode::eIMPULSE);
	dynamic->clearTorque(PxForceMode::eFORCE);
	dynamic->clearTorque(PxForceMode::eIMPULSE);

	// Re-pin the wake counter the way a restore does, so a body brought out of a pool is
	// awake and simulated rather than inheriting whatever sleep state the slot last held.
	dynamic->setWakeCounter(kNeverSleepWakeCounter);
}

void PxwBodyGetLinearVelocity(PxActor* actor, PxVec3* outVelocity)
{
	if (outVelocity == NULL)
	{
		return;
	}
	PxRigidBody* body = actor != NULL ? actor->is<PxRigidBody>() : NULL;
	*outVelocity = body != NULL ? body->getLinearVelocity() : PxVec3(0.0f);
}

void PxwBodySetLinearVelocity(PxActor* actor, const PxVec3* velocity)
{
	if (actor == NULL || velocity == NULL)
	{
		return;
	}
	// The velocity setters live on PxRigidDynamic, not PxRigidBody: an articulation link
	// is a body but its velocity is a solver output that cannot be written directly.
	PxRigidDynamic* body = actor->is<PxRigidDynamic>();
	if (body == NULL || body->getScene() == NULL || IsSimulationDisabled(*body))
	{
		return;
	}
	if (body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
	{
		return;
	}
	// autowake false: waking a body that was asleep would change the simulation being
	// driven; the framework owns wake state through its pinned wake counter.
	body->setLinearVelocity(*velocity, false);
}

void PxwBodyGetAngularVelocity(PxActor* actor, PxVec3* outVelocity)
{
	if (outVelocity == NULL)
	{
		return;
	}
	PxRigidBody* body = actor != NULL ? actor->is<PxRigidBody>() : NULL;
	*outVelocity = body != NULL ? body->getAngularVelocity() : PxVec3(0.0f);
}

void PxwBodySetAngularVelocity(PxActor* actor, const PxVec3* velocity)
{
	if (actor == NULL || velocity == NULL)
	{
		return;
	}
	// See PxwBodySetLinearVelocity: the setter is a PxRigidDynamic member.
	PxRigidDynamic* body = actor->is<PxRigidDynamic>();
	if (body == NULL || body->getScene() == NULL || IsSimulationDisabled(*body))
	{
		return;
	}
	if (body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)
	{
		return;
	}
	body->setAngularVelocity(*velocity, false);
}

float PxwBodyGetMass(PxActor* actor)
{
	PxRigidBody* body = actor != NULL ? actor->is<PxRigidBody>() : NULL;
	return body != NULL ? body->getMass() : 0.0f;
}

// --------------------------------------------------------------------- mass ----

namespace
{
	// A diagonalisation is free to return either q or -q for the same rotation, and
	// which one comes out depends on the last bits of the input. Pick one, so that two
	// peers whose tensors differ imperceptibly cannot end up storing opposite
	// quaternions and hashing differently.
	PxQuat CanonicalSign(const PxQuat& q)
	{
		if (q.w > 0.0f) return q;
		if (q.w < 0.0f) return PxQuat(-q.x, -q.y, -q.z, -q.w);

		// w is exactly zero, a half turn. Fall through the axis components in a fixed
		// order so the choice is still total.
		if (q.x != 0.0f) return q.x > 0.0f ? q : PxQuat(-q.x, -q.y, -q.z, -q.w);
		if (q.y != 0.0f) return q.y > 0.0f ? q : PxQuat(-q.x, -q.y, -q.z, -q.w);
		if (q.z != 0.0f) return q.z > 0.0f ? q : PxQuat(-q.x, -q.y, -q.z, -q.w);
		return q;
	}

	// One shape's contribution to the body, in a form that can be ordered.
	//
	// Summing has to happen in a fixed order because floating point addition is not
	// associative, and attachment order is a fragile thing to rely on: it depends on
	// how a prefab was authored and on the order a loader happens to walk a hierarchy.
	// Sorting on the contribution itself removes the dependency, and it does so without
	// looking at mesh pointers, which differ between peers anyway.
	//
	// Two entries that compare equal are byte-identical, so their relative order cannot
	// change the sum. The comparison orders by raw bytes: the ordering it produces is
	// arbitrary but identical on every peer of the same architecture, which is the same
	// condition PhysX already requires for determinism.
	struct ShapeContribution
	{
		PxMassProperties props;
		PxTransform pose;

		bool operator<(const ShapeContribution& other) const
		{
			return std::memcmp(this, &other, sizeof(ShapeContribution)) < 0;
		}
	};
}

PxI32 PxwComputeMassProperties(PxRigidBody* actor, PxReal density, PxReal isotropyTolerance,
                               bool includeNonSimShapes, PxwMassProperties* out)
{
	if (actor == NULL || out == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	if (!(density > 0.0f))
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwComputeMassProperties: density must be positive");
		return PxwResult::eBAD_FORMAT;
	}
	if (isotropyTolerance < 0.0f)
	{
		isotropyTolerance = PXW_DEFAULT_ISOTROPY_TOLERANCE;
	}

	*out = PxwMassProperties();

	const PxU32 shapeCount = actor->getNbShapes();
	if (shapeCount == 0)
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwComputeMassProperties: actor has no shapes");
		return PxwResult::eBAD_FORMAT;
	}

	std::vector<PxShape*> shapes(shapeCount, static_cast<PxShape*>(NULL));
	actor->getShapes(shapes.data(), shapeCount);

	std::vector<ShapeContribution> contributions;
	contributions.reserve(shapeCount);

	for (PxU32 i = 0; i < shapeCount; ++i)
	{
		PxShape* shape = shapes[i];
		if (shape == NULL)
		{
			continue;
		}
		if (!includeNonSimShapes && !(shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE))
		{
			continue;
		}

		ShapeContribution contribution;
		std::memset(&contribution, 0, sizeof(contribution));
		contribution.props = PxMassProperties(shape->getGeometry()) * density;
		contribution.pose = shape->getLocalPose();
		contributions.push_back(contribution);
	}

	if (contributions.empty())
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwComputeMassProperties: actor has no shapes that contribute mass");
		return PxwResult::eBAD_FORMAT;
	}

	// Canonical summation order, so the answer does not depend on how the shapes
	// happened to be attached. See ShapeContribution.
	std::sort(contributions.begin(), contributions.end());

	std::vector<PxMassProperties> props;
	std::vector<PxTransform> poses;
	props.reserve(contributions.size());
	poses.reserve(contributions.size());
	for (size_t i = 0; i < contributions.size(); ++i)
	{
		props.push_back(contributions[i].props);
		poses.push_back(contributions[i].pose);
	}

	const PxMassProperties total = PxMassProperties::sum(props.data(), poses.data(), static_cast<PxU32>(props.size()));
	if (!(total.mass > 0.0f))
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwComputeMassProperties: computed mass is not positive");
		return PxwResult::eBAD_FORMAT;
	}

	PxQuat massFrame(PxIdentity);
	PxVec3 diagonal = PxMassProperties::getMassSpaceInertia(total.inertiaTensor, massFrame);

	const PxReal largest = PxMax(diagonal.x, PxMax(diagonal.y, diagonal.z));
	const PxReal smallest = PxMin(diagonal.x, PxMin(diagonal.y, diagonal.z));
	out->anisotropy = largest > 0.0f ? (largest - smallest) / largest : 0.0f;

	if (!(diagonal.x > 0.0f) || !(diagonal.y > 0.0f) || !(diagonal.z > 0.0f))
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwComputeMassProperties: inertia tensor has non-positive principal moments");
		return PxwResult::eBAD_FORMAT;
	}

	PxVec3 centerOfMass = total.centerOfMass;

	if (out->anisotropy <= isotropyTolerance)
	{
		// The body is inertially close enough to a sphere that its principal axes carry
		// no information, only noise. Collapsing to the identity costs at most
		// `anisotropy` in each moment, and buys a mass frame that cannot swing under a
		// last-bit change in the inputs. It also leaves the actor pose round trip exact,
		// since a rotated mass frame is what makes it lossy.
		const PxReal mean = (diagonal.x + diagonal.y + diagonal.z) / 3.0f;
		diagonal = PxVec3(mean, mean, mean);
		massFrame = PxQuat(PxIdentity);
		out->massFrameCollapsed = 1;

		// Collapsing the frame is not enough on its own. A near-spherical compound --
		// a core sphere with a ring of offset spikes, say -- also has a centre of mass
		// that is a sum of per-shape contributions, and that sum is a last-bit
		// different on a peer whose floating point rounds differently. A COM that far
		// off origin is indistinguishable from origin for a body this close to a
		// uniform sphere, so snap it: a tiny, physically meaningless offset is not
		// worth a desync the moment the body shares a solver island. The threshold is
		// a fraction of the radius of gyration sqrt(meanI / mass), the body's own
		// length scale, so it scales with the body rather than being an absolute epsilon.
		const PxReal radiusOfGyration = (mean > 0.0f && total.mass > 0.0f)
			? PxSqrt(mean / total.mass) : 0.0f;
		const PxReal snapThreshold = 0.001f * radiusOfGyration;
		if (centerOfMass.magnitude() <= snapThreshold)
		{
			centerOfMass = PxVec3(0.0f);
		}
	}
	else
	{
		massFrame = CanonicalSign(massFrame.getNormalized());

		if (out->anisotropy < 0.05f)
		{
			char message[256];
			snprintf(message, sizeof(message),
				"PxwComputeMassProperties: principal moments differ by only %.3f%%, so the mass frame is "
				"ill conditioned. Replicate PxwMassProperties rather than recomputing it per peer, or raise "
				"the isotropy tolerance above %.4f to collapse the frame.",
				double(out->anisotropy) * 100.0, double(out->anisotropy));
			PxwLog(PxwLogSeverity::eWARNING, message);
		}
	}

	out->mass = total.mass;
	out->inertia = diagonal;
	out->cMassLocalPose = PxwPose(PxTransform(centerOfMass, massFrame));
	out->shapeCount = static_cast<PxU32>(props.size());

	return PxwResult::eOK;
}

PxI32 PxwApplyMassProperties(PxRigidBody* actor, const PxwMassProperties* props)
{
	if (actor == NULL || props == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	if (!(props->mass > 0.0f) || !(props->inertia.x > 0.0f) || !(props->inertia.y > 0.0f) || !(props->inertia.z > 0.0f))
	{
		PxwLog(PxwLogSeverity::eERROR, "PxwApplyMassProperties: mass and inertia must all be positive");
		return PxwResult::eBAD_FORMAT;
	}

	// Order matters only in that the mass frame must be set through setCMassLocalPose,
	// which preserves the actor pose. Mass and inertia are independent of it.
	actor->setMass(props->mass);
	actor->setMassSpaceInertiaTensor(props->inertia);
	actor->setCMassLocalPose(props->cMassLocalPose.ToPxTransform());

	return PxwResult::eOK;
}

PxI32 PxwSetupDeterministicMass(PxRigidBody* actor, PxReal density, PxReal isotropyTolerance,
                                bool includeNonSimShapes, PxwMassProperties* out)
{
	PxwMassProperties computed;
	const PxI32 result = PxwComputeMassProperties(actor, density, isotropyTolerance, includeNonSimShapes, &computed);
	if (result != PxwResult::eOK)
	{
		return result;
	}

	const PxI32 applied = PxwApplyMassProperties(actor, &computed);
	if (out != NULL)
	{
		*out = computed;
	}
	return applied;
}

PxU64 PxwHashMassProperties(const PxwMassProperties* props)
{
	if (props == NULL)
	{
		return 0;
	}

	// Only the fields that change the simulation. anisotropy and massFrameCollapsed are
	// diagnostics derived from them, so including them would add nothing but would make
	// the hash sensitive to a tolerance change that did not alter the outcome.
	PxU64 hash = kFnvOffsetBasis;
	hash = FnvAccumulate(hash, &props->mass, sizeof(props->mass));
	hash = FnvAccumulate(hash, &props->inertia, sizeof(props->inertia));
	hash = FnvAccumulate(hash, &props->cMassLocalPose, sizeof(props->cMassLocalPose));
	hash = FnvAccumulate(hash, &props->shapeCount, sizeof(props->shapeCount));
	return hash;
}

PxI32 PxwGetMassProperties(PxRigidBody* actor, PxwMassProperties* out)
{
	if (actor == NULL || out == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}

	*out = PxwMassProperties();
	out->mass = actor->getMass();
	out->inertia = actor->getMassSpaceInertiaTensor();
	out->cMassLocalPose = PxwPose(actor->getCMassLocalPose());
	out->shapeCount = actor->getNbShapes();

	const PxVec3& d = out->inertia;
	const PxReal largest = PxMax(d.x, PxMax(d.y, d.z));
	const PxReal smallest = PxMin(d.x, PxMin(d.y, d.z));
	out->anisotropy = largest > 0.0f ? (largest - smallest) / largest : 0.0f;

	return PxwResult::eOK;
}

// -------------------------------------------------------------------- world ----

PxwWorld* PxwWorldCreate(const PxwSceneDesc* desc)
{
	if (desc == NULL)
	{
		return NULL;
	}

	// Force the notification-adding filter shader on for every world, so the event callback
	// below has contacts and triggers to collect. The shader changes no collision or solve
	// decision, so this does not affect the simulation the rest of the layer is measured on.
	PxwSceneDesc sceneDesc = *desc;
	sceneDesc.flags |= PxwSceneFlag::eENABLE_CONTACT_EVENTS;

	PxScene* scene = GetGlobalPhysXWrapper().CreateSceneEx(sceneDesc);
	if (scene == NULL)
	{
		return NULL;
	}

	PxwWorld* world = new PxwWorld();
	world->scene = scene;
	scene->setSimulationEventCallback(&world->events);
	return world;
}

void PxwWorldDestroy(PxwWorld* world)
{
	if (world == NULL)
	{
		return;
	}

	if (world->simulating)
	{
		PxwWorldFetchResults(world);
	}

	// Detach every retained native handle explicitly. In particular, PxwVehicle
	// tracks its own in-scene flag and scene pointer; releasing the PxScene alone
	// leaves that bookkeeping stale and the next rebuilt world would step a chassis
	// that was never inserted into its replacement scene.
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		if (world->scene != NULL)
		{
			RemoveEntryFromScene(world->scene, world->entries[i]);
		}
		else
		{
			ReleaseArticulationCache(world->entries[i]);
		}
	}
	world->entries.clear();

	if (world->scene != NULL)
	{
		GetGlobalPhysXWrapper().ReleaseScene(world->scene);
		world->scene = NULL;
	}

	delete world;
}

PxScene* PxwWorldGetScene(PxwWorld* world)
{
	return world != NULL ? world->scene : NULL;
}

PxU32 PxwWorldIsGpuDynamicsEnabled(PxwWorld* world)
{
	if (world == NULL || world->scene == NULL)
	{
		return 0u;
	}
	return (world->scene->getFlags() & PxSceneFlag::eENABLE_GPU_DYNAMICS) ? 1u : 0u;
}

PxI32 PxwWorldRegister(PxwWorld* world, PxU32 stableId, void* handle, PxU32 kind)
{
	if (world == NULL || handle == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	if (kind > PxwHandleKind::eVEHICLE)
	{
		return PxwResult::eNULL_ARGUMENT;
	}

	const size_t insertAt = world->LowerBound(stableId);
	if (insertAt < world->entries.size() && world->entries[insertAt].stableId == stableId)
	{
		// Re-registering an ID that is queued for removal simply revives it, which is
		// what a pool does when an object is recycled in the same tick it was freed.
		PxwWorldEntry& existing = world->entries[insertAt];
		if (existing.pendingRemove && existing.handle == handle)
		{
			existing.pendingRemove = false;
			return PxwResult::eOK;
		}
		return PxwResult::eDUPLICATE_ID;
	}

	PxwWorldEntry entry;
	entry.stableId = stableId;
	entry.kind = kind;
	entry.handle = handle;
	entry.pendingAdd = true;

	if (kind == PxwHandleKind::eARTICULATION)
	{
		PxArticulationReducedCoordinate* articulation = static_cast<PxArticulationReducedCoordinate*>(handle);
		entry.dofCount = articulation->getDofs();
		entry.linkCount = articulation->getNbLinks();
	}
	else if (kind == PxwHandleKind::eVEHICLE)
	{
		// The axle description is fixed before Finalize and never changes, so the
		// wheel count and drive mode are stable for the life of the registration --
		// the vehicle equivalent of an articulation's DOF count.
		PxwVehicle* vehicle = static_cast<PxwVehicle*>(handle);
		entry.nbWheels = vehicle->GetWheelCount();
		entry.driveMode = static_cast<PxU32>(vehicle->GetDriveMode());
	}

	world->entries.insert(world->entries.begin() + static_cast<std::ptrdiff_t>(insertAt), entry);
	return PxwResult::eOK;
}

PxI32 PxwWorldUnregister(PxwWorld* world, PxU32 stableId)
{
	if (world == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}

	const PxI32 index = world->Find(stableId);
	if (index < 0)
	{
		return PxwResult::eUNKNOWN_ID;
	}

	PxwWorldEntry& entry = world->entries[static_cast<size_t>(index)];
	entry.pendingRemove = true;
	entry.pendingAdd = false;
	return PxwResult::eOK;
}

PxI32 PxwWorldCommitPending(PxwWorld* world)
{
	if (world == NULL || world->scene == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	if (world->simulating)
	{
		return PxwResult::eBUSY;
	}

	// Removals first, then additions, both in ascending stable-ID order. Every peer
	// therefore issues an identical sequence of scene mutations regardless of the
	// order in which gameplay code requested them.
	for (size_t i = world->entries.size(); i-- > 0; )
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!entry.pendingRemove)
		{
			continue;
		}
		RemoveEntryFromScene(world->scene, entry);
		ReleaseArticulationCache(entry);
		world->entries.erase(world->entries.begin() + static_cast<std::ptrdiff_t>(i));
	}

	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!entry.pendingAdd)
		{
			continue;
		}
		AddEntryToScene(world->scene, entry);
		entry.pendingAdd = false;

		if (!entry.enabled)
		{
			ApplyEnabled(entry, false);
		}
		else
		{
			// A body only has a wake counter worth setting once it is in a scene, so
			// the pin is applied here rather than at registration. It stays pinned
			// while awake; framework sleeping is what takes it down again.
			PinWakeCounter(entry);
		}
	}

	// The scene actor set just changed, so the query reverse index is rebuilt to match.
	RebuildActorLookup(*world);

	return PxwResult::eOK;
}

PxU32 PxwWorldGetEntryCount(PxwWorld* world)
{
	return world != NULL ? static_cast<PxU32>(world->entries.size()) : 0u;
}

void* PxwWorldFindHandle(PxwWorld* world, PxU32 stableId)
{
	if (world == NULL)
	{
		return NULL;
	}
	const PxI32 index = world->Find(stableId);
	return index >= 0 ? world->entries[static_cast<size_t>(index)].handle : NULL;
}

PxI32 PxwWorldSetEntryEnabled(PxwWorld* world, PxU32 stableId, bool enabled)
{
	if (world == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	const PxI32 index = world->Find(stableId);
	if (index < 0)
	{
		return PxwResult::eUNKNOWN_ID;
	}
	ApplyEnabled(world->entries[static_cast<size_t>(index)], enabled);
	return PxwResult::eOK;
}

PxI32 PxwWorldSetSleepParams(PxwWorld* world, PxReal linearThreshold, PxReal angularThreshold, PxU32 sleepTicks)
{
	if (world == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}

	world->sleepLinThresholdSq = linearThreshold * linearThreshold;
	world->sleepAngThresholdSq = angularThreshold * angularThreshold;
	world->sleepTicks = sleepTicks;

	// Intended to be called once at world creation, before anything is committed, so
	// this loop usually does nothing. It exists so a later call is still well
	// defined: awake bodies keep their pin and restart their rest counter, and
	// anything the framework had already slept is left alone until it is next touched.
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!entry.inScene || !entry.enabled)
		{
			continue;
		}
		entry.restTicks = 0;
		PinWakeCounter(entry);
	}

	return PxwResult::eOK;
}

void PxwWorldSimulate(PxwWorld* world, PxReal dt)
{
	if (world == NULL || world->scene == NULL || world->simulating)
	{
		return;
	}
	world->simulating = true;

	// Log the inherited FP mode for the first few steps, then pin a canonical one for the
	// solve. The solve runs on this calling thread (0 worker threads), so pinning here and
	// restoring in fetchResults covers the whole step regardless of what Unity left the
	// thread in. Restored after fetchResults, so the C#-side read of the MXCSR still shows
	// the caller's own value for comparison.
	if (gFpuDiagLogsLeft > 0)
	{
		--gFpuDiagLogsLeft;
		const PxU32 csr = ReadMxcsr();
		char buffer[192];
		std::snprintf(buffer, sizeof(buffer),
			"UNDPWR: stepping-thread MXCSR = 0x%04X (FTZ=%u DAZ=%u RC=%u) before the solve; "
			"pinning round-to-nearest with denormals kept.\n",
			csr, (csr & kMxcsrFtz) ? 1u : 0u, (csr & kMxcsrDaz) ? 1u : 0u,
			(csr & kMxcsrRcMask) >> 13);
		PxwLog(PxwLogSeverity::eINFO, buffer);
	}
	world->savedFpu = CanonicaliseFpu();

	// Contacts and triggers are reported during fetchResults; clear the buffers here so
	// they hold exactly this step's events when the drain runs afterwards.
	world->events.Clear();
	PxwSceneSimulate(world->scene, dt);
}

void PxwWorldFetchResults(PxwWorld* world)
{
	if (world == NULL || world->scene == NULL || !world->simulating)
	{
		return;
	}
	PxwSceneFetchResults(world->scene);
	world->simulating = false;

	// After fetchResults so it sees post-step velocities, and before the caller
	// captures, so the sleep decision it makes is part of the recorded state. Runs
	// under the pinned mode too, so its threshold comparisons match on every peer.
	UpdateSleepForWorld(*world);

	// The solve is done; hand the thread back to the caller in the mode it had.
	RestoreFpu(world->savedFpu);
}

void PxwWorldStep(PxwWorld* world, PxReal dt)
{
	PxwWorldSimulate(world, dt);
	PxwWorldFetchResults(world);
}

void PxwWorldResetContactState(PxwWorld* world)
{
	PxwWorldResetContactStateEx(world, PxwContactResetMode::eRESET_FILTERING);
}

void PxwWorldResetContactStateEx(PxwWorld* world, PxU32 mode)
{
	if (world == NULL || world->scene == NULL || world->simulating || mode == PxwContactResetMode::eNONE)
	{
		return;
	}

	PxScene* scene = world->scene;

	// Both modes iterate the registry rather than the scene's actor list, so the
	// order is the stable-ID order every peer shares.
	if (mode == PxwContactResetMode::eRESET_FILTERING)
	{
		for (size_t i = 0; i < world->entries.size(); ++i)
		{
			PxwWorldEntry& entry = world->entries[i];
			if (!entry.inScene)
			{
				continue;
			}

			if (entry.kind == PxwHandleKind::eARTICULATION)
			{
				PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
				if (articulation == NULL)
				{
					continue;
				}
				const PxU32 linkCount = articulation->getNbLinks();
				std::vector<PxArticulationLink*> links(linkCount);
				articulation->getLinks(links.data(), linkCount, 0);
				for (PxU32 link = 0; link < linkCount; ++link)
				{
					scene->resetFiltering(*links[link]);
				}
				continue;
			}

			PxRigidActor* actor = AsRigidActor(entry);
			if (actor != NULL)
			{
				scene->resetFiltering(*actor);
			}
		}
		return;
	}

	// eREINSERT: tear the scene down and rebuild it. Removals run in descending
	// stable-ID order and additions in ascending order, mirroring PxwWorldCommitPending
	// so the resulting scene composition is identical to a freshly built world.
	for (size_t i = world->entries.size(); i-- > 0; )
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!entry.inScene)
		{
			continue;
		}
		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			// The cache is tied to the articulation, not the scene, so it survives.
			scene->removeArticulation(*static_cast<PxArticulationReducedCoordinate*>(entry.handle));
		}
		else if (entry.kind == PxwHandleKind::eVEHICLE)
		{
			// Route through the wrapper rather than pulling the chassis out raw, so the
			// vehicle's own scene bookkeeping stays coherent and the per-scene step list
			// is kept in step. wakeOnLostTouch is false, as for rigids, so the reinsert
			// does not perturb the sleep state about to be restored.
			PxwVehicle* vehicle = AsVehicle(entry);
			if (vehicle != NULL)
			{
				VehicleUnregister(vehicle);
				vehicle->RemoveFromScene(false);
			}
		}
		else
		{
			PxRigidActor* actor = AsRigidActor(entry);
			if (actor != NULL)
			{
				// wakeOnLostTouch would perturb the very sleep state being restored.
				scene->removeActor(*actor, false);
			}
		}
	}

	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!entry.inScene)
		{
			continue;
		}
		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			scene->addArticulation(*static_cast<PxArticulationReducedCoordinate*>(entry.handle));
		}
		else if (entry.kind == PxwHandleKind::eVEHICLE)
		{
			// Mirror of the removal loop: the wrapper re-adds the chassis and the step
			// list re-registers, exactly as AddEntryToScene does for a fresh add.
			PxwVehicle* vehicle = AsVehicle(entry);
			if (vehicle != NULL)
			{
				vehicle->AddToScene();
				VehicleRegister(scene, vehicle);
			}
		}
		else
		{
			PxRigidActor* actor = AsRigidActor(entry);
			if (actor != NULL)
			{
				scene->addActor(*actor);
			}
		}
	}
}

// -------------------------------------------------------------------- state ----

PxU32 PxwWorldStateSize(PxwWorld* world)
{
	if (world == NULL)
	{
		return 0;
	}

	PxU32 total = static_cast<PxU32>(sizeof(StateHeader));
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (!IsCaptured(entry))
		{
			continue;
		}
		total += static_cast<PxU32>(sizeof(EntryHeader)) + PayloadSize(entry);
	}
	return total;
}

PxU32 PxwWorldCaptureState(PxwWorld* world, void* dst, PxU32 capacity, PxU64* outHash)
{
	if (world == NULL || dst == NULL)
	{
		return 0;
	}
	if (world->simulating)
	{
		LogMessage(PxErrorCode::eINVALID_OPERATION, "UNDPWR: cannot capture state while the scene is simulating.\n");
		return 0;
	}

	const PxU32 required = PxwWorldStateSize(world);
	if (capacity < required)
	{
		return 0;
	}

	PxU8* cursor = static_cast<PxU8*>(dst);
	StateHeader* header = reinterpret_cast<StateHeader*>(cursor);
	cursor += sizeof(StateHeader);

	PxU32 captured = 0;
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!IsCaptured(entry))
		{
			continue;
		}

		EntryHeader* entryHeader = reinterpret_cast<EntryHeader*>(cursor);
		entryHeader->stableId = entry.stableId;
		entryHeader->kind = entry.kind;
		entryHeader->payloadBytes = PayloadSize(entry);
		entryHeader->reserved = 0;
		cursor += sizeof(EntryHeader);

		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			ArticulationPayload* payload = reinterpret_cast<ArticulationPayload*>(cursor);
			PxReal* joints = reinterpret_cast<PxReal*>(cursor + sizeof(ArticulationPayload));
			CaptureArticulation(entry, *payload, joints);
		}
		else if (entry.kind == PxwHandleKind::eVEHICLE)
		{
			VehiclePayload* payload = reinterpret_cast<VehiclePayload*>(cursor);
			void* blob = cursor + sizeof(VehiclePayload);
			CaptureVehicle(entry, *payload, blob);
		}
		else if (entry.kind == PxwHandleKind::eRIGID_KINEMATIC)
		{
			if (!CaptureKinematic(entry, *reinterpret_cast<KinematicPayload*>(cursor))) return 0;
		}
		else
		{
			RigidPayload* payload = reinterpret_cast<RigidPayload*>(cursor);
			CaptureRigid(entry, *payload);
		}

		cursor += entryHeader->payloadBytes;
		++captured;
	}

	const PxU32 written = static_cast<PxU32>(cursor - static_cast<PxU8*>(dst));
	header->magic = kStateMagic;
	header->version = kStateVersion;
	header->entryCount = captured;
	header->totalBytes = written;

	if (outHash != NULL)
	{
		// The header is included so a changed entry count is itself a hash change.
		*outHash = FnvAccumulate(kFnvOffsetBasis, dst, written);
	}

	return written;
}

PxI32 PxwWorldRestoreState(PxwWorld* world, const void* src, PxU32 size)
{
	if (world == NULL || src == NULL)
	{
		return PxwResult::eNULL_ARGUMENT;
	}
	if (world->simulating)
	{
		return PxwResult::eBUSY;
	}
	if (size < sizeof(StateHeader))
	{
		return PxwResult::eBAD_FORMAT;
	}

	const PxU8* cursor = static_cast<const PxU8*>(src);
	const PxU8* end = cursor + size;

	const StateHeader* header = reinterpret_cast<const StateHeader*>(cursor);
	cursor += sizeof(StateHeader);

	if (header->magic != kStateMagic)
	{
		return PxwResult::eBAD_FORMAT;
	}
	if (header->version != kStateVersion)
	{
		return PxwResult::eVERSION_MISMATCH;
	}
	if (header->totalBytes > size)
	{
		return PxwResult::eBAD_FORMAT;
	}

	bool sawUnknownEntry = false;

	for (PxU32 i = 0; i < header->entryCount; ++i)
	{
		if (cursor + sizeof(EntryHeader) > end)
		{
			return PxwResult::eBAD_FORMAT;
		}

		const EntryHeader* entryHeader = reinterpret_cast<const EntryHeader*>(cursor);
		cursor += sizeof(EntryHeader);

		if (cursor + entryHeader->payloadBytes > end)
		{
			return PxwResult::eBAD_FORMAT;
		}

		const PxI32 index = world->Find(entryHeader->stableId);
		if (index < 0)
		{
			// The snapshot references a body this peer does not have. Keep restoring
			// the rest so the caller can diff, but report the mismatch.
			sawUnknownEntry = true;
			cursor += entryHeader->payloadBytes;
			continue;
		}

		PxwWorldEntry& entry = world->entries[static_cast<size_t>(index)];
		if (entry.kind != entryHeader->kind)
		{
			sawUnknownEntry = true;
			cursor += entryHeader->payloadBytes;
			continue;
		}

		if (entryHeader->payloadBytes != PayloadSize(entry)) return PxwResult::eBAD_FORMAT;

		// Parked state is applied before the rest, not after: how much of an entry can be
		// restored depends on whether it is parked, so it has to match the snapshot first.
		// With it applied afterwards, rewinding past a despawn left the respawned body on
		// whatever velocity it happened to carry -- the restore had skipped the velocity as
		// belonging to a parked slot, and the enable that followed brought it back anyway.
		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			const ArticulationPayload* payload = reinterpret_cast<const ArticulationPayload*>(cursor);
			const PxReal* joints = reinterpret_cast<const PxReal*>(cursor + sizeof(ArticulationPayload));
			ApplyEnabled(entry, (payload->flags & StateFlag::eDISABLED) == 0);
			RestoreArticulation(entry, *payload, joints);
		}
		else if (entry.kind == PxwHandleKind::eVEHICLE)
		{
			const VehiclePayload* payload = reinterpret_cast<const VehiclePayload*>(cursor);
			const void* blob = cursor + sizeof(VehiclePayload);
			ApplyEnabled(entry, (payload->chassis.flags & StateFlag::eDISABLED) == 0);
			RestoreVehicle(entry, *payload, blob);
		}
		else if (entry.kind == PxwHandleKind::eRIGID_KINEMATIC)
		{
			const auto& payload = *reinterpret_cast<const KinematicPayload*>(cursor);
			ApplyEnabled(entry, (payload.body.flags & StateFlag::eDISABLED) == 0);
			if (!RestoreKinematic(entry, payload)) return PxwResult::eBAD_FORMAT;
		}
		else
		{
			const RigidPayload* payload = reinterpret_cast<const RigidPayload*>(cursor);
			ApplyEnabled(entry, (payload->flags & StateFlag::eDISABLED) == 0);
			RestoreRigid(entry, *payload);
		}

		cursor += entryHeader->payloadBytes;
	}

	return sawUnknownEntry ? PxwResult::eENTRY_MISMATCH : PxwResult::eOK;
}

PxU64 PxwWorldHashState(PxwWorld* world)
{
	if (world == NULL)
	{
		return 0;
	}

	const PxU32 required = PxwWorldStateSize(world);
	if (world->scratch.size() < required)
	{
		world->scratch.resize(required);
	}

	PxU64 hash = 0;
	const PxU32 written = PxwWorldCaptureState(world, world->scratch.data(), static_cast<PxU32>(world->scratch.size()), &hash);
	return written > 0 ? hash : 0;
}

PxU32 PxwWorldHashPerEntry(PxwWorld* world, PxwEntryHash* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL || world->simulating)
	{
		return 0;
	}

	PxU32 count = 0;
	for (size_t i = 0; i < world->entries.size() && count < capacity; ++i)
	{
		PxwWorldEntry& entry = world->entries[i];
		if (!IsCaptured(entry))
		{
			continue;
		}

		PxU64 hash = kFnvOffsetBasis;
		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			const size_t jointFloats = static_cast<size_t>(entry.dofCount) * 3;
			if (world->scratch.size() < sizeof(ArticulationPayload) + sizeof(PxReal) * jointFloats)
			{
				world->scratch.resize(sizeof(ArticulationPayload) + sizeof(PxReal) * jointFloats);
			}
			ArticulationPayload* payload = reinterpret_cast<ArticulationPayload*>(world->scratch.data());
			PxReal* joints = reinterpret_cast<PxReal*>(world->scratch.data() + sizeof(ArticulationPayload));
			CaptureArticulation(entry, *payload, joints);
			hash = FnvAccumulate(hash, payload, sizeof(ArticulationPayload) + sizeof(PxReal) * jointFloats);
		}
		else if (entry.kind == PxwHandleKind::eVEHICLE)
		{
			const PxU32 payloadBytes = PayloadSize(entry);
			if (world->scratch.size() < payloadBytes)
			{
				world->scratch.resize(payloadBytes);
			}
			VehiclePayload* payload = reinterpret_cast<VehiclePayload*>(world->scratch.data());
			void* blob = world->scratch.data() + sizeof(VehiclePayload);
			CaptureVehicle(entry, *payload, blob);
			hash = FnvAccumulate(hash, payload, payloadBytes);
		}
		else
		{
			KinematicPayload payload;
			if (entry.kind == PxwHandleKind::eRIGID_KINEMATIC)
			{
				if (!CaptureKinematic(entry, payload)) return 0;
				hash = FnvAccumulate(hash, &payload, sizeof(payload));
			}
			else
			{
				RigidPayload rigidPayload;
				CaptureRigid(entry, rigidPayload);
				hash = FnvAccumulate(hash, &rigidPayload, sizeof(rigidPayload));
			}
		}

		dst[count].stableId = entry.stableId;
		dst[count].kind = entry.kind;
		dst[count].hash = hash;
		++count;
	}

	return count;
}

PxU32 PxwWorldReadPoses(PxwWorld* world, PxwPoseEntry* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL)
	{
		return 0;
	}

	PxU32 count = 0;
	for (size_t i = 0; i < world->entries.size() && count < capacity; ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
		{
			continue;
		}

		PxTransform pose(PxIdentity);
		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL)
			{
				continue;
			}
			pose = articulation->getRootGlobalPose();
		}
		else
		{
			PxRigidActor* actor = AsRigidActor(entry);
			if (actor == NULL)
			{
				continue;
			}
			pose = actor->getGlobalPose();
		}

		dst[count].stableId = entry.stableId;
		dst[count].kind = entry.kind;
		dst[count].pose = PxwPose(pose);
		++count;
	}

	return count;
}

static void FillInternalIdEntry(const PxwWorldEntry& entry, PxwInternalIdEntry& out)
{
	out.stableId = entry.stableId;
	out.kind = entry.kind;
	out.internalActorIndex = 0xFFFFFFFFu;
	out.padding = 0;
	out.islandNodeIndex = 0xFFFFFFFFFFFFFFFFull;

	if (entry.kind == PxwHandleKind::eARTICULATION)
	{
		// An articulation has no actor index of its own; its root link carries the
		// identity that matters for solver ordering.
		PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
		if (articulation != NULL && articulation->getNbLinks() > 0)
		{
			PxArticulationLink* root = NULL;
			articulation->getLinks(&root, 1, 0);
			if (root != NULL)
			{
				out.internalActorIndex = root->getInternalActorIndex();
				out.islandNodeIndex = root->getInternalIslandNodeIndex().index();
			}
		}
		return;
	}

	PxRigidActor* actor = AsRigidActor(entry);
	if (actor == NULL)
	{
		return;
	}

	out.internalActorIndex = actor->getInternalActorIndex();

	// Statics have no island node; only bodies participate in islands.
	PxRigidBody* body = actor->is<PxRigidBody>();
	if (body != NULL)
	{
		out.islandNodeIndex = body->getInternalIslandNodeIndex().index();
	}
}

PxU32 PxwWorldReadInternalIds(PxwWorld* world, PxwInternalIdEntry* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL)
	{
		return 0;
	}

	PxU32 count = 0;
	for (size_t i = 0; i < world->entries.size() && count < capacity; ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
		{
			continue;
		}

		FillInternalIdEntry(entry, dst[count]);
		++count;
	}

	return count;
}

PxU64 PxwWorldHashInternalIds(PxwWorld* world)
{
	if (world == NULL)
	{
		return 0;
	}

	PxU64 hash = kFnvOffsetBasis;
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
		{
			continue;
		}

		PxwInternalIdEntry record;
		FillInternalIdEntry(entry, record);
		hash = FnvAccumulate(hash, &record, sizeof(record));
	}

	return hash;
}

// ------------------------------------------------------- construction hashing ----
//
// A snapshot carries a body's state: where it is, how fast it is going, whether it is
// asleep. It does not carry how the body was BUILT -- its shapes, their local poses and
// offsets, its materials, its solver iteration counts, its depenetration clamp, its mass.
// Every one of those is read by every solve, and none of them appear in the state hash,
// the per-entry hashes or the internal-id hash. Two peers that construct the same body
// even slightly differently therefore agree on every checksum a session compares, and
// still diverge the moment the body is loaded hard enough for the difference to matter.
//
// That failure is unusually cruel to a compound with offset shapes. A single sphere has
// one geometry, one local pose and one material to get right; the spiked ball has
// twenty-five of each, and the mass canonicalisation that makes its mass frame stable
// across peers also throws away the detail that would otherwise have exposed a shape-level
// difference in the mass hash. So the surface where peers can silently disagree is
// twenty-five times larger precisely where the evidence is weakest.
//
// These hashes close that gap. Peers exchange them once when the world is built and again
// after a rebuild; a mismatch names construction as the cause immediately, at the body
// that differs, instead of surfacing hundreds of ticks later as an unexplained physics
// desync. Nothing here is addressable memory: meshes are identified by their vertex and
// element counts, never by pointer, so the hash is comparable across processes.

namespace
{
	// Folds the PxDefaultSimulationFilterShader group table into the construction hash.
	//
	// The table decides whether two shapes collide at all, so two peers that disagree about it
	// simulate differently while every actor, shape and geometry hashes identically. It is not
	// scene state either: PhysXExtensions keeps it as process-global state, so nothing else in
	// the construction hash can stand in for it.
	//
	// Only the disabled pairs contribute, in a fixed order, for two reasons. A world that never
	// touches groups hashes exactly as it did before this existed, so adding filtering does not
	// invalidate every recorded hash; and the contribution describes the table's meaning rather
	// than its storage, so it cannot depend on how the table was reached.
	PxU64 HashCollisionGroupTable(PxU64 hash)
	{
		for (PxU32 group0 = 0; group0 < kPxwNbCollisionGroups; ++group0)
		{
			// The table is symmetric in use, so only the upper triangle is inspected; a
			// caller that set just one direction still shows up here.
			for (PxU32 group1 = group0; group1 < kPxwNbCollisionGroups; ++group1)
			{
				if (PxGetGroupCollisionFlag(static_cast<PxU16>(group0), static_cast<PxU16>(group1)))
				{
					continue;
				}
				hash = FnvAccumulate(hash, &group0, sizeof(group0));
				hash = FnvAccumulate(hash, &group1, sizeof(group1));
			}
		}
		return hash;
	}

	PxU64 HashGeometryConstruction(PxU64 hash, const PxGeometry& geometry)
	{
		const PxU32 type = static_cast<PxU32>(geometry.getType());
		hash = FnvAccumulate(hash, &type, sizeof(type));

		switch (geometry.getType())
		{
		case PxGeometryType::eSPHERE:
		{
			const PxSphereGeometry& g = static_cast<const PxSphereGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.radius, sizeof(g.radius));
			break;
		}
		case PxGeometryType::eCAPSULE:
		{
			const PxCapsuleGeometry& g = static_cast<const PxCapsuleGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.radius, sizeof(g.radius));
			hash = FnvAccumulate(hash, &g.halfHeight, sizeof(g.halfHeight));
			break;
		}
		case PxGeometryType::eBOX:
		{
			const PxBoxGeometry& g = static_cast<const PxBoxGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.halfExtents, sizeof(g.halfExtents));
			break;
		}
		case PxGeometryType::eCONVEXMESH:
		{
			const PxConvexMeshGeometry& g = static_cast<const PxConvexMeshGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.scale, sizeof(g.scale));
			// Counts rather than the mesh pointer: the address differs between two
			// processes that cooked the identical mesh.
			const PxU32 vertices = g.convexMesh != NULL ? g.convexMesh->getNbVertices() : 0;
			const PxU32 polygons = g.convexMesh != NULL ? g.convexMesh->getNbPolygons() : 0;
			hash = FnvAccumulate(hash, &vertices, sizeof(vertices));
			hash = FnvAccumulate(hash, &polygons, sizeof(polygons));
			break;
		}
		case PxGeometryType::eTRIANGLEMESH:
		{
			const PxTriangleMeshGeometry& g = static_cast<const PxTriangleMeshGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.scale, sizeof(g.scale));
			const PxU32 vertices = g.triangleMesh != NULL ? g.triangleMesh->getNbVertices() : 0;
			const PxU32 triangles = g.triangleMesh != NULL ? g.triangleMesh->getNbTriangles() : 0;
			hash = FnvAccumulate(hash, &vertices, sizeof(vertices));
			hash = FnvAccumulate(hash, &triangles, sizeof(triangles));
			break;
		}
		case PxGeometryType::eCONVEXCORE:
		{
			const PxConvexCoreGeometry& g = static_cast<const PxConvexCoreGeometry&>(geometry);
			const PxConvexCore::Type coreType = g.getCoreType();
			const PxU32 coreTypeBits = static_cast<PxU32>(coreType);
			hash = FnvAccumulate(hash, &coreTypeBits, sizeof(coreTypeBits));

			// Only the bytes this core actually initialises. The rest of the geometry's core
			// buffer is uninitialised padding, so hashing all of it would make two peers
			// holding identical cylinders report a construction mismatch.
			const int paramCount = PxwConvexCoreParamCount(coreType);
			if (paramCount > 0)
			{
				hash = FnvAccumulate(hash, g.getCoreData(), sizeof(PxReal) * static_cast<size_t>(paramCount));
			}

			const PxReal margin = g.getMargin();
			hash = FnvAccumulate(hash, &margin, sizeof(margin));
			break;
		}
		case PxGeometryType::eHEIGHTFIELD:
		{
			const PxHeightFieldGeometry& g = static_cast<const PxHeightFieldGeometry&>(geometry);
			hash = FnvAccumulate(hash, &g.rowScale, sizeof(g.rowScale));
			hash = FnvAccumulate(hash, &g.columnScale, sizeof(g.columnScale));
			hash = FnvAccumulate(hash, &g.heightScale, sizeof(g.heightScale));
			const PxU32 rows = g.heightField != NULL ? g.heightField->getNbRows() : 0;
			const PxU32 columns = g.heightField != NULL ? g.heightField->getNbColumns() : 0;
			hash = FnvAccumulate(hash, &rows, sizeof(rows));
			hash = FnvAccumulate(hash, &columns, sizeof(columns));
			break;
		}
		default:
			break;
		}

		return hash;
	}

	PxU64 HashShapeConstruction(
		PxU64 hash, const PxShape& shape, bool includeLocalPose)
	{
		hash = HashGeometryConstruction(hash, shape.getGeometry());

		if (includeLocalPose)
		{
			// Vehicle wheel-shape poses are runtime output updated after every Vehicle2
			// step. Every other local pose is immutable construction and must participate.
			const PxTransform localPose = shape.getLocalPose();
			hash = FnvAccumulate(hash, &localPose, sizeof(localPose));
		}

		const PxReal contactOffset = shape.getContactOffset();
		const PxReal restOffset = shape.getRestOffset();
		const PxU32 shapeFlags = static_cast<PxU32>(shape.getFlags());
		hash = FnvAccumulate(hash, &contactOffset, sizeof(contactOffset));
		hash = FnvAccumulate(hash, &restOffset, sizeof(restOffset));
		hash = FnvAccumulate(hash, &shapeFlags, sizeof(shapeFlags));

		const PxFilterData simulationFilter = shape.getSimulationFilterData();
		const PxFilterData queryFilter = shape.getQueryFilterData();
		hash = FnvAccumulate(hash, &simulationFilter, sizeof(simulationFilter));
		hash = FnvAccumulate(hash, &queryFilter, sizeof(queryFilter));

		const PxU32 materialCount = shape.getNbMaterials();
		hash = FnvAccumulate(hash, &materialCount, sizeof(materialCount));
		for (PxU32 i = 0; i < materialCount; ++i)
		{
			PxMaterial* material = NULL;
			if (shape.getMaterials(&material, 1, i) != 1 || material == NULL)
			{
				continue;
			}
			const PxReal staticFriction = material->getStaticFriction();
			const PxReal dynamicFriction = material->getDynamicFriction();
			const PxReal restitution = material->getRestitution();
			const PxU32 frictionCombine = static_cast<PxU32>(material->getFrictionCombineMode());
			const PxU32 restitutionCombine = static_cast<PxU32>(material->getRestitutionCombineMode());
			const PxU32 materialFlags = static_cast<PxU32>(material->getFlags());
			hash = FnvAccumulate(hash, &staticFriction, sizeof(staticFriction));
			hash = FnvAccumulate(hash, &dynamicFriction, sizeof(dynamicFriction));
			hash = FnvAccumulate(hash, &restitution, sizeof(restitution));
			hash = FnvAccumulate(hash, &frictionCombine, sizeof(frictionCombine));
			hash = FnvAccumulate(hash, &restitutionCombine, sizeof(restitutionCombine));
			hash = FnvAccumulate(hash, &materialFlags, sizeof(materialFlags));
		}

		return hash;
	}

	// Folds a vehicle's construction-time wheel-shape local poses into the hash. These carry
	// the cylinder axis alignment (physxWheelShapeLocalPoses): a convex-core cylinder runs
	// along its own local +X and has to be turned onto the wheel axis, and that rotation is
	// composed with the runtime pose the vehicle rewrites every step. Unlike the runtime
	// PxShape wheel poses (deliberately excluded, see HashShapeConstruction), this rotation is
	// construction, so two peers with different frames must not hash equal on geometry alone.
	//
	// Sparse on purpose: only wheels whose pose is not identity contribute, keyed by wheel id
	// in axle order. A default cooked-prism vehicle leaves every pose at identity and adds
	// nothing, so its construction hash stays bit-identical to before this existed.
	PxU64 HashVehicleWheelConstructionPoses(PxU64 hash, const PxwVehicle& vehicle)
	{
		PxU32 wheelIds[PxVehicleLimits::eMAX_NB_WHEELS];
		PxTransform localPoses[PxVehicleLimits::eMAX_NB_WHEELS];
		const PxU32 count = vehicle.GetWheelShapeConstructionPoses(
			wheelIds, localPoses, PxVehicleLimits::eMAX_NB_WHEELS);
		for (PxU32 i = 0; i < count; ++i)
		{
			const PxTransform& pose = localPoses[i];
			const bool isIdentity =
				pose.p.x == 0.0f && pose.p.y == 0.0f && pose.p.z == 0.0f &&
				pose.q.x == 0.0f && pose.q.y == 0.0f && pose.q.z == 0.0f && pose.q.w == 1.0f;
			if (isIdentity)
				continue;
			hash = FnvAccumulate(hash, &wheelIds[i], sizeof(wheelIds[i]));
			hash = FnvAccumulate(hash, &pose, sizeof(pose));
		}

		// Fold in the scene-wide vehicle context the vehicle was finalized against. The actor
		// update mode, slip denominators and substep policy all change how the vehicle
		// integrates over time, so two peers configuring a scene differently must not hash
		// equal. These are identical across peers that build the same managed PhysxScene, so a
		// matched pair still agrees; a divergent configuration is named at construction time.
		PxScene* scene = vehicle.Scene();
		if (scene != NULL)
		{
			const PxwSceneSubstepPolicy substeps = VehicleGetSceneSubstepPolicy(scene);
			hash = FnvAccumulate(hash, &substeps.lowSubstepCount, sizeof(substeps.lowSubstepCount));
			hash = FnvAccumulate(hash, &substeps.highSubstepCount, sizeof(substeps.highSubstepCount));
			hash = FnvAccumulate(hash, &substeps.thresholdSpeed, sizeof(substeps.thresholdSpeed));

			const PxVehiclePhysXSimulationContext* context = VehicleGetSceneContext(scene);
			if (context != NULL)
			{
				const PxU32 updateMode = static_cast<PxU32>(context->physxActorUpdateMode);
				hash = FnvAccumulate(hash, &updateMode, sizeof(updateMode));
				hash = FnvAccumulate(hash, &context->tireSlipParams.minActiveLongSlipDenominator,
					sizeof(context->tireSlipParams.minActiveLongSlipDenominator));
				hash = FnvAccumulate(hash, &context->tireSlipParams.minPassiveLongSlipDenominator,
					sizeof(context->tireSlipParams.minPassiveLongSlipDenominator));
				hash = FnvAccumulate(hash, &context->tireSlipParams.minLatSlipDenominator,
					sizeof(context->tireSlipParams.minLatSlipDenominator));
			}
		}
		return hash;
	}

	// Shapes are hashed in attachment order, which is itself part of the construction:
	// PhysX generates contacts per shape in this order, so two peers that attached the
	// same shapes differently are not built the same way even though the set matches.
	PxU64 HashRigidActorConstruction(
		PxU64 hash, PxRigidActor& actor, const PxwVehicle* vehicle = NULL)
	{
		const PxU32 actorFlags = static_cast<PxU32>(actor.getActorFlags());
		hash = FnvAccumulate(hash, &actorFlags, sizeof(actorFlags));

		const PxU32 shapeCount = actor.getNbShapes();
		hash = FnvAccumulate(hash, &shapeCount, sizeof(shapeCount));
		for (PxU32 i = 0; i < shapeCount; ++i)
		{
			PxShape* shape = NULL;
			if (actor.getShapes(&shape, 1, i) != 1 || shape == NULL)
			{
				continue;
			}
			hash = HashShapeConstruction(
				hash, *shape, vehicle == NULL || !vehicle->IsWheelShape(shape));
		}

		PxRigidBody* body = actor.is<PxRigidBody>();
		if (body == NULL)
		{
			return hash;
		}

		// Mass is included even though PxwSetupDeterministicMass already canonicalises it,
		// because a body whose mass was authored rather than computed never went through
		// that path and can still differ.
		const PxReal mass = body->getMass();
		const PxVec3 inertia = body->getMassSpaceInertiaTensor();
		const PxTransform cMass = body->getCMassLocalPose();
		const PxU32 bodyFlags = static_cast<PxU32>(body->getRigidBodyFlags());
		const PxReal linearDamping = body->getLinearDamping();
		const PxReal angularDamping = body->getAngularDamping();
		const PxReal maxLinearVelocity = body->getMaxLinearVelocity();
		const PxReal maxAngularVelocity = body->getMaxAngularVelocity();
		const PxReal maxDepenetration = body->getMaxDepenetrationVelocity();
		const PxReal maxContactImpulse = body->getMaxContactImpulse();
		hash = FnvAccumulate(hash, &mass, sizeof(mass));
		hash = FnvAccumulate(hash, &inertia, sizeof(inertia));
		hash = FnvAccumulate(hash, &cMass, sizeof(cMass));
		hash = FnvAccumulate(hash, &bodyFlags, sizeof(bodyFlags));
		hash = FnvAccumulate(hash, &linearDamping, sizeof(linearDamping));
		hash = FnvAccumulate(hash, &angularDamping, sizeof(angularDamping));
		hash = FnvAccumulate(hash, &maxLinearVelocity, sizeof(maxLinearVelocity));
		hash = FnvAccumulate(hash, &maxAngularVelocity, sizeof(maxAngularVelocity));
		hash = FnvAccumulate(hash, &maxDepenetration, sizeof(maxDepenetration));
		hash = FnvAccumulate(hash, &maxContactImpulse, sizeof(maxContactImpulse));

		PxRigidDynamic* dynamic = actor.is<PxRigidDynamic>();
		if (dynamic != NULL)
		{
			PxU32 positionIters = 0;
			PxU32 velocityIters = 0;
			dynamic->getSolverIterationCounts(positionIters, velocityIters);
			const PxReal sleepThreshold = dynamic->getSleepThreshold();
			const PxReal stabilizationThreshold = dynamic->getStabilizationThreshold();
			const PxReal contactReportThreshold = dynamic->getContactReportThreshold();
			hash = FnvAccumulate(hash, &positionIters, sizeof(positionIters));
			hash = FnvAccumulate(hash, &velocityIters, sizeof(velocityIters));
			hash = FnvAccumulate(hash, &sleepThreshold, sizeof(sleepThreshold));
			hash = FnvAccumulate(hash, &stabilizationThreshold, sizeof(stabilizationThreshold));
			hash = FnvAccumulate(hash, &contactReportThreshold, sizeof(contactReportThreshold));
		}

		return hash;
	}

	PxU64 HashRigidActorConstructionPart(PxRigidActor& actor, PxU32 part, const PxwVehicle* vehicle = NULL)
	{
		PxU64 hash = kFnvOffsetBasis;

		// Part 12 isolates the vehicle's construction-time wheel-shape local poses, using the
		// same sparse rule as the aggregate hash. A non-vehicle actor contributes nothing here.
		if (part == 12)
		{
			if (vehicle != NULL)
				hash = HashVehicleWheelConstructionPoses(hash, *vehicle);
			return hash;
		}

		if (part == 0)
		{
			const PxU32 actorFlags = static_cast<PxU32>(actor.getActorFlags());
			hash = FnvAccumulate(hash, &actorFlags, sizeof(actorFlags));
			const PxU32 shapeCount = actor.getNbShapes();
			hash = FnvAccumulate(hash, &shapeCount, sizeof(shapeCount));
			for (PxU32 i = 0; i < shapeCount; ++i)
			{
				PxShape* shape = NULL;
				if (actor.getShapes(&shape, 1, i) == 1 && shape != NULL)
				{
					// Match the aggregate hash: a wheel shape's runtime local pose is excluded.
					const bool includeLocalPose = vehicle == NULL || !vehicle->IsWheelShape(shape);
					hash = HashShapeConstruction(hash, *shape, includeLocalPose);
				}
			}
			return hash;
		}

		if (part >= 3 && part <= 11)
		{
			const PxU32 actorFlags = static_cast<PxU32>(actor.getActorFlags());
			const PxU32 shapeCount = actor.getNbShapes();
			if (part == 3)
			{
				hash = FnvAccumulate(hash, &actorFlags, sizeof(actorFlags));
				hash = FnvAccumulate(hash, &shapeCount, sizeof(shapeCount));
				return hash;
			}

			for (PxU32 i = 0; i < shapeCount; ++i)
			{
				PxShape* shape = NULL;
				if (actor.getShapes(&shape, 1, i) != 1 || shape == NULL)
					continue;
				if (part == 4)
				{
					hash = HashGeometryConstruction(hash, shape->getGeometry());
				}
				else if (part == 5)
				{
					const PxTransform localPose = shape->getLocalPose();
					const PxReal contactOffset = shape->getContactOffset();
					const PxReal restOffset = shape->getRestOffset();
					const PxU32 shapeFlags = static_cast<PxU32>(shape->getFlags());
					const PxFilterData simulationFilter = shape->getSimulationFilterData();
					const PxFilterData queryFilter = shape->getQueryFilterData();
					// Runtime wheel poses are excluded here for the same reason as the aggregate
					// hash; every other shape metadata field still participates.
					if (vehicle == NULL || !vehicle->IsWheelShape(shape))
						hash = FnvAccumulate(hash, &localPose, sizeof(localPose));
					hash = FnvAccumulate(hash, &contactOffset, sizeof(contactOffset));
					hash = FnvAccumulate(hash, &restOffset, sizeof(restOffset));
					hash = FnvAccumulate(hash, &shapeFlags, sizeof(shapeFlags));
					hash = FnvAccumulate(hash, &simulationFilter, sizeof(simulationFilter));
					hash = FnvAccumulate(hash, &queryFilter, sizeof(queryFilter));
				}
				else if (part == 6)
				{
					const PxU32 materialCount = shape->getNbMaterials();
					hash = FnvAccumulate(hash, &materialCount, sizeof(materialCount));
					for (PxU32 j = 0; j < materialCount; ++j)
					{
						PxMaterial* material = NULL;
						if (shape->getMaterials(&material, 1, j) != 1 || material == NULL)
							continue;
						const PxReal staticFriction = material->getStaticFriction();
						const PxReal dynamicFriction = material->getDynamicFriction();
						const PxReal restitution = material->getRestitution();
						const PxU32 frictionCombine = static_cast<PxU32>(material->getFrictionCombineMode());
						const PxU32 restitutionCombine = static_cast<PxU32>(material->getRestitutionCombineMode());
						const PxU32 materialFlags = static_cast<PxU32>(material->getFlags());
						hash = FnvAccumulate(hash, &staticFriction, sizeof(staticFriction));
						hash = FnvAccumulate(hash, &dynamicFriction, sizeof(dynamicFriction));
						hash = FnvAccumulate(hash, &restitution, sizeof(restitution));
						hash = FnvAccumulate(hash, &frictionCombine, sizeof(frictionCombine));
						hash = FnvAccumulate(hash, &restitutionCombine, sizeof(restitutionCombine));
						hash = FnvAccumulate(hash, &materialFlags, sizeof(materialFlags));
					}
				}
				else if (part == 7)
				{
					// Wheel shapes are skipped: their local pose is runtime output, not
					// construction. Part 12 carries their construction-time axis pose instead.
					if (vehicle == NULL || !vehicle->IsWheelShape(shape))
					{
						const PxTransform localPose = shape->getLocalPose();
						hash = FnvAccumulate(hash, &localPose, sizeof(localPose));
					}
				}
				else if (part == 8)
				{
					const PxReal contactOffset = shape->getContactOffset();
					const PxReal restOffset = shape->getRestOffset();
					hash = FnvAccumulate(hash, &contactOffset, sizeof(contactOffset));
					hash = FnvAccumulate(hash, &restOffset, sizeof(restOffset));
				}
				else if (part == 9)
				{
					const PxU32 shapeFlags = static_cast<PxU32>(shape->getFlags());
					hash = FnvAccumulate(hash, &shapeFlags, sizeof(shapeFlags));
				}
				else if (part == 10)
				{
					const PxFilterData simulationFilter = shape->getSimulationFilterData();
					hash = FnvAccumulate(hash, &simulationFilter, sizeof(simulationFilter));
				}
				else
				{
					const PxFilterData queryFilter = shape->getQueryFilterData();
					hash = FnvAccumulate(hash, &queryFilter, sizeof(queryFilter));
				}
			}
			return hash;
		}

		PxRigidBody* body = actor.is<PxRigidBody>();
		if (body == NULL)
			return hash;

		if (part == 1)
		{
			const PxReal mass = body->getMass();
			const PxVec3 inertia = body->getMassSpaceInertiaTensor();
			const PxTransform cMass = body->getCMassLocalPose();
			const PxU32 bodyFlags = static_cast<PxU32>(body->getRigidBodyFlags());
			const PxReal linearDamping = body->getLinearDamping();
			const PxReal angularDamping = body->getAngularDamping();
			const PxReal maxLinearVelocity = body->getMaxLinearVelocity();
			const PxReal maxAngularVelocity = body->getMaxAngularVelocity();
			const PxReal maxDepenetration = body->getMaxDepenetrationVelocity();
			const PxReal maxContactImpulse = body->getMaxContactImpulse();
			hash = FnvAccumulate(hash, &mass, sizeof(mass));
			hash = FnvAccumulate(hash, &inertia, sizeof(inertia));
			hash = FnvAccumulate(hash, &cMass, sizeof(cMass));
			hash = FnvAccumulate(hash, &bodyFlags, sizeof(bodyFlags));
			hash = FnvAccumulate(hash, &linearDamping, sizeof(linearDamping));
			hash = FnvAccumulate(hash, &angularDamping, sizeof(angularDamping));
			hash = FnvAccumulate(hash, &maxLinearVelocity, sizeof(maxLinearVelocity));
			hash = FnvAccumulate(hash, &maxAngularVelocity, sizeof(maxAngularVelocity));
			hash = FnvAccumulate(hash, &maxDepenetration, sizeof(maxDepenetration));
			hash = FnvAccumulate(hash, &maxContactImpulse, sizeof(maxContactImpulse));
			return hash;
		}

		PxRigidDynamic* dynamic = actor.is<PxRigidDynamic>();
		if (dynamic != NULL && part == 2)
		{
			PxU32 positionIters = 0;
			PxU32 velocityIters = 0;
			dynamic->getSolverIterationCounts(positionIters, velocityIters);
			const PxReal sleepThreshold = dynamic->getSleepThreshold();
			const PxReal stabilizationThreshold = dynamic->getStabilizationThreshold();
			const PxReal contactReportThreshold = dynamic->getContactReportThreshold();
			hash = FnvAccumulate(hash, &positionIters, sizeof(positionIters));
			hash = FnvAccumulate(hash, &velocityIters, sizeof(velocityIters));
			hash = FnvAccumulate(hash, &sleepThreshold, sizeof(sleepThreshold));
			hash = FnvAccumulate(hash, &stabilizationThreshold, sizeof(stabilizationThreshold));
			hash = FnvAccumulate(hash, &contactReportThreshold, sizeof(contactReportThreshold));
		}
		return hash;
	}

	PxU64 HashEntryConstruction(const PxwWorldEntry& entry)
	{
		PxU64 hash = kFnvOffsetBasis;
		hash = FnvAccumulate(hash, &entry.stableId, sizeof(entry.stableId));
		hash = FnvAccumulate(hash, &entry.kind, sizeof(entry.kind));

		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL)
			{
				return hash;
			}

			const PxU32 linkCount = articulation->getNbLinks();
			hash = FnvAccumulate(hash, &linkCount, sizeof(linkCount));
			for (PxU32 i = 0; i < linkCount; ++i)
			{
				PxArticulationLink* link = NULL;
				if (articulation->getLinks(&link, 1, i) != 1 || link == NULL)
				{
					continue;
				}
				hash = HashRigidActorConstruction(hash, *link);
			}

			PxU32 positionIters = 0;
			PxU32 velocityIters = 0;
			articulation->getSolverIterationCounts(positionIters, velocityIters);
			hash = FnvAccumulate(hash, &positionIters, sizeof(positionIters));
			hash = FnvAccumulate(hash, &velocityIters, sizeof(velocityIters));
			return hash;
		}

		PxRigidActor* actor = AsRigidActor(entry);
		if (actor != NULL)
		{
			PxwVehicle* vehicle = entry.kind == PxwHandleKind::eVEHICLE ? AsVehicle(entry) : NULL;
			hash = HashRigidActorConstruction(hash, *actor, vehicle);
			if (vehicle != NULL)
			{
				// Construction-time cylinder axis alignment, excluded from the per-shape hash
				// because the wheel PxShape pose it lives behind is runtime output.
				hash = HashVehicleWheelConstructionPoses(hash, *vehicle);
			}
		}
		return hash;
	}

	PxU64 HashEntryConstructionPart(const PxwWorldEntry& entry, PxU32 part)
	{
		PxU64 hash = kFnvOffsetBasis;
		hash = FnvAccumulate(hash, &entry.stableId, sizeof(entry.stableId));
		hash = FnvAccumulate(hash, &entry.kind, sizeof(entry.kind));

		if (entry.kind == PxwHandleKind::eARTICULATION)
		{
			PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
			if (articulation == NULL)
				return hash;
			const PxU32 linkCount = articulation->getNbLinks();
			hash = FnvAccumulate(hash, &linkCount, sizeof(linkCount));
			for (PxU32 i = 0; i < linkCount; ++i)
			{
				PxArticulationLink* link = NULL;
				if (articulation->getLinks(&link, 1, i) == 1 && link != NULL)
				{
					const PxU64 linkHash = HashRigidActorConstructionPart(*link, part);
					hash = FnvAccumulate(hash, &linkHash, sizeof(linkHash));
				}
			}
			return hash;
		}

		PxRigidActor* actor = AsRigidActor(entry);
		if (actor != NULL)
		{
			PxwVehicle* vehicle = entry.kind == PxwHandleKind::eVEHICLE ? AsVehicle(entry) : NULL;
			const PxU64 actorHash = HashRigidActorConstructionPart(*actor, part, vehicle);
			hash = FnvAccumulate(hash, &actorHash, sizeof(actorHash));
		}
		return hash;
	}
}

PxU64 PxwWorldHashConstruction(PxwWorld* world)
{
	if (world == NULL)
	{
		return 0;
	}

	PxU64 hash = kFnvOffsetBasis;
	for (size_t i = 0; i < world->entries.size(); ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
		{
			continue;
		}
		const PxU64 entryHash = HashEntryConstruction(entry);
		hash = FnvAccumulate(hash, &entryHash, sizeof(entryHash));
	}

	hash = HashCollisionGroupTable(hash);

	return hash;
}

PxU32 PxwWorldHashConstructionPerEntry(PxwWorld* world, PxwEntryHash* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL)
	{
		return 0;
	}

	PxU32 count = 0;
	for (size_t i = 0; i < world->entries.size() && count < capacity; ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
		{
			continue;
		}

		dst[count].stableId = entry.stableId;
		dst[count].kind = entry.kind;
		dst[count].hash = HashEntryConstruction(entry);
		++count;
	}

	return count;
}

PxU32 PxwWorldHashConstructionPartPerEntry(
	PxwWorld* world, PxwEntryHash* dst, PxU32 capacity, PxU32 part)
{
	if (world == NULL || dst == NULL)
		return 0;

	PxU32 count = 0;
	for (size_t i = 0; i < world->entries.size() && count < capacity; ++i)
	{
		const PxwWorldEntry& entry = world->entries[i];
		if (entry.handle == NULL)
			continue;
		dst[count].stableId = entry.stableId;
		dst[count].kind = entry.kind;
		dst[count].hash = HashEntryConstructionPart(entry, part);
		++count;
	}
	return count;
}

PxU32 PxwWorldReadArticulationLinkPoses(PxwWorld* world, PxU32 stableId, PxwTransformData* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL)
	{
		return 0;
	}

	const PxI32 index = world->Find(stableId);
	if (index < 0)
	{
		return 0;
	}

	const PxwWorldEntry& entry = world->entries[static_cast<size_t>(index)];
	PxArticulationReducedCoordinate* articulation = AsArticulation(entry);
	if (articulation == NULL)
	{
		return 0;
	}

	const PxU32 linkCount = articulation->getNbLinks();
	if (linkCount == 0)
	{
		return 0;
	}

	std::vector<PxArticulationLink*> links(linkCount);
	articulation->getLinks(links.data(), linkCount, 0);

	const PxU32 count = linkCount < capacity ? linkCount : capacity;
	for (PxU32 i = 0; i < count; ++i)
	{
		// Written at the link's own index so the order matches GetArticulationLinkIndex
		// on the managed side rather than the order getLinks happened to return.
		const PxU32 linkIndex = links[i]->getLinkIndex();
		if (linkIndex < capacity)
		{
			dst[linkIndex] = PxwTransformData(links[i]->getGlobalPose());
		}
	}

	return count;
}

PxU64 PxwHashBuffer(const void* src, PxU32 size)
{
	if (src == NULL || size == 0)
	{
		return 0;
	}
	return FnvAccumulate(kFnvOffsetBasis, src, size);
}

// ------------------------------------------------------------- scene queries ----

namespace
{
	// True when a hit on a body of the given kind passes the caller's filter. A zero mask
	// matches everything; otherwise the mask is ANDed against a single bit per kind.
	inline bool PassesFilter(PxU32 filterMask, PxU32 kind)
	{
		return filterMask == 0u || (filterMask & (1u << kind)) != 0u;
	}

	// Resolves, filters and sorts the touches from a raycast or sweep into the caller's
	// buffer. PxRaycastHit and PxSweepHit share the fields this reads, so one template
	// serves both. Hits on unregistered actors are dropped; the rest are sorted by
	// distance then stable ID and truncated to capacity from the front.
	template <typename HitT>
	PxU32 EmitSortedLineHits(const PxwWorld& world, const HitT* touches, PxU32 touchCount,
		PxU32 filterMask, PxwRaycastHit* hits, PxU32 capacity)
	{
		std::vector<PxwRaycastHit> resolved;
		resolved.reserve(touchCount);

		for (PxU32 i = 0; i < touchCount; ++i)
		{
			const HitT& t = touches[i];
			PxU32 stableId = 0;
			PxU32 kind = 0;
			if (t.actor == NULL || !world.ResolveActor(t.actor, stableId, kind))
			{
				continue;
			}
			if (!PassesFilter(filterMask, kind))
			{
				continue;
			}

			PxwRaycastHit h;
			h.stableId = stableId;
			h.kind = kind;
			h.point = t.position;
			h.normal = t.normal;
			h.distance = t.distance;
			h.faceIndex = t.faceIndex;
			resolved.push_back(h);
		}

		std::sort(resolved.begin(), resolved.end(),
			[](const PxwRaycastHit& a, const PxwRaycastHit& b)
			{
				if (a.distance != b.distance)
				{
					return a.distance < b.distance;
				}
				return a.stableId < b.stableId;
			});

		PxU32 count = static_cast<PxU32>(resolved.size());
		if (count > capacity)
		{
			count = capacity;
		}
		for (PxU32 i = 0; i < count; ++i)
		{
			hits[i] = resolved[i];
		}
		return count;
	}
}

PxU32 PxwWorldRaycast(PxwWorld* world, const PxVec3* origin, const PxVec3* direction, PxReal maxDistance,
	PxU32 filterMask, PxwRaycastHit* hits, PxU32 capacity)
{
	if (world == NULL || world->scene == NULL || origin == NULL || direction == NULL ||
		hits == NULL || capacity == 0u || maxDistance <= 0.0f)
	{
		return 0;
	}

	PxVec3 unitDir = *direction;
	const PxReal length = unitDir.magnitude();
	if (length <= 0.0f)
	{
		return 0;
	}
	unitDir /= length;

	PxRaycastHit touches[kMaxQueryTouches];
	PxRaycastBuffer buffer(touches, kMaxQueryTouches);
	const PxHitFlags hitFlags = PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eFACE_INDEX;
	// eNO_BLOCK turns every hit into a touch, so the whole set is gathered and then sorted
	// here rather than letting PhysX pick a single blocking hit in an unspecified order.
	const PxQueryFilterData filterData(PxQueryFlags(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK));

	world->scene->raycast(*origin, unitDir, maxDistance, buffer, hitFlags, filterData);

	return EmitSortedLineHits(*world, buffer.touches, buffer.nbTouches, filterMask, hits, capacity);
}

PxU32 PxwWorldOverlap(PxwWorld* world, PxU32 shape, const PxVec3* center, const PxVec3* halfExtents, PxReal radius,
	const PxQuat* rotation, PxU32 filterMask, PxwOverlapHit* hits, PxU32 capacity)
{
	if (world == NULL || world->scene == NULL || center == NULL || hits == NULL || capacity == 0u)
	{
		return 0;
	}

	const PxVec3 extents = halfExtents != NULL ? *halfExtents : PxVec3(0.0f);
	PxSphereGeometry sphere(1.0f);
	PxBoxGeometry box(1.0f, 1.0f, 1.0f);
	PxCapsuleGeometry capsule(1.0f, 1.0f);
	PxGeometry* geometry = NULL;
	if (!BuildQueryGeometry(shape, extents, radius, sphere, box, capsule, &geometry))
	{
		return 0;
	}

	const PxQuat q = rotation != NULL ? *rotation : PxQuat(PxIdentity);
	const PxTransform pose(*center, q);

	PxOverlapHit touches[kMaxQueryTouches];
	PxOverlapBuffer buffer(touches, kMaxQueryTouches);
	const PxQueryFilterData filterData(PxQueryFlags(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK));

	world->scene->overlap(*geometry, pose, buffer, filterData);

	std::vector<PxwOverlapHit> resolved;
	resolved.reserve(buffer.nbTouches);
	for (PxU32 i = 0; i < buffer.nbTouches; ++i)
	{
		const PxOverlapHit& t = buffer.touches[i];
		PxU32 stableId = 0;
		PxU32 kind = 0;
		if (t.actor == NULL || !world->ResolveActor(t.actor, stableId, kind))
		{
			continue;
		}
		if (!PassesFilter(filterMask, kind))
		{
			continue;
		}
		PxwOverlapHit h;
		h.stableId = stableId;
		h.kind = kind;
		resolved.push_back(h);
	}

	std::sort(resolved.begin(), resolved.end(),
		[](const PxwOverlapHit& a, const PxwOverlapHit& b)
		{
			return a.stableId < b.stableId;
		});

	PxU32 count = static_cast<PxU32>(resolved.size());
	if (count > capacity)
	{
		count = capacity;
	}
	for (PxU32 i = 0; i < count; ++i)
	{
		hits[i] = resolved[i];
	}
	return count;
}

PxU32 PxwWorldSweep(PxwWorld* world, PxU32 shape, const PxVec3* origin, const PxVec3* halfExtents, PxReal radius,
	const PxQuat* rotation, const PxVec3* direction, PxReal maxDistance,
	PxU32 filterMask, PxwRaycastHit* hits, PxU32 capacity)
{
	if (world == NULL || world->scene == NULL || origin == NULL || direction == NULL ||
		hits == NULL || capacity == 0u || maxDistance <= 0.0f)
	{
		return 0;
	}

	const PxVec3 extents = halfExtents != NULL ? *halfExtents : PxVec3(0.0f);
	PxSphereGeometry sphere(1.0f);
	PxBoxGeometry box(1.0f, 1.0f, 1.0f);
	PxCapsuleGeometry capsule(1.0f, 1.0f);
	PxGeometry* geometry = NULL;
	if (!BuildQueryGeometry(shape, extents, radius, sphere, box, capsule, &geometry))
	{
		return 0;
	}

	PxVec3 unitDir = *direction;
	const PxReal length = unitDir.magnitude();
	if (length <= 0.0f)
	{
		return 0;
	}
	unitDir /= length;

	const PxQuat q = rotation != NULL ? *rotation : PxQuat(PxIdentity);
	const PxTransform pose(*origin, q);

	PxSweepHit touches[kMaxQueryTouches];
	PxSweepBuffer buffer(touches, kMaxQueryTouches);
	const PxHitFlags hitFlags = PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eFACE_INDEX;
	const PxQueryFilterData filterData(PxQueryFlags(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK));

	world->scene->sweep(*geometry, pose, unitDir, maxDistance, buffer, hitFlags, filterData);

	return EmitSortedLineHits(*world, buffer.touches, buffer.nbTouches, filterMask, hits, capacity);
}

PxU32 PxwWorldSweepLinks(PxwWorld* world, PxU32 shape, const PxVec3* origin, const PxVec3* halfExtents, PxReal radius,
	const PxQuat* rotation, const PxVec3* direction, PxReal maxDistance,
	PxU32 filterMask, PxU32 ignoreId, PxwLinkSweepHit* hits, PxU32 capacity)
{
	if (world == NULL || world->scene == NULL || origin == NULL || direction == NULL ||
		hits == NULL || capacity == 0u || maxDistance <= 0.0f)
	{
		return 0;
	}

	const PxVec3 extents = halfExtents != NULL ? *halfExtents : PxVec3(0.0f);
	PxSphereGeometry sphere(1.0f);
	PxBoxGeometry box(1.0f, 1.0f, 1.0f);
	PxCapsuleGeometry capsule(1.0f, 1.0f);
	PxGeometry* geometry = NULL;
	if (!BuildQueryGeometry(shape, extents, radius, sphere, box, capsule, &geometry))
	{
		return 0;
	}

	PxVec3 unitDir = *direction;
	const PxReal length = unitDir.magnitude();
	if (length <= 0.0f)
	{
		return 0;
	}
	unitDir /= length;

	const PxQuat q = rotation != NULL ? *rotation : PxQuat(PxIdentity);
	PxSweepHit touches[kMaxQueryTouches];
	PxSweepBuffer buffer(touches, kMaxQueryTouches);
	// eMTD gives a shape that already overlaps the start pose a usable point and normal.
	const PxHitFlags hitFlags = PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eMTD;
	const PxQueryFilterData filterData(PxQueryFlags(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::eNO_BLOCK));

	world->scene->sweep(*geometry, PxTransform(*origin, q), unitDir, maxDistance, buffer, hitFlags, filterData);

	std::vector<PxwLinkSweepHit> resolved;
	resolved.reserve(buffer.nbTouches);
	for (PxU32 i = 0; i < buffer.nbTouches; ++i)
	{
		const PxSweepHit& t = buffer.touches[i];
		PxwLinkSweepHit h;
		if (t.actor == NULL || !world->ResolveBody(t.actor, h.stableId, h.kind, h.link)) { continue; }
		if (!PassesFilter(filterMask, h.kind) || (ignoreId != 0u && h.stableId == ignoreId)) { continue; }
		h.shape = ShapeIndex(*t.actor, t.shape);
		h.point = t.position;
		h.normal = t.normal;
		h.distance = t.distance;
		resolved.push_back(h);
	}

	std::sort(resolved.begin(), resolved.end(),
		[](const PxwLinkSweepHit& a, const PxwLinkSweepHit& b)
		{
			if (a.distance != b.distance) { return a.distance < b.distance; }
			if (a.stableId != b.stableId) { return a.stableId < b.stableId; }
			if (a.link != b.link) { return a.link < b.link; }
			if (a.shape != b.shape) { return a.shape < b.shape; }
			return VecLess(a.point, b.point);
		});

	const PxU32 count = PxMin(capacity, static_cast<PxU32>(resolved.size()));
	std::copy(resolved.begin(), resolved.begin() + count, hits);
	return count;
}

// --------------------------------------------------------- contact draining ----

namespace
{
	bool ContactEventLess(const PxwContactEvent& x, const PxwContactEvent& y)
	{
		if (x.idA != y.idA) { return x.idA < y.idA; }
		return x.idB < y.idB;
	}

	bool LinkContactEventLess(const PxwLinkContactEvent& x, const PxwLinkContactEvent& y)
	{
		if (x.idA != y.idA) { return x.idA < y.idA; }
		if (x.idB != y.idB) { return x.idB < y.idB; }
		if (x.linkA != y.linkA) { return x.linkA < y.linkA; }
		if (x.linkB != y.linkB) { return x.linkB < y.linkB; }
		if (x.shapeA != y.shapeA) { return x.shapeA < y.shapeA; }
		if (x.shapeB != y.shapeB) { return x.shapeB < y.shapeB; }
		return VecLess(x.point, y.point);
	}

	bool TriggerEventLess(const PxwTriggerEvent& x, const PxwTriggerEvent& y)
	{
		if (x.triggerId != y.triggerId) { return x.triggerId < y.triggerId; }
		return x.otherId < y.otherId;
	}
}

PxU32 PxwWorldDrainContacts(PxwWorld* world, PxwContactEvent* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL || capacity == 0)
	{
		return 0;
	}

	std::vector<PxwContactEvent>& out = world->contactScratch;
	out.clear();
	out.reserve(world->events.contacts.size());

	for (size_t i = 0; i < world->events.contacts.size(); ++i)
	{
		const WorldEventCallback::RawContact& rc = world->events.contacts[i];
		PxU32 id0 = 0, id1 = 0, kind0 = 0, kind1 = 0;
		if (rc.actor0 == NULL || rc.actor1 == NULL) { continue; }
		if (!world->ResolveActor(rc.actor0, id0, kind0)) { continue; }
		if (!world->ResolveActor(rc.actor1, id1, kind1)) { continue; }
		if (id0 == id1) { continue; }

		PxwContactEvent ev;
		ev.point = rc.point;
		ev.impulse = rc.impulse;
		// PhysX orients the reported normal from actor1 toward actor0. The output normal
		// must point from A (the smaller stable ID) toward B, so flip when A is actor0.
		if (id0 < id1)
		{
			ev.idA = id0;
			ev.idB = id1;
			ev.normal = -rc.normal;
		}
		else
		{
			ev.idA = id1;
			ev.idB = id0;
			ev.normal = rc.normal;
		}
		out.push_back(ev);
	}

	std::sort(out.begin(), out.end(), ContactEventLess);

	const PxU32 n = (capacity < out.size()) ? capacity : static_cast<PxU32>(out.size());
	for (PxU32 i = 0; i < n; ++i)
	{
		dst[i] = out[i];
	}
	return n;
}

PxU32 PxwWorldDrainLinkContacts(PxwWorld* world, PxwLinkContactEvent* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL || capacity == 0)
	{
		return 0;
	}

	std::vector<PxwLinkContactEvent>& out = world->linkContactScratch;
	out.clear();
	out.reserve(world->events.contacts.size());

	for (size_t i = 0; i < world->events.contacts.size(); ++i)
	{
		const WorldEventCallback::RawContact& rc = world->events.contacts[i];
		PxU32 id0 = 0, id1 = 0, kind = 0, link0 = 0, link1 = 0;
		if (rc.actor0 == NULL || rc.actor1 == NULL) { continue; }
		if (!world->ResolveBody(rc.actor0, id0, kind, link0)) { continue; }
		if (!world->ResolveBody(rc.actor1, id1, kind, link1)) { continue; }
		if (id0 == id1) { continue; }

		// PhysX orients the normal from actor1 toward actor0; see PxwWorldDrainContacts.
		const bool actor0IsA = id0 < id1;
		PxwLinkContactEvent ev;
		ev.idA = actor0IsA ? id0 : id1;
		ev.idB = actor0IsA ? id1 : id0;
		ev.linkA = actor0IsA ? link0 : link1;
		ev.linkB = actor0IsA ? link1 : link0;
		ev.shapeA = actor0IsA ? rc.shape0 : rc.shape1;
		ev.shapeB = actor0IsA ? rc.shape1 : rc.shape0;
		ev.point = rc.deepPoint;
		ev.normal = actor0IsA ? -rc.deepNormal : rc.deepNormal;
		ev.separation = rc.separation;
		ev.impulse = rc.impulse;
		out.push_back(ev);
	}

	std::sort(out.begin(), out.end(), LinkContactEventLess);

	const PxU32 n = PxMin(capacity, static_cast<PxU32>(out.size()));
	std::copy(out.begin(), out.begin() + n, dst);
	return n;
}

PxU32 PxwWorldDrainTriggers(PxwWorld* world, PxwTriggerEvent* dst, PxU32 capacity)
{
	if (world == NULL || dst == NULL || capacity == 0)
	{
		return 0;
	}

	std::vector<PxwTriggerEvent>& out = world->triggerScratch;
	out.clear();
	out.reserve(world->events.triggers.size());

	for (size_t i = 0; i < world->events.triggers.size(); ++i)
	{
		const WorldEventCallback::RawTrigger& rt = world->events.triggers[i];
		PxU32 triggerId = 0, otherId = 0, kindT = 0, kindO = 0;
		if (rt.trigger == NULL || rt.other == NULL) { continue; }
		if (!world->ResolveActor(rt.trigger, triggerId, kindT)) { continue; }
		if (!world->ResolveActor(rt.other, otherId, kindO)) { continue; }

		PxwTriggerEvent ev;
		ev.triggerId = triggerId;
		ev.otherId = otherId;
		ev.status = rt.status;
		out.push_back(ev);
	}

	std::sort(out.begin(), out.end(), TriggerEventLess);

	const PxU32 n = (capacity < out.size()) ? capacity : static_cast<PxU32>(out.size());
	for (PxU32 i = 0; i < n; ++i)
	{
		dst[i] = out[i];
	}
	return n;
}
