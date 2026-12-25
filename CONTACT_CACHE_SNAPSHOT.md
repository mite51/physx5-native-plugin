# Contact-cache snapshots (removed prototype)

**Status: not in the code.** This describes a prototype that stored PhysX's contact history
inside rollback snapshots. It worked, but only for scenes made of articulations and static
colliders, so it was removed on 2026-12-22 rather than left as an option that fails in most
scenes. What ships instead is [clearing the contact caches before every step](#what-ships-today).

This page records the problem, what was built, what was measured, why it is unfinished and
what finishing it would take. The [appendix](#appendix-the-removed-code) holds the removed code
as patches that can be applied again.

Contents: [the problem](#the-problem) · [what ships today](#what-ships-today) ·
[the prototype](#the-prototype) · [results](#results) · [limitations](#limitations) ·
[finishing it](#finishing-it) · [bringing it back](#bringing-it-back) ·
[appendix](#appendix-the-removed-code)

## The problem

Rollback needs one property: a step taken from a restored snapshot must produce the same bytes
as the same step taken by a world that was never rewound.

PhysX carries contact history from one step into the next:

- **persistent contact manifolds (PCM)**: up to four contact points per pair, plus the relative
  pose and feature indices used to refresh them;
- **collision-cache data** for pairs that do not use PCM;
- **friction anchors**: the points where a contact first stuck, which later steps pull back to;
- **touch state**: whether each pair was touching, and whether it joins two bodies in an island.

A snapshot of body state holds none of this. So after a rewind, the replayed step starts from
different history than the original step did, and the two diverge.

There are three ways to deal with it:

| Approach | How it works | Contacts behave like ordinary PhysX |
| --- | --- | :---: |
| Restore before every step | Re-posing every body discards the history as a side effect | no |
| Clear before every step (**ships today**) | Discards the history on purpose | no |
| Store it in the snapshot (**this prototype**) | A restore puts the history back | yes |

The first two make every step "cold": contacts are rebuilt from nothing each time. That is
deterministic and works for every actor kind, but resting contact and static friction differ
from ordinary PhysX, which matters most for a policy trained in ordinary PhysX. Avoiding that
difference was the reason for the prototype.

`PxScene::resetFiltering` is not a fourth option. It also discards history, but it re-creates
pairs with new internal shape IDs. That reorders contacts, costs 17-70% of step time and did
not make continuous stepping deterministic
([measurements](tests/CONTACT_RESET_COST_RESULTS.md)).

Two nearby problems were fixed separately, and those fixes remain in the code:

- **Articulation poses lost precision on restore.** Snapshot format 5 stores each link's exact
  centre-of-mass pose and velocity (`PxCaptureArticulationLinkRollbackState` /
  `PxRestoreArticulationLinkRollbackState`). A contact-history snapshot is useless without
  this: the bodies must restore exactly too.
- **Framework sleeping diverged** across a sleep or wake. See the sleep entry in
  [CHANGES.md](CHANGES.md).

None of this is caused by multithreading. Results are identical at 0, 1, 2, 4 and 8 workers
([worker results](tests/CPU_WORKER_RESULTS.md)).

## What ships today

`PxwWorldSetContactCachePolicy` offers two policies. It must be called after `PxwWorldCreate`
and before any actor is registered, and it is part of the construction hash.

| Policy | Behaviour |
| --- | --- |
| `ePERSISTENT` (0, native default) | Ordinary PhysX. Bit-exact rollback depends on the caller restoring before every step. |
| `eCOLD_EACH_STEP` (1, always used by Unity CPU worlds) | `PxwWorldSimulate` calls `PxClearSceneContactCaches` first. |

`PxClearSceneContactCaches` (`PxScene.h`, implemented by
`PxsNphaseImplementationContext::clearContactCaches`) empties every pair's manifold, collision
cache and friction anchors. It keeps the pairs, the shape IDs and the touch notifications. It
works on CPU scenes only and needs an idle scene. `PxwWorldResetContactState` does the same
thing once, on demand.

In Unity, `DeterministicWorld` always selects this policy, and there is no setting for it. GPU
worlds, and plugins too old to have the function, keep persistent contacts.

### Clearing is the same as the old behaviour

`PxwUndpwrTests --compare-contact-modes` runs each fixture for 600 ticks and compares worlds
fed identical input:

| Fixture (PGS and TGS) | Old default vs clear | Rollback, both | `resetFiltering` vs clear | Clear vs ordinary PhysX |
| --- | --- | --- | --- | --- |
| Box stack and falling spheres | identical | identical | differs from tick 3-4 | differs from tick 2 (chaotic, up to 12 m) |
| Articulation chain on ground | identical | identical | identical | 0.24 mm (PGS), 1.9 mm (TGS) |
| Engine-drive vehicle | identical | identical | identical | 3.5-3.7 mm |
| Kinematic paddle through boxes | identical | identical | differs from tick 3-28 | 0.14-0.19 m |
| Sleeping stack woken by impact | identical | identical | differs from tick 21 | differs from tick 2 |

"Old default" is persistent contacts with a restore before every step. "Rollback" compares a
peer that rewinds 1-7 ticks every frame with one that never rewinds.

- **Cost:** 1.7-3.1% of step time in the 32/64-humanoid benchmarks. Compared with the old
  default it is -1.0% to +4.7% (median +1.6%), which is within run-to-run noise
  (`tests/run_contact_mode_comparison.py`).
- **PACK karts** (32 karts, 60 Hz, both benchmark layouts): confirmed-tick hashes were identical
  before and after the switch at rollback depth 0, 3 and 8, with 0 and 4 workers.

## The prototype

### Design

The prototype was a third policy, `eCHECKPOINT_WARM` (2). Forward steps left the caches alone,
so physics was exactly ordinary PhysX. Each snapshot also carried the contact history, and a
restore put it back. The world could then step continuously and restore only on a real rewind.

It had three layers:

1. **PhysX SDK.** Serialises and restores per-pair history. Three functions in `PxScene.h`:
   `PxCaptureSceneContactCacheState`, `PxRestoreSceneContactCacheState` and
   `PxFinishSceneContactCacheRestore`. The codec was `PxsContactCheckpoint.inl`.
2. **Native plugin.** Appended the SDK's blob to the body snapshot (format 6 = format 5 plus the
   blob) and rejected anything outside the supported scope.
3. **Unity.** A `SimConfig.KeepContactCacheInSnapshot` checkbox selected the policy.
   `RollbackEngine` tracked which tick the live world held (`_liveTick`) and skipped the restore
   when it already held the tick to step from. Without that skip, every forward tick would pay
   for a restore it does not need.

### What was stored

Pairs are keyed by their two shapes' **transform-cache IDs** and sorted by that key, so the blob
does not depend on the order pairs were created in. Every block is padded with zeros to 16 bytes,
and only meaningful fields are written, so equal states give equal bytes.

| Block | Size | Contents |
| --- | ---: | --- |
| Header | 16 B | magic `PCC1`, version 2, pair count, total bytes |
| Pair | 32 B each | both shape IDs, cache kind and size, friction count, `mPairData`, touch flags |
| Manifold | 80 B, PCM pairs | relative transform, both quaternions, counts, warm-start feature indices |
| Point | 40 B each, up to 4 | local point on each body, normal and penetration |
| Friction patch | 104 B each | material coefficients, normals, up to 2 anchors, relative rotation |

A pair without PCM stores its raw contact-cache stream instead of a manifold and points.

Contact streams, Jacobians and solver workspace are not stored, because each step regenerates
them. Friction on a pair whose island edge is disconnected is not stored either: PhysX discards
it when the edge is next activated, so it is stale.

### Life of a restore

The order matters:

1. **Restore bodies first, then contacts** (scene idle). The blob is fully validated before
   anything changes, so a bad blob leaves the scene as it was. The live caches are then cleared
   and the blob is copied into one aligned arena.
2. **Fix touch and island state immediately.** `Sc::ShapeInteraction::restoreContactTouchState`
   sets the touching flag, event-list membership and island edge without raising touch events. A
   live pair missing from the blob did not exist at that tick, so it is marked not touching.
3. **Narrow phase** (`applyContactCheckpoint`, called per pair from worker tasks). Each pair
   loads its saved manifold, or starts empty if it was not saved.
4. **Before the solver** (`restoreContactCheckpointFriction`, called from both the PGS and TGS
   dynamics). Reconnecting an old edge looks like a new contact to PhysX, which zeroes its
   friction. This stage puts the saved anchors back.
5. **After `fetchResults`** (`PxFinishSceneContactCacheRestore`). The next capture reads live
   caches again. The arena stays allocated, because restored caches can still point into it.

Between steps 1 and 3 the live caches are not yet valid, so a capture there returns the restored
blob unchanged. Any change to the set of pairs has to invalidate the cached capture list
(`invalidateContactCheckpoint`).

## Results

Measured on an i9-12900K with a CPU-only Release build: 24-link, 69-DOF driven humanoids at
120 Hz, friction 0.5, 600 frames. "Wide" and "dense" are pair spacings of 4 and 1.2.

**Correctness, in the supported scope:**

- 110 irregular packet-delivery cases and 6 controls passed, across PGS/TGS, 32/64 humanoids,
  wide/dense layouts and 0/1/2/4/8 workers.
- They covered 21,740 rewinds of every depth from 1 to 27 and 130,960 replayed steps. Snapshots
  matched a never-rewound world byte for byte.
- In 48 further controls, ordinary PhysX, warm snapshots without restores, and warm snapshots
  restored every tick all gave identical bodies, contact points and impulses. Storing the
  history did not disturb the simulation.
- Trained-model rollouts were never run, so the benefit to a real policy is unmeasured.

**Snapshot size:**

| Humanoids | Body-only | Mean with contacts | Peak with contacts |
| ---: | ---: | ---: | ---: |
| 32 | 68 KiB | 191-299 KiB | 267-357 KiB |
| 64 | 135 KiB | 388-621 KiB | 514-710 KiB |

That is roughly 6-9 KiB extra per humanoid at peak. A 32-slot history needs about 8-22 MiB.

**Time** (milliseconds):

| Humanoids | Workers | Save, whole snapshot | Restore call | Restore call plus slower first step |
| ---: | ---: | ---: | ---: | ---: |
| 32 | 0 | 0.08-0.17 | 0.36-0.65 | 0.41-0.76 |
| 64 | 0 | 0.21-0.45 | 0.84-1.59 | 0.80-1.56 |
| 32 | 4 | 0.08-0.16 | 0.34-0.63 | 0.48-0.84 |
| 64 | 4 | 0.18-0.44 | 0.79-1.69 | 0.96-1.89 |

- Saving every tick added 2.4-7.8% to step-plus-save time with 0 workers and 4.2-11.9% with 4.
  Clearing costs 1.7-3.1%.
- Forward ticks pay no restore cost, provided redundant restores are skipped.
- Hashing is extra. The serial FNV-64 `PxwHashBuffer` took 0.22-0.60 ms for a peak-sized
  snapshot, which can be more than saving it. A faster hash is the obvious first optimisation.

All of these ran with PCM on. Earlier "PCM off" labels were wrong
([correction](tests/PCM_CONFIGURATION_CORRECTION.md)), so the non-PCM path in the codec has no
independent test coverage.

## Limitations

The plugin rejected everything below with `eUNSUPPORTED`.

| Not supported | Why | Effort to add |
| --- | --- | --- |
| Dynamic rigid bodies | No exact body restore (see below) | Moderate |
| Vehicles | The chassis is a dynamic rigid body | Comes with dynamic bodies, plus tests |
| Kinematic bodies | Same restore problem, and untested | Small to moderate |
| Convex meshes | Rejected by the shape check; never tested | Probably small |
| Triangle meshes, heightfields, custom geometry | Use multi-manifolds or their own contact code, which the codec cannot store | Moderate |
| Sleeping | Pairs are created and destroyed as islands sleep and wake | Hard, no design yet |
| Adding, removing or disabling actors after the first snapshot | Transform-cache IDs are not stable identities | Hard |
| CCD, speculative CCD, stabilization | Carry extra state that was not investigated | Unknown |
| GPU simulation | Contact data lives on the GPU in another form | Separate project |

These are limits of storing contact history, not of rollback in general. With clearing, dynamic
bodies, vehicles, kinematics, rigid-body sleeping and pooled enable/disable all work.

## Finishing it

Suggested order. Each step is useful on its own.

### 1. Dynamic rigid bodies

This is the main gap. Contact history is stored per pair whatever owns the shapes, so the codec
should need little or no change. The problem is the body:

- Rigid bodies are restored with `setGlobalPose`. It normalises the rotation and converts between
  the actor frame and the centre-of-mass frame. Either can change the last bits.
- Today that is hidden, because every step follows a restore and so every step sees the rounded
  pose. With continuous stepping, the live world has the unrounded pose and the replay does not.

Work needed:

1. Add exact capture and restore of a rigid body's centre-of-mass pose and velocities to the SDK.
   `PxCaptureArticulationLinkRollbackState` in `NpArticulationLink.cpp` is the model to follow.
   Restoring has to update everything that `setGlobalPose` does (scene-query bounds, broad phase)
   without the conversion.
2. Store that state in the rigid-body payload and raise the snapshot format.
3. Accept `eRIGID_DYNAMIC` in `PxwWorldRegister`.
4. Test stacks and falling bodies on PGS and TGS, at rewind depths 1-7 and more, with 0-8 workers.

### 2. Vehicles

Vehicle2's own state (wheels, suspension, sticky tyres, drivetrain and the chassis copy) is
already in the snapshot, and vehicle constraints are recomputed every step. So this should
mostly be step 1 plus accepting `eVEHICLE`. Test chassis against walls, other vehicles and
loose bodies, with a chassis whose centre of mass is offset, because that is what exercises the
frame conversion.

The payoff for karts is small. Wheels use road queries and tyre forces rather than PhysX
contacts, so contact history only matters when a chassis hits something. In the vehicle fixture,
clearing moved the result by 3.5-3.7 mm compared with ordinary PhysX.

### 3. Kinematics and convex meshes

Kinematics need the same exact pose, plus tests. Convex meshes against each other or against
primitives use the same single four-point manifold as boxes in 5.6.1 (`PxsContext::createCache`),
so the removed comments that call convex a multi-manifold case are wrong. Relaxing the shape
check (`WarmCheckpointShapesSupported`) and adding tests may be all that is missing. The newer
convex-core shapes (`eCONVEXCORE`) need a separate look.

### 4. Triangle meshes and heightfields

These use `Gu::MultiplePersistentContactManifold`, saved between steps as a compact stream
(`MultiPersistentManifoldHeader`, then per-manifold headers and cached points; see
`PxcNpBatch.cpp`). Add a third cache kind that stores that stream and validates its size. The
triangle indices in it are stable as long as the mesh is.

### 5. Sleeping and changing topology

Unsolved. Both come down to identity: a rewind can cross a point where a pair, or a shape's
transform-cache ID, was created or destroyed. A design needs stable shape keys (for example
stable actor ID plus shape index) and a way to re-create or drop pairs in a repeatable order.
Pair order matters too, because it affects solver order.

### Rules for any version

- A restore followed by a capture must give the same bytes.
- Never write uninitialised padding, or equal states will hash differently.
- Keep comparing against a never-rewound world, not just peer against peer. Two peers can agree
  and both be wrong.
- Keep a persistent-contacts negative control. It must diverge, or the test proves nothing.
- Every managed `ISimStateProvider` must also round-trip exactly, because skipping restores means
  managed state is no longer refreshed before each step.
- Decide what happens to unsupported actors before exposing a setting. A partly supported option
  is why this was removed.

## Bringing it back

Retired values, which should not be reused for something else: policy **2**, snapshot format
**6**, blob magic `PCC1` version **2**. A revived version should use snapshot format 7 or later.

1. Copy each patch from the appendix into a file. They apply to the tree in which this document
   was added. The base commits before that uncommitted work were PhysX `dda4efca`
   (`5.6.1_protomotions`), physx5-native-plugin `45a8ca8` and physx5-for-unity `3e16dbb`.
2. Apply each one from its repository's root. The patches use LF line endings and the sources use
   CRLF, so ignore whitespace, then convert the changed files back to CRLF:

   ```text
   git apply -p2 --ignore-whitespace warm-contacts.patch
   ```

3. Rebuild the PhysX SDK (`PhysX`, `PhysXExtensions` and `PhysXVehicle2`), then the plugin.
   The two must match.
4. Run the tests:

   ```text
   ctest --test-dir build-tests -C Release --output-on-failure
   python tests/run_packet_rollback.py --warm-contacts --jobs 3 --output build-tests/warm-contact-matrix
   python tests/run_warm_checkpoint_cost.py --workers 0 --output build-tests/warm-checkpoint-cost-w0
   python tests/run_warm_checkpoint_cost.py --workers 4 --output build-tests/warm-checkpoint-cost
   ```

Useful single checks from `PxwArticulationInteractionTests` once the patch is applied:

- `--humanoids 2 --hz 120 --friction 0.5 --frames 300 --warm-forward-control` compares ordinary
  PhysX, warm snapshots and restore-every-tick, contact impulses included.
- `--humanoids 32 --workers 2 --hz 120 --friction 0.5 --frames 300 --packets --packet-continuous
  --warm-contacts --packet-profile jitter --packet-seed 17` runs one irregular rollback case.
- `--humanoids 2 --hz 120 --friction 0.5 --warm-contacts --packet-roundtrip-probe` checks that
  malformed blobs are rejected.

## Appendix: the removed code

One patch per repository. Paths start with the repository name. Not included, because they were
early estimates or trivial: the storage-sizing and hash-timing scripts, and the Unity tests that
only checked the removed setting's validation.

### PhysX SDK

~~~~diff
--- a/PhysX/physx/include/PxScene.h
+++ b/PhysX/physx/include/PxScene.h
@@ -1801,14 +1801,20 @@
 Ordinary forward simulation carries persistent contact manifolds and friction anchors
 from one step into the next. A body-only rollback snapshot does not contain them, so a
 replayed step starts from different contact history than the original step did, and
-the trajectories diverge. PxClearSceneContactCaches removes that difference by discarding
-the history: called before every step, it makes every step cold and dependent only on body
-state. It is cheap (a few percent of step time), but it changes contact behavior compared
-with normal PhysX.
-
-CPU only; call it on an idle scene (after fetchResults, before simulate). It is not a
-substitute for PxScene::resetFiltering, which removes and recreates pairs and changes
-broad-phase shape IDs; that path does not give deterministic replay, and costs far more.
+the trajectories diverge. These functions give a rollback layer two ways to remove that
+difference:
+
+  * PxClearSceneContactCaches: discard the history before every step, so every step is
+    cold and depends only on body state. Cheap (a few percent of step time), but it
+    changes contact behavior compared with normal PhysX.
+  * PxCaptureSceneContactCacheState / PxRestoreSceneContactCacheState: checkpoint the
+    history alongside body state, so a restore puts it back. Preserves normal contact
+    behavior; restore is only needed on an actual rewind.
+
+Both are CPU only and must be called on an idle scene (after fetchResults, before
+simulate). They are not a substitute for PxScene::resetFiltering, which removes and
+recreates pairs and changes broad-phase shape IDs; that path neither restores the
+original history nor gives deterministic replay, and costs far more.
 */
 
 /**
@@ -1827,6 +1833,49 @@
 PX_PHYSX_CORE_API bool PxClearSceneContactCaches(PxScene& scene);
 
 /**
+\brief Experimental: serializes the scene's live discrete-contact history.
+
+Captures, for every narrow-phase pair, the persistent manifold or contact stream,
+friction anchors (connected island edges only) and touch / island-edge state, keyed by
+the shapes' transform-cache IDs. The blob is only valid for the same scene, or an
+identically constructed one with identical shape registration order, and the same SDK
+build.
+
+Supported: discrete contacts between primitives (sphere, plane, capsule, box) using a
+single manifold. Returns 0 for unsupported data (mesh, height-field or convex pairs,
+friction patches with more than two anchors), for a busy scene, or for GPU scenes.
+
+\param[in] scene CPU scene, idle. Requires exclusive access (write lock when enabled).
+\param[out] dst Destination, or NULL to query the size.
+\param[in] capacity Size of dst in bytes.
+\return Bytes written (or required when dst is NULL), or 0 on failure.
+
+\note Between a restore and the step that consumes it, capture returns the restored
+blob unchanged. After that step, call PxFinishSceneContactCacheRestore before capturing.
+*/
+PX_PHYSX_CORE_API PxU32 PxCaptureSceneContactCacheState(PxScene& scene, void* dst, PxU32 capacity);
+
+/**
+\brief Experimental: restores a blob from PxCaptureSceneContactCacheState.
+
+Validates the whole blob first; on failure nothing changes. On success every live cache
+is cleared, touch and island-edge state is set to the checkpoint's immediately, and the
+next simulate() generates contacts from the restored manifolds and friction. Pairs that
+did not exist in the checkpoint start cold. Restore body state first.
+
+\return False for a malformed blob, a busy scene or a GPU scene.
+*/
+PX_PHYSX_CORE_API bool PxRestoreSceneContactCacheState(PxScene& scene, const void* src, PxU32 bytes);
+
+/**
+\brief Experimental: ends a restore after the step that consumed it.
+
+Call after fetchResults, every step, when using contact-cache checkpoints. Harmless when
+no restore is pending.
+*/
+PX_PHYSX_CORE_API void PxFinishSceneContactCacheRestore(PxScene& scene);
+
+/**
 \brief Protomotions rollback patch: enables or disables lost-touch wake-ups.
 
 Normally, when a pair stops touching, PhysX wakes a body whose partner is static, and wakes
--- a/PhysX/physx/source/lowlevel/software/include/PxsNphaseImplementationContext.h
+++ b/PhysX/physx/source/lowlevel/software/include/PxsNphaseImplementationContext.h
@@ -39,6 +39,22 @@
 namespace physx
 {
 
+struct PxsContactCheckpoint;	// Rollback patch, PxsContactCheckpoint.inl
+
+namespace ContactCheckpoint
+{
+	// Sc-level pair state stored in a warm-contact checkpoint, as reported by the
+	// pairFlags callback of PxsNphaseImplementationContext::captureContactCheckpoint.
+	struct PairFlag
+	{
+		enum Enum
+		{
+			eINTERACTION_TOUCHING	= 1u << 0,	// Sc::ShapeInteraction::hasTouch()
+			eEDGE_CONNECTED			= 1u << 1	// Island-manager contact edge is connected.
+		};
+	};
+}
+
 struct PxsContactManagers : PxsContactManagerBase
 {
 	PxArray<PxsContactManagerOutput>	mOutputContactManagers;
@@ -83,16 +99,46 @@
 											mNewNarrowPhasePairs			(index, callback),
 											mModifyCallback					(NULL),
 											mIslandSim						(islandSim),
-											mGPU							(gpu)
+											mGPU							(gpu),
+											mCheckpoint						(NULL)
 											{}
-
-	// Protomotions rollback patch, backing PxClearSceneContactCaches in PxScene.h. Requires an
-	// idle scene and CPU narrow phase.
-	//
+											~PxsNphaseImplementationContext();
+
+	// Protomotions rollback patch: CPU contact-cache control for rollback. See
+	// PxClearSceneContactCaches / PxCaptureSceneContactCacheState in PxScene.h, and
+	// PxsContactCheckpoint.inl for the checkpoint format and lifecycle. All of these
+	// require an idle scene and CPU narrow phase, except applyContactCheckpoint and
+	// restoreContactCheckpointFriction, which run inside the step.
+
 	// Discards every pair's persistent manifold / contact stream and friction anchors,
 	// keeping the pairs themselves and the broad-phase shape IDs. Pairs regenerate their
 	// contacts cold on the next step.
 			void							clearContactCaches();
+
+	// Drops the cached capture references. Called whenever the pair set changes.
+			void							invalidateContactCheckpoint();
+
+	// Serializes the live caches into dst (or returns the size when dst is NULL). pairFlags
+	// reports ContactCheckpoint::PairFlag bits for a pair's Sc-level state. Returns 0 for
+	// unsupported data or a too-small buffer.
+			PxU32							captureContactCheckpoint(void* dst, PxU32 capacity, PxU32 (*pairFlags)(const PxsContactManager*));
+
+	// Validates and installs a checkpoint; it drives the next narrow phase. Leaves the
+	// scene unchanged and returns false for a malformed blob.
+			bool							restoreContactCheckpoint(const void* src, PxU32 bytes);
+
+	// Pushes the restored touch and island-edge state to the Sc layer through callback
+	// (manager, interactionTouching, edgeConnected).
+			void							syncContactCheckpointTouches(void (*callback)(PxsContactManager*, bool, bool));
+
+	// Ends the restore once the step that consumed it has been fetched.
+			void							finishContactCheckpointRestore();
+
+	// Narrow-phase hook: points one pair's cache at its restored block.
+			void							applyContactCheckpoint(PxcNpWorkUnit& unit, Gu::Cache& cache, PxsContactManagerOutput& output);
+
+	// Dynamics hook: re-points restored friction after island activation zeroed it.
+	virtual	void							restoreContactCheckpointFriction()	PX_OVERRIDE	PX_FINAL;
 
 	// PxvNphaseImplementationContext
 	virtual void							destroy()	PX_OVERRIDE	PX_FINAL;
@@ -182,6 +228,9 @@
 			PxArray<PxsContactManager*>		mCmFoundLost;
 
 			const bool						mGPU;
+
+			// Rollback patch state; NULL until a checkpoint is first captured or restored.
+			PxsContactCheckpoint*			mCheckpoint;
 private:
 			void							unregisterContactManagerInternal(PxU32 npIndex, PxsContactManagers& managers, PxsContactManagerOutput* cmOutputs);
 
--- a/PhysX/physx/source/lowlevel/software/include/PxvNphaseImplementationContext.h
+++ b/PhysX/physx/source/lowlevel/software/include/PxvNphaseImplementationContext.h
@@ -155,6 +155,9 @@
 	virtual PxsContactManagerOutput&	getNewContactManagerOutput(PxU32 index) = 0;
 
 	virtual PxsContactManagerOutputIterator	getContactManagerOutputs() = 0;
+	// Protomotions rollback patch: called by the CPU solvers after island activation, so a
+	// restored warm-contact checkpoint can put back friction anchors. No-op elsewhere.
+	virtual void						restoreContactCheckpointFriction() {}
 
 	virtual void						setContactModifyCallback(PxContactModifyCallback* callback) = 0;
 
--- /dev/null
+++ b/PhysX/physx/source/lowlevel/software/src/PxsContactCheckpoint.inl
@@ -0,0 +1,642 @@
+// Protomotions rollback patch (branch 5.6.1_protomotions).
+//
+// CPU warm-contact checkpoint: the narrow-phase half of
+// PxCaptureSceneContactCacheState / PxRestoreSceneContactCacheState /
+// PxFinishSceneContactCacheRestore (declared in PxScene.h, implemented in NpScene.cpp).
+// Included once, by PxsNphaseImplementationContext.cpp.
+//
+// Why it exists
+// -------------
+// A rollback snapshot that holds only body state cannot reproduce an uninterrupted
+// trajectory, because ordinary forward stepping also carries persistent contact
+// manifolds and friction anchors from one step into the next. Restoring a body
+// snapshot leaves that history behind, so a replayed step and the original step
+// start from different contact state. This file serializes exactly that history so a
+// restore puts it back, and a world can step continuously and only restore on an
+// actual rewind.
+//
+// What is captured, per narrow-phase pair
+// ---------------------------------------
+// Pairs are keyed by the two shapes' transform-cache IDs. Those IDs are only stable
+// while scene construction and shape registration are unchanged, so a checkpoint is
+// only valid for the scene (or an identically built scene) it was taken from.
+//   * Contact-generation cache: a single persistent contact manifold (PCM), or the
+//     legacy PxcLocalContactsCache stream (non-PCM).
+//   * The pair's Gu::Cache::mPairData byte.
+//   * Friction patches (anchors) the solver correlates against, only when the pair's
+//     island edge is connected. Dynamics zeroes friction on edge activation, so a
+//     disconnected edge has no live friction even if a stale pointer remains.
+//   * The narrow-phase touch flag and the Sc::ShapeInteraction touch/edge state.
+//
+// Unsupported data makes capture return 0 rather than write a partial checkpoint:
+// multi-manifolds (meshes, height fields, convex), more than four contacts or
+// warm-start points, and friction patches with more than two anchors. A failed
+// restore leaves the scene unchanged.
+//
+// Lifecycle
+// ---------
+//   capture  (idle scene)  Serializes the live caches. The sorted pair references are
+//                          kept until the pair set changes (invalidateContactCheckpoint).
+//   restore  (idle scene)  Validates the blob, clears every live cache, copies the blob
+//                          into one owned arena and marks it active. Touch and island
+//                          edge state are synchronised immediately.
+//   simulate               Narrow phase (applyContactCheckpoint) points each pair at its
+//                          saved block, or clears it if the pair was not saved. Dynamics
+//                          (restoreContactCheckpointFriction) re-points friction after
+//                          island activation would have zeroed it.
+//   fetchResults, finish   The arena stays alive, because restored non-PCM caches and
+//                          friction may still point into it, but it is no longer active.
+//                          The next capture serializes live state again.
+//
+// Blob layout (same SDK build only; every block 16-byte aligned)
+// --------------------------------------------------------------
+//   Header
+//   Header::pairs times, sorted ascending by (shape0, shape1):
+//     Pair
+//     cache block     Pair::cacheBytes: Manifold + Point[contacts], or the raw stream
+//     friction block  Pair::frictionCount * Dy::FrictionPatch, padded to 16 bytes
+
+#include "GuPersistentContactManifold.h"
+#include "PxcContactCache.h"
+#include "../../../lowleveldynamics/src/DyFrictionPatch.h"
+#include <algorithm>
+#include <atomic>
+#include <memory>
+#include <vector>
+
+namespace physx
+{
+namespace ContactCheckpoint
+{
+	static const PxU32 kMagic = 0x31434350u;	// "PCC1"
+	static const PxU32 kVersion = 2u;
+	static const PxU32 kUnsupported = 0xffffffffu;
+
+	struct Header
+	{
+		PxU32 magic;
+		PxU32 version;
+		PxU32 pairs;
+		PxU32 bytes;	// Whole blob, header included.
+	};
+
+	struct Pair
+	{
+		PxU32 shape0;				// Transform-cache ID of the pair's first shape.
+		PxU32 shape1;				// Transform-cache ID of the pair's second shape.
+		PxU32 kind;					// 1 = PCM manifold, 0 = legacy contact stream.
+		PxU32 cacheBytes;			// Aligned size of the cache block.
+		PxU32 frictionCount;		// Friction patches following the cache block.
+		PxU32 pairData;				// Gu::Cache::mPairData.
+		PxU32 narrowPhaseTouching;	// 1 when the narrow-phase output reported touch.
+		PxU32 interactionFlags;		// PairFlag bits.
+	};
+
+	struct Manifold
+	{
+		PxTransform relative;
+		PxQuat quatA, quatB;
+		PxU32 contacts, capacity, warm;
+		PxU8 indicesA[4], indicesB[4];
+	};
+
+	struct Point
+	{
+		PxVec3 a, b;
+		PxVec4 normalPen;
+	};
+
+	PX_COMPILE_TIME_ASSERT(sizeof(Header) == 16);
+	PX_COMPILE_TIME_ASSERT(sizeof(Pair) == 32);
+	PX_COMPILE_TIME_ASSERT(sizeof(Manifold) == 80);
+	PX_COMPILE_TIME_ASSERT(sizeof(Point) == 40);
+	PX_COMPILE_TIME_ASSERT(sizeof(Dy::FrictionPatch) == 104);
+
+	static PX_FORCE_INLINE PxU64 key(PxU32 shape0, PxU32 shape1)
+	{
+		return (PxU64(shape0) << 32) | shape1;
+	}
+
+	static PX_FORCE_INLINE PxU32 aligned(PxU32 n)
+	{
+		return (n + 15) & ~15u;
+	}
+
+	// Unpadded byte count of a pair's cache, or kUnsupported.
+	static PxU32 rawCacheBytes(const Gu::Cache& cache)
+	{
+		if(cache.isMultiManifold())
+			return kUnsupported;
+
+		if(cache.isManifold())
+		{
+			const Gu::PersistentContactManifold& m = const_cast<Gu::Cache&>(cache).getManifold();
+			if(m.mNumContacts > 4 || m.mNumWarmStartPoints > 4)
+				return kUnsupported;
+			return sizeof(Manifold) + m.mNumContacts * sizeof(Point);
+		}
+
+		if(!cache.mCachedSize)
+			return 0;
+
+		const PxU32 prefix = sizeof(PxcLocalContactsCache) + sizeof(PxU32);
+		if(!cache.mCachedData || cache.mCachedSize < prefix)
+			return kUnsupported;
+
+		PxU32 dataBytes;
+		PxMemCopy(&dataBytes, cache.mCachedData + sizeof(PxcLocalContactsCache), sizeof(PxU32));
+		if(dataBytes > cache.mCachedSize - prefix)
+			return kUnsupported;
+
+		// Excludes the stream's alignment padding, which is never initialized and would
+		// make otherwise identical checkpoints differ.
+		return prefix + dataBytes;
+	}
+
+	static PxU32 cacheBytes(const Gu::Cache& cache)
+	{
+		const PxU32 n = rawCacheBytes(cache);
+		return n == kUnsupported ? n : aligned(n);
+	}
+
+	// Writes cacheBytes(cache) bytes, zero padded so equal states give equal blobs.
+	static void writeCache(const Gu::Cache& cache, PxU8* dst)
+	{
+		if(!cache.isManifold())
+		{
+			const PxU32 n = rawCacheBytes(cache);
+			if(n)
+				PxMemCopy(dst, cache.mCachedData, n);
+			PxMemZero(dst + n, aligned(n) - n);
+			return;
+		}
+
+		const Gu::PersistentContactManifold& m = const_cast<Gu::Cache&>(cache).getManifold();
+		Manifold out;
+		PxMemZero(&out, sizeof(out));
+		aos::V3StoreU(m.mRelativeTransform.p, out.relative.p);
+		PxMemCopy(&out.relative.q, &m.mRelativeTransform.q, sizeof(PxQuat));
+		PxMemCopy(&out.quatA, &m.mQuatA, sizeof(PxQuat));
+		PxMemCopy(&out.quatB, &m.mQuatB, sizeof(PxQuat));
+		out.contacts = m.mNumContacts;
+		out.capacity = m.mCapacity;
+		out.warm = m.mNumWarmStartPoints;
+		PxMemCopy(out.indicesA, m.mAIndice, out.warm);
+		PxMemCopy(out.indicesB, m.mBIndice, out.warm);
+		PxMemCopy(dst, &out, sizeof(out));
+		dst += sizeof(out);
+
+		for(PxU32 i = 0; i < out.contacts; ++i)
+		{
+			Point point;
+			aos::V3StoreU(m.mContactPoints[i].mLocalPointA, point.a);
+			aos::V3StoreU(m.mContactPoints[i].mLocalPointB, point.b);
+			aos::V4StoreU(m.mContactPoints[i].mLocalNormalPen, &point.normalPen.x);
+			PxMemCopy(dst, &point, sizeof(point));
+			dst += sizeof(point);
+		}
+
+		const PxU32 n = sizeof(Manifold) + out.contacts * sizeof(Point);
+		PxMemZero(dst, aligned(n) - n);
+	}
+
+	// Copies only the fields the solver reads, so padding and unused anchor slots never
+	// make two equal states serialize differently.
+	static Dy::FrictionPatch canonicalFriction(const Dy::FrictionPatch& in)
+	{
+		Dy::FrictionPatch out;
+		PxMemZero(&out, sizeof(out));
+		out.broken = in.broken;
+		out.materialFlags = in.materialFlags;
+		out.anchorCount = in.anchorCount;
+		out.restitution = in.restitution;
+		out.staticFriction = in.staticFriction;
+		out.dynamicFriction = in.dynamicFriction;
+		out.body0Normal = in.body0Normal;
+		out.body1Normal = in.body1Normal;
+		out.relativeQuat = in.relativeQuat;
+		for(PxU32 i = 0; i < PxMin(PxU32(in.anchorCount), 2u); ++i)
+		{
+			out.body0Anchors[i] = in.body0Anchors[i];
+			out.body1Anchors[i] = in.body1Anchors[i];
+		}
+		return out;
+	}
+
+	// A pair in a restored checkpoint: its header and where its blocks sit in the arena.
+	struct Saved
+	{
+		Pair header;
+		PxU32 cacheOffset;
+		PxU32 frictionOffset;
+	};
+
+	// A live pair prepared for capture.
+	struct Ref
+	{
+		Pair header;
+		const Gu::Cache* cache;
+		const Dy::FrictionPatch* friction;
+	};
+} // namespace ContactCheckpoint
+
+// Owned by PxsNphaseImplementationContext::mCheckpoint. Holds either the prepared
+// capture references for the live scene, or a restored blob (arena + index), or both.
+struct PxsContactCheckpoint
+{
+	bool								active;			// A restored blob drives the next narrow phase.
+	std::atomic<bool>					failed;			// Set from narrow-phase tasks on a layout mismatch.
+	std::atomic<bool>					refsReady;		// refs/preparedBytes describe the live pair set.
+	PxU8*								arena;			// Restored blob; restored caches point into it.
+	PxU32								bytes;			// Size of arena.
+	PxU32								preparedBytes;	// Capture size for refs.
+	std::vector<ContactCheckpoint::Saved>	pairs;		// Restored pairs, sorted by key.
+	std::vector<ContactCheckpoint::Ref>		refs;		// Live pairs, sorted by key.
+
+	PxsContactCheckpoint() : active(false), failed(false), refsReady(false), arena(NULL), bytes(0), preparedBytes(0) {}
+	~PxsContactCheckpoint() { PX_FREE(arena); }
+
+	const ContactCheckpoint::Saved* find(PxU64 id) const
+	{
+		const std::vector<ContactCheckpoint::Saved>::const_iterator it = std::lower_bound(pairs.begin(), pairs.end(), id,
+			[](const ContactCheckpoint::Saved& saved, PxU64 value)
+			{
+				return ContactCheckpoint::key(saved.header.shape0, saved.header.shape1) < value;
+			});
+		return it != pairs.end() && ContactCheckpoint::key(it->header.shape0, it->header.shape1) == id ? &*it : NULL;
+	}
+
+	Dy::FrictionPatch* friction(const ContactCheckpoint::Saved& saved) const
+	{
+		return saved.header.frictionCount ? reinterpret_cast<Dy::FrictionPatch*>(arena + saved.frictionOffset) : NULL;
+	}
+};
+
+PxsNphaseImplementationContext::~PxsNphaseImplementationContext()
+{
+	delete mCheckpoint;
+}
+
+void PxsNphaseImplementationContext::invalidateContactCheckpoint()
+{
+	if(mCheckpoint)
+		mCheckpoint->refsReady.store(false, std::memory_order_relaxed);
+}
+
+PxU32 PxsNphaseImplementationContext::captureContactCheckpoint(void* destination, PxU32 capacity, PxU32 (*pairFlags)(const PxsContactManager*))
+{
+	using namespace ContactCheckpoint;
+
+	if(mGPU || (mCheckpoint && mCheckpoint->failed.load()))
+		return 0;
+
+	// Between a restore and the step that consumes it, the live caches have not been
+	// re-pointed yet. The restored blob is, by definition, the current state.
+	if(mCheckpoint && mCheckpoint->active)
+	{
+		if(destination)
+		{
+			if(capacity < mCheckpoint->bytes)
+				return 0;
+			PxMemCopy(destination, mCheckpoint->arena, mCheckpoint->bytes);
+		}
+		return mCheckpoint->bytes;
+	}
+
+	if(!mCheckpoint)
+		mCheckpoint = new PxsContactCheckpoint;
+	PxsContactCheckpoint& prepared = *mCheckpoint;
+
+	// A size query followed by a capture of the same idle scene walks the pairs once.
+	if(!prepared.refsReady.load(std::memory_order_relaxed))
+	{
+		prepared.refs.clear();
+		const PxsContactManagers* groups[] = { &mNarrowPhasePairs, &mNewNarrowPhasePairs };
+		prepared.refs.reserve(groups[0]->mContactManagerMapping.size() + groups[1]->mContactManagerMapping.size());
+
+		PxU64 total = sizeof(Header);
+		for(PxU32 g = 0; g < 2; ++g)
+		{
+			const PxsContactManagers& managers = *groups[g];
+			for(PxU32 i = 0; i < managers.mContactManagerMapping.size(); ++i)
+			{
+				const PxcNpWorkUnit& unit = managers.mContactManagerMapping[i]->getWorkUnit();
+				const Gu::Cache& cache = managers.mCaches[i];
+				const PxU32 n = cacheBytes(cache);
+				const PxU32 flags = pairFlags(managers.mContactManagerMapping[i]);
+				const PxU32 frictions = (flags & PairFlag::eEDGE_CONNECTED) ? unit.mFrictionPatchCount : 0;
+				if(n == kUnsupported || (frictions && !unit.mFrictionDataPtr))
+					return 0;
+
+				Pair pair;
+				pair.shape0 = unit.mTransformCache0;
+				pair.shape1 = unit.mTransformCache1;
+				pair.kind = cache.isManifold() ? 1u : 0u;
+				pair.cacheBytes = n;
+				pair.frictionCount = frictions;
+				pair.pairData = cache.mPairData;
+				pair.narrowPhaseTouching = (managers.mOutputContactManagers[i].statusFlag & PxsContactManagerStatusFlag::eHAS_TOUCH) ? 1u : 0u;
+				pair.interactionFlags = flags;
+
+				total += sizeof(Pair) + n + aligned(frictions * sizeof(Dy::FrictionPatch));
+				Ref ref = { pair, &cache, reinterpret_cast<const Dy::FrictionPatch*>(unit.mFrictionDataPtr) };
+				prepared.refs.push_back(ref);
+			}
+		}
+		if(total > 0xffffffffu)
+			return 0;
+
+		// Sorted by shape IDs, so the blob does not depend on pair-creation history.
+		std::sort(prepared.refs.begin(), prepared.refs.end(), [](const Ref& a, const Ref& b)
+		{
+			return key(a.header.shape0, a.header.shape1) < key(b.header.shape0, b.header.shape1);
+		});
+		prepared.preparedBytes = PxU32(total);
+		prepared.refsReady.store(true, std::memory_order_relaxed);
+	}
+
+	const PxU32 total = prepared.preparedBytes;
+	if(!destination)
+		return total;
+	if(capacity < total)
+		return 0;
+
+	const Header header = { kMagic, kVersion, PxU32(prepared.refs.size()), total };
+	PxU8* dst = static_cast<PxU8*>(destination);
+	PxMemCopy(dst, &header, sizeof(header));
+	dst += sizeof(header);
+
+	for(PxU32 r = 0; r < prepared.refs.size(); ++r)
+	{
+		const Ref& ref = prepared.refs[r];
+		const Pair& pair = ref.header;
+		PxMemCopy(dst, &pair, sizeof(pair));
+		dst += sizeof(pair);
+
+		writeCache(*ref.cache, dst);
+		dst += pair.cacheBytes;
+
+		for(PxU32 i = 0; i < pair.frictionCount; ++i)
+		{
+			if(ref.friction[i].anchorCount > 2)
+				return 0;
+			const Dy::FrictionPatch encoded = canonicalFriction(ref.friction[i]);
+			PxMemCopy(dst, &encoded, sizeof(encoded));
+			dst += sizeof(encoded);
+		}
+		const PxU32 raw = pair.frictionCount * sizeof(Dy::FrictionPatch);
+		const PxU32 padding = aligned(raw) - raw;
+		PxMemZero(dst, padding);
+		dst += padding;
+	}
+	return total;
+}
+
+bool PxsNphaseImplementationContext::restoreContactCheckpoint(const void* source, PxU32 bytes)
+{
+	using namespace ContactCheckpoint;
+
+	if(mGPU || !source || bytes < sizeof(Header))
+		return false;
+
+	Header header;
+	PxMemCopy(&header, source, sizeof(header));
+	if(header.magic != kMagic || header.version != kVersion || header.bytes != bytes ||
+		header.pairs > (bytes - sizeof(header)) / sizeof(Pair))
+		return false;
+
+	// Build the replacement completely before touching the scene, so a malformed blob
+	// leaves the current caches alone.
+	std::unique_ptr<PxsContactCheckpoint> pending(new PxsContactCheckpoint);
+	pending->arena = static_cast<PxU8*>(PX_ALLOC(bytes, "warm contact restore arena"));
+	if(!pending->arena)
+		return false;
+	pending->bytes = bytes;
+	// One copy owns every restored cache and friction block at a stable, aligned address.
+	PxMemCopy(pending->arena, source, bytes);
+	pending->pairs.reserve(header.pairs);
+
+	PxU32 offset = sizeof(Header);
+	PxU64 previous = 0;
+	for(PxU32 i = 0; i < header.pairs; ++i)
+	{
+		if(bytes - offset < sizeof(Pair))
+			return false;
+
+		Saved saved;
+		PxMemCopy(&saved.header, pending->arena + offset, sizeof(Pair));
+		offset += sizeof(Pair);
+
+		const Pair& p = saved.header;
+		if(p.kind > 1 || p.pairData > 255 || p.frictionCount > 255 || p.cacheBytes > 65535 || (p.cacheBytes & 15) ||
+			p.narrowPhaseTouching > 1 || (p.interactionFlags & ~PxU32(PairFlag::eINTERACTION_TOUCHING | PairFlag::eEDGE_CONNECTED)))
+			return false;
+
+		const PxU64 payload = PxU64(p.cacheBytes) + aligned(p.frictionCount * sizeof(Dy::FrictionPatch));
+		if(payload > bytes - offset)
+			return false;
+
+		saved.cacheOffset = offset;
+		if(p.kind == 1)
+		{
+			if(p.cacheBytes < sizeof(Manifold))
+				return false;
+			Manifold m;
+			PxMemCopy(&m, pending->arena + offset, sizeof(m));
+			if(m.contacts > 4 || m.warm > 4 || (m.capacity != 1 && m.capacity != 4) || m.contacts > m.capacity ||
+				p.cacheBytes != aligned(sizeof(Manifold) + m.contacts * sizeof(Point)))
+				return false;
+		}
+		else if(p.cacheBytes)
+		{
+			if(p.cacheBytes < sizeof(PxcLocalContactsCache) + sizeof(PxU32))
+				return false;
+			PxU32 raw;
+			PxMemCopy(&raw, pending->arena + offset + sizeof(PxcLocalContactsCache), sizeof(PxU32));
+			if(raw > p.cacheBytes - sizeof(PxcLocalContactsCache) - sizeof(PxU32) ||
+				aligned(raw + sizeof(PxcLocalContactsCache) + sizeof(PxU32)) != p.cacheBytes)
+				return false;
+		}
+		offset += p.cacheBytes;
+
+		saved.frictionOffset = offset;
+		const Dy::FrictionPatch* friction = reinterpret_cast<const Dy::FrictionPatch*>(pending->arena + offset);
+		for(PxU32 j = 0; j < p.frictionCount; ++j)
+		{
+			if(friction[j].anchorCount > 2)
+				return false;
+		}
+		offset += aligned(p.frictionCount * sizeof(Dy::FrictionPatch));
+
+		// Strictly ascending keys: the index is binary searched and must have no duplicates.
+		const PxU64 id = key(p.shape0, p.shape1);
+		if(i && id <= previous)
+			return false;
+		previous = id;
+		pending->pairs.push_back(saved);
+	}
+	if(offset != bytes)
+		return false;
+
+	// Live caches may point into the previous restore's arena; detach them first.
+	clearContactCaches();
+	delete mCheckpoint;
+	mCheckpoint = pending.release();
+	mCheckpoint->active = true;
+	return true;
+}
+
+void PxsNphaseImplementationContext::syncContactCheckpointTouches(void (*callback)(PxsContactManager*, bool, bool))
+{
+	using namespace ContactCheckpoint;
+
+	if(!mCheckpoint || !mCheckpoint->active)
+		return;
+
+	PxsContactManagers* groups[] = { &mNarrowPhasePairs, &mNewNarrowPhasePairs };
+	for(PxU32 g = 0; g < 2; ++g)
+	{
+		PxsContactManagers& managers = *groups[g];
+		for(PxU32 i = 0; i < managers.mContactManagerMapping.size(); ++i)
+		{
+			PxsContactManager* manager = managers.mContactManagerMapping[i];
+			PxcNpWorkUnit& unit = manager->getWorkUnit();
+			const Saved* found = mCheckpoint->find(key(unit.mTransformCache0, unit.mTransformCache1));
+
+			// A pair absent from the checkpoint did not exist then: it is not touching.
+			const bool touching = found && found->header.narrowPhaseTouching != 0;
+			const PxU32 flags = found ? found->header.interactionFlags : 0;
+			callback(manager, (flags & PairFlag::eINTERACTION_TOUCHING) != 0, (flags & PairFlag::eEDGE_CONNECTED) != 0);
+
+			const PxU8 value = PxU8(touching ? PxsContactManagerStatusFlag::eHAS_TOUCH : PxsContactManagerStatusFlag::eHAS_NO_TOUCH);
+			PxsContactManagerOutput& output = managers.mOutputContactManagers[i];
+			output.statusFlag = PxU8((output.statusFlag & ~PxsContactManagerStatusFlag::eTOUCH_KNOWN) | value);
+			unit.mStatusFlags = PxU8((unit.mStatusFlags & ~PxcNpWorkUnitStatusFlag::eTOUCH_KNOWN) | value);
+		}
+	}
+}
+
+void PxsNphaseImplementationContext::restoreContactCheckpointFriction()
+{
+	using namespace ContactCheckpoint;
+
+	if(!mCheckpoint || !mCheckpoint->active)
+		return;
+
+	PxsContactManagers* groups[] = { &mNarrowPhasePairs, &mNewNarrowPhasePairs };
+	for(PxU32 g = 0; g < 2; ++g)
+	{
+		PxsContactManagers& managers = *groups[g];
+		for(PxU32 i = 0; i < managers.mContactManagerMapping.size(); ++i)
+		{
+			PxcNpWorkUnit& unit = managers.mContactManagerMapping[i]->getWorkUnit();
+			const Saved* found = mCheckpoint->find(key(unit.mTransformCache0, unit.mTransformCache1));
+			if(!found || !(found->header.interactionFlags & PairFlag::eEDGE_CONNECTED))
+				continue;
+			if(!managers.mOutputContactManagers[i].nbContacts)
+				continue;
+
+			// Reconnecting a historical edge during restore can look like a fresh
+			// activation, which zeroes friction. Undo only that synthetic reset so the
+			// solver correlates against the saved anchors.
+			unit.mFrictionDataPtr = reinterpret_cast<PxU8*>(mCheckpoint->friction(*found));
+			unit.mFrictionPatchCount = PxU8(found->header.frictionCount);
+		}
+	}
+}
+
+void PxsNphaseImplementationContext::finishContactCheckpointRestore()
+{
+	if(mCheckpoint)
+	{
+		mCheckpoint->active = false;
+		invalidateContactCheckpoint();
+	}
+}
+
+void PxsNphaseImplementationContext::applyContactCheckpoint(PxcNpWorkUnit& unit, Gu::Cache& cache, PxsContactManagerOutput& output)
+{
+	using namespace ContactCheckpoint;
+
+	// Called from narrow-phase tasks, possibly on several worker threads at once. Each
+	// call touches only its own pair; the shared checkpoint is read-only apart from the
+	// atomic failure flag.
+	if(!mCheckpoint || !mCheckpoint->active)
+		return;
+
+	const Saved* saved = mCheckpoint->find(key(unit.mTransformCache0, unit.mTransformCache1));
+
+	// Start from nothing. A pair created in the discarded history, and absent from the
+	// checkpoint, must generate fresh contacts.
+	unit.mFrictionDataPtr = NULL;
+	unit.mFrictionPatchCount = 0;
+	cache.mPairData = 0;
+	if(cache.isManifold() && !cache.isMultiManifold())
+		cache.getManifold().clearManifold();
+	else if(!cache.isManifold())
+	{
+		cache.mCachedData = NULL;
+		cache.mCachedSize = 0;
+	}
+	output.statusFlag |= PxsContactManagerStatusFlag::eDIRTY_MANAGER;
+	if(!saved)
+		return;
+
+	const Pair& p = saved->header;
+	PxU8* cacheData = p.cacheBytes ? mCheckpoint->arena + saved->cacheOffset : NULL;
+	cache.mPairData = PxU8(p.pairData);
+
+	if(p.kind == 1)
+	{
+		// The cache type follows from the geometry pair, so a mismatch means the scene
+		// is not the one the checkpoint was taken from.
+		if(!cache.isManifold() || cache.isMultiManifold())
+		{
+			mCheckpoint->failed.store(true);
+			return;
+		}
+		Manifold m;
+		PxMemCopy(&m, cacheData, sizeof(m));
+		Gu::PersistentContactManifold& target = cache.getManifold();
+		if(target.mCapacity != m.capacity)
+		{
+			mCheckpoint->failed.store(true);
+			return;
+		}
+		target.mRelativeTransform = aos::PxTransformV(m.relative);
+		target.mQuatA = aos::QuatVLoadU(&m.quatA.x);
+		target.mQuatB = aos::QuatVLoadU(&m.quatB.x);
+		target.mNumContacts = PxU8(m.contacts);
+		target.mNumWarmStartPoints = PxU8(m.warm);
+		PxMemCopy(target.mAIndice, m.indicesA, 4);
+		PxMemCopy(target.mBIndice, m.indicesB, 4);
+
+		const PxU8* pointBytes = cacheData + sizeof(Manifold);
+		for(PxU32 j = 0; j < m.contacts; ++j)
+		{
+			Point point;
+			PxMemCopy(&point, pointBytes, sizeof(point));
+			pointBytes += sizeof(point);
+			target.mContactPoints[j].mLocalPointA = aos::V3LoadU(point.a);
+			target.mContactPoints[j].mLocalPointB = aos::V3LoadU(point.b);
+			target.mContactPoints[j].mLocalNormalPen = aos::V4LoadU(&point.normalPen.x);
+		}
+	}
+	else
+	{
+		if(cache.isManifold())
+		{
+			mCheckpoint->failed.store(true);
+			return;
+		}
+		// The narrow phase reads this stream in place, which is why the arena outlives
+		// the restore.
+		cache.mCachedData = cacheData;
+		cache.mCachedSize = PxU16(aligned(p.cacheBytes));
+	}
+
+	unit.mFrictionDataPtr = reinterpret_cast<PxU8*>(mCheckpoint->friction(*saved));
+	unit.mFrictionPatchCount = PxU8(p.frictionCount);
+}
+
+} // namespace physx
--- a/PhysX/physx/source/lowlevel/software/src/PxsNphaseImplementationContext.cpp
+++ b/PhysX/physx/source/lowlevel/software/src/PxsNphaseImplementationContext.cpp
@@ -46,6 +46,9 @@
 
 using namespace physx;
 
+// Protomotions rollback patch: warm-contact checkpoint implementation.
+#include "PxsContactCheckpoint.inl"
+
 #if PX_VC
 #pragma warning(push)
 #pragma warning(disable : 4324)
@@ -444,6 +447,8 @@
 
 				Gu::Cache& cache = mCaches[i];
 
+				// Rollback patch: a no-op unless a restored warm-contact checkpoint is active.
+				static_cast<PxsNphaseImplementationContext*>(mContext->getNphaseImplementationContext())->applyContactCheckpoint(unit, cache, output);
 				NarrowPhase(*threadContext, unit, cache, output, contextID);
 				
 				const PxU16 newTouch = PxTo8(output.statusFlag & PxsContactManagerStatusFlag::eHAS_TOUCH);
@@ -598,6 +603,7 @@
 void PxsNphaseImplementationContext::updateContactManager(PxReal dt, bool /*hasContactDistanceChanged*/, PxBaseTask* continuation, 
 	PxBaseTask* firstPassNpContinuation, Cm::FanoutTask* /*updateBoundAndShapeTask*/)
 {
+	invalidateContactCheckpoint();	// Rollback patch: caches are about to change.
 	PX_PROFILE_ZONE("Sim.queueNarrowPhase", mContext.mContextID);
 
 	firstPassNpContinuation->removeReference();
@@ -642,6 +648,7 @@
 
 void PxsNphaseImplementationContext::registerContactManager(PxsContactManager* cm, const Sc::ShapeInteraction* shapeInteraction, PxI32 touching, PxU32 patchCount)
 {
+	invalidateContactCheckpoint();	// Rollback patch: the pair set changes.
 	PX_ASSERT(cm);
 
 	PxcNpWorkUnit& workUnit = cm->getWorkUnit();
@@ -733,6 +740,7 @@
 // step, which makes that step independent of how the scene reached its current state.
 void PxsNphaseImplementationContext::clearContactCaches()
 {
+	invalidateContactCheckpoint();
 	PX_ASSERT(!mGPU);
 	PxsContactManagers* groups[] = { &mNarrowPhasePairs, &mNewNarrowPhasePairs };
 	for(PxU32 group = 0; group < 2; ++group)
@@ -994,6 +1002,7 @@
 
 void PxsNphaseImplementationContext::unregisterContactManagerInternal(PxU32 npIndex, PxsContactManagers& managers, PxsContactManagerOutput* cmOutputs)
 {
+	invalidateContactCheckpoint();	// Rollback patch: the pair set changes.
 //	PX_PROFILE_ZONE("unregisterContactManagerInternal", 0);
 
 	//TODO - remove this element from the list.
--- a/PhysX/physx/source/lowleveldynamics/src/DyDynamics.cpp
+++ b/PhysX/physx/source/lowleveldynamics/src/DyDynamics.cpp
@@ -1929,6 +1929,10 @@
 		}
 	}
 
+	// Protomotions rollback patch: island activation above zeroes friction for newly
+	// connected edges. A restored warm-contact checkpoint puts its anchors back here.
+	nphase->restoreContactCheckpointFriction();
+
 #if PX_ENABLE_SIM_STATS
 	if (islandCount > 0)
 	{
--- a/PhysX/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp
+++ b/PhysX/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp
@@ -551,6 +551,10 @@
 				cm->getWorkUnit().mFrictionPatchCount = 0; //KS - zero the friction patch count on any activating edges
 		}
 	}
+
+	// Protomotions rollback patch: island activation above zeroes friction for newly
+	// connected edges. A restored warm-contact checkpoint puts its anchors back here.
+	nphase->restoreContactCheckpointFriction();
 
 #if PX_ENABLE_SIM_STATS
 	if (islandCount > 0)
--- a/PhysX/physx/source/physx/src/NpScene.cpp
+++ b/PhysX/physx/source/physx/src/NpScene.cpp
@@ -28,6 +28,7 @@
 
 #include "NpScene.h"
 #include "PxsNphaseImplementationContext.h"
+#include "ScShapeInteraction.h"
 #include "NpRigidStatic.h"
 #include "NpRigidDynamic.h"
 #include "NpArticulationReducedCoordinate.h"
@@ -2565,7 +2566,8 @@
 }
 
 // ------------------------------------------------------------------------------------
-// Protomotions rollback patch: CPU contact-cache control. See PxScene.h for the contract.
+// Protomotions rollback patch: CPU contact-cache control. See PxScene.h for the contract
+// and PxsContactCheckpoint.inl for the checkpoint format.
 // ------------------------------------------------------------------------------------
 
 namespace
@@ -2579,6 +2581,22 @@
 			np.getBroadPhaseType() == PxBroadPhaseType::eGPU)
 			return NULL;
 		return static_cast<PxsNphaseImplementationContext*>(np.getScScene().getLowLevelContext()->getNphaseImplementationContext());
+	}
+
+	// Sc-level pair state for a checkpoint: ContactCheckpoint::PairFlag bits.
+	PxU32 contactCheckpointPairFlags(const PxsContactManager* manager)
+	{
+		const Sc::ShapeInteraction* interaction = manager->getShapeInteraction();
+		PxU32 flags = interaction->hasTouch() ? PxU32(ContactCheckpoint::PairFlag::eINTERACTION_TOUCHING) : 0u;
+		const IG::EdgeIndex edge = interaction->getEdgeIndex();
+		if(edge != IG_INVALID_EDGE && interaction->getScene().getSimpleIslandManager()->isEdgeConnected(edge))
+			flags |= ContactCheckpoint::PairFlag::eEDGE_CONNECTED;
+		return flags;
+	}
+
+	void restoreContactCheckpointTouch(PxsContactManager* manager, bool touching, bool edgeConnected)
+	{
+		manager->getShapeInteraction()->restoreContactTouchState(touching, edgeConnected);
 	}
 }
 
@@ -2593,6 +2611,25 @@
 	return true;
 }
 
+PxU32 physx::PxCaptureSceneContactCacheState(PxScene& scene, void* dst, PxU32 capacity)
+{
+	NpScene& np = static_cast<NpScene&>(scene);
+	NP_WRITE_CHECK(&np);
+	PxsNphaseImplementationContext* context = cpuNarrowPhaseContext(np);
+	return context ? context->captureContactCheckpoint(dst, capacity, contactCheckpointPairFlags) : 0;
+}
+
+bool physx::PxRestoreSceneContactCacheState(PxScene& scene, const void* src, PxU32 bytes)
+{
+	NpScene& np = static_cast<NpScene&>(scene);
+	NP_WRITE_CHECK(&np);
+	PxsNphaseImplementationContext* context = cpuNarrowPhaseContext(np);
+	if(!context || !context->restoreContactCheckpoint(src, bytes))
+		return false;
+	context->syncContactCheckpointTouches(restoreContactCheckpointTouch);
+	return true;
+}
+
 bool physx::PxSetSceneLostTouchWakeUps(PxScene& scene, bool enabled)
 {
 	NpScene& np = static_cast<NpScene&>(scene);
@@ -2601,6 +2638,15 @@
 		return false;
 	np.getScScene().setLostTouchWakeUps(enabled);
 	return true;
+}
+
+void physx::PxFinishSceneContactCacheRestore(PxScene& scene)
+{
+	NpScene& np = static_cast<NpScene&>(scene);
+	NP_WRITE_CHECK(&np);
+	PxsNphaseImplementationContext* context = cpuNarrowPhaseContext(np);
+	if(context)
+		context->finishContactCheckpointRestore();
 }
 
 bool NpScene::resetFiltering(PxActor& actor)
--- a/PhysX/physx/source/simulationcontroller/src/ScShapeInteraction.cpp
+++ b/PhysX/physx/source/simulationcontroller/src/ScShapeInteraction.cpp
@@ -657,6 +657,50 @@
 	return startOffset;
 }
 
+// Protomotions rollback patch: puts this interaction's touch and island-edge state back to
+// what a warm-contact checkpoint recorded (PxRestoreSceneContactCacheState). Mirrors the
+// counter and event-list bookkeeping of managerNewTouch / managerLostTouch, but raises no
+// touch events: a restore rewinds history, it does not create new contact.
+void Sc::ShapeInteraction::restoreContactTouchState(bool touching, bool connected)
+{
+	if(touching != bool(hasTouch()))
+	{
+		if(touching)
+		{
+			getScene().getNPhaseCore()->managerNewTouch(*this);
+			setHasTouch();
+			if(isReportPair())
+			{
+				adjustCountersOnNewTouch();
+				if(getPairFlags() & PxPairFlag::eNOTIFY_TOUCH_PERSISTS)
+					getScene().getNPhaseCore()->addToPersistentContactEventPairs(this);
+				else if(getPairFlags() & CONTACT_FORCE_THRESHOLD_PAIRS)
+					getScene().getNPhaseCore()->addToForceThresholdContactEventPairs(this);
+			}
+		}
+		else
+		{
+			if(isReportPair())
+			{
+				if(readFlag(IS_IN_FORCE_THRESHOLD_EVENT_LIST))
+					getScene().getNPhaseCore()->removeFromForceThresholdContactEventPairs(this);
+				else if(readFlag(IS_IN_PERSISTENT_EVENT_LIST))
+					getScene().getNPhaseCore()->removeFromPersistentContactEventPairs(this);
+				clearFlag(FORCE_THRESHOLD_EXCEEDED_FLAGS);
+				adjustCountersOnLostTouch();
+			}
+			setHasNoTouch();
+		}
+	}
+	if(mEdgeIndex != IG_INVALID_EDGE && !readFlag(CONTACTS_RESPONSE_DISABLED))
+	{
+		if(connected)
+			getScene().getSimpleIslandManager()->setEdgeConnected(mEdgeIndex, IG::Edge::eCONTACT_MANAGER);
+		else
+			getScene().getSimpleIslandManager()->setEdgeDisconnected(mEdgeIndex);
+	}
+}
+
 // Note that LL will not send end touch events for managers that are destroyed while having contact
 void Sc::ShapeInteraction::managerNewTouch(PxU32 ccdPass, PxsContactManagerOutputIterator& outputs)
 {
--- a/PhysX/physx/source/simulationcontroller/src/ScShapeInteraction.h
+++ b/PhysX/physx/source/simulationcontroller/src/ScShapeInteraction.h
@@ -120,6 +120,8 @@
 						PxU32					getContactPointData(const void*& contactPatches, const void*& contactPoints, PxU32& contactDataSize, PxU32& contactPointCount, PxU32& patchCount, const PxReal*& impulses, PxU32 startOffset, PxsContactManagerOutputIterator& outputs);
 						PxU32					getContactPointData(const void*& contactPatches, const void*& contactPoints, PxU32& contactDataSize, PxU32& contactPointCount, PxU32& patchCount, const PxReal*& impulses, PxU32 startOffset, PxsContactManagerOutputIterator& outputs, const void*& frictionPatches);
 
+						// Rollback patch: see PxRestoreSceneContactCacheState.
+						void					restoreContactTouchState(bool touching, bool connected);
 						bool					managerLostTouch(PxU32 ccdPass, PxsContactManagerOutputIterator& outputs);
 						void					managerNewTouch(PxU32 ccdPass, PxsContactManagerOutputIterator& outputs);
 
~~~~

### Native plugin and tests

~~~~diff
--- a/physx5-native-plugin/CMakeLists.txt
+++ b/physx5-native-plugin/CMakeLists.txt
@@ -552,6 +552,22 @@
         --packets --packet-continuous --cold-contacts --packet-profile instant --packet-negative-control)
     set_tests_properties(PxwHumanoidContinuousColdPgs PxwHumanoidContinuousColdTgsPcm
         PxwHumanoidContinuousColdNegativeControl PROPERTIES TIMEOUT 180)
+    add_test(NAME PxwWarmForwardPgs COMMAND PxwArticulationInteractionTests
+        --humanoids 2 --workers 0 --hz 120 --friction 0.5 --frames 300 --warm-forward-control)
+    add_test(NAME PxwWarmForwardTgs COMMAND PxwArticulationInteractionTests
+        --humanoids 2 --workers 8 --hz 120 --friction 0.5 --frames 300 --tgs --warm-forward-control)
+    add_test(NAME PxwWarmPacketPgs COMMAND PxwArticulationInteractionTests
+        --humanoids 32 --workers 2 --hz 120 --friction 0.5 --frames 300
+        --packets --packet-continuous --warm-contacts --packet-profile jitter --packet-seed 17)
+    add_test(NAME PxwWarmPacketDenseTgs COMMAND PxwArticulationInteractionTests
+        --humanoids 64 --workers 8 --pair-pitch 1.2 --hz 120 --friction 0.5 --frames 300 --tgs
+        --packets --packet-continuous --warm-contacts --packet-profile mixed --packet-seed 233)
+    foreach(workers 0 8)
+        add_test(NAME PxwWarmCheckpointValidation${workers} COMMAND PxwArticulationInteractionTests
+            --humanoids 2 --workers ${workers} --hz 120 --friction 0.5 --warm-contacts --packet-roundtrip-probe)
+        set_tests_properties(PxwWarmCheckpointValidation${workers} PROPERTIES TIMEOUT 60)
+    endforeach()
+    set_tests_properties(PxwWarmForwardPgs PxwWarmForwardTgs PxwWarmPacketPgs PxwWarmPacketDenseTgs PROPERTIES TIMEOUT 180)
     add_test(NAME PxwHumanoidPacketNegativeControl COMMAND PxwArticulationInteractionTests
         --humanoids 32 --tgs --hz 120 --friction 0.5 --frames 120 --workers 4
         --packets --packet-profile instant --packet-negative-control)
--- a/physx5-native-plugin/include/PxwUndpwr.h
+++ b/physx5-native-plugin/include/PxwUndpwr.h
@@ -32,14 +32,19 @@
 //     before every simulate, so each step depends only on body state. Works with
 //     every actor kind and costs a few percent of step time, but changes contact and
 //     friction behaviour compared with ordinary PhysX.
+//   * eCHECKPOINT_WARM (experimental). Snapshots (format 6) also carry the live
+//     contact and friction history, so a restore puts it back and ordinary PhysX
+//     contact behaviour is preserved. The world may step continuously and restore only
+//     on an actual rewind. Limited to fixed, always-active primitive articulations and
+//     static ground.
 //
 // Articulation snapshots (format 5 and later) also carry every link's exact
 // centre-of-mass pose and velocity, so restoring an articulation is bit transparent.
 //
-// See README.md for the measured cost and the reports under tests/ for raw results.
-// CONTACT_CACHE_SNAPSHOT.md covers why contact history is not stored in snapshots.
-// Matching construction, inputs, timestep, platform and SDK build remain requirements;
-// external gameplay state must also be restored.
+// See CONTACT_CACHE_POLICIES.md for the design, measured costs and validation, and the
+// reports under tests/ for raw results. Matching construction, inputs, timestep,
+// platform and SDK build remain requirements; external gameplay state must also be
+// restored.
 
 #include "PxPhysicsAPI.h"
 #include "PhysXWrapper.h"
@@ -92,8 +97,12 @@
 
             /// Clear contact-generation and friction caches before every simulate. Every
             /// step is cold and a function of body state alone. CPU, enhanced determinism.
-            eCOLD_EACH_STEP = 1
-            // 2 was a removed experiment (CONTACT_CACHE_SNAPSHOT.md); do not reuse it.
+            eCOLD_EACH_STEP = 1,
+
+            /// Experimental: snapshot the live contact and friction history (format 6) so a
+            /// restore reproduces an uninterrupted warm trajectory. CPU, enhanced
+            /// determinism, fixed always-active primitive articulations and static ground.
+            eCHECKPOINT_WARM = 2
         };
     };
 
@@ -231,10 +240,10 @@
     };
 
     /// One-off operations on carried contact and pair history, for
-    /// PxwWorldResetContactStateEx. Wiping caches on a restore cannot recreate the
-    /// history the original step had. To make replay deterministic, choose a
-    /// PxwContactCachePolicy instead; these modes are for hard resynchronisation and for
-    /// measurement.
+    /// PxwWorldResetContactStateEx. These do not checkpoint anything: with body-only
+    /// snapshots, wiping caches on a restore cannot recreate the history the original
+    /// step had. To make replay deterministic, choose a PxwContactCachePolicy instead;
+    /// these modes are for hard resynchronisation and for measurement.
     struct PxwContactResetMode
     {
         enum Enum : PxU32
@@ -540,8 +549,9 @@
         PxReal linearThreshold, PxReal angularThreshold, PxU32 sleepTicks);
 
     /// Selects the world's PxwContactCachePolicy. Call immediately after
-    /// PxwWorldCreate, before any actor is registered. Every peer must select the same
-    /// policy; the aggregate PxwWorldHashConstruction includes it.
+    /// PxwWorldCreate (and before PxwWorldSetSleepParams for eCHECKPOINT_WARM), before
+    /// any actor is registered. Every peer must select the same policy; the aggregate
+    /// PxwWorldHashConstruction includes it.
     ///
     /// ePERSISTENT: the default, existing behaviour.
     ///
@@ -549,9 +559,19 @@
     /// first, without reinserting shapes or changing broad-phase IDs. Snapshots stay
     /// format 5. Gives a distinct cold-contact trajectory, not ordinary PhysX contacts.
     ///
+    /// eCHECKPOINT_WARM (experimental): snapshots become format 6 and carry the live
+    /// manifolds, friction anchors and touch state; restore puts them back, and
+    /// PxwWorldFetchResults ends the restore. Accepted actors: static rigid bodies and
+    /// articulations, primitive shapes only (sphere, plane, capsule, box), no CCD.
+    /// Rejected with eUNSUPPORTED: dynamic or kinematic rigid bodies and vehicles,
+    /// framework sleeping, scene CCD or stabilization, disabling an entry, and any
+    /// registration change after the first capture or restore. Shapes must not be
+    /// added or removed behind the world's back either.
+    ///
     /// Returns eOK, eNULL_ARGUMENT, eBUSY (simulating or actors already registered),
     /// eINVALID_ARGUMENT (unknown policy), or eUNSUPPORTED (a non-default policy without
-    /// enhanced determinism, or with GPU dynamics, GPU broad phase or the direct GPU API).
+    /// enhanced determinism, with GPU dynamics, GPU broad phase or the direct GPU API, or
+    /// eCHECKPOINT_WARM with the scene features above).
     ///
     /// Neither policy adds contact-event history, CCD or vehicle-integrator state to
     /// snapshots.
--- a/physx5-native-plugin/src/PxwUndpwr.cpp
+++ b/physx5-native-plugin/src/PxwUndpwr.cpp
@@ -24,8 +24,11 @@
 		// chassis rigid body a vehicle already carried.
 		// v4 adds pending kinematic targets and movement/sleep phase. v3 is rejected.
 		// v5 preserves exact per-link COM poses/velocities for articulation rollback. v4 is
-		// rejected. (v6 was a removed experiment; see CONTACT_CACHE_SNAPSHOT.md. Use v7 next.)
+		// rejected.
+		// v6 is v5 followed by the scene's warm-contact checkpoint
+		// (PxCaptureSceneContactCacheState); written only under eCHECKPOINT_WARM.
 		const PxU32 kStateVersion = 5u;
+		const PxU32 kWarmStateVersion = 6u;
 
 		const PxU64 kFnvOffsetBasis = 0xcbf29ce484222325ULL;
 		const PxU64 kFnvPrime = 0x100000001b3ULL;
@@ -365,6 +368,14 @@
 		PxU32 sleepTicks;
 		// A PxwContactCachePolicy, fixed before the first registration.
 		PxU32 contactCachePolicy;
+		// eCHECKPOINT_WARM: set by the first capture or restore. A warm checkpoint is keyed
+		// by shape registration, so the registry cannot change after that.
+		bool warmTopologyLocked;
+
+		PxU32 StateVersion() const
+		{
+			return contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM ? kWarmStateVersion : kStateVersion;
+		}
 
 		// Reverse index from a scene actor pointer back to the identity every peer knows
 		// it by. PhysX reports a scene-query hit as a PxRigidActor*, but the registry is
@@ -384,7 +395,7 @@
 		PxwWorld()
 			: scene(NULL), simulating(false), savedFpu(0u),
 			  sleepLinThresholdSq(0.0f), sleepAngThresholdSq(0.0f), sleepTicks(0),
-			  contactCachePolicy(PxwContactCachePolicy::ePERSISTENT) {}
+			  contactCachePolicy(PxwContactCachePolicy::ePERSISTENT), warmTopologyLocked(false) {}
 
 		// Resolves a scene actor to its stable ID and kind, or returns false when the
 		// actor is not one this world registered.
@@ -1968,6 +1979,20 @@
 	return (world->scene->getFlags() & PxSceneFlag::eENABLE_GPU_DYNAMICS) ? 1u : 0u;
 }
 
+namespace
+{
+	bool WarmCheckpointShapesSupported(PxRigidActor& actor)
+	{
+		for (PxU32 i = 0; i < actor.getNbShapes(); ++i)
+		{
+			PxShape* shape = NULL;
+			if (actor.getShapes(&shape, 1, i) != 1 || !shape || shape->getGeometry().getType() > PxGeometryType::eBOX)
+				return false;
+		}
+		return true;
+	}
+}
+
 PxI32 PxwWorldRegister(PxwWorld* world, PxU32 stableId, void* handle, PxU32 kind)
 {
 	if (world == NULL || handle == NULL)
@@ -1977,6 +2002,25 @@
 	if (kind > PxwHandleKind::eVEHICLE)
 	{
 		return PxwResult::eNULL_ARGUMENT;
+	}
+
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM)
+	{
+		if (world->warmTopologyLocked) return PxwResult::eUNSUPPORTED;
+		if (kind == PxwHandleKind::eRIGID_STATIC)
+		{
+			if (!WarmCheckpointShapesSupported(*static_cast<PxRigidStatic*>(handle))) return PxwResult::eUNSUPPORTED;
+		}
+		else if (kind == PxwHandleKind::eARTICULATION)
+		{
+			auto* articulation = static_cast<PxArticulationReducedCoordinate*>(handle);
+			std::vector<PxArticulationLink*> links(articulation->getNbLinks());
+			articulation->getLinks(links.data(), PxU32(links.size()));
+			for (auto* link : links)
+				if (!WarmCheckpointShapesSupported(*link) || (link->getRigidBodyFlags() &
+					(PxRigidBodyFlag::eENABLE_CCD | PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD))) return PxwResult::eUNSUPPORTED;
+		}
+		else return PxwResult::eUNSUPPORTED; // Other actor serializers are not verified for warm continuation.
 	}
 
 	const size_t insertAt = world->LowerBound(stableId);
@@ -2026,6 +2070,9 @@
 		return PxwResult::eNULL_ARGUMENT;
 	}
 
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM && world->warmTopologyLocked)
+		return PxwResult::eUNSUPPORTED;
+
 	const PxI32 index = world->Find(stableId);
 	if (index < 0)
 	{
@@ -2119,6 +2166,8 @@
 	{
 		return PxwResult::eUNKNOWN_ID;
 	}
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM && !enabled)
+		return PxwResult::eUNSUPPORTED;
 	ApplyEnabled(world->entries[static_cast<size_t>(index)], enabled);
 	return PxwResult::eOK;
 }
@@ -2129,6 +2178,9 @@
 	{
 		return PxwResult::eNULL_ARGUMENT;
 	}
+
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM && sleepTicks)
+		return PxwResult::eUNSUPPORTED;
 
 	world->sleepLinThresholdSq = linearThreshold * linearThreshold;
 	world->sleepAngThresholdSq = angularThreshold * angularThreshold;
@@ -2164,11 +2216,14 @@
 {
 	if (!world) return PxwResult::eNULL_ARGUMENT;
 	if (world->simulating || !world->entries.empty()) return PxwResult::eBUSY;
-	if (policy > PxwContactCachePolicy::eCOLD_EACH_STEP) return PxwResult::eINVALID_ARGUMENT;
+	if (policy > PxwContactCachePolicy::eCHECKPOINT_WARM) return PxwResult::eINVALID_ARGUMENT;
 	if (policy != PxwContactCachePolicy::ePERSISTENT &&
 		(!(world->scene->getFlags() & PxSceneFlag::eENABLE_ENHANCED_DETERMINISM) ||
 		(world->scene->getFlags() & (PxSceneFlag::eENABLE_GPU_DYNAMICS | PxSceneFlag::eENABLE_DIRECT_GPU_API)) ||
 		world->scene->getBroadPhaseType() == PxBroadPhaseType::eGPU)) return PxwResult::eUNSUPPORTED;
+	if (policy == PxwContactCachePolicy::eCHECKPOINT_WARM && (world->sleepTicks ||
+		(world->scene->getFlags() & (PxSceneFlag::eENABLE_CCD | PxSceneFlag::eENABLE_STABILIZATION))))
+		return PxwResult::eUNSUPPORTED;
 	world->contactCachePolicy = policy;
 	return PxwResult::eOK;
 }
@@ -2232,6 +2287,10 @@
 	}
 	PxwSceneFetchResults(world->scene);
 	world->simulating = false;
+	// eCHECKPOINT_WARM: the step that consumed a restored checkpoint is done; the next
+	// capture serializes live caches again.
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM)
+		PxFinishSceneContactCacheRestore(*world->scene);
 
 	// After fetchResults so it sees post-step velocities, and before the caller
 	// captures, so the sleep decision it makes is part of the recorded state. Runs
@@ -2400,6 +2459,12 @@
 		}
 		total += static_cast<PxU32>(sizeof(EntryHeader)) + PayloadSize(entry);
 	}
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM)
+	{
+		const PxU32 contacts = PxCaptureSceneContactCacheState(*world->scene, NULL, 0);
+		if (!contacts || total > 0xffffffffu - contacts) return 0;
+		total += contacts;
+	}
 	return total;
 }
 
@@ -2467,11 +2532,19 @@
 		++captured;
 	}
 
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM)
+	{
+		const PxU32 n = PxCaptureSceneContactCacheState(*world->scene, cursor,
+			capacity - PxU32(cursor - static_cast<PxU8*>(dst)));
+		if (!n) return 0;
+		cursor += n;
+	}
 	const PxU32 written = static_cast<PxU32>(cursor - static_cast<PxU8*>(dst));
 	header->magic = kStateMagic;
-	header->version = kStateVersion;
+	header->version = world->StateVersion();
 	header->entryCount = captured;
 	header->totalBytes = written;
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM) world->warmTopologyLocked = true;
 
 	if (outHash != NULL)
 	{
@@ -2507,7 +2580,7 @@
 	{
 		return PxwResult::eBAD_FORMAT;
 	}
-	if (header->version != kStateVersion)
+	if (header->version != world->StateVersion())
 	{
 		return PxwResult::eVERSION_MISMATCH;
 	}
@@ -2562,6 +2635,8 @@
 		{
 			const ArticulationPayload* payload = reinterpret_cast<const ArticulationPayload*>(cursor);
 			const PxReal* joints = reinterpret_cast<const PxReal*>(cursor + sizeof(ArticulationPayload));
+			if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM && (payload->flags & StateFlag::eDISABLED))
+				return PxwResult::eUNSUPPORTED;
 			ApplyEnabled(entry, (payload->flags & StateFlag::eDISABLED) == 0);
 			if (!RestoreArticulation(entry, *payload, joints)) return PxwResult::eBAD_FORMAT;
 		}
@@ -2588,6 +2663,13 @@
 		cursor += entryHeader->payloadBytes;
 	}
 
+	if (world->contactCachePolicy == PxwContactCachePolicy::eCHECKPOINT_WARM)
+	{
+		const auto* snapshotEnd = static_cast<const PxU8*>(src) + header->totalBytes;
+		if (cursor > snapshotEnd || !PxRestoreSceneContactCacheState(*world->scene, cursor, PxU32(snapshotEnd-cursor)))
+			return PxwResult::eBAD_FORMAT;
+		world->warmTopologyLocked = true;
+	}
 	return sawUnknownEntry ? PxwResult::eENTRY_MISMATCH : PxwResult::eOK;
 }
 
@@ -3413,6 +3495,7 @@
 	hash = HashCollisionGroupTable(hash);
 	if (world->contactCachePolicy != PxwContactCachePolicy::ePERSISTENT)
 	{
+		// Tag value predates eCHECKPOINT_WARM; the policy value that follows tells them apart.
 		const PxU64 tag = 0x434f4c44434f4e54ULL; // "COLDCONT"
 		hash = FnvAccumulate(hash, &tag, sizeof(tag));
 		hash = FnvAccumulate(hash, &world->contactCachePolicy, sizeof(world->contactCachePolicy));
--- a/physx5-native-plugin/tests/HumanoidPacketRollback.inl
+++ b/physx5-native-plugin/tests/HumanoidPacketRollback.inl
@@ -152,11 +152,69 @@
         std::printf("\n");
     }
 };
+size_t physicalSnapshotBytes(const Snapshot& snapshot) {
+    require(snapshot.size()>=16,"state header");
+    PxU32 count;std::memcpy(&count,snapshot.data()+8,4);size_t offset=16;
+    for(PxU32 i=0;i<count;++i) {
+        require(offset+16<=snapshot.size(),"entry header");
+        PxU32 bytes;std::memcpy(&bytes,snapshot.data()+offset+8,4);offset+=16+bytes;
+        require(offset<=snapshot.size(),"entry payload");
+    }
+    return offset;
+}
+bool runWarmForwardControl(bool tgs,bool pcm,int frames,const std::vector<PacketInput>& truth) {
+    World baseline,warm,restored;
+    warmContactPolicy=false;baseline.build(tgs,pcm,true);baseline.profileRole=0;
+    warmContactPolicy=true;warm.build(tgs,pcm,true);warm.profileRole=1;
+    restored.build(tgs,pcm,true);restored.profileRole=2;
+    static_assert(sizeof(ContactProbe::Point)==56,"point comparison requires no padding");
+    verifyContactOutputs=true;
+    auto sb=baseline.capture(),sw=warm.capture(),sr=restored.capture();
+    size_t contactReports=0;
+    for(int t=0;t<frames;++t) {
+        if(t%2==0) {
+            sb=baseline.tick(sb,t,false,&truth[t],false);
+            sw=warm.tick(sw,t,false,&truth[t],false);
+            sr=restored.tick(sr,t,false,&truth[t],true);
+        } else {
+            sr=restored.tick(sr,t,false,&truth[t],true);
+            sw=warm.tick(sw,t,false,&truth[t],false);
+            sb=baseline.tick(sb,t,false,&truth[t],false);
+        }
+        const auto n=physicalSnapshotBytes(sb);
+        if(n!=physicalSnapshotBytes(sw) || n!=physicalSnapshotBytes(sr) ||
+            std::memcmp(sb.data()+16,sw.data()+16,n-16) ||
+            std::memcmp(sb.data()+16,sr.data()+16,n-16) || sw!=sr) {
+            std::printf("WARM_FORWARD_CONTROL DESYNC tick=%d warmSnapshotsEqual=%d\n",t,sw==sr);return false;
+        }
+        auto points=[](World& w) {
+            auto result=w.probe.points;
+            std::sort(result.begin(),result.end(),[](const ContactProbe::Point& a,const ContactProbe::Point& b){
+                return std::memcmp(&a,&b,sizeof(a))<0;
+            });
+            return result;
+        };
+        const auto a=points(baseline),b=points(warm),c=points(restored);
+        if(a.size()!=b.size() || a.size()!=c.size() ||
+            (!a.empty() && (std::memcmp(a.data(),b.data(),a.size()*sizeof(a[0])) ||
+            std::memcmp(a.data(),c.data(),a.size()*sizeof(a[0]))))) {
+            std::printf("WARM_FORWARD_CONTROL CONTACT_DESYNC tick=%d reports=%zu,%zu,%zu\n",t,a.size(),b.size(),c.size());return false;
+        }
+        contactReports+=a.size();
+    }
+    require(contactReports>0,"forward control had no contact reports");
+    for(const World* world:{&baseline,&warm,&restored})
+        require(std::count(world->probe.touched.begin(),world->probe.touched.end(),true)==humanoidCount,
+                "warm forward control did not exercise all humanoids");
+    std::printf("WARM_FORWARD_CONTROL MATCH frames=%d contactReports=%zu warmSnapshotsEqual=1\n",frames,contactReports);
+    return true;
+}
+
 bool runPackets(bool tgs,bool pcm,int frames,const PacketOptions& options) {
     std::printf("PACKET_CASE solver=%s pcm=%d humanoids=%d pairPitch=%g workers=%d oracleWorkers=0 profile=%s seed=%u frames=%d dt=%g negative=%d\n",
         tgs?"TGS":"PGS",pcm,humanoidCount,pairPitch,workers,options.profile,options.seed,frames,dt,options.negative);
     std::printf("PACKET_STEP_STYLE %s\n",options.continuous?"continuous":"canonical");
-    std::printf("PACKET_CONTACT_POLICY %s\n",coldContactPolicy ? "cold-each-step" :
+    std::printf("PACKET_CONTACT_POLICY %s\n",warmContactPolicy ? "checkpoint-warm" : coldContactPolicy ? "cold-each-step" :
         diagnosticClearCaches ? "diagnostic-cache-clear" : diagnosticResetContacts ? "diagnostic-refilter" : "persistent");
     SetGroupCollisionFlag(7,8,!diagnosticNoContacts);
     if(diagnosticNoContacts) {SetGroupCollisionFlag(7,7,false);SetGroupCollisionFlag(8,8,false);}
@@ -164,6 +222,7 @@
     if(options.eventPath) {events.open(options.eventPath);require(bool(events),"open packet events");events<<"kind,wall,peer,tick,value,head,depth\n";}
     if(hashPath) {hashes.open(hashPath);require(bool(hashes),"open packet hashes");}
     auto truth=packetTruth(frames);
+    if(warmForwardControl) return runWarmForwardControl(tgs,pcm,frames,truth);
     World oracle; oracle.build(tgs,pcm,true,options.probe ? workers:0);
     require(PxwWorldGetScene(oracle.world)->getCpuDispatcher()->getWorkerCount()==PxU32(options.probe ? workers:0),"oracle/probe worker count");
     if(options.probe) {
@@ -204,9 +263,33 @@
         reinterpret_cast<PxU32*>(old.data())[1]=4;
         require(PxwWorldRestoreState(oracle.world,old.data(),PxU32(old.size()))==PxwResult::eVERSION_MISMATCH,
                 "reject old articulation snapshot format");
+        if(warmContactPolicy) {
+            auto* scene=PxwWorldGetScene(oracle.world);
+            std::vector<PxU8> cache(PxCaptureSceneContactCacheState(*scene,nullptr,0));
+            require(!cache.empty() && PxCaptureSceneContactCacheState(*scene,cache.data(),PxU32(cache.size()))==cache.size(),"capture warm cache blob");
+            for(int field:{0,1,2,3}) {
+                auto bad=cache;
+                reinterpret_cast<PxU32*>(bad.data())[field]^=0x40000000u;
+                require(!PxRestoreSceneContactCacheState(*scene,bad.data(),PxU32(bad.size())),"reject malformed warm cache header");
+            }
+            require(!PxRestoreSceneContactCacheState(*scene,cache.data(),PxU32(cache.size()-1)),"reject truncated warm cache");
+            PxU32 pairs;std::memcpy(&pairs,cache.data()+8,4);
+            if(pairs) {
+                auto bad=cache;reinterpret_cast<PxU32*>(bad.data())[6]=99;
+                require(!PxRestoreSceneContactCacheState(*scene,bad.data(),PxU32(bad.size())),"reject malformed warm cache kind");
+            }
+            std::vector<PxU8> after(cache.size());
+            require(PxCaptureSceneContactCacheState(*scene,after.data(),PxU32(after.size()))==cache.size() && after==cache,
+                    "invalid warm restore changed live cache state");
+        }
         PxwWorldSimulate(oracle.world,dt);
         require(!PxCaptureArticulationLinkRollbackState(*link,after),"reject link capture during simulation");
         require(!PxRestoreArticulationLinkRollbackState(*link,saved),"reject link restore during simulation");
+        if(warmContactPolicy) {
+            auto* scene=PxwWorldGetScene(oracle.world);PxU32 bad[4]{};
+            require(PxCaptureSceneContactCacheState(*scene,nullptr,0)==0,"reject warm capture during simulation");
+            require(!PxRestoreSceneContactCacheState(*scene,bad,sizeof(bad)),"reject warm restore during simulation");
+        }
         PxwWorldFetchResults(oracle.world);
         std::printf("ROUNDTRIP_VALIDATION invalidPose=reject invalidVelocity=reject oldFormat=reject busy=reject\n");
         return exact;
--- a/physx5-native-plugin/tests/PxwArticulationInteractionTests.cpp
+++ b/physx5-native-plugin/tests/PxwArticulationInteractionTests.cpp
@@ -40,8 +40,11 @@
 float pairPitch=4.0f;
 unsigned callerMxcsr=0;
 bool probeFp=false, benchmark=false;
-bool diagnosticNoContacts=false, diagnosticResetContacts=false, diagnosticClearCaches=false, coldContactPolicy=false;
-bool profileSnapshots=false;
+bool diagnosticNoContacts=false, diagnosticResetContacts=false, diagnosticClearCaches=false, coldContactPolicy=false, warmContactPolicy=false;
+bool contactCacheStats=false;
+struct ContactCacheSample { PxU32 pairs, touching, hits, compressedBytes; };
+std::vector<ContactCacheSample> contactCacheSamples;
+bool profileSnapshots=false,warmForwardControl=false,verifyContactOutputs=false;
 struct CaptureMetric { int role; PxU32 policy,bytes; double query,pack,total; };
 struct RestoreMetric { int role; PxU32 policy; double us; };
 struct StepMetric { int role; bool restored; double us; };
@@ -111,7 +114,7 @@
                     contact=true; touched[ai]=touched[bi]=true;
                     crossPairContact |= ai/2!=bi/2;
                 }
-        if(trace) for(PxU32 i=0;i<count;++i) {
+        if(trace || verifyContactOutputs) for(PxU32 i=0;i<count;++i) {
             PxContactPairPoint pts[64];
             auto n=pairs[i].extractContacts(pts,64);
             for(PxU32 j=0;j<n;++j) points.push_back({ai,
@@ -152,12 +155,13 @@
         desc.frictionOffsetThreshold=0.04f;
         desc.ccdMaxPasses=1;
         world=PxwWorldCreate(&desc);
+        if(warmContactPolicy) require(PxwWorldSetContactCachePolicy(world,PxwContactCachePolicy::eCHECKPOINT_WARM)==0,"set warm-checkpoint policy");
         if(coldContactPolicy) require(PxwWorldSetContactCachePolicy(world,PxwContactCachePolicy::eCOLD_EACH_STEP)==0,"set cold-contact policy");
         require(world!=nullptr,"create world");
         auto scene=PxwWorldGetScene(world);
-        std::printf("SCENE_CONFIGURATION workers=%u pcmRequested=%d pcmActual=%d enhanced=%d\n",
+        std::printf("SCENE_CONFIGURATION workers=%u pcmRequested=%d pcmActual=%d enhanced=%d warmCheckpoint=%d\n",
             scene->getCpuDispatcher()->getWorkerCount(),pcm,bool(scene->getFlags() & PxSceneFlag::eENABLE_PCM),
-            bool(scene->getFlags() & PxSceneFlag::eENABLE_ENHANCED_DETERMINISM));
+            bool(scene->getFlags() & PxSceneFlag::eENABLE_ENHANCED_DETERMINISM),warmContactPolicy);
         probe.downstream=scene->getSimulationEventCallback();
         scene->setSimulationEventCallback(&probe);
         PxwWorldSetSleepParams(world,0,0,0);
@@ -326,6 +330,13 @@
         pendingRestore=false;
         if(diagnosticResetContacts || diagnosticClearCaches)
             contactResetTimes.push_back(std::chrono::duration<double,std::micro>(resetEnd-begin).count());
+        if(contactCacheStats) {
+            PxSimulationStatistics stats;
+            PxwWorldGetScene(world)->getSimulationStatistics(stats);
+            contactCacheSamples.push_back({stats.nbDiscreteContactPairsTotal,
+                stats.nbDiscreteContactPairsWithContacts,stats.nbDiscreteContactPairsWithCacheHits,
+                stats.compressedContactSize});
+        }
         if(probe.contact) { if(firstContact<0) firstContact=tickIndex; ++contactSteps; }
         return capture();
     }
@@ -408,6 +419,21 @@
         std::printf("CONTACT_RESET_TIMING steps=%zu mean_us=%.3f median_us=%.3f p95_us=%.3f\n",
             times.size(),sum/times.size(),times[times.size()/2],times[times.size()*95/100]);
     }
+    if(!contactCacheSamples.empty()) {
+        PxU64 sumPairs=0,sumTouching=0,sumHits=0,sumCompressed=0;
+        PxU32 peakPairs=0,peakTouching=0,peakCompressed=0;
+        for(const auto& sample:contactCacheSamples) {
+            sumPairs+=sample.pairs; sumTouching+=sample.touching;
+            sumHits+=sample.hits; sumCompressed+=sample.compressedBytes;
+            peakPairs=std::max(peakPairs,sample.pairs);
+            peakTouching=std::max(peakTouching,sample.touching);
+            peakCompressed=std::max(peakCompressed,sample.compressedBytes);
+        }
+        const double n=double(contactCacheSamples.size());
+        std::printf("CONTACT_CACHE_STATS samples=%zu meanPairs=%.3f peakPairs=%u meanTouching=%.3f peakTouching=%u meanHits=%.3f meanCompressedBytes=%.3f peakCompressedBytes=%u\n",
+            contactCacheSamples.size(),sumPairs/n,peakPairs,sumTouching/n,peakTouching,sumHits/n,
+            sumCompressed/n,peakCompressed);
+    }
     std::printf("RESULT %s firstContactA=%d firstContactB=%d contactStepsA=%d contactStepsB=%d\n",
         matched?"MATCH":"DESYNC",a.firstContact,b.firstContact,a.contactSteps,b.contactSteps);
     const int touchedA=int(std::count(a.probe.touched.begin(),a.probe.touched.end(),true));
@@ -471,7 +497,10 @@
         else if(!std::strcmp(argv[i],"--packet-continuous")) {packets=true;packetOptions.continuous=true;}
         else if(!std::strcmp(argv[i],"--packet-roundtrip-probe")) {packets=true;packetOptions.probe=true;}
         else if(!std::strcmp(argv[i],"--packet-free-flight")) {packets=true;diagnosticNoContacts=true;}
+        else if(!std::strcmp(argv[i],"--contact-cache-stats")) contactCacheStats=true;
         else if(!std::strcmp(argv[i],"--profile-snapshots")) profileSnapshots=true;
+        else if(!std::strcmp(argv[i],"--warm-forward-control")) {warmForwardControl=true;warmContactPolicy=true;packets=true;profileSnapshots=true;}
+        else if(!std::strcmp(argv[i],"--warm-contacts")) warmContactPolicy=true;
         else if(!std::strcmp(argv[i],"--cold-contacts")) coldContactPolicy=true;
         else if(!std::strcmp(argv[i],"--clear-contact-caches")) diagnosticClearCaches=true;
         else if(!std::strcmp(argv[i],"--reset-contacts")) diagnosticResetContacts=true;
@@ -503,7 +532,7 @@
         workers<0 || workers>64 || (benchmark && (leadA || leadB || wrongPrediction)) ||
         leadA<0 || leadB<0 || frames<1 || hz<1 || !PxIsFinite(spacing) || spacing<=0 ||
         !PxIsFinite(approachSpeed) || !PxIsFinite(humanoidFriction) || humanoidFriction<0) return 2;
-    if(int(diagnosticResetContacts)+int(diagnosticClearCaches)+int(coldContactPolicy)>1) return 2;
+    if(int(diagnosticResetContacts)+int(diagnosticClearCaches)+int(coldContactPolicy)+int(warmContactPolicy)>1) return 2;
     if(packets && (!humanoid || benchmark || leadA || leadB || wrongPrediction || !collision ||
         frames<100 || !packetOptions.valid())) return 2;
     dt=1.0f/hz;
--- a/physx5-native-plugin/tests/PxwUndpwrTests.cpp
+++ b/physx5-native-plugin/tests/PxwUndpwrTests.cpp
@@ -1891,8 +1891,6 @@
 		Check(PxwWorldSetContactCachePolicy(world, 99) == PxwResult::eINVALID_ARGUMENT &&
 			PxwWorldGetContactCachePolicy(world) == PxwContactCachePolicy::ePERSISTENT,
 			"unknown policy is rejected without changing configuration");
-		Check(PxwWorldSetContactCachePolicy(world, 2) == PxwResult::eINVALID_ARGUMENT,
-			"the removed contact-history snapshot policy is rejected");
 		Check(PxwWorldSetContactCachePolicy(NULL, 1) == PxwResult::eNULL_ARGUMENT, "null policy world rejected");
 		auto ordinaryDesc = desc;
 		ordinaryDesc.flags &= ~PxU32(PxwSceneFlag::eENABLE_ENHANCED_DETERMINISM);
@@ -1918,6 +1916,50 @@
 		PxwWorldDestroy(world);
 	}
 
+	void TestWarmCheckpointPolicyConstraints()
+	{
+		std::printf("TestWarmCheckpointPolicyConstraints\n");
+		auto desc = MakeDeterministicSceneDesc();
+		PxwWorld* world = PxwWorldCreate(&desc);
+		Check(PxwWorldSetSleepParams(world,0,0,2) == PxwResult::eOK, "ordinary sleep configuration remains available");
+		Check(PxwWorldSetContactCachePolicy(world,PxwContactCachePolicy::eCHECKPOINT_WARM) == PxwResult::eUNSUPPORTED,
+			"warm prototype rejects an already configured sleeping scene");
+		PxwWorldSetSleepParams(world,0,0,0);
+		Check(PxwWorldSetContactCachePolicy(world,PxwContactCachePolicy::eCHECKPOINT_WARM) == PxwResult::eOK,
+			"warm checkpoint policy is available explicitly");
+		Check(PxwWorldSetSleepParams(world,0,0,2) == PxwResult::eUNSUPPORTED, "warm prototype cannot enable framework sleep");
+		auto* physics = GetGlobalPhysXWrapper().GetPhysics();
+		auto* dynamic = physics->createRigidDynamic(PxTransform(PxIdentity));
+		Check(PxwWorldRegister(world,2,dynamic,PxwHandleKind::eRIGID_DYNAMIC) == PxwResult::eUNSUPPORTED,
+			"warm prototype rejects actor serializers without verified exact continuation");
+		dynamic->release();
+		auto* ground = physics->createRigidStatic(PxTransform(PxIdentity));
+		Check(PxwWorldRegister(world,1,ground,PxwHandleKind::eRIGID_STATIC) == PxwResult::eOK &&
+			PxwWorldCommitPending(world) == PxwResult::eOK, "warm prototype accepts fixed static ground");
+		std::vector<PxU8> snapshot(PxwWorldStateSize(world));
+		Check(PxwWorldCaptureState(world,snapshot.data(),PxU32(snapshot.size()),NULL) == snapshot.size() &&
+			reinterpret_cast<const PxU32*>(snapshot.data())[1] == 6u, "warm snapshots have a distinct format version");
+		auto old = snapshot; reinterpret_cast<PxU32*>(old.data())[1]=5;
+		Check(PxwWorldRestoreState(world,old.data(),PxU32(old.size())) == PxwResult::eVERSION_MISMATCH,
+			"body-only snapshots cannot silently enter warm-checkpoint mode");
+		Check(PxwWorldRestoreState(world,snapshot.data(),PxU32(snapshot.size())) == PxwResult::eOK,
+			"restore a warm snapshot into the same construction");
+		Check(PxwWorldUnregister(world,1) == PxwResult::eUNSUPPORTED, "warm history locks registered topology");
+		Check(PxwWorldSetEntryEnabled(world,1,false) == PxwResult::eUNSUPPORTED, "warm prototype rejects changing active topology");
+		auto* extra=physics->createRigidStatic(PxTransform(PxIdentity));
+		Check(PxwWorldRegister(world,3,extra,PxwHandleKind::eRIGID_STATIC) == PxwResult::eUNSUPPORTED,
+			"warm history rejects later actor registration");
+		extra->release();PxwWorldDestroy(world);
+		for(PxU32 flag:{PxU32(PxwSceneFlag::eENABLE_CCD),PxU32(PxwSceneFlag::eENABLE_STABILIZATION)})
+		{
+			auto unsupported=desc;unsupported.flags|=flag;
+			world=PxwWorldCreate(&unsupported);
+			Check(PxwWorldSetContactCachePolicy(world,PxwContactCachePolicy::eCHECKPOINT_WARM) == PxwResult::eUNSUPPORTED,
+				"warm prototype rejects uncheckpointed CCD/stabilization state");
+			PxwWorldDestroy(world);
+		}
+	}
+
 	void TestConstructionHashAgreesForIdenticalBuilds()
 	{
 		std::printf("TestConstructionHashAgreesForIdenticalBuilds\n");
@@ -3419,16 +3461,18 @@
 	// late input forces a rewind must still reproduce, bit for bit, the trajectory of a
 	// world that was never rewound. With ordinary persistent contacts it cannot, because the
 	// replayed step starts from the restored bodies but not from the contact history the
-	// original step had. eCOLD_EACH_STEP removes the history from every step.
+	// original step had. eCOLD_EACH_STEP removes the history from every step;
+	// eCHECKPOINT_WARM puts it back on restore.
 	//
 	// The fixture is the chain lying on static ground: a fixed-base articulation of boxes,
-	// constantly in contact, driven at the tip.
+	// constantly in contact, driven at the tip. Both policies accept it.
 
 	const char* ContactPolicyName(PxU32 policy)
 	{
 		switch (policy)
 		{
 		case PxwContactCachePolicy::eCOLD_EACH_STEP: return "clear caches each step";
+		case PxwContactCachePolicy::eCHECKPOINT_WARM: return "warm-contact checkpoint";
 		default: return "persistent";
 		}
 	}
@@ -3452,8 +3496,9 @@
 		std::vector<std::vector<PxU8> > history(historyDepth);
 		history[0] = peer.Capture();
 		Check(!history[0].empty(), std::string("capture succeeds [") + ContactPolicyName(policy) + "]");
-		Check(history[0].size() >= 8 && reinterpret_cast<const PxU32*>(history[0].data())[1] == 5u,
-			std::string("snapshots are format 5 [") + ContactPolicyName(policy) + "]");
+		const PxU32 expectedVersion = policy == PxwContactCachePolicy::eCHECKPOINT_WARM ? 6u : 5u;
+		Check(history[0].size() >= 8 && reinterpret_cast<const PxU32*>(history[0].data())[1] == expectedVersion,
+			std::string("snapshot format matches the policy [") + ContactPolicyName(policy) + "]");
 
 		bool matched = true;
 		int tick = 1;
@@ -3521,6 +3566,10 @@
 			std::string("clearing caches each step replays continuous rewinds exactly [") + SolverName() + "]");
 		Check(RunContactPolicyRollback(PxwContactCachePolicy::eCOLD_EACH_STEP, true, frames),
 			std::string("clearing caches each step replays restore-every-step rewinds exactly [") + SolverName() + "]");
+		Check(RunContactPolicyRollback(PxwContactCachePolicy::eCHECKPOINT_WARM, false, frames),
+			std::string("warm-contact checkpoints replay continuous rewinds exactly [") + SolverName() + "]");
+		Check(RunContactPolicyRollback(PxwContactCachePolicy::eCHECKPOINT_WARM, true, frames),
+			std::string("warm-contact checkpoints replay restore-every-step rewinds exactly [") + SolverName() + "]");
 
 		// Negative control: why a policy is needed at all. Reported, not required.
 		Observe(RunContactPolicyRollback(PxwContactCachePolicy::ePERSISTENT, false, frames),
@@ -3532,7 +3581,7 @@
 	// eCOLD_EACH_STEP trajectory. resetFiltering is reported alongside: in this one-chain
 	// fixture it happens to agree, but it also recreates pairs and reinserts shapes, and in
 	// the multi-humanoid scenes of PxwArticulationInteractionTests it does not (see
-	// tests/CONTACT_RESET_COST_RESULTS.md).
+	// CONTACT_CACHE_POLICIES.md).
 	void TestResetContactStateClearsCaches()
 	{
 		std::printf("TestResetContactStateClearsCaches [%s]\n", SolverName());
@@ -5740,6 +5789,7 @@
 	}
 
 	TestContactCachePolicy();
+	TestWarmCheckpointPolicyConstraints();
 	TestRegistryOrdering();
 	TestBaselineDeterminism();
 	TestRegistrationOrderIndependence();
--- a/physx5-native-plugin/tests/run_packet_rollback.py
+++ b/physx5-native-plugin/tests/run_packet_rollback.py
@@ -87,10 +87,12 @@
                         help='also characterize stepping without per-step restores; actual history rewinds still restore')
     parser.add_argument('--jobs', type=int, default=1, help='independent native processes; never use for performance timing')
     parser.add_argument('--resume', action='store_true', help='reuse fully validated cases with identical commands and binary')
+    parser.add_argument('--warm-contacts', action='store_true', help='checkpoint warm CPU contact state; preserve normal forward physics')
     parser.add_argument('--cold-contacts', action='store_true',
                         help='verify continuous rollback using the opt-in CPU cold-contact policy')
     args = parser.parse_args()
-    if args.cold_contacts: args.continuous_characterization = True
+    if args.cold_contacts and args.warm_contacts: parser.error('select one contact policy')
+    if args.cold_contacts or args.warm_contacts: args.continuous_characterization = True
     if args.jobs < 1: parser.error('jobs must be positive')
     if args.frames < 100 or any(n < 2 or n > 256 or n % 2 for n in args.sizes):
         parser.error('use at least 100 frames and even scene sizes in 2..256')
@@ -121,6 +123,7 @@
         if negative: command += ['--packet-negative-control']
         if args.continuous_characterization: command += ['--packet-continuous']
         if args.cold_contacts: command += ['--cold-contacts']
+        if args.warm_contacts: command += ['--warm-contacts']
         prior = next((r for r in previous if r['stem'] == stem and r['command'] == command and
                       r.get('binary_sha256') == binary_sha256 and r.get('native_match') and
                       not r.get('validation_errors') and events.exists() and
@@ -141,7 +144,7 @@
         actual_pcm_values = re.findall(r'SCENE_CONFIGURATION .*?pcmActual=(\d+)', output)
         actual_pcm = bool(int(actual_pcm_values[0])) if actual_pcm_values else None
         r = dict(stem=stem, layout=layout, solver=solver, humanoids=size, workers=workers,
-                 actual_pcm=actual_pcm,
+                 warm_contacts=args.warm_contacts, actual_pcm=actual_pcm,
                  cold_contacts=args.cold_contacts,
                  step_style='continuous' if args.continuous_characterization else 'canonical',
                  profile=profile, seed=seed, pcm=pcm, negative=negative, frames=frames,
@@ -196,7 +199,7 @@
         r = run('wide', solver, min(args.sizes), 4, 'instant', 17, negative=True, frames=120)
         if not r['native_match'] or r['validation_errors']: return 2
     pending = []
-    if args.continuous_characterization and not args.cold_contacts:
+    if args.continuous_characterization and not (args.cold_contacts or args.warm_contacts):
         configurations = [(min(args.sizes), 'wide', False), (max(args.sizes), 'dense', True)]
     else:
         configurations = [(n, layout, False) for n in sorted(set(args.sizes)) for layout in ('wide', 'dense')]
@@ -206,7 +209,7 @@
                 for workers in COUNTS:
                     pending.append((layout, solver, size, workers, profile, seed, pcm))
     # PCM plus mixed jitter/bursts/duplicates in the largest scene, both layouts.
-    if not args.continuous_characterization or args.cold_contacts:
+    if not args.continuous_characterization or args.cold_contacts or args.warm_contacts:
         for layout in ('wide', 'dense'):
             for solver in ('pgs', 'tgs'):
                 for workers in COUNTS:
--- /dev/null
+++ b/physx5-native-plugin/tests/run_warm_checkpoint_cost.py
@@ -0,0 +1,101 @@
+"""Measure real warm contact snapshots, matched physics and complete restore cost.
+
+Three worlds follow identical inputs: normal physics/body-only snapshots (role 0),
+normal physics/warm snapshots (role 1), and warm snapshots restored each tick (role 2).
+Native controls compare all body state, both warm snapshots, and contact point/normal/
+impulse reports every step. Timing cases run sequentially. No defaults are changed.
+"""
+import argparse
+import hashlib
+import json
+from pathlib import Path
+import re
+import statistics
+import subprocess
+import time
+
+
+def main():
+    parser = argparse.ArgumentParser(description=__doc__)
+    parser.add_argument('--output', type=Path, default=Path('build-tests/warm-checkpoint-cost'))
+    parser.add_argument('--frames', type=int, default=600)
+    parser.add_argument('--repeats', type=int, default=3)
+    parser.add_argument('--workers', type=int, default=4)
+    args = parser.parse_args()
+    if args.frames < 300 or args.repeats < 3:
+        parser.error('use at least 300 frames and three repeats')
+    args.output.mkdir(parents=True, exist_ok=True)
+    exe = Path('build-tests/Release/PxwArticulationInteractionTests.exe').resolve()
+    provenance = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
+                  for p in [exe, *exe.parent.glob('PhysX*_64.dll')]}
+    records = []
+    for solver in ('pgs', 'tgs'):
+        for size in (32, 64):
+            for layout, pitch in [('wide', '4'), ('dense', '1.2')]:
+                for repeat in range(args.repeats):
+                    name = f'{layout}-{solver}-n{size}-w{args.workers}-r{repeat}'
+                    command = [str(exe), '--humanoids', str(size), '--pair-pitch', pitch,
+                               '--workers', str(args.workers), '--hz', '120', '--friction', '0.5',
+                               '--frames', str(args.frames), '--warm-forward-control']
+                    if solver == 'tgs':
+                        command += ['--tgs']
+                    begin = time.perf_counter()
+                    process = subprocess.run(command, capture_output=True, text=True, timeout=300)
+                    log = process.stdout + process.stderr
+                    (args.output / (name + '.log')).write_text(log)
+                    row = dict(name=name, solver=solver, size=size, layout=layout, workers=args.workers,
+                               repeat=repeat, command=command, exit=process.returncode,
+                               seconds=time.perf_counter()-begin, provenance=provenance,
+                               capture={}, restore={}, step={})
+                    for line in log.splitlines():
+                        for label, field in [('SNAPSHOT_CAPTURE ', 'capture'),
+                                             ('SNAPSHOT_RESTORE ', 'restore'), ('SNAPSHOT_STEP ', 'step')]:
+                            if line.startswith(label):
+                                values = {k: float(v) for k, v in
+                                          (item.split('=') for item in line[len(label):].split())}
+                                row[field][str(int(values['role']))] = values
+                    actual = re.findall(r'SCENE_CONFIGURATION .*?pcmActual=(\d+)', log)
+                    row['actual_pcm'] = [int(v) for v in actual]
+                    row['valid'] = (process.returncode == 0 and
+                                    f'WARM_FORWARD_CONTROL MATCH frames={args.frames}' in log and
+                                    set(row['capture']) == {'0', '1', '2'} and '2' in row['restore'] and
+                                    set(row['step']) == {'0', '1', '2'} and len(actual) == 3 and
+                                    len(set(actual)) == 1)
+                    records.append(row)
+                    (args.output / 'results.json').write_text(json.dumps(records, indent=2))
+                    print(name, 'PASS' if row['valid'] else 'FAIL', flush=True)
+                    if not row['valid']:
+                        return 1
+    summary = []
+    for solver in ('pgs', 'tgs'):
+        for size in (32, 64):
+            for layout in ('wide', 'dense'):
+                subset = [r for r in records if (r['solver'], r['size'], r['layout']) == (solver, size, layout)]
+                median = statistics.median
+                normal_step = median(r['step']['1']['meanUs'] for r in subset)
+                restored_step = median(r['step']['2']['meanUs'] for r in subset)
+                restore = median(r['restore']['2']['meanUs'] for r in subset)
+                baseline_capture = median(r['capture']['0']['totalMeanUs'] for r in subset)
+                capture = median(r['capture']['1']['totalMeanUs'] for r in subset)
+                peak = max(r['capture']['1']['peakBytes'] for r in subset)
+                body = subset[0]['capture']['0']['peakBytes']
+                summary.append(dict(solver=solver, size=size, layout=layout, workers=args.workers,
+                                    actual_pcm=subset[0]['actual_pcm'][0], body_bytes=body,
+                                    mean_snapshot_bytes=median(r['capture']['1']['meanBytes'] for r in subset),
+                                    peak_snapshot_bytes=peak, peak_contact_bytes=peak-body,
+                                    baseline_capture_us=baseline_capture, capture_us=capture,
+                                    extra_capture_us=capture-baseline_capture,
+                                    capture_p95_us=median(r['capture']['1']['totalP95Us'] for r in subset),
+                                    restore_api_us=restore,
+                                    deferred_step_extra_us=restored_step-normal_step,
+                                    total_restore_extra_us=restore+restored_step-normal_step,
+                                    normal_step_us=normal_step,
+                                    normal_tick_us=normal_step+capture,
+                                    baseline_tick_us=median(r['step']['0']['meanUs'] for r in subset)+baseline_capture))
+    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2))
+    print(json.dumps(summary, indent=2), flush=True)
+    return 0
+
+
+if __name__ == '__main__':
+    raise SystemExit(main())
~~~~

### Unity package

~~~~diff
--- a/physx5-for-unity/Runtime/UNDPWR/Core/DeterministicWorld.cs
+++ b/physx5-for-unity/Runtime/UNDPWR/Core/DeterministicWorld.cs
@@ -29,14 +29,24 @@
     ///
     /// <para><b>What a snapshot does and does not contain.</b> Capture records pose,
     /// velocity, sleep state, articulation joint state and every articulation link's exact
-    /// body state. It does not record PhysX's contact history (persistent manifolds and
-    /// friction anchors). Instead the native world discards that history before every step
-    /// (<see cref="ContactCachePolicy"/>), so a step is a pure function of the state it
-    /// starts from, and a step after a restore agrees with a step after another step.
-    /// <see cref="UNDPWR.Rollback.RollbackEngine"/> still restores before every step, which
-    /// keeps rigid bodies exact too (a restored pose is canonicalised, an integrated one is
-    /// not). Earlier versions relied on a restore incidentally discarding contact history;
-    /// with exact articulation restore that no longer happens, so it is cleared
+    /// body state. Whether it also records PhysX's contact history (persistent manifolds
+    /// and friction anchors) depends on <see cref="SimConfig.KeepContactCacheInSnapshot"/>,
+    /// applied natively as the world's <see cref="ContactCachePolicy"/>:
+    /// <list type="bullet">
+    /// <item><description><b>Off: direct contact-cache clearing every step.</b> The snapshot
+    /// holds bodies only, and the native world discards all contact history before each
+    /// step, so a step is a pure function of the state it starts from. A step after a
+    /// restore and a step after another step then agree. <see cref="UNDPWR.Rollback.RollbackEngine"/>
+    /// still restores before every step, which keeps rigid bodies exact too (a restored
+    /// pose is canonicalised, an integrated one is not).</description></item>
+    /// <item><description><b>On: keep contact cache in snapshot state.</b> Experimental.
+    /// The snapshot also holds the contact history and a restore puts it back, so the
+    /// world keeps ordinary warm-started contacts, and the engine steps continuously,
+    /// restoring only on an actual rewind. Limited to always-active articulations and
+    /// static colliders.</description></item>
+    /// </list>
+    /// Earlier versions relied on a restore incidentally discarding contact history; with
+    /// exact articulation restore that no longer happens, so the history is now handled
     /// explicitly.</para>
     ///
     /// <para><b>Sleeping.</b> PhysX's own sleep timing does not replay, so the framework
@@ -118,12 +128,21 @@
         }
 
         /// <summary>
-        /// How the native world treats contact history:
-        /// <see cref="SimContactCachePolicy.ClearEachStep"/>, or
-        /// <see cref="SimContactCachePolicy.Persistent"/> when clearing is not available
-        /// (a GPU scene, or a native plugin that predates it).
+        /// The contact-cache policy the native world is actually running, which is what
+        /// <see cref="SimConfig.ContactCachePolicy"/> asked for, except
+        /// <see cref="SimContactCachePolicy.Persistent"/> when it could not be applied: a GPU
+        /// scene asked to clear caches, or a native plugin that predates the setting.
         /// </summary>
         public SimContactCachePolicy ContactCachePolicy { get; private set; }
+
+        /// <summary>
+        /// True when snapshots carry contact history, so a restore reproduces an
+        /// uninterrupted run and the world may be stepped continuously between rewinds.
+        /// </summary>
+        public bool KeepsContactCacheInSnapshot
+        {
+            get { return ContactCachePolicy == SimContactCachePolicy.KeepInSnapshot; }
+        }
 
         /// <summary>How many entries the registry holds, committed and pending.</summary>
         public int EntityCount { get { return _entities.Count; } }
@@ -177,7 +196,7 @@
             try
             {
                 // Before anything is registered: the native world refuses to change policy
-                // once it holds actors.
+                // once it holds actors, and the warm checkpoint must be chosen before sleep.
                 ApplyContactCachePolicy();
 
                 // Before anything is registered, so that every actor is pinned as it enters
@@ -197,16 +216,16 @@
                 "World created: {0} Hz, {1} snapshot history, {2} backend, sleep after {3} ticks, contact caches: {4}",
                 _config.TickRate, _config.SnapshotHistory, _config.Backend,
                 _config.SleepTicks == 0 ? "never" : _config.SleepTicks.ToString(),
-                ContactCachePolicy == SimContactCachePolicy.ClearEachStep ? "cleared every step" : "persistent"));
-        }
-
-        /// <summary>
-        /// Has the native world clear contact caches before every step, falling back to
-        /// persistent caches where that is not available.
+                DescribeContactCachePolicy(ContactCachePolicy)));
+        }
+
+        /// <summary>
+        /// Selects the native contact-cache policy for
+        /// <see cref="SimConfig.KeepContactCacheInSnapshot"/>.
         /// </summary>
         private void ApplyContactCachePolicy()
         {
-            const SimContactCachePolicy requested = SimContactCachePolicy.ClearEachStep;
+            SimContactCachePolicy requested = _config.ContactCachePolicy;
             NativeResult result;
             try
             {
@@ -214,8 +233,15 @@
             }
             catch (EntryPointNotFoundException)
             {
-                // A plugin built before contact-cache policies. Carry on with the old behaviour
-                // rather than break every project.
+                // A plugin built before contact-cache policies. Clearing caches is the default,
+                // so carry on with the old behaviour rather than break every project; keeping
+                // caches in snapshots was asked for explicitly, so that cannot be faked.
+                if (requested == SimContactCachePolicy.KeepInSnapshot)
+                {
+                    throw new InvalidOperationException(
+                        "SimConfig.KeepContactCacheInSnapshot needs a PhysXUnity native plugin built with contact-cache " +
+                        "policies. Rebuild physx5-native-plugin against the matching patched PhysX and deploy it.");
+                }
                 SimLog.Warning(
                     "The PhysXUnity native plugin predates contact-cache policies, so contact caches stay persistent " +
                     "(the previous behaviour) instead of being cleared every step. Rebuild and deploy physx5-native-plugin.");
@@ -223,7 +249,8 @@
                 return;
             }
 
-            if (result == NativeResult.Unsupported && _config.Backend == SimBackendMode.GpuExperimental)
+            if (result == NativeResult.Unsupported && requested == SimContactCachePolicy.ClearEachStep
+                && _config.Backend == SimBackendMode.GpuExperimental)
             {
                 // GPU dynamics have no CPU contact caches to clear. The GPU backend makes no
                 // determinism promise anyway.
@@ -234,6 +261,16 @@
 
             result.ThrowIfFailed(string.Format("PxwWorldSetContactCachePolicy({0})", requested));
             ContactCachePolicy = requested;
+        }
+
+        private static string DescribeContactCachePolicy(SimContactCachePolicy policy)
+        {
+            switch (policy)
+            {
+                case SimContactCachePolicy.ClearEachStep: return "cleared every step";
+                case SimContactCachePolicy.KeepInSnapshot: return "kept in snapshots (experimental)";
+                default: return "persistent";
+            }
         }
 
         // ---------------------------------------------------------- registration ----
@@ -283,6 +320,12 @@
         private void PushRegistration(uint stableId, IntPtr nativeHandle, SimHandleKind kind)
         {
             NativeResult result = (NativeResult)NativeMethods.PxwWorldRegister(_world, stableId, nativeHandle, (uint)kind);
+            if (result == NativeResult.Unsupported && KeepsContactCacheInSnapshot)
+            {
+                throw new SimNativeException(result, string.Format(
+                    "PxwWorldRegister(id {0}, {1}); SimConfig.KeepContactCacheInSnapshot supports only articulations and " +
+                    "static colliders made of primitive shapes, registered before the first snapshot", stableId, kind));
+            }
             result.ThrowIfFailed(string.Format("PxwWorldRegister(id {0})", stableId));
 
             // The deterministic defaults have to be pushed onto the body; PhysX does not
@@ -385,7 +428,10 @@
             NativeResult result = (NativeResult)NativeMethods.PxwWorldSetEntryEnabled(_world, stableId, enabled);
             if (!result.Succeeded())
             {
-                SimLog.Error(string.Format("PxwWorldSetEntryEnabled(id {0}) returned {1}", stableId, result));
+                SimLog.Error(result == NativeResult.Unsupported && KeepsContactCacheInSnapshot
+                    ? string.Format("SetEntityEnabled(id {0}, false) is not supported with SimConfig.KeepContactCacheInSnapshot; " +
+                                    "the warm-contact checkpoint needs every entity active", stableId)
+                    : string.Format("PxwWorldSetEntryEnabled(id {0}) returned {1}", stableId, result));
                 return false;
             }
 
@@ -584,8 +630,9 @@
         /// <remarks>
         /// Comparable bit-for-bit against another peer at a confirmed tick, because each
         /// confirmed tick is a pure function of the snapshot before it, independent of how
-        /// far each peer predicted: contact caches are cleared every step, so a step carries
-        /// no contact history in.
+        /// far each peer predicted: with contact caches cleared every step because the step
+        /// carries no contact history, and with contact caches kept in snapshots because a
+        /// restore puts that history back.
         /// </remarks>
         public ulong HashState()
         {
--- a/physx5-for-unity/Runtime/UNDPWR/Core/SimConfig.cs
+++ b/physx5-for-unity/Runtime/UNDPWR/Core/SimConfig.cs
@@ -105,6 +105,43 @@
         public bool EnablePcm = true;
 
         /// <summary>
+        /// How contact history is kept consistent under rollback. Off (the default):
+        /// direct contact-cache clearing every step. On: keep the contact cache in the
+        /// snapshot state.
+        /// </summary>
+        /// <remarks>
+        /// Ordinary PhysX carries contact manifolds and friction anchors from one step into
+        /// the next. A snapshot of body state alone does not hold them, so a replayed step
+        /// and the original must both start without that history (restoring before every
+        /// step discards it as a side effect) or both start with it.
+        /// <para>
+        /// <b>Off: direct contact-cache clearing every step.</b> The native world discards
+        /// every pair's contact cache and friction anchors before each step, so each step
+        /// depends only on the restored bodies. The rollback engine keeps restoring before
+        /// every step, and the result is byte-identical to the behaviour before this option
+        /// existed. Works with every actor kind and costs a few percent of step time,
+        /// but contacts never warm start, so contact and friction behaviour differ from
+        /// ordinary PhysX (and from what a policy trained in ordinary PhysX saw).
+        /// </para>
+        /// <para>
+        /// <b>On: keep contact cache in snapshot state.</b> Experimental. Every snapshot also
+        /// carries the live contact and friction history, and a restore puts it back, so
+        /// ordinary PhysX contact behaviour is preserved. The engine then steps the world
+        /// continuously and restores only when a late input forces a rewind. Snapshots are
+        /// larger (roughly 6-9 KiB more per humanoid in contact) and a restore costs more. The
+        /// native checkpoint currently supports only always-active articulations and static
+        /// colliders made of primitive shapes: registering a dynamic or kinematic rigid body
+        /// or a vehicle, disabling an entity, or registering anything after the first
+        /// snapshot fails. Requires the CPU backend, no sleeping, no CCD and no
+        /// stabilization (see <see cref="Validate"/>).
+        /// </para>
+        /// Hashed, because the two modes simulate differently.
+        /// </remarks>
+        [Tooltip("Off: clear contact caches every step (cold contacts, any actor kind). On: keep contact caches in snapshots " +
+                 "(warm contacts, experimental: articulations and static colliders only). Must match on every peer.")]
+        public bool KeepContactCacheInSnapshot = false;
+
+        /// <summary>
         /// Speed, in metres per second, below which a body counts as at rest for the
         /// purpose of framework sleeping. See <see cref="SleepTicks"/>.
         /// </summary>
@@ -198,6 +235,14 @@
         }
 
         /// <summary>
+        /// The native contact-cache policy <see cref="KeepContactCacheInSnapshot"/> selects.
+        /// </summary>
+        public SimContactCachePolicy ContactCachePolicy
+        {
+            get { return KeepContactCacheInSnapshot ? SimContactCachePolicy.KeepInSnapshot : SimContactCachePolicy.ClearEachStep; }
+        }
+
+        /// <summary>
         /// Validates the configuration, returning false and a description when a field
         /// would make the simulation non-deterministic or the rollback engine unusable.
         /// </summary>
@@ -223,6 +268,25 @@
             {
                 reason = "MassIsotropyTolerance must be in [0, 1).";
                 return false;
+            }
+            if (KeepContactCacheInSnapshot)
+            {
+                // The warm-contact checkpoint snapshots only what these features leave alone.
+                if (Backend != SimBackendMode.Cpu)
+                {
+                    reason = "KeepContactCacheInSnapshot requires the CPU backend.";
+                    return false;
+                }
+                if (SleepTicks != 0)
+                {
+                    reason = "KeepContactCacheInSnapshot does not support sleeping; set SleepTicks to 0.";
+                    return false;
+                }
+                if (EnableCcd || EnableStabilization)
+                {
+                    reason = "KeepContactCacheInSnapshot does not support CCD or stabilization.";
+                    return false;
+                }
             }
             reason = null;
             return true;
@@ -264,6 +328,7 @@
             hash = SimHash.Combine(hash, MassIsotropyTolerance);
             hash = SimHash.Combine(hash, (int)Backend);
             hash = SimHash.Combine(hash, (int)CpuWorkerThreads);
+            hash = SimHash.Combine(hash, KeepContactCacheInSnapshot ? 1 : 0);
             return hash;
         }
 
--- a/physx5-for-unity/Runtime/UNDPWR/Interop/NativeTypes.cs
+++ b/physx5-for-unity/Runtime/UNDPWR/Interop/NativeTypes.cs
@@ -53,16 +53,16 @@
         InvalidArgument = -9,
 
         /// <summary>
-        /// The world's configuration does not support the operation, for example clearing
-        /// CPU contact caches in a GPU scene.
+        /// The world's configuration does not support the operation, for example an actor
+        /// kind the warm-contact checkpoint cannot snapshot.
         /// </summary>
         Unsupported = -10
     }
 
     /// <summary>
     /// How the native world treats PhysX's carried contact history. Mirrors
-    /// <c>pxw::PxwContactCachePolicy</c>. <see cref="UNDPWR.Core.DeterministicWorld"/>
-    /// always asks for <see cref="ClearEachStep"/>.
+    /// <c>pxw::PxwContactCachePolicy</c>. Managed code chooses between the two rollback
+    /// modes with <see cref="UNDPWR.Core.SimConfig.KeepContactCacheInSnapshot"/>.
     /// </summary>
     public enum SimContactCachePolicy : uint
     {
@@ -73,7 +73,10 @@
         Persistent = 0,
 
         /// <summary>Contact caches are cleared before every step.</summary>
-        ClearEachStep = 1
+        ClearEachStep = 1,
+
+        /// <summary>Contact caches are captured in, and restored from, every snapshot.</summary>
+        KeepInSnapshot = 2
     }
 
     /// <summary>Helpers for turning a <see cref="NativeResult"/> into an exception.</summary>
--- a/physx5-for-unity/Runtime/UNDPWR/Rollback/RollbackEngine.cs
+++ b/physx5-for-unity/Runtime/UNDPWR/Rollback/RollbackEngine.cs
@@ -64,9 +64,20 @@
     /// Documentation/DeterminismInvestigation.md section 8 records the measurements.</para>
     ///
     /// <para><b>Contact history.</b> PhysX carries contact manifolds and friction anchors from
-    /// one step to the next, outside the body snapshot. The native world clears that history
-    /// before each step, and the engine restores before every step as described above, so
-    /// every step, forward or replayed, is a cold function of the snapshot before it.</para>
+    /// one step to the next, outside the body snapshot. <see cref="SimConfig.KeepContactCacheInSnapshot"/>
+    /// picks how that is kept out of the way:</para>
+    /// <list type="bullet">
+    /// <item><description>Off (default), direct contact-cache clearing every step: the native
+    /// world clears the history before each step, and the engine restores before every step
+    /// as described above. Every step, forward or replayed, is a cold function of the
+    /// snapshot before it.</description></item>
+    /// <item><description>On, keep contact cache in snapshot state (experimental): snapshots
+    /// carry the history, so restore-and-step equals an uninterrupted step. The engine then
+    /// skips the restore when the live world already holds the predecessor tick and only
+    /// restores on an actual rewind. This relies on every <see cref="ISimStateProvider"/>
+    /// round-tripping its state exactly, since managed state is no longer re-restored before
+    /// each step either.</description></item>
+    /// </list>
     ///
     /// <para><b>What a tick looks like.</b> Every <see cref="Advance"/>:</para>
     /// <list type="number">
@@ -102,6 +113,11 @@
 
         private int _confirmedTick = -1;
         private int _currentTick = -1;
+
+        // The tick whose state the live native world and managed channels hold right now, or
+        // -1 when that is unknown (mid-step, or after a failure). Lets a world that keeps its
+        // contact cache in snapshots skip restoring a state it already has.
+        private int _liveTick = -1;
         private int _targetTick = -1;
         private bool _stalled;
         private string _hardResyncReason;
@@ -307,6 +323,7 @@
             _confirmedTick = 0;
             _currentTick = 0;
             _targetTick = 0;
+            _liveTick = 0;
 
             SimLog.Info(string.Format(
                 "Initialised at tick 0; physics {0} bytes hash 0x{1:X16}, combined hash 0x{2:X16}",
@@ -491,7 +508,7 @@
             {
                 int tick = _confirmedTick + 1;
 
-                if (!TryRestoreTo(_confirmedTick))
+                if (!PrepareToStepFrom(_confirmedTick))
                 {
                     return;
                 }
@@ -632,7 +649,7 @@
                 // earliest dirty tick, so replayFrom - 1 was not disturbed and its snapshot
                 // -- confirmed when it equals _confirmedTick, otherwise a prediction from a
                 // prior frame -- still holds.
-                if (!TryRestoreTo(replayFrom - 1))
+                if (!PrepareToStepFrom(replayFrom - 1))
                 {
                     return;
                 }
@@ -648,10 +665,11 @@
                     // identical to a run that was never rolled back. The first restore is the
                     // rewind above, so only subsequent steps re-restore. Restoring twice would
                     // be as wrong as not at all: quaternion normalisation is not idempotent and
-                    // a second restore shifts the rotation by one ULP.
+                    // a second restore shifts the rotation by one ULP. A world that keeps its
+                    // contact cache in snapshots is already exactly at tick - 1, so it skips this.
                     if (tick > replayFrom)
                     {
-                        if (!TryRestoreTo(tick - 1))
+                        if (!PrepareToStepFrom(tick - 1))
                         {
                             return;
                         }
@@ -681,6 +699,28 @@
                 "Conditionally replayed {0} tick(s) from tick {1} to {2}", replayed, replayFrom, windowEnd));
         }
 
+        /// <summary>
+        /// Puts the world in the state of <paramref name="tick"/>, ready to step to the next
+        /// tick: a restore, unless the world keeps its contact cache in snapshots and already
+        /// holds exactly that state.
+        /// </summary>
+        /// <remarks>
+        /// With contact caches cleared every step the restore always runs. That is what keeps
+        /// rigid bodies exact: a restored pose is canonicalised, and an integrated pose is not,
+        /// so a world that stepped straight on would differ by an ULP from one that restored.
+        /// With contact caches kept in snapshots only articulations and static colliders are
+        /// allowed, and their restore is bit transparent, contact history included, so stepping
+        /// on from the live state gives the same bytes and the restore would be pure cost.
+        /// </remarks>
+        private bool PrepareToStepFrom(int tick)
+        {
+            if (_world.KeepsContactCacheInSnapshot && _liveTick == tick)
+            {
+                return true;
+            }
+            return TryRestoreTo(tick);
+        }
+
         private bool TryRestoreTo(int tick)
         {
             Snapshot snapshot;
@@ -693,13 +733,16 @@
                 return false;
             }
 
-            // Just reinstate the snapshot. No contact reset here: the native world clears contact
-            // history on every step (see DeterministicWorld.ContactCachePolicy) rather than on
-            // every restore. A reset on restore would be harmful under variable-depth rollback,
-            // where peers rewind by different amounts and so would reset a different number of
-            // times. Hard resynchronisation recreates the native world instead.
+            // Just reinstate the snapshot. No contact reset here: contact history is handled by
+            // the world's contact-cache policy (see SimConfig.KeepContactCacheInSnapshot), on
+            // every step rather than on every restore. A reset on restore would be harmful
+            // under variable-depth rollback, where peers rewind by different amounts and so
+            // would reset a different number of times. Hard resynchronisation recreates the
+            // native world instead.
+            _liveTick = -1;
             _world.RestoreState(snapshot.Data, snapshot.Size);
             RestoreManagedFrom(snapshot);
+            _liveTick = tick;
             return true;
         }
 
@@ -733,6 +776,7 @@
                 }
             }
 
+            _liveTick = -1;
             for (int i = 0; i < _handlers.Count; ++i)
             {
                 _handlers[i].OnBeforeStep(_world, tick, frame, isReplay);
@@ -744,6 +788,7 @@
             {
                 _handlers[i].OnAfterStep(_world, tick, isReplay);
             }
+            _liveTick = tick;
 
             SimLog.CurrentTick = -1;
         }
@@ -1003,6 +1048,7 @@
                 "Synchronised rebuild: resuming at tick {0} from a {1} byte snapshot, {2} player(s), rebuilding the native world",
                 resumeTick, state.PhysicsSize, state.PlayerIds == null ? 0 : state.PlayerIds.Length));
 
+            _liveTick = -1;
             _world.RecreateNativeWorld();
 
             _world.RestoreState(state.PhysicsData, state.PhysicsSize);
@@ -1095,6 +1141,7 @@
             _confirmedTick = resumeTick;
             _currentTick = resumeTick;
             _targetTick = resumeTick;
+            _liveTick = resumeTick;
             _stalled = false;
             LastReplayLength = 0;
             LastSimulationSteps = 0;
--- a/physx5-for-unity/Tests~/Managed/DeliveredContactCacheModeTests.cs
+++ b/physx5-for-unity/Tests~/Managed/DeliveredContactCacheModeTests.cs
@@ -11,7 +11,7 @@
 using UNDPWR.Rollback;
 
 /// <summary>
-/// Per-step contact-cache clearing (<see cref="SimContactCachePolicy.ClearEachStep"/>)
+/// Both contact-cache rollback modes (<see cref="SimConfig.KeepContactCacheInSnapshot"/>)
 /// against the delivered native plugin, through the real <see cref="RollbackEngine"/>.
 /// </summary>
 /// <remarks>
@@ -19,8 +19,9 @@
 /// never predicts. The other receives them in bursts, so it predicts, mispredicts and
 /// rewinds by varying depths. Their confirmed snapshots must agree byte for byte on every
 /// tick. Two single-link articulations are pushed around a static floor by the inputs, so
-/// every step has ground contacts with friction, which is exactly the history that is
-/// cleared before every step.
+/// every step has ground contacts with friction, which is exactly the history the two
+/// modes handle differently: cleared before every step, or carried in the snapshot (where
+/// the engine also skips restores it does not need).
 /// Opt in with PHYSX_NATIVE_DIR, as for <see cref="DeliveredPluginTests"/>.
 /// </remarks>
 [TestFixture, NonParallelizable]
@@ -41,6 +42,7 @@
     [DllImport(Dll)] private static extern void ReleaseShape(IntPtr s);
     [DllImport(Dll)] private static extern void DeletePxGeometry(IntPtr g);
     [DllImport(Dll)] private static extern IntPtr CreateStaticRigidActor(IntPtr s, ref ShapePose p, IntPtr shape);
+    [DllImport(Dll)] private static extern IntPtr CreateDynamicRigidActor(IntPtr s, ref ShapePose p, IntPtr shape);
     [DllImport(Dll)] private static extern IntPtr CreateArticulationRoot(uint flags, int iterations);
     [DllImport(Dll)] private static extern IntPtr CreateArticulationLink(IntPtr root, IntPtr parent, ref ShapePose p);
     [DllImport(Dll)] private static extern void SetArticulationLinkShape(IntPtr link, IntPtr shape);
@@ -78,19 +80,20 @@
         ReleasePhysX();
     }
 
-    [Test]
-    public void ClearContactCachesEveryStep_PeersAgreeUnderRollback()
-    {
-        SimConfig config = MakeConfig();
+    [TestCase(false, TestName = "ClearContactCachesEveryStep_PeersAgreeUnderRollback")]
+    [TestCase(true, TestName = "KeepContactCacheInSnapshot_PeersAgreeUnderRollback")]
+    public void PeersAgreeUnderRollback(bool keepContactCache)
+    {
+        SimConfig config = MakeConfig(keepContactCache);
         IntPtr[] onTimeBodies, lateBodies;
         using (DeterministicWorld onTimeWorld = BuildWorld(config, out onTimeBodies))
         using (DeterministicWorld lateWorld = BuildWorld(config, out lateBodies))
         {
             foreach (DeterministicWorld world in new[] { onTimeWorld, lateWorld })
             {
-                Assert.That(world.ContactCachePolicy, Is.EqualTo(SimContactCachePolicy.ClearEachStep));
+                Assert.That(world.ContactCachePolicy, Is.EqualTo(config.ContactCachePolicy));
                 Assert.That((SimContactCachePolicy)NativeMethods.PxwWorldGetContactCachePolicy(world.Handle),
-                    Is.EqualTo(SimContactCachePolicy.ClearEachStep), "the native world clears contact caches");
+                    Is.EqualTo(config.ContactCachePolicy), "the native world runs the selected policy");
             }
 
             RollbackEngine onTime = MakeEngine(onTimeWorld, onTimeBodies);
@@ -138,27 +141,56 @@
                 Assert.That(SimBody.GetPose(body).PosY, Is.LessThan(0.5f), "the bodies stay down on the floor, in contact");
 
             Console.WriteLine(string.Format("{0}: {1} ticks agreed, {2} mispredictions, {3} replayed ticks, snapshot {4} bytes",
-                onTimeWorld.ContactCachePolicy, compared, late.TotalMispredictions, late.TotalReplayedTicks, a0.Size));
+                config.ContactCachePolicy, compared, late.TotalMispredictions, late.TotalReplayedTicks, a0.Size));
         }
     }
 
     [Test]
-    public void ClearingPlacesNoRestrictionOnTheWorld()
-    {
+    public void KeepContactCacheInSnapshot_RejectsWhatItCannotSnapshot()
+    {
+        SimConfig config = MakeConfig(true);
         IntPtr[] bodies;
-        using (DeterministicWorld world = BuildWorld(MakeConfig(), out bodies))
-        {
+        using (DeterministicWorld world = BuildWorld(config, out bodies))
+        {
+            // Dynamic rigid bodies have no exact warm continuation; the error says why.
+            IntPtr material = Track(_materials, CreatePxMaterial(0.5f, 0.5f, 0));
+            IntPtr geometry = Track(_geometries, CreateBoxGeometry(0.2f, 0.2f, 0.2f));
+            IntPtr shape = Track(_shapes, CreateShape(geometry, material, false));
+            var pose = new ShapePose { position = new Vector3(0, 3, 0), rotation = Quaternion.identity };
+            IntPtr dynamic = CreateDynamicRigidActor(IntPtr.Zero, ref pose, shape);
+            SimNativeException error = Assert.Throws<SimNativeException>(() => world.Register(99, dynamic, SimHandleKind.RigidDynamic));
+            Assert.That(error.Result, Is.EqualTo(NativeResult.Unsupported));
+            StringAssert.Contains("KeepContactCacheInSnapshot", error.Message);
+
+            // Every entity must stay active. The refusal is logged through Debug.LogError,
+            // which only works inside Unity, so logging is silenced around it here.
+            SimLog.Verbosity savedLevel = SimLog.Level;
+            SimLog.Level = SimLog.Verbosity.Silent;
+            try { Assert.That(world.SetEntityEnabled(10, false), Is.False); }
+            finally { SimLog.Level = savedLevel; }
+
+            // Snapshots carry the contact cache: format 6.
             world.CommitPending();
             byte[] buffer = null;
-            world.CaptureState(ref buffer, out _);
-            Assert.That(BitConverter.ToUInt32(buffer, 4), Is.EqualTo(5u), "snapshots hold bodies only (format 5)");
-            Assert.That(world.SetEntityEnabled(10, false), Is.True, "entities can be disabled after a snapshot");
-        }
-    }
-
-    private static SimConfig MakeConfig()
+            int size = world.CaptureState(ref buffer, out _);
+            Assert.That(size, Is.GreaterThan(0));
+            Assert.That(BitConverter.ToUInt32(buffer, 4), Is.EqualTo(6u));
+        }
+
+        using (DeterministicWorld clearing = BuildWorld(MakeConfig(false), out bodies))
+        {
+            clearing.CommitPending();
+            byte[] buffer = null;
+            clearing.CaptureState(ref buffer, out _);
+            Assert.That(BitConverter.ToUInt32(buffer, 4), Is.EqualTo(5u), "clearing mode keeps body-only format-5 snapshots");
+            Assert.That(clearing.SetEntityEnabled(10, false), Is.True, "clearing mode places no restriction on entities");
+        }
+    }
+
+    private static SimConfig MakeConfig(bool keepContactCache)
     {
         SimConfig config = SimConfig.Deterministic;
+        config.KeepContactCacheInSnapshot = keepContactCache;
         config.CpuWorkerThreads = 2;
         return config;
     }
~~~~
