# Plan: cheaper contact-state handling for rollback

Status: proposal, 2026-12-22. Stage 0 was partly done on 2026-12-23 for gladiator mode: the vehicle
chassis fix is in the source and the DLLs were rebuilt from it. Stages 1-4 are not started. The rest
of the stashed tests and reports are still only in the stashes.

## Summary

1. **The contact clear needs no PhysX change.** One public call before `simulate()` does what the
   patched `PxClearSceneContactCaches` does. In testing the two gave bit-identical trajectories.
2. **Clearing alone saves nothing today.** `RollbackEngine` does not call `resetFiltering`. It
   restores the full snapshot before every step, which already discards contact history. The saving
   comes from skipping those restores.
3. **Skipping restores needs one small PhysX addition**, about 60 lines: save and restore a body's
   exact pose. It covers rigid bodies, kinematics, articulation links and vehicle chassis.
4. **Expected gain is modest:** roughly 3-9% of step time in a first test. Stage 3 therefore starts
   with a measurement and stops if the gain is not there.
5. **GPU scenes cannot be made rollback-exact by any clear.** Sleeping is a separate problem and
   stays off.

PhysX lines added: about 60, against about 300 in the shelved version.

## Where things stand

| Item | Finding |
| --- | --- |
| `resetFiltering` per frame | Not in the committed code. Only `PxwWorldResetContactState(Ex)` and `PxwSceneResetContactState` use it, and nothing in the Unity runtime calls them. `RollbackEngine.TryRestoreTo` says it was tried and was harmful. |
| Work in `optimize_contact_state.md` | Not in any working tree. It is in a stash named `contact_cache` / `contact cache` in PhysX, physx5-native-plugin and physx5-for-unity. |
| DLLs in `physx5-for-unity/Plugins` | Built from the stashed code (they contain `PxClearSceneContactCaches`). They do not match the checked-out source, which writes snapshot format 4. |
| Deployed build | CPU only. There is no `PhysXGpu_64.dll`. |
| Sleeping | `SleepTicks = 0` by default. PACK's benchmark sets 0 and no project code turns it on. |

## The zero-patch clear

```cpp
// Before scene->simulate(). Writes back the value already there.
scene->setDominanceGroupPair(30, 31, scene->getDominanceGroupPair(30, 31));
```

Setting any dominance pair raises a scene-wide "dominance changed" flag, even if the value is the
same. The next `simulate()` then visits every contact pair (`NPhaseCore::updateDirtyInteractions`)
and calls `resetManagerCachedState` on each active one. That discards the manifold, collision cache,
friction anchors and CCD contacts. Pairs, shape IDs and sleep state are kept.

- It is the per-pair reset that `setGlobalPose` and `applyCache` already trigger, so it matches
  what every restore does now.
- Sleeping pairs hold no cache, so there is nothing to miss.
- A game using dominance groups 30 and 31 is unaffected, because the current value is written back.
- **Risk:** this is a side effect, not a documented promise. An SDK upgrade could remove it, so a
  test must fail if it stops working (stage 1).

## What was tested

Throwaway program, Release SDK, contact piles of boxes, spheres, convex hulls and 8-link driven
articulations on a triangle mesh. Every tick compared bit for bit.

**One peer never rewinds; the other rewinds 5 ticks every 20.** Rigid, articulation and mixed
scenes, PGS and TGS, 0 workers (mixed also with 4):

| Body restore | No clear | SDK clear | Zero-patch clear |
| --- | --- | --- | --- |
| Public setters (today) | diverges | diverges | diverges |
| Exact pose and velocity | diverges | **400 of 400 match** | **400 of 400 match** |

Both parts are needed: exact bodies and the clear. The exact rigid-body restore was emulated by
writing PhysX internals from the test, so stage 2 still has to prove the real one.

**Both peers restore the same snapshot, after different histories:**

| Mode | Awake rigid or mixed | Awake articulations only | PhysX sleeping on |
| --- | --- | --- | --- |
| Restore only (today), or with either clear | match | match | diverges |
| `resetFiltering` | **diverges** | match | diverges |

**Step time, PGS, 0 workers.** One run each, so treat it as indicative:

| Scene | Persistent contacts | Restore every step (today) | Zero-patch clear, no restore | Saving against today |
| --- | ---: | ---: | ---: | ---: |
| 192 bodies + 32 articulations | 1.95 ms | 2.69 ms | 2.44 ms | 9% |
| 32 articulations | 1.20 ms | 1.46 ms | 1.41 ms | 3% |
| 192 bodies | 0.47 ms | 0.89 ms | 0.82 ms | 8% |

Clearing cost 17-73% over persistent contacts here. The 1.7-3.1% in the existing document came from
primitive-shape humanoids with 4 workers and does not carry over to meshes and convexes. Most of the
cost is probably rebuilding contacts from nothing, which no form of clearing avoids. TGS timings
were too noisy to use.

Not tested: vehicles, kinematics, heightfields, joints, PCM off, and actors added or parked
mid-run. CCD was tested separately; see [CCD](#ccd).

## Do articulations need their own contact handling?

No. You were right about this.

- **When restored:** `applyCache` already drops the contact cache of every link. PhysX's own comment
  there says so.
- **When stepping without a restore:** the scene-wide clear covers links like any other body.

They do need exact link poses, because rebuilding links from joint angles rounds differently.

## Stages

### Stage 0: make source and binaries agree

1. Apply each stash to a review branch. Do not pop them onto the main branches.
2. Keep: tests, benchmark scripts, reports, and the vehicle chassis-copy fix (`VehicleHelper.cpp`,
   no PhysX change).
3. Leave out: `PxClearSceneContactCaches`, the sleep functions and the two TGS edits.
4. Rebuild and redeploy from committed source.

**Done when** the deployed DLLs come from a commit and the existing CTest suite passes.

### Stage 1: zero-patch clear (no PhysX change)

1. Add `ClearContactCaches(PxScene*)` to `PxwUndpwr.cpp` using the call above.
2. Keep the stashed `eCOLD_EACH_STEP` policy, but have it call this helper in `PxwWorldSimulate`.
   Leave the policy off in Unity until stage 3, since today's restores make it redundant.
3. Make `PxwWorldResetContactState` and `PxwSceneResetContactState` use it. Keep `eRESET_FILTERING`
   for diagnostics only. The clear now takes effect at the next `simulate()`, so document that.
4. Tests: identical to restore-every-step for all actor kinds, plus a control with the clear off
   that **must** diverge. The control is what catches an SDK change.

**Done when** both hold on PGS and TGS at 0, 1, 2, 4 and 8 workers.

### Stage 2: exact body state (about 60 PhysX lines)

1. Replace the stashed link-only functions with one pair for any `PxRigidBody`:
   `PxCaptureRigidBodyRollbackState` and `PxRestoreRigidBodyRollbackState`. They copy the
   centre-of-mass pose and both velocities with no conversion.
2. Restore must still send PhysX's normal "body moved" notifications, so bounds, scene queries and
   contacts update.
3. Restore order: existing public restore first, exact values last. For kinematics, exact values go
   before `PxRestoreKinematicRollbackState`.
4. Add the exact pose to rigid, kinematic and vehicle payloads. Use snapshot format 8; 7 is
   deployed, and 5 and 6 are retired.

**Done when** restore then capture returns the same bytes for every actor kind, including bodies
with an offset or rotated centre of mass, and a rewinding peer matches a never-rewound one.

### Stage 3: skip restores the world does not need

**Measure first.** Prototype it, then run the PACK vehicle ladder and an SMPL humanoid scene at
rollback depth 0 and 8. Stop here if `RollbackEngine.Advance` p99 improves by less than 5%. Stages 0
and 1 are still worth keeping.

1. Track which tick the live world holds (`_liveTick`). In `TryRestoreTo`, skip the native restore
   when it already holds the requested tick. The removed prototype in
   [CONTACT_CACHE_SNAPSHOT.md](CONTACT_CACHE_SNAPSHOT.md) has this logic.
2. Turn on `eCOLD_EACH_STEP` for CPU worlds. The two must be enabled together.
3. **Keep the managed restore every tick.** SMPL re-applies its drive targets from managed state,
   and native snapshots do not hold drive targets.
4. Invalidate `_liveTick` when something changes the world outside a step: commit, teleport, rebuild,
   or an enable flag that actually changes. `SMPLCollisionObject.RestoreState` sets the flag every
   tick with the same value, which must not count.
5. Add a debug check that captures the live world before each skipped restore and compares it with
   the snapshot. Today a restore silently repairs stray changes; after this it will not.
6. Keep restore-every-step as a fallback setting, include it in the config hash, and ship it to all
   peers together. The two modes round differently, so they cannot be mixed in one session.

**Done when** 600-tick runs match a never-rewound peer at depths 1-27 on every fixture below, and
the PACK and SMPL confirmed hashes agree across depths and worker counts.

### Stage 4: sleeping (only if you need it)

Keep `SleepTicks = 0`. Clearing does not cause the sleep problem; today's code has it too. PhysX
decides sleeping per island and wakes bodies using touch history that snapshots do not hold.
`resetFiltering` rebuilt every pair, and it did not fix this either.

- **Now:** warn when `SleepTicks > 0`, and reject it in worlds that contain articulations.
- **If needed later:** land the stashed sleep-readiness and lost-touch functions as their own change,
  about 130 PhysX lines. Leave out the two TGS edits, because UNDPWR only uses PGS. It would cover
  rigid bodies, not articulations.

## What works and what does not

"Works" means bit-exact rollback on CPU between peers with the same build and CPU architecture.

| Feature | After this plan | Notes |
| --- | --- | --- |
| Rigid bodies, static actors | Works | Tested in prototype |
| Articulations | Works | Tested in prototype. Drive targets must be re-applied by the game. |
| Boxes, spheres, capsules, convexes, triangle meshes | Works | Tested in prototype |
| Heightfields, custom geometry | Expected | Same per-pair reset; add tests |
| Kinematics | Expected | Needs stage 2 plus tests |
| Vehicles | Expected | The chassis is a rigid body; wheels use queries, not contacts. Needs the chassis-copy fix and tests. |
| PGS and TGS | Works | Tested; UNDPWR only uses PGS |
| D6 joints | Partial | Not in the snapshot. Drive targets and broken state must be handled by the game. |
| Parking and unparking pooled actors | Expected | Works with today's restore; retest with skipping |
| Adding or removing actors mid-session | As today | Tick boundary only, same tick on every peer |
| Contact and trigger events | Partial | Which bodies touch is reliable. Begin/end events and impulses may differ after a rewind. |
| Contact stacks deeper than 8 | Unknown | An existing documented limit; retest |
| Sleeping | **Does not work** | Stage 4 |
| Swept CCD | Does not run today | `EnableCcd` has no effect. If wired up, it matched on PGS but not on TGS. See [CCD](#ccd). |
| Speculative CCD | **Does not work** | Diverged after rewinds. UNDPWR already forces it off on rigid bodies. |
| Stabilization | **Not supported** | Keeps extra per-body history (from source, not tested). Off by default; reject with the new policy. |
| GPU rigid bodies and articulations | **Does not work** | See below |
| Particles, soft bodies, cloth | **Does not work** | GPU only and not in the snapshot |

### CCD

**CCD does not run today, even with `SimConfig.EnableCcd = true`.** PhysX needs three switches, and
the wrapper only sets the first:

| Switch | Set by the wrapper? |
| --- | --- |
| Scene: `PxSceneFlag::eENABLE_CCD` | Yes, from `EnableCcd` |
| Body: `PxRigidBodyFlag::eENABLE_CCD` | No, and there is no API for it |
| Pair: `PxPairFlag::eDETECT_CCD_CONTACT` | No, neither filter shader sets it |

A sphere of 5 cm radius at 100 m/s passed through a 2 cm wall with CCD off and with only the scene switch on.
It was stopped with all three switches, and with speculative CCD.

Rollback with fast bodies, exact body restore and the zero-patch clear, against a peer that never
rewinds (400 ticks; rigid, articulation, mixed, and mixed with 4 workers):

| Mode | PGS | TGS |
| --- | --- | --- |
| CCD off | 4 of 4 scenes match | 4 of 4 match |
| Swept CCD, all three switches | 4 of 4 match | 2 of 4 match (both mixed scenes diverge at tick 60) |
| Speculative CCD | Only the articulation scene matches reliably | Only the articulation scene matches |

This plan does not add CCD. If fast objects need it, wiring up swept CCD on PGS is a separate change
to the wrapper only, with no PhysX change. Until then, `SimConfig` should warn that `EnableCcd` does
nothing.

### GPU

Tested with a debug build on the local RTX 4090:

- Two GPU worlds that never rewind matched for 60 ticks.
- Rigid scenes with different histories diverged on the **first** step after restoring the same
  snapshot. That happened with no clear, the zero-patch clear and `resetFiltering`. Articulations
  matched in one small PGS case and diverged in the others.

Two reasons found in the source:

- GPU friction anchors are stored per solver edge. A contact reset keeps the edge, so old friction
  survives.
- The GPU solver builds its constraint order step by step as contacts come and go, so the order
  depends on history. This is the likely reason `resetFiltering` fails too. PhysX also does not
  support enhanced determinism on the GPU.

**Plan for GPU:** no PhysX changes. Keep restoring before every step, reject `eCOLD_EACH_STEP`, and
keep `SimNetConfig.Validate` refusing GPU for networked sessions. To use GPU in a networked game,
have the server send corrections instead of relying on matching simulation. Exact GPU rollback would
mean rebuilding friction and solver ordering every step, which is a separate project.

## Test fixtures for stages 1-3

Run each on PGS, with a TGS subset, at 0, 1, 2, 4 and 8 workers, against a never-rewound world:

- box stack hit by spheres; convexes on a triangle mesh; bodies on a heightfield
- driven articulations touching each other, dynamic bodies and a mesh
- kinematic pushing a pile, with the rewind crossing the start and end of its motion
- direct-drive and engine-drive vehicles hitting walls, each other and loose bodies, with an offset
  centre of mass and different low/high substep counts
- pooled actors parked and unparked inside the rewind window
- D6-jointed bodies with changing drive targets

Fix the PCM flag in the tests first. "PCM off" runs so far really had it on
(`PxSceneDesc` enables it by default).

## Decisions for you

1. **Start with stages 0 and 1?** Recommended. They add no PhysX code and end the source/DLL mismatch.
2. **Is 5% the right bar for stage 3?** It is my suggestion.
3. **Does either game need sleeping?** If not, stage 4 stays closed.
