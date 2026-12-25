# Optimizing contact state for rollback

This covers three changes to the plugin and the patched PhysX SDK, all aimed at making a
replayed step produce the same bytes as the original:

1. [Clearing contact caches](#1-clearing-contact-caches-instead-of-resetfiltering) directly,
   instead of calling `resetFiltering`.
2. [Rollback-safe sleeping](#2-rollback-safe-sleeping) for rigid bodies.
3. [Exact articulation restore](#3-exact-articulation-restore).

They are independent. Clearing the caches does not need the other two.

| Change | PhysX lines added | When it matters |
| --- | ---: | --- |
| Contact-cache clearing | about 95 | Every step of every CPU world in Unity |
| Rollback-safe sleeping | about 150 | Only with `SleepTicks > 0` (off by default) |
| Exact articulation restore | about 60 | Stepping articulations without restoring before each step |

## 1. Clearing contact caches instead of `resetFiltering`

### The problem

PhysX carries contact history from one step to the next: contact manifolds, collision caches and
friction anchors. Snapshots hold only body state, so after a rewind that history belongs to steps
that no longer happened. Discarding it before every step makes each step depend on body state
alone.

`PxwWorldResetContactState` was meant to do this, but it called `PxScene::resetFiltering` on every
actor. That is a much bigger operation than discarding history.

### What changed

`PxwWorldResetContactState` now calls `PxClearSceneContactCaches`, a new function in the patched
SDK. It goes through the existing contact pairs and empties each one's history. I found no public
PhysX call that does only this, which is why the SDK had to change.

| | `resetFiltering` (before) | `PxClearSceneContactCaches` (now) |
| --- | --- | --- |
| Contact history | Discarded | Discarded |
| Contact pairs | Destroyed and created again | Kept |
| Broad phase | Every shape removed and reinserted | Untouched |
| Internal shape IDs | Can change, which can reorder contacts | Kept |
| Sleeping bodies | Woken | Left alone |
| Added step time, 4 workers | 34-66% | 1.7-3.1% |
| Irregular rollback tests, stepping continuously | All 20 failed | All 20 passed, then 110 of 110 in the full set |

The timings are from scenes with 32 and 64 humanoids. Across all worker counts, `resetFiltering`
added 17-70%. Clearing was only timed with 4 workers. See the
[cost results](tests/CONTACT_RESET_COST_RESULTS.md).

The shape IDs are the important part for correctness. PhysX uses them to order contacts, and the
solver's result depends on that order. Two peers that reset a different number of times can end up
with different IDs, and so different results.

### How to use it

- **Every step:** select `eCOLD_EACH_STEP` with `PxwWorldSetContactCachePolicy` before registering
  any actors. Unity's `DeterministicWorld` does this for CPU worlds.
- **Once, on demand:** call `PxwWorldResetContactState`. Calling it before every step gives exactly
  the same result as the policy (`TestResetContactStateClearsCaches`).
- **The old behaviour:** pass `eRESET_FILTERING` to `PxwWorldResetContactStateEx`.

### Limits

- Contacts never carry over between steps, so resting contact and friction differ from ordinary
  PhysX.
- CPU scenes only, and not while the scene is simulating.
- On its own, it does not make continuous stepping exact. Bodies must also restore exactly, which
  dynamic rigid bodies and vehicles do not yet.
- `RollbackEngine` restores before every step, and that already discards the history as a side
  effect. In every comparison, results with and without the explicit clear were identical. The
  clear makes this deliberate rather than accidental.

## 2. Rollback-safe sleeping

### The problem

With `SleepTicks > 0`, rewinding two or more ticks across a body falling asleep or waking up could
diverge. There were three causes, each relying on something a snapshot does not hold.

### What changed

**Bodies now sleep as an island.** An island is a group of bodies joined by contacts. PhysX sleeps
and wakes whole islands, but the plugin was putting bodies to sleep one at a time. A body could be
asleep inside an island that was still awake, and what happened next depended on past steps.

- The plugin now only marks a slow body as *ready*, using the new
  `PxSetRigidDynamicSleepReadiness`. PhysX puts the island to sleep once every body in it is ready.
- A restore sets this from the snapshot alone. A body that is already asleep at the right pose is
  left alone. Any other sleeper is restored as ready with zero velocity, and its island goes back
  to sleep on the next step without moving.

**Losing a contact no longer wakes a body.** PhysX normally wakes a sleeper when something stops
touching it. After a rewind, the record of what was touching comes from the discarded steps. The
new `PxSetSceneLostTouchWakeUps` turns this off while sleeping is on. New contacts still wake
sleepers.

**Under TGS, one island no longer affects another.** After a restore, an island can be awake for
one step on one peer and asleep on the other. That should not matter to other islands, but it did:

- Contacts were solved in groups of up to four, and islands could share a group. They are now
  solved one at a time, as PGS already did.
- A batch with no contacts was moved in one full step instead of several substeps, which rounds
  differently. It now always uses substeps.

These two edits apply to every TGS scene with enhanced determinism, whether or not it uses
sleeping. They change its floating-point results, and their cost has not been measured. UNDPWR
always uses PGS, so it is not affected.

### Result

A stack that settles, sleeps and is hit by a sphere now replays exactly. A peer that rewinds every
frame matches one that never rewinds on all 600 frames, for depths 1-7, on PGS and TGS.

### Limits

- A stack that keeps jittering above the thresholds never sleeps.
- Wake a body yourself when you remove, disable or teleport something it rests on.
- All bodies and articulations must use the same solver iteration counts.
- Vehicles use the same chassis code but have not been tested with sleeping.
- Articulations still sleep individually and are not covered. Keep sleeping off in scenes that
  have them.

## 3. Exact articulation restore

### The problem

A snapshot used to store an articulation's root pose, root velocity and joint state. A restore
rebuilt every link from those. The rebuilt links were very close to the originals but not
identical, for two reasons:

- working out link poses from joint angles does not round the same way as the simulation did;
- PhysX's public pose functions normalise rotations and convert between the actor's origin and its
  centre of mass, and each conversion rounds.

This does not matter if every step follows a restore, because every step then starts from the same
rounded state. It breaks continuous stepping, where one peer holds the original values and the
other holds rebuilt ones.

### What changed

Snapshot format 5 also stores each link's position, rotation, linear velocity and angular velocity,
exactly as PhysX holds them internally. That is 52 bytes per link, or 1,248 bytes for a 24-link
humanoid. Two new SDK functions copy the values with no conversion:
`PxCaptureArticulationLinkRollbackState` and `PxRestoreArticulationLinkRollbackState`.

The restore order matters:

1. Root pose and velocity. This recalculates every link and discards joint velocities.
2. Joint positions, velocities and forces. This updates the links again.
3. The exact link values, last, replacing the rebuilt ones.

The last step still tells PhysX that the links moved, so collision bounds and contacts update as
usual.

### Result

- Restoring a snapshot and capturing it again gives identical bytes, on PGS and TGS with 0, 1, 2, 4
  and 8 workers.
- With no contacts, continuous stepping with rewinds is exact in all 40 test cases.
- With contacts, exact links alone are not enough: all 10 cases still failed. Adding contact-cache
  clearing fixed them.

See the [continuous rollback findings](tests/CONTINUOUS_ROLLBACK_FINDINGS.md).

### Limits

- Snapshots in format 4 are rejected, so all peers must upgrade together.
- CPU scenes only, and not while the scene is simulating.
- Each articulation must be built the same way on every peer, with unchanged mass properties.
- `RollbackEngine` does not depend on this today, because it restores before every step. It is
  groundwork for stepping articulations continuously.

## Where the code is

| Change | PhysX SDK | Plugin (`src/PxwUndpwr.cpp`) |
| --- | --- | --- |
| Cache clearing | `PxScene.h`, `NpScene.cpp`, `PxsNphaseImplementationContext` | `PxwWorldSimulate`, `PxwWorldResetContactStateEx` |
| Sleeping | `PxRigidDynamic.h`, `NpRigidDynamic.cpp`, `PxsSimpleIslandManager`, `ScPipeline.cpp`, `ScShapeInteraction.cpp`, `DyTGSDynamics.cpp` | `UpdateSleepForWorld`, `RestoreRigid`, `PxwWorldSetSleepParams` |
| Articulation restore | `PxArticulationLink.h`, `NpArticulationLink.cpp` | `CaptureArticulation`, `RestoreArticulation` |

Tests: `PxwUndpwrTests` (add `--compare-contact-modes` for the comparisons above) and
`PxwArticulationInteractionTests`. Storing contact history in snapshots, rather than clearing it, was
tried and removed; see [CONTACT_CACHE_SNAPSHOT.md](CONTACT_CACHE_SNAPSHOT.md).
