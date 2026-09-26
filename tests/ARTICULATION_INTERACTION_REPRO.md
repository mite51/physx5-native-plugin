# Two-articulation rollback interaction reproduction

Follow-up: the application still desynced after this first fix. The
[SMPL humanoid reproduction](HUMANOID_INTERACTION_REPRO.md) documents the second reproduced
cause, additional SDK fix and current runtime. Results and checksums below record the first delivery.

Verified 2026-09-26 on Windows x86-64, CPU, Release, local patched PhysX 5.6.1.
Uses the current TD-1 working tree and snapshot version 4. This is a native synthetic
fixture, not the application's SMPL humanoid, policy, or network transport.

## Fix and current result

The native SDK fix is in `C:/Git/PhysX/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp`,
`DynamicsTGSContext::prepareBodiesAndConstraints`. With `eENABLE_ENHANCED_DETERMINISM`,
TGS now orders contact managers by the two shape transform-cache IDs before constraint
partitioning, matching the ordering already used by PGS. Collision remains enabled and
the solver remains TGS. Scene construction must still match between peers.

Telemetry (`--trace`) showed byte-identical restored snapshots and link positions/velocities
immediately before the failing step, and identical contact points/normals/separations.
The two contact pairs arrived in opposite orders and produced different solved impulses.
The fix removes contact-creation history from TGS's solve order. It does not reset contacts,
round snapshot values, suppress collision, or change snapshot format.

Both original failing configurations now pass 3,000 ticks with collisions enabled.
The 120 Hz correction case also passes 3,000 ticks with thousands of contact steps.
All 17 registered native tests pass, including five new TGS regressions. The full matrix
now passes **40/40 cases, 3,000 confirmed ticks per case**, and **54/54 managed tests** pass
against both the staged and installed fixed runtime.

The six matching runtime DLLs are staged in `C:/Git/physx5-native-plugin/build-td1/tgs-fix`,
with checksums in `SHA256.json`. Only `PhysX_64.dll` differs from the prior TD-1 delivery:
SHA-256 `02064173C5CFE56D1859A8578AAF43566FD5026C3F88A6DAFEE4F4A64D348A5E`.
Deployment into `C:/Git/physx5-for-unity/Plugins/Windows/x86_64` is **complete** after the
user closed Unity. The installed DLL checksum is verified, the installed binary manifest
is updated, and all 54 managed tests pass against the installed binaries.

Changing the solve order changes simulation results. Upgrade all peers together and restart
deterministic sessions; do not mix old/new SDK binaries even though snapshot format remains 4.
This fixes the simplified reproduction; the SMPL application has not been rerun.

## Original failure (before the fix)

**Reproduced a contact-dependent desync with TGS and free-moving articulations.**
The same corrected-input sequence produces different confirmed snapshot bytes when
the peers have simulated different speculative inputs or different prediction leads.

The 40-case matrix varies PGS/TGS, PCM off/on, fixed/free bases, and five history cases:
no prediction, equal six-tick prediction, 0-vs-8-tick prediction, equal six-tick prediction
with incorrect speculative targets on peer B, and that correction case with inter-articulation
collision disabled. Passing cases completed 3,000 confirmed ticks each; failures stop at
the first mismatching tick. **36 cases passed; four cases desynced.**

| Failing configuration | First mismatching tick (zero-based) | Largest link-position difference | Largest link linear-velocity difference |
| --- | --- | --- | --- |
| TGS, free bases, contact on, 0-vs-8 prediction lead, PCM off | 22 | 7.20882e-7 m | 9.88292e-6 m/s |
| Same, PCM on | 22 | 7.20882e-7 m | 9.88292e-6 m/s |
| TGS, free bases, contact on, six-tick leads, incorrect speculative targets on B, PCM off | 21 | 6.11033e-7 m | 9.19564e-6 m/s |
| Same, PCM on | 21 | 6.11033e-7 m | 9.19564e-6 m/s |

The six-tick correction failure repeated in **three of three fresh processes**, at the
same tick and with the same snapshot hashes: A `2177935952940819769`, B `15707987476272975179`.
Contact was observed starting at simulation tick 16 on A and 17 on B (including speculative
steps). Both worlds restore and apply the correct joint targets before each confirmed tick.

All PGS cases passed. Fixed-base TGS cases passed. Free-base TGS cases with identical
prediction histories passed. Disabling contact between the two articulations makes the
incorrect-prediction cases pass with either solver, while retaining ground contacts.
PCM off does **not** fix the failing TGS cases.

These tiny differences were sufficient for a bitwise hash desync. The fixture stops at the
first mismatch; it does not measure subsequent visible divergence. The controls implicate
history-dependent TGS/contact behavior, but do not identify the exact internal solver state
or prove that this is the cause of the application's SMPL desync. Application validation is
still needed; the native reproduction is now covered by the fix above.

## Reproduce

From the native plugin repository:

```powershell
cmake -S . -B build-td1 -DBUILD_TESTS=ON -DBUILD_PHYSX_FIRST=ON -DUSE_GPU=OFF -DDEPLOY_TO_UNITY=ON
cmake --build build-td1 --config Release --target PxwArticulationInteractionTests --parallel 6

# Previously failed at tick 21; now must pass with collisions enabled.
./build-td1/Release/PxwArticulationInteractionTests.exe --tgs --floating --lead-a 6 --lead-b 6 --wrong-prediction --frames 100

# Contact-disabled control: passes.
./build-td1/Release/PxwArticulationInteractionTests.exe --tgs --floating --lead-a 6 --lead-b 6 --wrong-prediction --frames 100 --no-collision

# PGS control: passes (omit --tgs).
./build-td1/Release/PxwArticulationInteractionTests.exe --floating --lead-a 6 --lead-b 6 --wrong-prediction --frames 100

# Full diagnostic matrix; any mismatch exits 1.
./tests/run-articulation-interactions.ps1

# All native regressions, including the original failing TGS cases.
ctest --test-dir build-td1 -C Release --output-on-failure
```

The last command passes all 17 registered tests, including 11 interaction cases.
The original failing TGS combinations are permanent required regressions, with no
expected-failure annotation.

Original logs are `build-td1/articulation-interaction-matrix.log` and `build-td1/interaction-trace.log`.
Fixed-build logs are `build-td1/interaction-fixed-matrix.log`, `build-td1/interaction-fixed-ctest.log`
and `build-td1/interaction-fixed-120hz.log` (ignored build outputs).

## Fixture and diagnostics

Each peer owns two separate five-link capsule articulations with spherical driven joints.
Self-collision is disabled; groups 7 and 8 control inter-articulation contact. Fixed bases
have no ground. `--floating` enables free bases, initial inward root velocities and a static
ground. Joint targets repeatedly approach/separate and include tangential motion. Geometry,
material, masses, drive settings, registration and confirmed inputs are identical between peers.

Every step restores its input snapshot, reapplies all drive targets, steps at 60 Hz, and
captures a new snapshot. Predictions are discarded before the next confirmed step. With
`--wrong-prediction`, only B's speculative swing targets are reversed; its confirmed inputs
are still identical to A's. No inference or state-dependent gameplay inputs are involved.

A fixture callback forwards to the world's original callback and separately verifies that
the touching links belong to *different* articulations. An interaction run without such
contact fails as an invalid fixture. The disabled-pair control fails if any such contact occurs.
`firstContact` and `contactSteps` include speculative steps, so counts differ with prediction lead.

The executable exits 0 for byte-identical confirmed snapshots, 1 for a desync, and 2 for
invalid arguments/fixture errors. It prints the first differing snapshot byte, both hashes,
largest live link-position and linear-velocity differences, and the link with the largest
position difference. Optional switches: `--tgs`, `--pcm`, `--floating`, `--no-collision`,
`--wrong-prediction`, `--lead-a N`, `--lead-b N`, `--frames N`, `--hz N` (default 60), and
`--trace` (pre-step state and detailed contact telemetry on the first desync).
