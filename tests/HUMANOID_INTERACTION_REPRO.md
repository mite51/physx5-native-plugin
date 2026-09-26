# SMPL humanoid rollback interaction reproduction

Verified 2026-09-26 on Windows x86-64 CPU, Release, local patched PhysX 5.6.1,
snapshot version 4. This extends the [five-link reproduction](ARTICULATION_INTERACTION_REPRO.md)
after the application still desynced with the first TGS contact-order fix.

## Fixture

Two separate **24-link, 69-DOF SMPL articulations** collide with each other and the ground.
Both self-collision and inter-articulation collision remain enabled. The checked-in
`data/SmplHumanoidFixture.h` contains physical descriptors extracted from
`C:/Dev/Protomotion3/Assets/Prefab/smpl_humanoid.prefab`: hierarchy, local transforms,
24 primitive shapes, masses, damping, joint anchors, armature, motions and drive settings.
Root solver iterations are 4/4. The default humanoid material has zero friction, matching
the component's default material; `--friction 0.5` adds a separate stress configuration.
The ground material has friction 1. Capsule poses retain the prefab's legacy native X axis.

The test uses Z-up gravity, free bases initially 0.9 m apart with inward velocities of
1 m/s, and deterministic sine-wave joint targets held for four 120 Hz ticks. It reapplies
all targets after every restore. Sleeping is disabled, as in the deterministic world.
Peer B can make incorrect speculative predictions or have a different prediction lead;
confirmed inputs and initial snapshots are identical. Each confirmed snapshot must match
byte for byte. Contact callbacks verify that links from the two different articulations
actually touched. Reported contact counts include speculative steps.

This reproduces the physical hierarchy without Unity, ONNX inference, recorded animation,
or network transport. It does not establish that the full application is now desync-free.

## Reproduced failure and fix

Using the **same final test executable** with the previously installed first-fix runtime
(`PhysX_64.dll` SHA-256 `02064173C5CFE56D1859A8578AAF43566FD5026C3F88A6DAFEE4F4A64D348A5E`),
TGS with six-tick prediction on both peers and incorrect speculative targets on B fails
at zero-based tick **296** with the default zero-friction humanoid material:

- Confirmed hashes: A `2039995195596627332`, B `12740212094111234813`.
- Maximum link-position difference: `0.000372533 m`, peer's second humanoid, `L_Toe`.
- Maximum link linear-velocity difference: `0.0124913 m/s`.
- Immediately before the step: identical restored snapshots and live link state;
  77 reported contact points on each peer after the step.

The nonzero-friction configuration also reproduced the problem: TGS failed at tick 224,
and PGS failed at tick 332. Temporary SDK telemetry traced differing constraint partitions
to **empty contact pairs retained from discarded predictions**. Those pairs had zero
current contact points but still influenced where real contacts were solved. TGS's earlier
shape-based sorting alone could not remove that difference.

With enhanced determinism enabled, both TGS and PGS now exclude zero-contact pairs before
constraint partitioning and clear their stale friction references. PGS additionally retains
shape-based ordering for articulation contacts instead of sorting them again by allocation
index. Changes are in the matching SDK's `DyTGSDynamics.cpp` and `DyDynamics.cpp`.
Real collisions remain enabled. The changes are gated by enhanced determinism and do not
change the snapshot format or wrapper ABI. Upgrade all peers together and restart sessions.

## Validation and reproduction

- All **23 registered native tests** pass, including six new humanoid regressions.
- All **24 humanoid matrix cases** pass for **3,000 confirmed ticks each**: PGS/TGS,
  PCM off/on, friction 0/0.5, and baseline/unequal-lead/corrected-prediction histories.
  Self-collision and inter-humanoid collision are enabled in every matrix case.
- All **40 existing five-link matrix cases** still pass for 3,000 ticks each.
- All **54 managed tests** pass against both the staged and installed replacement runtime.

From the native plugin repository:

```powershell
cmake -S . -B build-td1 -DBUILD_TESTS=ON -DBUILD_PHYSX_FIRST=ON -DUSE_GPU=OFF -DDEPLOY_TO_UNITY=ON
cmake --build build-td1 --config Release --target PxwArticulationInteractionTests --parallel 6

# Previously failed at tick 296 with the prior runtime; now passes.
./build-td1/Release/PxwArticulationInteractionTests.exe --humanoid --tgs --hz 120 --frames 1000 --lead-a 6 --lead-b 6 --wrong-prediction --trace

./tests/run-humanoid-interactions.ps1
./tests/run-articulation-interactions.ps1
ctest --test-dir build-td1 -C Release --output-on-failure
```

Additional fixture controls: `--spacing` (half the root separation), `--speed` (inward root
speed), `--friction`, `--no-self-collision`, and the original `--no-collision`. Collision
disabling is diagnostic only and is not part of the fix. All failing configurations above
are permanent required regressions, with no expected-failure annotation.

Logs (ignored build outputs): `build-td1/humanoid-before-zero-friction.log`,
`build-td1/humanoid-ctest.log`, `build-td1/humanoid-matrix.log`, and
`build-td1/humanoid-simple-matrix.log`. The controlled old-runtime copy is in
`build-td1/humanoid-before`; the six replacement DLLs and their `SHA256.json` are in
`build-td1/humanoid-fix`. Replacement `PhysX_64.dll` SHA-256:
`67EFB1467B284D6A3550AC5724DB67DDD8BF666A0906B2C23ACA9807D2658552`.
See the managed package's `TD1_HANDOFF.md` and `TD1_BINARY_MANIFEST.json` for installation status.
Installation is complete after Unity closed. All six installed DLL checksums match the
staged runtime, the installed manifest is updated, and all 54 managed tests pass against
the installed binaries (`Tests~/Managed/bin/humanoid-installed-managed.log` in the managed repo).

## Regenerating the physical data

The executable uses the checked-in header and needs neither Python nor the source prefab.
Only regeneration requires Python and PyYAML:

```powershell
python tests/data/export_smpl_fixture.py C:/Dev/Protomotion3/Assets/Prefab/smpl_humanoid.prefab tests/data/SmplHumanoidFixture.h
```

Source prefab SHA-256: `1e03fb81c70713c4876b1c5006f7afcafa6f5d89954fdc50ca77a3da5576ad02`.
The exporter rejects unsupported scaled/intermediate transforms, nonzero anchor rotations,
custom materials, disabled/missing shape components and authored-direction capsules. A fresh
export was checked against the header byte for byte. No mesh, policy or model assets are included.
