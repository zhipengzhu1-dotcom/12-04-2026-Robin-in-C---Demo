# robin_oracle: reference poses from Blender + mmd_tools

Test material for checking the C skeleton code. For each `poses\*.pose.txt` it writes `ref\<pose>.verts.bin` and `ref\<pose>.bones.txt` (formats in `POSE_FORMAT.md`), computed by Blender 5.2.3 with the mmd_tools 4.5.14 add-on. Nothing here reads the C project.


## Commands

```
python -I build_ref.py        # regenerate ref\ (about 40 s)
python -I verify_ref.py       # run every check below (about 50 s; starts Blender for the extra runs)
python -I verify_ref.py --no-blender   # only the pure-Python checks of ref\ (about 2 s)
```

`build_ref.py` takes `--out`, `--work`, `--poses` and pose names, for building elsewhere or a subset.

## How it works

`build_ref.py` starts one Blender per pose: `blender.exe -b --factory-startup --offline-mode --python oracle_blender.py -- <pose> ref work`. Factory settings keep the user's other add-ons out. mmd_tools is enabled for that process only (`addon_utils.enable(..., default_set=False)`), and preference auto-save is switched off in memory. No file under the user's Blender 5.2 config or extensions folder changed during this work.

`oracle_blender.py`, per pose:

1. Imports `..\知更鸟\知更鸟.pmx` with `mmd_tools.import_model`: scale 1.0 (MMD units), types MESH, ARMATURE, DISPLAY and MORPHS (no PHYSICS: no rigid bodies, no joints, no rigid-body world), `clean_model=False`, `remove_doubles=False`, `rename_bones=False`, IK loop factor 5 (the operator's default).
2. Writes the pose as a one-frame VMD (`work\<pose>.vmd`, names in cp932) and imports it with `mmd_tools.import_vmd` (bone mapper PMX, scale 1.0, no margin). Bone keys, morph keys and IK on/off keys therefore go through mmd_tools' own VMD path. These VMDs are standard VMD 0002 files, so MMD can load them too.
3. Evaluates the depsgraph and reads the evaluated mesh (shape keys, then the armature modifier) and the evaluated pose-bone heads. Blender (x, y, z) becomes MMD (x, z, y). At scale 1 that swap is exact in float32.
4. Writes `ref\`, and writes `work\<pose>.diag.json`: bone world matrices in MMD axes, how mmd_tools set up each inherited rotation, IK constraint states and the self-check results.

It stops with an error if any self-check fails:

- the mesh has 40,412 vertices, in PMX order: the `mmd_vertex_order` group decodes to the identity, and the stored positions equal the PMX's bit for bit;
- every vertex-group weight equals the PMX weight (float32, duplicates merged); no weighted bone has deform off; no B-bones; the armature modifier is plain linear blend skinning;
- all 1,067 PMX bones exist, with unique names, and each bone_id equals its PMX index;
- each of the 40 inherit bones has mmd_tools' Transform constraint with scale = PMX weight, reading from the right source;
- every posed bone's Blender rotation and location equal my own conversion `L = Bᵀ S R S B`, `t_bl = Bᵀ S t` (B = bone rest matrix, S = y/z swap); only the bones in the pose file moved;
- every shape key's value equals the pose's morph weight (0 for the unlisted ones), and each is a plain relative key;
- each IK constraint's influence matches the pose's IK switches;
- no rigid bodies, nothing transforms after physics, and all object matrices are identity.

`verify_ref.py` runs the checks of ref\ described below, writes `work\<pose>.approx.json`, and writes `work\slerp_fk\` (see "Secondary dump"). `pmxread.py` is my own PMX reader, used by both scripts. It is independent of mmd_tools' parser.

## What was verified (numbers from `python -I verify_ref.py`)

- **Rest pose.** `p0_rest` against the PMX: vertices max 7.96e-5 (a foot vertex), median 9.5e-7, 752 bit-equal. Bones max 5.7e-5 (右足先EX). The large values are in the legs (2,848 vertices weighted to the 32 bones below 腰キャンセル左/右). There, float32 noise from the D-bone constraints and from the IK solver, which iterates even at a reached target, accounts for the error: with every IK off, the leg vertex max is 1.9e-5. Over the rest of the model the error is at most 5.7e-6 (vertices) and 2.9e-6 (bones), which is float32 rounding in the skinning matrices.
- **Whole-model cross-check.** My own double-precision FK plus linear blend skinning in `verify_ref.py` agrees with Blender for every pose, on all 1,067 bones and 40,412 vertices, to 1.21e-4 or better, once mmd_tools' inherit rule is modelled. With MMD's slerp rule it agrees everywhere except below the fractional inherits (see the table below). For the IK poses, the IK links' local rotations are copied from Blender. The IK-off check pose (`work\checks\c3_legs_ik_off`) is pure FK, with nothing taken from Blender, and agrees to 3e-5.
- **Inherited rotation, by hand.** Weight -1 (腰キャンセル左, 左肩C) and weight +1 (左足D) match a hand chain to at most 2.3e-5 in position and 3.6e-4° in rotation. Without the inherit the results would be 0.12 to 2.8 units away. D bones copy the IK-solved legs to about 0.001°.
- **Skinning.** The PMX has only BDEF1 (11,291), BDEF2 (8,747) and BDEF4 (20,374) vertices: no SDEF or QDEF, no negative weights. BDEF4 weights sum to 1 within 4.5e-8, so the armature modifier's weight normalisation changes nothing, and linear blend skinning is MMD's rule for every vertex. All 70 morphs are vertex morphs.
- **Morphs.** `p5`: measured equals PMX position + Σ w·offset to 3.6e-6. The 38,775 vertices in no listed morph are bit-identical to `p0`.
- **IK.** Reachable ankle targets are met to within 9e-4 (`p3`, `p6`). The knee angle equals the law-of-cosines value to 0.002°. Unreachable targets end at the best distance the limits allow, aimed at the target to within 0.007°. In `p4` that is the hip–ankle span with the knee at its rest bend (a knee cannot straighten past rest). For the right toe in `p3`/`p6` it is |foot length − ankle-to-target distance|. With IK off (`p2`, and `p3` with IK off), the legs stay at FK, 1.7 to 5.9 units from their targets.
- **Determinism.** A second full build is byte-identical for all 14 files.

## Exact and approximate outputs

"Exact" here means the Blender path computes MMD's rule, up to float32 noise of about 1e-4 or less. `work\<pose>.approx.json` lists the vertex and bone indices of each approximate class.

| pose | approximate parts |
|---|---|
| p0_rest | none (legs carry up to 8e-5 of noise) |
| p1_upper_fk | 88 bones / 4,939 vertices below fractional inherits (twist bones, 補助 bones, eyes): up to 3.2° and 0.05 units |
| p2_legs_fk | 4 bones (ひざ補助/足首補助) / 810 vertices: up to 0.34° and 0.0012 units |
| p3_legs_ik | 30 bones / 2,848 vertices depend on Blender's IK solution; 810 of those vertices are also below 補助 bones (up to 3.0°) |
| p4_root_move | the same 30 bones / 2,848 vertices (IK, unreachable targets); 補助 bones up to 0.27° |
| p5_morphs | none |
| p6_combo | union of the p1 and p3 cases: 92 inherit bones / 5,749 vertices; 30 IK bones / 2,848 vertices |

## Caveats: where mmd_tools is not MMD

1. **Fractional inherit weights use Euler-angle scaling, not slerp.** mmd_tools builds an inherited rotation with a Transform constraint. It reads the source's local rotation in a Blender bone frame (via `_shadow_`/`_dummy_` bones), splits it into Euler angles (XYZ order, ZYX for negative weights), multiplies each angle by the weight, and rebuilds an XYZ Euler. For weights of +1 and -1 this is exact. For other weights it equals slerp only when the source rotates about one axis of that bone frame. `verify_ref.py` models the rule, and with it the FK matches Blender to 1.2e-4 everywhere. With slerp, the inherit bones differ by up to 3.3° in these poses (右足首補助 in `p6`; 3.2° for the twist bones).
2. **IK uses Blender's legacy solver, not MMD's CCD.**
   - Iterations are the PMX loop count × 5 (200 for legs, 15 for toes).
   - The per-iteration unit angle is ignored. The PMX gives つま先ＩＫ 3 loops × 0.314 rad = 54° in total. Blender rotates 右足首 59.9° in `p3` (58.9° in `p6`). If MMD caps each step at the unit angle, it cannot do this.
   - The ankle residuals (5e-4 to 9e-4) fit a fixed stopping tolerance of about 1e-3 Blender units. At scale 1 that is 1e-3 MMD units; mmd_tools' default import scale of 0.08 would make it 12× coarser.
   - The knee limit (MMD x ∈ [-180°, -0.5°]) becomes Blender's IK limit [0°, 180°] plus a Limit Rotation constraint with a 0.5° minimum. That constraint has no effect after the IK solve: knees stay at their rest bend in `p0` and in the unreachable `p4`. MMD would presumably clamp to 0.5° of extra bend in `p4`.
   - The leg's swivel about the hip–ankle line and the foot's twist about the ankle–toe line are free degrees of freedom, so they need not match MMD.
   - Trustworthy in the IK poses: ankle position (when reachable), knee angle, toe aim, leg lengths. Not trustworthy: swivel, foot twist, and the vertices that follow them.
3. **IK switches in a VMD with no bone keys are ignored by mmd_tools' VMD importer.** `__assignToArmature` returns before reading them. `oracle_blender.py` adds rest keys on the IK bones in that case, which mean nothing in MMD. None of the seven poses needs this; the c0 check pose does.
4. **Evaluation order.** Blender evaluates in dependency order; MMD evaluates in (transform layer, index) order. `verify_ref.py` checks that every parent, inherit and IK dependency in this PMX points forward in MMD's order, so the two agree for this model.
5. **Untested by these poses.** None of the inherit bones has its own key, so the order in which an own rotation and an inherited rotation compose is not exercised. Blender applies the inherited rotation first (as a child), which is also my understanding of MMD. Chained inherits (ひざ補助 ← ひざD ← ひざ) read the source's full local rotation. That equals reading its inherited part here, because ひざD and 足首D have no keys.
6. **The VMD stores the pose numbers as float32** (relative rounding about 6e-8).

## Pose files: translation frame

`POSE_FORMAT.md` says a bone line means what a VMD key means, and also that `tx ty tz` runs "along the model's X, Y, Z axes". The two readings differ when an ancestor is rotated. A VMD translation is applied in the parent's frame, so it turns with the parent. `ref\` uses the VMD reading, as do mmd_tools and my FK in `verify_ref.py`. Only `p6` can tell the readings apart: 全ての親 is rotated there, and taking the world axes instead would move センター by 0.34, 左足ＩＫ by 0.97 and 右足ＩＫ by 0.55 units. In `p3` and `p4` the translated bones (右つま先ＩＫ, グルーブ) move along their rotated ancestors' rotation axes, so the two readings give the same result.

## Pose files: bend directions

Under VMD semantics (the convention mmd_tools uses, and the one my own conversion check reproduces), `p2`'s 左ひざ/右ひざ keys (+50° and +25° about X) bend the knees backwards. In `ref\p2_legs_fk` both knees sit behind the hip–ankle line (+Z; the model faces −Z). The PMX's own knee IK limit (x from −180° to −0.5°) makes natural flexion a negative X rotation, and the IK poses `p3`/`p6` do bend the knees forwards. In `p1` the forearms also end up behind the body plane (+Z), though there the twist bones make the bending plane harder to judge. Either the poses are meant to be unnatural, which is fine for a test, or they were written with the conjugate quaternion. A C implementation that bends `p2`'s knees forwards is applying the inverse rotation.

## Secondary dump

`work\slerp_fk\<pose>.{verts.bin,bones.txt}` is my own FK and skinning from `verify_ref.py`. It uses slerp inherits and, in IK poses, Blender's IK-link rotations. It is not mmd_tools. It exists to check the fractional-inherit vertices that mmd_tools gets only approximately. Elsewhere it agrees with `ref\` to about 1e-4.

## Files

- `build_ref.py`: driver; one Blender process per pose.
- `oracle_blender.py`: runs inside Blender: import, VMD, evaluate, dump, self-checks.
- `verify_ref.py`: checks of ref\ against the PMX, hand computations and its own FK; check poses; determinism.
- `pmxread.py`: independent PMX reader.
- `ref\`: the reference dumps.
- `work\`: VMDs, diagnostics, approx lists, check poses (`checks\`), the second build (`run2\`), `slerp_fk\`, and `verify_output.txt` (the output of the last full verify run).

# Physics reference: Bullet through Blender + mmd_tools

For each `motions\*.motion.txt` (format in `MOTION_FORMAT.md`), `ref_physics\<motion>.f<frame>.bones.txt` holds every bone's head position at each `sample` frame: MMD axes and units, PMX order, the bone-dump format of `POSE_FORMAT.md`. The model's 973 rigid bodies and 1,395 joints are simulated by Blender 5.2.3's rigid-body world, as mmd_tools 4.5.14 builds it. Blender 5.2.3 bundles Bullet 3.07 (`extern/bullet2/README.blender`). `ref_nophysics\` holds the same dumps with physics not built, so the bones just follow the motion. `ref_physics_variants\{hz60,hz300,spring2}\` hold three variants. Each changes one setting.

Use it to compare how far and how fast parts hang, lag, swing and settle, not for exact positions. The Bullet step rate, which MMD does not document, changes how far the hair hangs by a factor of about 2 (see "How much to trust it"). A 1e-4 perturbation in the state grows to 0.1 units within a second of motion. Nothing here reads the C project. The licence terms above apply to all of it.

## Commands

```
python -I build_physics_ref.py              # build the rig, then run all 25 Blender jobs: about 6 min
python -I verify_physics.py                 # every check below, with 4 extra Blender runs: about 4 min
python -I verify_physics.py --no-blender    # only the checks of the existing outputs: about 20 s
```

The 25 jobs are 5 motions × (nophysics, primary, hz60, hz300, spring2). They run 12 Blenders at a time, and each Blender peaks at about 1.4 GB. `build_physics_ref.py` also takes `--jobs`, `--variants`, `--motions`, `--dest` and `--rig`. `verify_physics.py` writes its output to `work_physics\verify_output.txt` and a summary to `work_physics\summary.json`.

## How it works

1. **Build the rig.** One `blender.exe -b --factory-startup --offline-mode --python physics_blender.py -- build-rig ...` process does this:
   - Imports the PMX with `mmd_tools.import_model`: types ARMATURE and PHYSICS, scale 1, IK loop factor 5.
   - Runs `mmd_tools.build_rig` at the rest pose with the operator's defaults (non-collision distance scale 1.5, collision margin 1e-6).
   - Checks the result against my own PMX reader, `pmxphys.py` (pure Python, independent of mmd_tools).
   - Saves `work_physics\rig_built.blend`.

   The build takes about 105 s, almost all of it creating mmd_tools' 29,534 non-collision constraint objects. Loading the saved rig takes 2 s.
2. **Run each motion and variant in its own Blender process.** The process:
   - Loads the rig. No-physics runs import the model without physics instead.
   - Writes the motion as a VMD with a key on every whole frame for every keyed bone (exact values, linear interpolation), and imports it with `mmd_tools.import_vmd`.
   - Applies the variant's world and joint settings, then checks the set-up again.
   - Calls `frame_set` once per frame, in order, from Blender frame 1 (motion frame 0) to the motion's length. At each frame it reads the evaluated pose-bone heads and the rigid bodies' world matrices.
   - Writes the dumps at the sample frames.

   A rig built at rest is only valid because every motion's frame 0 is the rest pose. `physics_blender.py` refuses a motion whose frame 0 isn't. With `--fresh` it builds the rig in its own process instead.
3. **Diagnostics.** Each run writes to `work_physics\<variant>\`:
   - the VMD;
   - `<motion>.diag.json`, with the set-up report, key checks and timings;
   - per-frame traces of every bone head and body position (`.bones.f32`, `.bodies.f32`: float32 [frame][index][x, y, z], MMD axes);
   - body world matrices at the sample frames (`.bodymats.f32`, Blender axes).

   The joints' frames and limits as built are in `work_physics\rig_joints.json`.
4. **Exit.** Each Blender process ends with `os._exit(0)` after writing its outputs. Blender 5.2.3 crashes while freeing this scene at exit: `EXCEPTION_ACCESS_VIOLATION` in `btRigidBody::removeConstraintRef`, called from `BKE_rigidbody_free_constraint` during `WM_exit`. Blender's temporary and crash files go to `work_physics\tmp`.

## Set-up: PMX → mmd_tools → Bullet

Each item is marked with how it is known:

- **confirmed**: read in the mmd_tools, Blender or Bullet source, and checked in the built scene by `setup_report` in `physics_blender.py`. A mismatch stops the run.
- **code**: read in source only.
- **measured**: observed in the runs here.
- **assumed**: a choice, or a claim about MMD that could not be checked.

MMD's own code is not available. "MMD-like engines" below means three open reimplementations: saba, babylon-mmd and three.js's MMD loader. Where I read their source it says so.

### Rigid bodies (45 follow-bone, 835 physics, 93 physics + bone position)

| item | what Bullet gets in Blender | status |
|---|---|---|
| shape | sphere radius; box half-extents (y and z swapped into Blender axes); capsule `btCapsuleShapeZ(r, h)`, which matches MMD's radius and cylinder height | confirmed: sizes within 1.2e-7 |
| placement | position (x, z, y). Rotation R = Ry·Rx·Rz in MMD axes (mmd_tools: Euler xzy × −1, mode YXZ). saba and babylon-mmd use the same order for bodies (code). | confirmed: within 4.6e-5 and 3.0e-5 rad of the PMX at the start frame |
| mass | the PMX value, unchanged. The 18 dynamic bodies below Blender's UI minimum of 0.001 keep theirs (down to 8.8e-11); the largest is 118,280. | confirmed |
| linear and angular damping | the PMX value, unchanged, including the 46 linear values above 1 (max 2.0). Bullet's `setDamping` clamps to [0, 1] and damps as v ← v·(1−d)^dt, so d ≥ 1 zeroes the velocity at every step. | confirmed (Blender); code (Bullet) |
| friction, restitution | the PMX values | confirmed |
| collision margin | 1e-6, not Bullet's default 0.04 | confirmed |
| deactivation (sleeping) | off | confirmed |
| mode 0, follow bone | kinematic body parented to its bone | confirmed |
| mode 1, physics | dynamic body. The bone gets COPY_TRANSFORMS from an empty parented to the body. | confirmed: 829 bodies, plus 6 with no bone |
| mode 2, physics + bone position | dynamic body. The bone gets COPY_ROTATION: rotation from the body, position from its parent chain. The body is not pulled back to the bone; saba does the same (code). | confirmed: 91 bodies, plus 2 with no bone |
| bodies with no bone | 8 breast bodies, simulated; they act only through joints | confirmed |
| additional damping | off. Blender never sets `m_additionalDamping`; saba sets it on (code). | code |

### Collision groups

- **MMD's rule:** a pair doesn't collide if either body's mask excludes the other's group. In this model that covers 312,948 pairs.
- **What mmd_tools does:** every body goes in Blender collision collection 0, so every pair collides unless a constraint disables it:
  - each joint disables its own pair (1,374 pairs);
  - one GENERIC "ncc" constraint per masked pair closer at rest than 1.5 × the mean of the two bodies' bounding-box diagonals (29,534 pairs).
- **What that leaves:** the other **282,040 masked pairs can collide in Blender**, and 5,132 of them are within 1 unit of each other at rest. No pair that MMD lets collide is disabled. (confirmed)

### Joints (all 1,395 are 6-DOF springs)

| item | what Bullet gets in Blender | status |
|---|---|---|
| constraint type | primary: SPRING1 = `btGeneric6DofSpringConstraint`, the only spring 6-DOF constraint in Bullet 2.75 (the 2.75 sources have no Spring2). mmd_tools leaves Blender's default, SPRING2 = `btGeneric6DofSpring2Constraint`; that is the `spring2` variant. | confirmed; code (2.75) |
| frames | joint at its PMX position and rotation (Ry·Rx·Rz). The frames in A and B are fixed from the transforms at the start frame. | confirmed: within 1.8e-5 and 2.1e-5 rad |
| linear limits | MMD (x, y, z) min/max become Blender (x, z, y), unchanged. min > max (6 joints) stays min > max, which Bullet treats as a free axis. | confirmed: exact |
| angular limits | Blender lower = −max and upper = −min, on axes (x, z, y): the mirror image that comes with the axis swap. min > max (35 joints, all three axes) stays a free axis. | confirmed: exact |
| springs | stiffness copied to (x, z, y); all six axes enabled. A zero-stiffness Spring1 spring applies no impulse, so this equals enabling only the nonzero ones, as saba and babylon-mmd do. | confirmed |
| spring damping and equilibrium | primary: Blender damping 0, which Blender passes to Bullet as 1 − d = 1.0, the `btGeneric6DofSpringConstraint` default that saba and babylon-mmd leave alone (code). The equilibrium is the pose at the start frame (`setEquilibriumPoint`). | confirmed |
| joint limit stiffness | Bullet 3.07 corrects a violated limit with ERP 0.2 for both angular (`m_stopERP`) and linear limits. Bullet 2.75 uses 0.5, and babylon-mmd sets 0.475 by hand. Blender exposes no setting for it. | code |
| Euler order of the joint rotation | Ry·Rx·Rz, as for bodies (mmd_tools; babylon-mmd too). saba uses Rz·Ry·Rx for joints. The two orders differ by more than 5° on 374 joints (max 18°). | assumed |

### World

| setting | Blender default | mmd_tools leaves | MMD, as far as known | primary | status |
|---|---|---|---|---|---|
| gravity | 9.81 | 9.81 | 98 (9.8 × 10) in babylon-mmd ("the MMD program is set this way"), three.js and saba; mmd_tools has the same line commented out | (0, −98, 0) MMD = (0, 0, −98) Blender | assumed |
| Bullet step | 1/300 s (10 substeps per 30 fps frame) | unchanged | unknown; babylon-mmd 1/60, saba 1/120 | 1/120 s (4 substeps) | assumed, see below |
| solver iterations | 10 | 10 | Bullet's default 10; the MMD-like engines leave it | 10 | assumed |
| split impulse | off | off | off (Bullet 2.75 default) | off | confirmed / code |
| time scale | 1 | 1 | – | 1 | confirmed |
| frame rate | – | 30 | 30 | 30 | confirmed |
| cache | frames 1–250 | | | frames 1 to length + 1, in memory | confirmed |

**Why 120 Hz.** MMD's step is not documented. I chose 120 Hz over 60 Hz for two reasons:

- **Limit stiffness.** Blender's limits are 2.5 times softer than Bullet 2.75's (ERP 0.2 vs 0.5). At 60 Hz they don't hold: when m0_settle ends, 219 joints sit more than 5° outside their angular limits and 150 sit more than 0.1 units outside their linear limits, and the hair hangs 4.2 units below rest. Doubling the step rate roughly makes up for the softer ERP: with ERP 0.2 at 120 Hz, a violated limit is corrected at about the same rate per second as with ERP 0.5 at 60 Hz. At 120 Hz the counts drop to 56 joints and 2 joints. 120 Hz is also saba's rate.
- **Damping above 1.** For bodies with damping ≥ 1, Bullet 3.07's damping order lets gravity through at g·dt per step, and halving dt halves that (see the departures below).

The `hz60` variant (babylon-mmd's step) and `hz300` (Blender's default) bracket the choice.

### How Blender steps (rigidbody.cc; code)

- **The world.** A `btDiscreteDynamicsWorld` with a `btDbvtBroadphase` and a sequential-impulse solver.
- **When it steps.** Only when the new frame is exactly one after the last simulated frame. Each frame then calls `stepSimulation(dt, 0, dt)` once per substep.
- **Follow-bone bodies.** Before each substep, every kinematic body is placed partway between its transforms at the previous and the current frame: position by linear interpolation, rotation by `interp_qt_qtqt` (slerp). So follow-bone bodies move smoothly within a frame, along a straight chord between whole frames. At the 3° per frame of `m2_turn` the chord stays within 4e-4 × radius of the arc.
- **The start.** Nothing is stepped at the start frame. The world is rebuilt when the scene goes from frame 1 to frame 2 with an outdated cache: bodies at their current placement, zero velocity. The first step therefore simulates motion frame 0 → 1.

## What was verified (numbers from `python -I verify_physics.py`)

- **Set-up.** Every item marked confirmed above was checked in the built scene and in every run.
- **Files.** 255 dumps, each with 1,067 lines in PMX order. All values are finite, and each dump equals the per-frame trace at its frame.
- **Start state.** Frame 0 with physics equals frame 0 without it to 2.7e-6, in every motion and variant. No-physics frame 0 equals `ref\p0_rest` to 5e-8.
- **Bones physics doesn't drive.** These are the 127 bones that neither carry a simulated body nor hang below one; they include the bones that carry follow-bone bodies. They equal no-physics exactly (difference 0) at every frame of every motion and variant.
- **Motion keys.** At whole frames, the keyed bones' Blender rotations and locations equal the motion file's values to 1.9e-7 rad. At half frames they equal slerp/lerp to 3.6e-7 rad, so the rotation path follows the shortest arc.
- **Nothing flies off.** The largest bone displacement from no-physics at any frame of any motion is 11.3 units (primary). It is the long ribbon's tip during `m2_turn`. No body coordinate exceeds 21.6 in magnitude; the model is about 20 units tall.
- **Determinism.**
  - A second build is byte-identical for all 51 primary files. It used a new rig build and new processes.
  - Building the rig inside the run's own process, instead of loading the saved one, gives identical files.
  - Baking with `ptcache.bake` before anything is read, then reading every frame from the bake, gives identical files. Stepping frame by frame therefore equals a bake.
- **Not reproducible: a second pass in the same process.** Going back to the start frame, resetting the cache and simulating again inside one Blender process does not repeat the first pass. Both passes start from bit-identical bones and bodies at frame 0. They differ by 1.1e-4 after the first frame, and the difference grows to 0.10 units by frame 29. A bake made after a first pass in the same process differed the same way (0.12 units, measured once with an earlier version of the check). I did not find which state survives into the second pass. Every reference run is a first pass in a fresh process. This growth is also a direct measure of how quickly small differences grow in these chains.

## What the reference shows (primary)

The family tables, tip trajectories, speeds and joint-limit statistics are in `work_physics\verify_output.txt`. Families go by bone name: Hair, Skirt, Tape (ribbon), Wings (head wings), Sleeve, BowTie, Earrings, 胸 (chest). The probe "tips" are the ends of the longest physics chain in each family:

- ribbon: `Ctr_Tape_03_end`, 26 physics bones;
- hair: `Ctr_B_HairC_07·6`, 42;
- skirt: `Ctr_R_SkirtC_04·6补_end`, 31;
- wings: `Ctr_L_Wings_01_end`, 25.

Offsets below are tip minus no-physics, in units. The model faces −Z.

- **m0_settle** (rest for 150 frames)
  - **Drop.** Hair and skirt drop fast. Largest bone displacement: 0.7/0.6 at frame 3, 2.2/2.4 at frame 15.
  - **Settle times** (tip stays within 0.05 of its frame-150 position): bow tie, sleeve and earrings frame 1; chest 4; wings 15; hair 25; ribbon 55; skirt 107.
  - **Final tip offsets:**
    - hair: −0.90 in y;
    - ribbon: −1.19 in y and −2.32 in z (swings down and in towards the body);
    - skirt: −1.16 in y and −2.27 in z;
    - wings: −0.39 in y;
    - chest: +0.19 in y, because the PMX puts the breast joints' rest pose outside their linear limits, so the breasts spring up.
  - **End speeds.** The fastest bone in each family at frames 149–150: hair 0.38, skirt 0.29, ribbon 0.013 units/s; wings, bow tie and chest 0. The fastest simulated body moves at 0.37 units/s.
  - **Still moving.** Some hair and skirt bodies keep a slow jitter of about 0.3 units/s. No probe tip moves more than 0.03 between frames 90 and 150.
- **m1_shift** (センター +3 X over frames 30–36, 18 units/s)
  - **Lag.** Mean x lag at frame 36, as the body moves +x: hair −2.1, ribbon −2.4, wings −1.3, skirt −1.3.
  - **Recovery.** Family mean change below 0.1 by frame 52 for the skirt and hair, by frame 60 for the wings.
  - **The ribbon overshoots.** Its tip swings up 7.2 units at frame 52 (displacement 11.0) and is back near its hanging position by frame 90. It then rests 0.4 (mean) from where it hung before the shift.
- **m2_turn** (全ての親 0 → 45° → 90° about Y over frames 30–60)
  - **The whip.** The ribbon tip trails out to 10.3 units at frame 60; the hair tip moves 2.1 sideways.
  - **Settle.** By frame 75 for the hair, skirt and wings; by frame 120 for the ribbon. The hanging offsets end turned with the body, so they don't return to their frame-30 values.
- **m3_crouch** (センター down 3 and back 0.4, 上半身 tilted 15° about X, over frames 30–50; held; back by frame 130)
  - **Going down.** Parts float up relative to the body: ribbon tip +4.4, wings tip +2.5 and hair tip +0.5 in y at frame 50.
  - **Standing up.** They lag below: hair tip −2.0, ribbon −2.0 and wings −1.3 in y at frames 120–130.
  - **Settle.** Hair, skirt and wings by frame 150. The ribbon is still 0.34 (mean) off at frame 150 and 0.18 at frame 180.
- **m4_headshake** (頭 ±30° Y over frames 30–62)
  - **Swing.** The hair tip swings from −0.9 to +2.1 in x, and the head wings ±1.5–2.0 in z, in step with the shake.
  - **Barely affected.** Earrings move at most 0.07. The skirt moves 0.04 (mean), and the sleeves, bow tie and chest don't respond.
  - **Settle.** Hair and wings by frame 80 (mean change 0.04 or less).

## How much to trust it

- **Trust most:** which parts respond to which motion, the direction of lag and overshoot, and the order in which families settle. These are the same in every variant.
- **Trust in order of magnitude only:** how far parts hang, and swing amplitudes. Between the step-rate variants, the hanging distance of the hair tip ranges from 4.2 units below rest (60 Hz) through 0.9 below (120 Hz) to 0.8 above (300 Hz) at the end of m0_settle. My guess, not checked, is that at 300 Hz the stiffer limits force the 157 joints whose rest pose lies outside their angular range back inside it, which lifts the hair tip. The largest family differences from primary at frame 150:

  | variant | hair | ribbon | skirt | wings |
  |---|---|---|---|---|
  | hz60 | 3.7 | 2.7 | 1.9 | 0.5 |
  | hz300 | 3.2 | 2.1 | 1.0 | 0.4 |
  | spring2 | 0.6 | 0.06 | 0.3 | 0 |

  Spring2 changes the chest and the "other" family by 0.14 and 0.35.
- **Trust least:**
  - **The long ribbons.** 41 of their 43 dynamic bodies have linear and angular damping ≥ 1, and masses go down to 8.8e-11. Their behaviour depends most on Bullet's version (see the departures). Their joints are among the most violated: up to 56° outside their limits in `m3_crouch`.
  - **Single-bone positions in swinging chains.** A 1e-4 difference grows to 0.1 units within 30 frames, so compare families and tips, not individual bones, to better than about 0.1.
- **Joint limits are soft in every variant.** In primary, at the end of each motion, 2 joints sit more than 0.1 units outside their linear limits and 56–60 joints sit more than 5° outside their angular limits. Worst angular excess during a motion, by family: hair 56°, ribbon 56°, skirt 27°, wings 22°. For comparison, at the same moments hz60 has 148–160 and 211–236 such joints, and hz300 has 0 and 8–10.
- **At rest, already outside the limits.** At frame 0, 4 joints sit outside their linear limits (up to 0.32 units, the breast joints) and 157 outside their angular limits (up to 4.2°), as the PMX defines them.

## Departures from MMD and their likely effect

1. **Bullet 3.07, not 2.75.** That MMD uses 2.75 is assumed: the only source is a comment in mmd_tools. The differences below were read in the 2.75 and 3.07 sources.
   - **Joint limits are softer in Blender:** ERP 0.2 vs 0.5. Chains stretch past their limits, and the effect shrinks as the step rate rises. Likely effect: parts hang lower and swing wider than in MMD at the same step rate.
   - **Damping order.**
     - Bullet 2.75 adds gravity first and then damps, so a body with damping ≥ 1 never feels gravity; it moves only when its joints pull it.
     - Bullet 3.07 damps first and adds gravity in the solver, so such a body still falls at g·dt per step: 0.8 units/s at 120 Hz.
     - This affects the ribbons (41 bodies, linear and angular ≥ 1) and the head wings (46 bodies with linear damping ≥ 1).
     - Likely effect: those parts sag and drift under gravity here, and would hang where their joints put them in MMD.
   - **Smaller differences.** Bullet 3.07 adds an implicit gyroscopic term (on by default) and the frame-offset formulation of the 6-DOF constraint. These are probably minor next to the two above. Contact error correction is 0.2 in both versions when split impulse is off.
2. **The step rate is unknown.** This is the largest effect. See "How much to trust it".
3. **Spring1's spring drive depends on the step rate.** Bullet's spring motor has a target velocity of fps × damping / iterations × k × x and an impulse bound of |k x| / fps. The same PMX springs therefore act differently at different step rates, in every Bullet version.
4. **Collision masks are approximated.** 282,040 masked pairs can collide here (5,132 within 1 unit at rest). Likely effect: hair strands, skirt panels and ribbons may push on each other where MMD lets them pass through. I did not measure how many of those contacts actually happen.
5. **Margin 1e-6 instead of 0.04.** Boxes have sharp corners instead of 0.04-rounded ones. Likely effect: negligible at these body sizes (0.1 to 2 units).
6. **No additional damping.** saba turns on Bullet's extra damping of slow bodies; Blender can't. Likely effect: slower final settling and the residual jitter of about 0.3 units/s seen at the end of m0_settle.
7. **Mode 2.** It is implemented as COPY_ROTATION, as saba does. babylon-mmd follows a published analysis of MMD and switches a mode-2 body to mode 1 when its joint partner's bone is the parent of its bone. That rule would change 36 of the 93 mode-2 bodies here. Likely effect: small, at most the joint stretch at those bones.
8. **Joint angles are decomposed in Blender's axes.**
   - **The mismatch.** Bullet splits a joint's relative rotation into X, Y, Z Euler angles in the joint's frame. Through the axis swap, Blender's X, Y, Z are MMD's X, Z, Y with mirrored signs. mmd_tools' limit mapping is therefore exact for rotation about one axis but not for combined rotations.
   - **Gimbal lock.** The axis where the decomposition locks moves from MMD's Y axis to its Z axis.
   - **Measured.** In the primary runs this changes a joint angle by up to 25.7° and a limit's excess by up to 10.5°. The excess differs by more than 1° in 1,001 of 71,145 joint-samples.
   - That MMD decomposes in its own axes is assumed: babylon-mmd feeds Bullet in MMD's axes.
9. **Joint Euler order Ry·Rx·Rz.** Assumed; saba's order would turn 374 joint frames by 5–18°.
10. **Gravity 98.** Assumed, following the MMD-like engines.
11. **Start of simulation.** Blender builds the world at the rest pose with zero velocities and steps from motion frame 0. How MMD starts physics at playback (for example a warm-up) is unknown.
12. **The skeleton caveats above still apply.** IK uses Blender's solver and fractional inherits use Euler scaling. Only `m3_crouch` drives IK legs, and the bodies on the legs follow the bones.

## Not verified

- **Nothing was compared with MMD itself.** Every statement about MMD comes from mmd_tools' comments and three open reimplementations, not from MMD.
- **No source citation for:** MMD's Bullet version, step rate, iteration count, gravity, joint Euler order, and its handling of damping above 1 and of mode 2.
- **Kinematic sub-step interpolation** was read in the source, not measured.
- **Contacts:** whether collisions between masked pairs actually happen during these motions was not checked.
- **The cause of the in-process second-pass difference** is unknown (see "What was verified").
- **The hz300 hair lift** is explained only by inference.

## Files (physics reference)

- `build_physics_ref.py`: driver. It builds the rig once, then runs one Blender per motion and variant, several at a time.
- `physics_blender.py`: runs inside Blender. It builds the rig, imports the VMD, applies the variants, steps the frames, writes the dumps and runs the set-up checks. It also has the `--fresh`, `--restart` and `--bake-first` check modes.
- `verify_physics.py`: every check and statistic in this section.
- `pmxphys.py`: an independent reader for the PMX rigid-body and joint sections. It builds on `pmxread.py`.
- `ref_physics\`, `ref_nophysics\`, `ref_physics_variants\<variant>\`: the dumps.
- `work_physics\`, which contains:
  - the saved rig `rig_built.blend` and its `rig_setup.json` and `rig_joints.json`;
  - per-variant VMDs, diagnostics and traces;
  - the second build (`run2\`) and the check runs (`checks\`);
  - `verify_output.txt` and `summary.json`.
