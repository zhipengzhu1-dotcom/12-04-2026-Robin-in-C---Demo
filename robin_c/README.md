# robin_c: the Robin (知更鸟) MMD model folder as C

This folder holds the MikuMikuDance model folder `..\知更鸟\` (4 PMX models and 12 textures) as
C source. It also holds the C tooling that produced that source and checks it:

- a typed C schema for PMX 2.0 models, with a reader (PMX bytes to structs) and a writer
  (structs to PMX bytes),
- a generator (`pmxgen`) that reads the model folder and writes the C data,
- the generated data: each model as `const` typed structs, each texture as its encoded file bytes
  plus a typed record,
- a verifier (`pmx_verify`) that links only the generated data. It serialises every model with the
  writer, writes all 16 files, and compares each with the original byte for byte.

Everything is C, plus one build script. There are no third-party libraries.


## Layout

```
robin_c\
  build.bat                 one command: build, run the refusal tests, generate, compile, verify
  package.bat               the package to share: Robin.exe, README.txt, NOTICES.txt, zipped
  package\                  its icon, version resource and text files
  README.md
  include\
    pmx.h                   the PMX 2.0 schema (typed structs and enums) and the reader/writer/patch API
    pmx_assets.h            texture records, the catalog of a model folder, PNG/BMP header probe
    pmx_fs.h                file access with UTF-8 paths (wide Windows APIs), UTF-8 argv for tools
  src\                      the reusable library (build\pmx.lib)
    pmx_internal.h          helpers shared by the library sources
    pmx_read.c              PMX bytes -> PmxModel, bounds-checked, refuses anything unsupported
    pmx_write.c             PmxModel -> PMX bytes, field by field, little-endian, range-checked
    pmx_patch.c             variant models as patches: diff by serialised record, apply
    pmx_util.c              errors, byte buffer, allocation arena, strict UTF-16LE <-> UTF-8
    pmx_image.c             width/height/bit depth from PNG and BMP headers
    pmx_fs.c                read/write/list files with UTF-8 paths (_wfopen, FindFirstFileW, ...)
  tools\
    pmxgen.c                the generator: model folder -> generated\*.c
    pmx_verify.c            the round-trip verifier (links the generated data)
    pmx_reject_test.c       refusal tests and round trips of features the real files do not use
    default_paths.h         default input folder (..\知更鸟, escaped) and output folders
  generated\                written by pmxgen (pure ASCII, about 95 MB)
    robin_data.h            extern declarations of everything below
    robin_catalog.c         the catalog: every file of the model folder and the object holding it
    robin_body.c            知更鸟.pmx: header, indices, texture paths, materials, bones, morphs, frames, rigid bodies, joints
    robin_body_vertices.c   知更鸟.pmx: the 40,412 vertices
    robin_body_nocollide.c  知更鸟胸部与手部无碰撞.pmx: robin_body plus 9 replacement records
    robin_wings.c, robin_wings_vertices.c            知更鸟_翅膀.pmx
    robin_microphone.c, robin_microphone_vertices.c  知更鸟_麦克风.pmx
    robin_tex_*.c           the 12 textures: bytes plus a PmxTextureFile record each
    robin_sources.rsp       the list of generated .c files, used by build.bat
  build\                    created by build.bat (objects, executables, out\ with the 16 rebuilt files)
```

## Build and verify

You need Visual Studio 2022 (MSVC, x64). Nothing else. From a command prompt:

```
build.bat
```

From Git Bash: `cmd.exe //c "C:\\...\\robin_c\\build.bat"`. If `cl` is not on PATH, the script
finds and calls `vcvars64.bat`. It then runs five steps:

1. Compiles the library (`src\` to `build\pmx.lib`), `pmxgen` and `pmx_reject_test`.
2. Runs the refusal tests (see below), including four model folders that `pmxgen` must refuse.
3. Runs `pmxgen`. It reads `..\知更鸟\` and rewrites `generated\`.
4. Compiles the generated data and `pmx_verify`.
5. Runs `pmx_verify`. It writes the 16 files to `build\out\`, compares each with the original,
   prints PASS/FAIL per file and exits non-zero on any failure.

`build.bat` exits 0 only if every step and check passes. Its last line before `done` must say
`16 of 16 files identical to the originals`. `build.bat nogen` skips step 3 and
compiles `generated\` as it is. `build.bat clean` deletes `build\`. A full run takes about
6 seconds here: step 3 takes 1.4 s, and compiling the 95 MB of generated C takes about 3 s with `/MP`.

All C is compiled as C (`/TC /std:c11`) at `/W4` with `_CRT_SECURE_NO_WARNINGS`, and builds with
no warnings. The tools take `--input`, `--output` (and `pmxgen` takes `--name`). Their defaults
are relative to `robin_c\`, which is where `build.bat` runs them.

### The viewer, the tests and the checks: `build_view.bat`

`build_view.bat` builds the rest (the core library, the viewer, the headless tools and the tests)
into `build\view\` and runs the tests. It needs `generated\`. A fresh checkout or worktree has
neither `generated\` nor `build\`; there it runs `build.bat` first by itself, so any of the
commands below works straight away. From Git Bash, with `W` the tree:

```
cmd.exe //c "$(cygpath -w "$W/robin_c/build_view.bat")" quick actions > quick.log 2>&1
```

The logs are long: send them to a file and read the tail.

| Command | What it does | Time here |
|---|---|---|
| `build_view.bat quick NAME... [options]` | the short loop: rebuilds what Robin alive runs on, runs the named tests of `rv_alivetest` | about 3 s plus the tests |
| `build_view.bat` | compiles everything from scratch, then runs every headless self-test | about 2.5 min |
| `build_view.bat check` | the full check: the same, then every check (needs `ffmpeg` on PATH) | about 7 min |
| `build_view.bat clean` | deletes `build\view\` | |

**The short loop.** `build_view.bat quick NAME...` recompiles the PMX library (`src\`) and the
core library (`core\`), links `rv_alivetest.exe`, `rv_alivedump.exe` and `robin_view.exe`, and
runs `rv_alivetest` with every argument after `quick`. The exit code is the tests': 0 when
everything that ran passed. The generated data is compiled once, by the first build of the tree,
and reused after that (it changes only when the model or `pmxgen` does; a full build compiles it
again). The other programs in `build\view\` (`rv_posedump`, `rv_motiondump`, `rv_phystest` and the
other tests) stay as the last full build left them. With no name, `quick` lists the tests and
exits 1.

`rv_alivetest --list` prints the tests by name, in the order a full run takes them:

| Name | Covers | Time here |
|---|---|---|
| `layer0` | random streams, springs, minimum-jerk moves, easing, smooth noise | 0.04 s |
| `tables` | support hull, expression tables, action names, `--act` refusals | 0.04 s |
| `actions` | every action once on the whole rig without physics: feet, balance, joint ranges, flight, arm speeds | 0.8 s |
| `director` | the director for `--seconds T` (60) without physics: blinks, breaths, time per step | 1.0 s |
| `determinism` | the same seed twice gives the same poses bit for bit; another seed differs | 0.6 s |
| `physics` | `--phys-seeds N` (3) runs of `--phys-seconds T` (120) with the live physics rig: every action, then the director; contact and stretch limits; the ribbon behind her after turns | about 2 min |
| `ribbon` | `--ribbon-seeds N` (3) runs of `--ribbon-seconds T` (120) from bust height with the director: the ribbon hangs behind her 4 s after every turn, hop, jump and look-back | about 1.5 min |
| `held` | every pose of the hand-pose table held in each hand with the live physics rig: crossings of forearm and hand with her clothes, face and ornaments (and for the cheek, her hair), counted as `robin_oracle\judge_hands.py` counts them, under 10 per sample | about 40 s |

`rv_alivetest NAME...` runs only the named tests, in the table's order, each once. An unknown name
runs nothing, lists the tests and exits 1. With no name every test runs: that is what
`build_view.bat` and the full check do. With names the last line says how many ran, as in
`alivetest: all passed (1 of 8 tests)`.

The physics test is the slow one. In the short loop it can be shortened, for example
`build_view.bat quick physics --phys-seeds 1 --phys-seconds 60` (about 25 s; under 60 s of
simulation some actions are never reached and fail for want of samples). Its limits are set over
three seeds, so a single seed can fail a contact share that three seeds meet: treat a short run as
a smoke test and the full check's run as the verdict.

A new test is a function `static void test_x(const Opts *o)` in `tests\rv_alivetest.c` and a row
in its table `tests`. The full run and `--list` pick it up from that row; nothing else needs to
change.

**The full check** runs every test and every check: the headless self-tests (textures, core,
poses, physics, all of `rv_alivetest`), then the screenshots, capture determinism, window runs,
the pose and motion dumps, the physics tests on the full rig, frame sequences, and 120 s of
`rv_alivedump` with physics. It passes when the exit code is 0 and the log has no `FAIL` line.

**When to use each.** While you change the motion system (`core\rv_alive*`, `core\rv_contact*`,
`core\rv_rigmod*`) and its tests, use `quick` with the tests you are working on, as often as you
like; it is also the quickest way to get a fresh `rv_alivedump.exe` and `robin_view.exe` for dumps
and frames. Run the full check, `build_view.bat check`, before you call a change done (after
merging the integration branch into yours), and as soon as you touch anything outside the motion
system: the PMX library, the generated data, the physics, the skeleton, the renderer, the other
tools or the batch files. Only the full check runs the physics test at its defaults, makes the
pose and motion dumps, takes the screenshots and frames, and runs `rv_alivedump`.

### The package to share: `package.bat`

`package.bat` runs `build_view.bat` (the full build and its self-tests), then makes
`build\dist\Robin\` and the same folder zipped, `build\dist\Robin-win64.zip`. `package.bat nocheck`
skips the build and packages what `build\view\` holds, quick or full. The folder holds:

- `Robin.exe`: `robin_view.exe` linked again as a GUI program (`/SUBSYSTEM:WINDOWS`), with the icon
  and version information of `package\Robin.rc` (`package\robin.ico` is her face, rendered by
  `robin_view`). It needs only Windows' own DLLs: the C runtime is linked statically.
- `README.txt` and `NOTICES.txt`, copied from `package\` and the repository root (UTF-8 with a BOM
  and CRLF, for Notepad):
  what she is and how to start her in English and Chinese, and the model's terms and the Bullet
  licence.

What the window does for someone who double-clicks it, in `robin_view.exe` as much as `Robin.exe`:

- The title is `Robin 知更鸟 · F1: controls / 操作说明`, and F1 shows the controls in a message box
  in English and Chinese.
- The window is 4:3 and fitted to the screen's work area (`--size` or `--frames` gives a fixed
  size), so it is never taller than a small laptop screen.
- `--gpu-budget MS` (default 8): every 20 frames the GPU time per frame is averaged, and while it is
  over the budget the supersampling steps down (3 to 2 to 1), so a slow GPU keeps her moving
  smoothly. `--ssaa` or `--frames` turns this off unless `--gpu-budget` is given.
- P names the saved screenshot in the title bar for 3 s.
- Started from Explorer, `Robin.exe` has no console, so its errors also go to a message box. Started
  from a terminal, it attaches to the terminal's console and prints there.
- The exports `NvOptimusEnablement` and `AmdPowerXpressRequestHighPerformance` ask laptops with two
  GPUs for the discrete one.

## What is verified, and how

- **Round trip of all 16 files (`pmx_verify`).** For each model, the verifier takes the compiled-in
  `PmxModel` and serialises it with `pmx_write`. For the variant, it first runs `pmx_patch_apply`
  on its base. For each texture, it takes the compiled-in byte array. It writes each file to
  `build\out\`, reads it back from disk and compares it with the original in `..\知更鸟\`. The
  originals are read only for that comparison: run with `--input` set to a folder that does not
  exist, it still writes all 16 files, and they are still identical. It also checks that every
  file in the model folder appears in the catalog.
- **Before emitting anything, `pmxgen` checks:**
  - That `pmx_read` then `pmx_write` reproduces each `.pmx` exactly.
  - That the variant, rebuilt from its patch, reproduces its file exactly.
  - That every emitted float literal parses back to the same 32-bit pattern, both with `strtof`
    and with `strtod` followed by rounding to float. So it does not matter which way a compiler
    parses the literal.
  - That every string survives UTF-16LE to UTF-8 to UTF-16LE unchanged. The reader does this
    check for every string it loads.

  If any of these fails, `pmxgen` stops and writes nothing.
- **Patch self-test (`pmx_verify`).** It changes one record in each of the nine sections of a copy
  of `robin_body`, and the header too. Then it checks that `pmx_patch_diff` finds exactly those
  records and that `pmx_patch_apply` rebuilds the same bytes. The real variant only differs in
  bones and rigid bodies, so this test is the only coverage of the other sections' patch paths.
- **Refusal tests (`pmx_reject_test`, plus four `pmxgen` runs in `build.bat`).**
  - The reader must refuse: PMX 2.1, UTF-8 text, a globals count other than 8, SDEF, QDEF, an
    unknown deform type, bone and material morphs, joint type 1, bytes after the joints (soft
    bodies), a truncated file, a lone UTF-16 surrogate, and a bad magic number.
  - The writer must refuse: PMX 2.1, UTF-8 text, index size 3, 5 extra UV sets, SDEF, an index
    too large for its width, invalid UTF-8, a UTF-8-encoded surrogate, a bone morph, and joint
    type 1.
  - `pmxgen` must refuse a NaN float, an infinite float, an SDEF vertex, and a file that is
    neither PMX nor PNG/BMP.

  Each refusal must come with a message that names the problem.
- **Synthetic round trips (`pmx_reject_test`).** These cover features that none of the four files
  use: vertex/bone/morph/rigid-body index sizes 1 and 4 (the files use 2, and 1 for the
  microphone's bones and rigid bodies), 0, 2 and 4 additional UV sets (the files use 1 and 3), a
  shared toon, and bones with an external parent, inherited translation, or the inherit-local or
  after-physics flags. In each case write, read, write must give the same bytes and fields.
- **Determinism.** Running `pmxgen` twice gives byte-identical `generated\` files. Files are
  processed in bytewise path order, and nothing in the output depends on time or on absolute
  paths. This was checked by hand (sha256 of all 22 files before and after a re-run); the build
  does not check it.
- **ASCII.** Every source file, generated or not, is pure ASCII. Only this README contains
  non-ASCII text.

## How the data is expressed

**Models are typed, never raw bytes.** Every value sits in a named field of a struct from
`pmx.h`, and the bytes of a `.pmx` exist only after `pmx_write` has serialised those fields. The
only `unsigned char` arrays in `generated\` are the texture files.

- A vertex is a `PmxVertex`. Only the bone and weight slots its deform type stores are written:

  ```c
  /* 1 */ {.position = {0.17095166f, 17.0517f, -0.7555218f}, .normal = {0.4037987f, -0.29117644f, -0.8672732f}, .uv = {0.5687145f, 0.53538865f}, .additional_uv = {{-1e-08f, 1.0f, 0.0f, 0.0f}, {0.51472926f, 0.18246758f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}}, .deform = PMX_DEFORM_BDEF4, .bone = {16, 130, 131, 0}, .weight = {0.7146473f, 0.28237757f, 0.0029751f, 0.0f}, .edge_scale = 1.0f},
  ```

- A bone is a `PmxBone`. The optional fields (tail bone or tail offset, inherit, fixed axis, local
  axes, external parent, IK) are written only when its `flags` say the file stores them. Flags are
  written as OR'd enum names, and IK links get their own `PmxIkLink` array.
- Morphs (`PmxMorph` with a `PmxVertexMorphOffset` array), display frames (`PmxDisplayFrame` with
  `PmxDisplayItem`s), rigid bodies (`PmxRigidBody`), joints (`PmxJoint`) and materials
  (`PmxMaterial`) all follow the same pattern. Enum fields use their names, for example
  `PMX_SHAPE_SPHERE` or `PMX_PHYSICS_DYNAMIC`.
- **Floats** are the shortest decimal literal that reproduces the exact bit pattern. For example,
  `0.1f` rather than `0.100000001f`, and `100.0f` rather than `1e+02f`. Negative zero stays
  `-0.0f`. The main model's vertex data keeps all 2,126 of its negative zeros, and the generator
  reports the count. NaN and infinity have no decimal literal, so `pmxgen` refuses them with a
  message rather than emit something different. None of these files contain any.
- **Strings** are UTF-8 C strings. Non-ASCII bytes are written as 3-digit octal escapes. `?` is
  escaped, so no trigraph can form. A literal is split after an escape that is followed by a digit,
  as in `"\267" "2"`. The split is not needed for correctness, but it silences MSVC's C4125. Long
  texts such as the comment are split at their `\r\n`.
- **Textures** keep their encoded bytes verbatim, so a PNG stays PNG-compressed. A `PmxTextureFile`
  record next to the bytes gives the relative path, byte length, format, width, height and bits
  per pixel, parsed from the file header.
- **ASCII names.** A table in `pmxgen.c` gives ASCII names to these files: `robin_body`,
  `robin_body_nocollide`, `robin_wings`, `robin_microphone`, `robin_tex_face_png` and so on. The
  original Chinese file names are kept as UTF-8 strings in the catalog (`.path`). A file not in
  the table gets a name made from the ASCII characters of its path.

### The no-collision variant shares the main body's data

`知更鸟胸部与手部无碰撞.pmx` is the same size as `知更鸟.pmx` and differs in 28 bytes. `pmxgen`
compares every record of the two models by its serialised bytes. Nine records differ: the local
axes of bones 23, 26, 37, 851, 852, 928 and 933, and the collision mask of rigid bodies 955 and
961 (`0x6000` in the body, `0x0000` in the variant).

So `generated\robin_body_nocollide.c` (7 KB) is a `PmxModelPatch`: a pointer to `robin_body`
plus those nine full replacement records (`PmxRecordPatch`, a section, an index and a typed
record). It holds no vertices, indices, morphs or joints. `pmx_patch_apply()` builds the full model
at run time. Only the two patched arrays (bones and rigid bodies) are copied and updated. Every
other array, including the 40,412 vertices, points at `robin_body`'s data.

A model becomes a patch automatically when its record counts and header globals match an
earlier model and at most 10% of its records differ.

## Using it from C

```c
#include "robin_data.h"   /* generated\ ; also include\ */

/* compiled-in data: a const model, ready to use */
const PmxModel *body = &robin_body;
printf("%d vertices, first bone %s\n", body->vertex_count, body->bones[0].name);

/* the variant: build it from its patch, use it, free it */
PmxModel nocollide; PmxError err;
if (pmx_patch_apply(&robin_body_nocollide, &nocollide, &err) == 0) { /* ... */ pmx_model_free(&nocollide); }

/* or load any PMX 2.0 file at run time with the same structs */
unsigned char *bytes; size_t size; PmxModel m;
if (pmx_fs_read_file("model.pmx", &bytes, &size, &err) == 0 && pmx_read(bytes, size, &m, &err) == 0) {
    /* ... */ pmx_model_free(&m);
}
```

Link with `build\pmx.lib`, plus the generated objects if you use the compiled-in data.

## Physics (rigid bodies and joints of the body)

`core\` simulates the rigid bodies and joints of `robin_body` (973 bodies: 10 spheres, 442 boxes,
521 capsules; 45 follow their bones, 835 are dynamic, 93 dynamic and bone-aligned; 1,395 spring
6DOF joints) the way MikuMikuDance drives Bullet 2.75. It has no window or GL dependency, and it is
built by `build_view.bat`. The wings and the microphone have rigid bodies of their own, but these
are not created: the wings follow the body rigidly through shared bones, and the microphone stands
free. `rv_physrig_init` builds the physics for any one rig model, but every program calls it for
the body only.

```
core\rv_phys.h, rv_phys.c          the world: bodies, spring 6DOF joints, sequential-impulse solver, step
core\rv_phys_collide.c             AABBs, broadphase with group/mask filter, every shape pair, manifolds
core\rv_phys_int.h                 shared helpers and scratch buffers
core\rv_physrig.h, rv_physrig.c    a PMX model's bodies and joints, kept in step with its skeleton
core\rv_motion.h, rv_motion.c      the motion text format of ..\robin_oracle\MOTION_FORMAT.md
core\rv_sim.h, rv_sim.c            fixed 1/120 s steps: pose at the step's time, then step the physics
app\rv_motiondump.c                rv_motiondump.exe: run a motion with physics, dump bones at its samples
tests\rv_phystest.c                known-answer tests, whole-rig runs, determinism, timing
```

**Programs.**

- `rv_motiondump --motion FILE --out-dir DIR [--model body|wings|microphone] [--no-physics]`
  writes `DIR\<motion>.f<frame>.bones.txt` for every `sample` line.
- `rv_posedump` simulates when the dumped rig's main model is the body: it resets the bodies in
  the pose, then simulates `--seconds T` (default 0) holding the pose. `--no-physics` gives the
  dumps from before physics existed, byte for byte.
- `robin_view` simulates by default; `--no-physics` turns that off. `--motion FILE` plays a
  motion. `--capture-seq DIR --seconds T [--fps F]` (with `--alive`, `--motion`, `--demo` or `--pose`) writes
  frames `DIR\frame_NNNNN.png` for times `i / F`, i = 0..round(T F).
- `rv_phystest [--stage a|b] [--motions DIR] [--rig quick|full|none]` runs the tests in two stages:
  (a) bodies, joints, solver and bone sync with collision detection off; (b) collisions and
  contacts.

**The step**, as `btDiscreteDynamicsWorld::stepSimulation` runs it with a fixed step of 1/120 s
and one substep:

1. The motion poses the skeleton at the step's time, and each follow body is placed at
   bone ∘ offset (`saveKinematicState`).
2. Gravity (0, −98, 0), then the velocities are integrated and damped: `v *= (1−d)^dt`, plus
   Bullet's additional damping.
3. Collision detection runs at the current transforms.
4. The solver runs 10 Gauss-Seidel iterations: joint rows, then contact rows, then friction rows.
   Contacts are warm-started at 0.85.
5. The transforms are integrated (exponential map; at most π/4 of rotation per step).

After the last step of a frame, the bodies are written back into the bones. Everything is double
precision. Bullet as MMD uses it is single precision.

**Decisions.** Each decision gives its source and how sure it is:

| Decision | Source | Sure |
|---|---|---|
| Solver: 10 iterations, ERP 0.2, warm start 0.85, no split impulse, slop 0, one friction direction | `btContactSolverInfo` defaults in 2.75 | high |
| Limit ERP 0.5 on angular (`m_ERP`) and linear (`m_restitution`) limits; motor factor uses fps × 0.2 | `btGeneric6DofConstraint.h/.cpp` 2.75 | high |
| Joint limits: lower > upper means a free axis, lower = upper a locked one; a value exactly at a locked limit makes no row | `testLimitValue` 2.75 | high |
| Springs: only on axes with stiffness ≠ 0, equilibrium 0, target velocity = fps / iterations × force, max force = abs(force) / fps | `btGeneric6DofSpringConstraint` 2.75, saba (`enableSpring` only when ≠ 0) | high |
| Joint frames `inv(body rest) ∘ joint`, linear reference frame A | saba, babylon-mmd | high |
| Gravity −98 (9.8 × 10 units per metre); additional damping on; no deactivation | saba (`setGravity(0, -9.8*10, 0)`, `m_additionalDamping = true`, `DISABLE_DEACTIVATION`) | high for saba, medium for MMD |
| Follow bodies are kinematic with mass 0; mode 1 writes the whole transform back; mode 2 keeps the bone's own translation from its moved parent | saba, babylon-mmd | high |
| Group bit `1 << n`; the PMX 16-bit word is Bullet's mask **as stored** (bit set = collides), despite its PMX name "non-collision group" | saba and babylon-mmd pass it unchanged; and the variant `知更鸟胸部与手部无碰撞.pmx` ("no collision for chest and hands") changes bodies 955 and 961 from `0x6000` to `0x0000`, which only means "collides with nothing" if bit set = collides | high |
| Rotation of bodies and joints: R = Ry(y) Rx(x) Rz(z) | babylon-mmd (`FromEulerAngles`, both); saba uses this for bodies but Bullet's `setEulerZYX` (Rz Ry Rx) for joints. Robin's data: with Ry Rx Rz, 726 of the 729 boxes and capsules that have two or more angles over 0.1 rad lie along their bones (mean 0.49°; Rz Ry Rx gives 22°). For joints the data does not decide (372 of the 781 multi-angle joints copy a body's angles) | high for bodies, medium for joints |
| Offset of a body: bone rest frame⁻¹ ∘ body rest (MMD bones have no rest rotation); a body without a bone (bone −1) is placed by bone 0 and writes nothing back; when several bodies name one bone, the last in file order writes it | saba (`m_offsetMat`), my reading for bone −1 | medium |
| Write-back in deform order; a bone with no body whose parent moved is recomputed before later bone-aligned children read it | MMD's bone order; my reading | medium |
| Follow bodies are posed at **each step's** time (the motion is evaluated between frames) | the task's brief; MMD itself poses once per frame | as specified |
| Reset: every body at bone ∘ offset in the frame-0 pose, zero velocity, contacts forgotten | `MOTION_FORMAT.md` | as specified |
| Contact breaking threshold 0.02 × bounding-sphere radius (the smaller of the two); manifolds of 4 points, Bullet's replacement and refresh rules; AABBs grown by 0.02 | `btPersistentManifold`, `btCollisionShape` 2.75 | high |
| Friction = fa × fb, restitution = ra × rb | `btManifoldResult` 2.75 | high |
| Box-box: ODE's `dBoxBox2` as Bullet 2.75 carries it, quirks included | `btBoxBoxDetector.cpp` 2.75 | high |
| Sphere-capsule, box-capsule: closed form on the shapes GJK/EPA sees (exact capsule; box with its 0.04 margin as rounded edges) | geometry of 2.75's margins; GJK/EPA tolerance is not modelled | medium |
| Sphere-box: the exact box (2.75's special case shrinks the box by its margin; no sphere-box pair of this body can collide) | 2.75 source | medium |
| Order in the solver: joints in file order, manifolds sorted by body pair; Bullet's island sort is not replicated | my choice | low: Gauss-Seidel results depend on this order |
| No ground plane (saba adds one, babylon-mmd does not); `RvPhysParams.ground` turns one on | my choice | medium |

**Ported from Bullet.** Parts of `core\rv_phys.c` and `core\rv_phys_collide.c` are closely ported
from Bullet Physics 2.75. They were written anew in C; no Bullet code is linked or copied. The
source file headers list the functions. Bullet Continuous Collision Detection and Physics Library,
Copyright (c) 2003-2009 Erwin Coumans, http://bulletphysics.org, zlib licence. The box-box test
(`btBoxBoxDetector`) is from the Open Dynamics Engine, Copyright (C) 2001,2002 Russell L. Smith,
re-distributed by Bullet under the zlib licence with his permission. These are altered versions
and not the original software. Bullet's licence:

> This software is provided 'as-is', without any express or implied warranty. In no event will
> the authors be held liable for any damages arising from the use of this software. Permission is
> granted to anyone to use this software for any purpose, including commercial applications, and
> to alter it and redistribute it freely, subject to the following restrictions:
> 1. The origin of this software must not be misrepresented; you must not claim that you wrote the
>    original software. If you use this software in a product, an acknowledgment in the product
>    documentation would be appreciated but is not required.
> 2. Altered source versions must be plainly marked as such, and must not be misrepresented as
>    being the original software.
> 3. This notice may not be removed or altered from any source distribution.

**Not verified.** Nothing here has been compared with real Bullet. That comparison is the
reference's job.

## Robin alive (motion generated at run time)

`robin_view` with no `--demo`, `--motion` or `--pose` opens on Robin alive: a poised idol idle
(feminine stance with the weight on one leg, a light bounce as if to music, hands that always rest
somewhere: clasped at the waist, together at the chest, behind the back, at the cheek, chin or
mouth; head tilts, breathing, blinks, a changing face, eyes on the camera) and, every few
seconds, an action: a hop, a big jump, a twirl, a quick turn, a turn away and look back over the
shoulder, a wave, a wink with a V sign by the eye, hands to the cheeks, one arm up, a lean toward
the viewer. Nothing is keyframed: poses are parameter sets (a hand target, a hand
orientation, a finger shape, a lean, an expression), and all movement between them comes from
springs (underdamped where a move should snap, overshoot and settle), minimum-jerk moves, random
processes drawn from the seed, ballistic flight under the physics engine's gravity, and analytic
two-bone IK for arms and legs. A wrist follows its target as a direction and a distance from the
shoulder, so a hand moving between two places swings round the shoulder as an arm does. The same
seed and inputs give the same motion bit for bit.

```
core\rv_alive.h                    the API, the layers, RvAliveParams (every tunable number)
core\rv_alive_params.c             the defaults
core\rv_alive_dyn.h, .c            layer 0: random streams, smooth noise, springs, minimum-jerk moves
core\rv_alive_int.h                internal declarations shared by the layers
core\rv_alive_mind.c               layer 1: breathing, balance, posture drift, gaze, blinks, hand drift
core\rv_alive_act.c                layer 2: expressions, idle style, the actions, the director
core\rv_alive_body.c               layer 3: the rig: pelvis, spine, head, eyes, arm and leg IK, jumps, turns,
                                   hands kept out of her, face morphs
core\rv_alive_shape.c              her shape as the hands see it: sections of the trunk, head and legs, the
                                   arm and hand balls, glove points over each hand
core\rv_alive_measure.h, .c        layer 4: centre of mass, support, joint angles, chain stretch, CSV, statistics
core\rv_contact.h, .c              layer 4: how deep hands and forearms sink into her skinned mesh
core\rv_cross.h, .c                layer 4: where forearms and hands cross her mesh, as judge_hands.py counts
core\rv_rigmod.h, .c               the named changes to the physics rig for the live scenes (below)
app\rv_alivedump.c                 rv_alivedump.exe: headless run, one CSV row per 1/120 s step
tests\rv_alivetest.c               layer-0 tests, every action on the whole rig, determinism, timing, and
                                   with the physics: hands inside her and chain stretch per action, and
                                   every hand pose held; each test has a name (`rv_alivetest --list`,
                                   see "The short loop")
```

**Viewer.** `--alive` (the window's default; `--no-alive` gives the rest pose), `--seed N`,
`--look X,Y,Z` (default: the camera, followed live in the window), `--act NAME@SECONDS`
(repeatable; turns the director off unless `--director 1`), `--director 0|1`, `--hold-hands
L[,R]` (hold hand poses from the table by name, to look at them), `--keep-out 0|1` (default 1),
`--authored-rig`. It works with `--capture` and `--capture-seq`; captures without `--alive` are
unchanged. Keys in the window: Space hop, J jump, T twirl, Q quick turn, B look back, W wave, V
peace sign, C hands to cheeks, U arm up, I lean in, X an action, D director on/off, F1 the controls. Before the clock starts, hair and skirt settle for 3.7 s of
simulated time while she eases from the stored pose into her stance.

**Headless.** `rv_alivedump --seconds T --seed S --out FILE.csv [--look X,Y,Z] [--act NAME@T]...
[--director 0|1] [--no-physics] [--quiet] [--contact-every S] [--contact-log FILE.csv]
[--hold-hands L[,R]] [--keep-out 0|1] [--authored-rig]` writes one row per step: time, action and phase,
expression, flight, height of the lowest sole point, each ankle and ball position, planted flags,
centre of mass and its ground projection, its signed distance inside the support polygon of the
shoe-sole vertices on the floor, pelvis/chest/head world yaw, pitch and roll, eye and head
directions, the gaze point and the look point, blink, lid, breath, weight share, heading, per
side upper-arm elevation and plane, elbow, wrist, forearm twist, hip flexion and abduction, knee,
ankle, the IK's miss, smile and wink morph weights, the fastest and RMS speed of the dynamic
rigid bodies, the largest chain stretch per class, and where the ribbon is (`tape_front`,
`tape_on_arm`: see Measures). It prints the run's statistics and the time per step. The default look point is the
front camera's eye, `0,10.393,-44.867`, so its runs match the viewer's front view.

**Constraints the motion keeps.** Planted feet do not slide: in a turn a standing foot turns on
the ball of the foot, about the point it stands on, and the stance turns about that ball with her;
the hop, the jump and the look-back leave the floor, turn and land in a new stance. While both feet
are down the centre of mass is kept inside the support polygon; in flight it follows a parabola
under gravity 98 from take-off to touch-down; the knee, ankle, elbow and wrist stay inside fixed
ranges. The model's own leg IK is switched off while she is driven.

**Turns.** The twirl is a turn on the ball of one foot: a wind-up (hips the other way, a dip, arms
opening), then up on the ball with the heel raised while the other foot pushes off, draws up
behind the standing calf with the toes pointed and comes down into the stance as the turn ends;
the arms gather in for the turn and open into a held finish while skirt and hair settle. The
centre of mass is held over the standing ball. The quick turn is four small steps, each landing
when the turn is a quarter further on, so each foot carries her round the same angle and the steps
close where she began. Both turns follow a speed profile that eases in and out over a quarter of
the turn each (peak 4/3 of the mean, about 465 deg/s). In a turn the head goes round with the body
rather than spotting: a head that snaps round flings the nearly rigid hair strands of this rig
until they stretch. The air spin of the first version is gone (it reached 166-216 % stretch in the
hair and 224-343 % in the ribbon; the turns stay under 40 %).

**Hands.** Hand poses are a table (`hand_pose_names` in `core\rv_alive_act.c`): clasp_top and
clasp_under (one hand over the back of the other, low in front), together (palm to palm at the
chest, fingers up), chest, cheek, chin, mouth, hip, behind (both hands behind the back), low, and
the action poses.
Each has an anchor (hips, chest or head), a palm direction, an elbow direction and a finger shape
(relaxed, soft, open, fist, peace, point, cup, flat, tuck, lay). The clasp, the chest and the mouth
slide the hand along its palm's normal until it touches her. The others are placed where they
touch: at her cheek the fingertips lie on the cheek below the eye and along the jaw, clear of her
fringe, with the palm off her face; the hand on the hip and the hanging hand are just clear of the
skirt, and the hands behind her back against it. The hand on her chest lies on the curve of the
chest piece with its thumb folded under, so it stays on the surface when her chest bounces as she
lands from a hop. The small offset each instance of a pose gets moves the hand across its palm,
never toward or away from what the palm faces; the cheek and the hands that hold each other get
none. `rv_alivetest held` holds every pose in each hand and counts, as `judge_hands.py` does,
where forearm and hand cross her (resting contact counts): under 10 per sample with her clothes,
face and ornaments for every pose, and with her hair as well for the cheek. Hair round the other
poses is judged by eye. After the arms are posed, the hands
are kept out of her: points spread over each hand's glove (with normals, from the skinned mesh at
rest) and balls along the forearm are tested against her shape (sections of the trunk, head and
legs that follow their bones, plus the other arm's balls and the other hand's glove points; where a
section has nothing of her in more than four sectors in a row, as at the top of her chest under
her chin, it stays open there instead of being bridged). A
hand inside moves the wrist out; a forearm or upper arm inside turns the elbow away from her about
the shoulder-wrist line and moves the hand. Each step moves the wrist by at most 0.2 units and
turns the elbow by at most 12 degrees, and the result is fed back into the hand's own state, so a
hand slides along her instead of passing through and being pushed out of the far side. A move
between two places that would cross her body (behind the back to the front) goes round by her
side with the arm long; one that would raise an arm up behind her head, through the hair hanging
there, goes forward and up. Gaze, which follows the camera, is unchanged by any of this.

**The physics rig in the live scenes** (`core\rv_rigmod.h`). Two named changes, made only for
`robin_view --alive` and `rv_alivedump`; `--authored-rig` in either leaves the rig exactly as the
model has it, and `rv_motiondump`, `rv_posedump` and the physics tests always use the authored rig.
`RV_RIGMOD_ARMS`: in the authored rig the arm and hand bodies (groups 13 and 14) collide only with
some back hair strands; the skirt, the front and side hair, the other back hair and the ribbon let
an arm pass through. Their masks gain groups 13 and 14, so hair and skirt give way to an arm
through the physics where their joints allow, and each hand's body (a capsule over wrist and palm)
becomes a box out to the fingertips, so a hand sweeping past the ribbon pushes it aside instead of
passing through it with its fingers.
`RV_RIGMOD_TAPE`: as authored, the ribbon at the back of her waist (two chains, 24 and 16 bodies)
has damping 1 (the solver zeroes its velocity, so it never falls), every joint locked and masses
falling 3.5 times per link: a rigid rod held out behind her. The override gives it masses falling
evenly from 1.5 at the waist to 0.15 at the end, damping (0.9 linear, 0.95 angular: with less, a
ribbon flung round her in a turn can stay wrapped round her skirt or across her arms for seconds),
joints that bend and twist within limits, and the floor to rest on, so it hangs, trails and swings.
Hair and skirt are not retuned.

**Measures.** `core\rv_contact.c` measures how far each hand and forearm sinks into the rest of
her on the skinned mesh (the header says how: solid body and stiff outfit as a closed surface,
simulated hair and cloth as sheets tested against the hand's own surface). `rv_alivedump
--contact-every S` samples it and prints, per action and for the idle, the deepest solid and soft
contact and the share of samples deeper than 0.1 units; `--contact-log` writes every sample with
the poses. Chain stretch is the length of each simulated chain over its rest length, summed only
over the bones that carry skin (helper bones the solver lets drift are left out); the CSV has its
largest value per class (hair, skirt, ribbon, other) and the statistics give it per action.
Where the ribbon is, from its links (the simulated bodies of the knot and both tails):
`tape_front` is the share of them ahead of the upright plane across her hips, facing the way her
hips face (0 while it hangs behind or beside her); `tape_on_arm` counts the links whose shape
touches or sinks into an arm or hand body, at a point no more than 1 unit behind that plane (hands
held behind her back carry the hanging ribbon, and that is where it belongs).
`rv_alivetest physics` runs, with the live rig, 3 seeds of 120 s (`--phys-seeds N`, `--phys-seconds T`):
every action once in an order drawn from the seed, then the director. Limits: per action and for
the idle, at most 6 % of contact samples deeper than 0.1 units and none deeper than 0.25; no chain
stretched more than 50 % over its rest length; once 4 s have passed since the last twirl, quick
turn, hop, jump or look-back, no ribbon link stays in front of her or on an arm for 0.5 s or more
at a stretch (a hand that pushes the ribbon aside touches it for a moment). `rv_alivetest
ribbon` checks the ribbon the same way from bust height (the look point at `0,16.4,-18`, where the
viewer's `--eye 0,16.4,-18` puts it), 3 seeds of 120 s with the director (`--ribbon-seeds N`,
`--ribbon-seconds T`).

## What the C does not do, and what is not tested

**The data part holds the model.** Rendering, skinning, IK and the physics above live in `core\`,
`render\` and `app\` (`build_view.bat`). The model data itself has no VMD motion loader. The PNG
and BMP files are carried in the data as their encoded bytes, and `core\rv_image.c` decodes them.

These PMX features are not supported. The reader and writer stop with a message naming the
feature and the record:

- SDEF and QDEF vertex deforms,
- group, bone, UV, additional-UV, material, flip and impulse morphs,
- PMX 2.1 (soft bodies, extra joint types, the 2.1 deform and morph types),
- PMX files with UTF-8 text encoding,
- any data after the joint section.

These four files use only BDEF1/2/4, vertex morphs and joint type 0, so nothing is lost.

Untested, or tested only partly:

- **Platforms.** The POSIX branch of `src\pmx_fs.c` (`fopen`, `opendir`, `mkdir`) has never been
  compiled or run, because only MSVC on Windows was available. Outside the `_WIN32` guards the code
  is meant to be standard C11, but it has not been built with gcc or clang. Byte order is handled
  explicitly (every value is read and written byte by byte, little-endian), but it has not been
  run on a big-endian machine.
- **Features no real file here uses.** These are tested only by the synthetic round trips in
  `pmx_reject_test`, not against files from other tools: index sizes 1 and 4 for vertices, 0, 2 or
  4 additional UV sets, shared toons, and bones with an external parent or inherited translation.
- **Patches.** Patch records for sections other than bones and rigid bodies are covered only by the
  patch self-test. A variant whose record counts differ from its base is emitted as a standalone
  model; that path is the normal one, and it is what the other three models use.
- **Run-time loading.** `pmx_read` is exercised on the four real files and on the synthetic and
  refusal inputs. It has not been fuzzed.
