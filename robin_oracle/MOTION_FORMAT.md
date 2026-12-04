# Motion files and physics dumps

Test inputs for checking physics: a short, fully specified body motion that drives the skeleton while hair, skirt, ribbons and other physics-driven parts are simulated. A motion file is a test driver only. Read `POSE_FORMAT.md` first; this format builds on it.

## Motion file (`motions\*.motion.txt`)

UTF-8 text, LF line endings, fields separated by a single TAB. Lines starting with `#` and empty lines are ignored.

```
length<TAB>N
sample<TAB>f
frame<TAB>f
bone<TAB>name<TAB>tx<TAB>ty<TAB>tz<TAB>qx<TAB>qy<TAB>qz<TAB>qw
morph<TAB>name<TAB>weight
ik<TAB>name<TAB>0 or 1
```

- Time is counted in frames at 30 frames per second. Frame 0 is the start; time in seconds is `frame / 30`.
- `length` is the last frame of the motion.
- Each `sample` line names a frame at which a bone dump is taken. There can be many.
- `frame f` starts a key block. The `bone`, `morph` and `ik` lines after it, up to the next `frame` line, belong to that block and mean what they mean in a pose file.
- The first block is at frame 0. Every block lists the same bones and morphs, so every keyed bone has a value in every block. Bones and morphs that appear in no block stay at rest for the whole motion.
- Between two consecutive blocks at frames `f0 < f1`, a bone's translation and a morph's weight change linearly with time, and a bone's rotation follows the shortest-arc spherical interpolation (slerp) between the two quaternions, linear in time. After the last block the last values hold. This defines the pose at every instant, not only at whole frames; an implementation that can pose only at whole frames must say so.
- An `ik` value holds from its block until a later block changes it.

## Physics

- At frame 0 nothing is moving: every simulated rigid body starts exactly where the model stores it relative to its bone, in the frame-0 pose, with zero velocity.
- From there physics runs forward in time while the motion drives the non-simulated bones. Step size and solver settings are the implementer's choice and must be reported.
- All four IK solvers are on unless an `ik` line says otherwise.

## Dump at a sample frame (`<motion name>.f<frame, 4 digits>.bones.txt`)

The bone dump format of `POSE_FORMAT.md`: one line per bone in PMX order, `index<TAB>name<TAB>x<TAB>y<TAB>z`, giving each bone's world position at time `frame / 30` after physics has been simulated up to that time. For example `m1_shift.f0045.bones.txt`.
