# Pose files and dump files

This folder holds test inputs and reference outputs for checking the C skeleton code in `..\robin_c\` against an independent implementation. It is test material, not part of the C project.

## Pose file (`poses\*.pose.txt`)

UTF-8 text, LF line endings, fields separated by a single TAB. Lines starting with `#` and empty lines are ignored. Each remaining line is one of:

```
bone<TAB>name<TAB>tx<TAB>ty<TAB>tz<TAB>qx<TAB>qy<TAB>qz<TAB>qw
morph<TAB>name<TAB>weight
ik<TAB>name<TAB>0 or 1
```

- `name` is the bone's or morph's Japanese name exactly as stored in the PMX (`name`, not `name_en`).
- A `bone` line means exactly what a bone keyframe in an MMD motion file (VMD) means, with the same numbers:
  - `tx ty tz` is the translation added to the bone's rest offset from its parent, expressed in the parent bone's frame. It therefore turns with rotated ancestors. When no ancestor is rotated, that frame is the model's X, Y, Z axes, because MMD bones have no rest rotation.
  - `qx qy qz qw` is the bone's local rotation as a unit quaternion in MMD's left-handed, Y-up coordinate system.
- A `morph` line sets a morph's weight (0 to 1).
- An `ik` line switches an IK bone's solver on (1) or off (0), named by the IK bone (for example `左足ＩＫ`), as the IK on/off keyframe in a VMD does. IK is on for every IK bone not listed.
- Bones and morphs that are not listed stay at rest. A file with no entries is the rest pose.
- Physics is not run. Bones that physics would drive stay rigidly attached to their parents.

## Vertex dump (`*.verts.bin`)

The deformed position of every vertex of one model, after morphs and skinning, in the PMX's vertex order: `vertex_count` records of three little-endian 32-bit floats `x y z`, in MMD coordinates and MMD units (the same space as the positions stored in the PMX). No header. For the body model that is 40,412 x 12 = 484,944 bytes.

## Bone dump (`*.bones.txt`)

UTF-8 text, LF, one line per bone in the PMX's bone order:

```
index<TAB>name<TAB>x<TAB>y<TAB>z
```

`x y z` is the world position of the bone's origin after the pose is evaluated, in MMD coordinates and units, printed with at least 7 significant digits.
