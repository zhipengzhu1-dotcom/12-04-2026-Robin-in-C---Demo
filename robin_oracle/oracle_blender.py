"""Evaluate one pose file with Blender + mmd_tools and write the two dump files.

Runs inside Blender (build_ref.py starts it; see README.md):

    blender -b --factory-startup --offline-mode --python oracle_blender.py -- <pose.txt> <ref_dir> <work_dir>

Steps: import the PMX through mmd_tools (scale 1, no clean-up, no physics), turn
the pose file into a one-frame VMD, import that VMD through mmd_tools, evaluate
the depsgraph, convert back to MMD axes and write
<ref_dir>/<pose>.verts.bin and <ref_dir>/<pose>.bones.txt. A diagnostics file
with bone world matrices and the self-check results goes to <work_dir>.
The script raises (and Blender exits non-zero) if any self-check fails.
"""
import array
import json
import math
import os
import struct
import sys

import addon_utils
import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pmxread  # noqa: E402  (independent PMX parser, not mmd_tools')

ADDON = "bl_ext.blender_org.mmd_tools"
PMX_PATH = os.path.join(os.path.dirname(HERE), "知更鸟", "知更鸟.pmx")
SCALE = 1.0          # import at MMD units: no scaling to undo
IK_LOOP_FACTOR = 5   # mmd_tools' operator default (Blender iterations = PMX loop count * 5)
FRAME = 1


class CheckFailed(Exception):
    pass


def check(cond, msg):
    if not cond:
        raise CheckFailed(msg)


# ---------------------------------------------------------------- pose file

def parse_pose(path):
    bones, morphs, iks = [], [], []
    seen = set()
    with open(path, "rb") as f:
        raw = f.read()
    check(b"\r" not in raw, "pose file has CR characters (format says LF)")
    for n, line in enumerate(raw.decode("utf-8").split("\n"), 1):
        if not line or line.startswith("#"):
            continue
        p = line.split("\t")
        kind = p[0]
        key = (kind, p[1] if len(p) > 1 else None)
        check(key not in seen, "%s:%d duplicate entry %r" % (path, n, key))
        seen.add(key)
        if kind == "bone":
            check(len(p) == 9, "%s:%d bone line needs 9 fields" % (path, n))
            v = [float(x) for x in p[2:]]
            bones.append((p[1], tuple(v[0:3]), tuple(v[3:7])))
        elif kind == "morph":
            check(len(p) == 3, "%s:%d morph line needs 3 fields" % (path, n))
            morphs.append((p[1], float(p[2])))
        elif kind == "ik":
            check(len(p) == 3 and p[2] in ("0", "1"), "%s:%d ik line needs 0 or 1" % (path, n))
            iks.append((p[1], p[2] == "1"))
        else:
            raise CheckFailed("%s:%d unknown line kind %r" % (path, n, kind))
    return bones, morphs, iks


# ---------------------------------------------------------------- VMD writer

def _name(s, size):
    b = s.encode("cp932")  # strict: a name cp932 cannot hold is an error, not a '?'
    check(len(b) <= 15, "name %r is %d bytes in cp932; VMD holds 15" % (s, len(b)))
    return b.ljust(size, b"\0")


def write_vmd(path, bones, morphs, iks, frame=0):
    """Standard VMD 0002 layout; one key per bone/morph at `frame`."""
    interp = bytes(([20] * 4 + [20] * 4 + [107] * 4 + [107] * 4) * 4)  # linear; unused for one key
    out = bytearray()
    out += b"Vocaloid Motion Data 0002".ljust(30, b"\0")
    out += b"".ljust(20, b"\0")
    out += struct.pack("<I", len(bones))
    for name, t, q in bones:
        out += _name(name, 15) + struct.pack("<I3f4f", frame, *t, *q) + interp
    out += struct.pack("<I", len(morphs))
    for name, w in morphs:
        out += _name(name, 15) + struct.pack("<If", frame, w)
    out += struct.pack("<I", 0)  # camera
    out += struct.pack("<I", 0)  # light
    out += struct.pack("<I", 0)  # self shadow
    if iks:
        out += struct.pack("<I", 1) + struct.pack("<IBI", frame, 1, len(iks))
        for name, on in iks:
            out += _name(name, 20) + struct.pack("<B", 1 if on else 0)
    else:
        out += struct.pack("<I", 0)
    with open(path, "wb") as f:
        f.write(bytes(out))


# ---------------------------------------------------------------- helpers

S3 = Matrix(((1, 0, 0), (0, 0, 1), (0, 1, 0)))  # MMD <-> Blender axis swap (its own inverse)


def to_mmd(v):
    return (v[0] / SCALE, v[2] / SCALE, v[1] / SCALE)


def mmd_quat_to_blender_local(q_xyzw, bone_rest3):
    """My own derivation (not mmd_tools'): L = B^T S R S B."""
    x, y, z, w = q_xyzw
    R = Quaternion((w, x, y, z)).normalized().to_matrix()
    return (bone_rest3.transposed() @ S3 @ R @ S3 @ bone_rest3).to_quaternion()


def quat_angle_between(a, b):
    d = a.normalized().conjugated() @ b.normalized()
    return 2.0 * math.atan2(math.sqrt(d.x * d.x + d.y * d.y + d.z * d.z), abs(d.w))


def setup():
    bpy.context.preferences.use_preferences_save = False  # never write the user's preferences
    mod = addon_utils.enable(ADDON, default_set=False, persistent=False)
    check(mod is not None and hasattr(bpy.ops.mmd_tools, "import_model"), "mmd_tools did not enable")
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    return mod


def import_model():
    before = set(bpy.data.objects)
    bpy.ops.mmd_tools.import_model(
        filepath=PMX_PATH,
        types={"MESH", "ARMATURE", "DISPLAY", "MORPHS"},  # no PHYSICS: no rigid bodies, no joints
        scale=SCALE,
        clean_model=False,      # keep every vertex, in PMX order
        remove_doubles=False,   # no merging
        import_adduv2_as_vertex_colors=False,
        fix_bone_order=True,
        fix_ik_links=False,
        ik_loop_factor=IK_LOOP_FACTOR,
        apply_bone_fixed_axis=False,
        rename_bones=False,     # keep the Japanese names
        use_underscore=False,
        use_mipmap=False,
        log_level="WARNING",
        save_log=False,
    )
    new = [o for o in bpy.data.objects if o not in before]
    roots = [o for o in new if o.mmd_type == "ROOT"]
    arms = [o for o in new if o.type == "ARMATURE"]
    meshes = [o for o in new if o.type == "MESH"]
    check(len(roots) == 1 and len(arms) == 1 and len(meshes) == 1,
          "import failed: roots=%d armatures=%d meshes=%d" % (len(roots), len(arms), len(meshes)))
    check(not any(o.rigid_body for o in bpy.data.objects), "rigid bodies exist")
    check(bpy.context.scene.rigidbody_world is None, "a rigid body world exists")
    return roots[0], arms[0], meshes[0]


# ---------------------------------------------------------------- main

def main(pose_path, ref_dir, work_dir):
    pose_name = os.path.basename(pose_path)
    pose_name = pose_name[:-len(".pose.txt")] if pose_name.endswith(".pose.txt") else os.path.splitext(pose_name)[0]
    diag = {"pose": pose_name, "checks": {}}
    C = diag["checks"]

    pmx = pmxread.read(PMX_PATH)
    pbones = pmx["bones"]
    nv = len(pmx["positions"])

    bones, morphs, iks = parse_pose(pose_path)
    setup()
    scene = bpy.context.scene
    scene.frame_set(FRAME)
    root, arm, mesh = import_model()

    # ---- the import keeps PMX order and data
    check(len(mesh.data.vertices) == nv, "vertex count %d != %d" % (len(mesh.data.vertices), nv))
    for o in (root, arm, mesh):
        check(o.matrix_world == Matrix.Identity(4), "%s matrix_world is not identity" % o.name)
    check([m.type for m in mesh.modifiers] == ["ARMATURE"], "unexpected modifiers %r" % [m.type for m in mesh.modifiers])
    amod = mesh.modifiers[0]
    check(amod.object == arm and amod.use_vertex_groups and not amod.use_bone_envelopes
          and not amod.use_deform_preserve_volume and not amod.use_multi_modifier and amod.vertex_group == "",
          "armature modifier settings are not plain linear blend skinning")

    vg = mesh.data.vertices
    order_group = mesh.vertex_groups["mmd_vertex_order"].index
    bad_order = 0
    for v in vg:
        w = next(g.weight for g in v.groups if g.group == order_group)
        if round(w * nv) != v.index:
            bad_order += 1
    check(bad_order == 0, "%d vertices disagree with mmd_vertex_order" % bad_order)
    C["vertex_order_group_mismatches"] = bad_order

    rest_bl = array.array("f", [0.0]) * (3 * nv)
    mesh.data.vertices.foreach_get("co", rest_bl)
    rest_err = 0.0
    for i, p in enumerate(pmx["positions"]):
        b = to_mmd(rest_bl[3 * i:3 * i + 3])
        rest_err = max(rest_err, abs(b[0] - p[0]), abs(b[1] - p[1]), abs(b[2] - p[2]))
    check(rest_err == 0.0, "stored mesh positions differ from PMX by %g" % rest_err)
    C["mesh_rest_positions_max_abs_diff"] = rest_err

    pose_bones = arm.pose.bones
    by_name_j = {}
    for b in pose_bones:
        if b.is_mmd_shadow_bone:
            continue
        check(b.mmd_bone.name_j not in by_name_j, "duplicate name_j %r" % b.mmd_bone.name_j)
        by_name_j[b.mmd_bone.name_j] = b
    check(len(by_name_j) == len(pbones), "%d non-shadow bones, PMX has %d" % (len(by_name_j), len(pbones)))
    blb = []
    id_mismatch = 0
    for pb in pbones:
        b = by_name_j.get(pb["name"])
        check(b is not None, "PMX bone %r missing in Blender" % pb["name"])
        if b.mmd_bone.bone_id != pb["index"]:
            id_mismatch += 1
        blb.append(b)
    C["bone_id_not_equal_pmx_index"] = id_mismatch

    # skin weights: Blender vertex groups == PMX weights (per vertex, duplicates merged)
    group_to_bone = {}
    for gi, g in enumerate(mesh.vertex_groups):
        if g.name in arm.pose.bones:
            group_to_bone[gi] = arm.pose.bones[g.name]
    bone_index = {b.name: i for i, b in enumerate(blb)}
    weight_err, weight_bad = 0.0, 0
    deform_bones_used = set()
    for v in vg:
        want = {}
        t, bs, ws = pmx["skin"][v.index]
        for bi, w in zip(bs, ws):
            if bi >= 0:
                want[bi] = want.get(bi, 0.0) + w
        have = {}
        for g in v.groups:
            pbn = group_to_bone.get(g.group)
            if pbn is None:
                continue
            have[bone_index[pbn.name]] = g.weight
        keys = set(want) | set(have)
        for k in keys:
            if want.get(k, 0.0) != 0.0 or have.get(k, 0.0) != 0.0:
                deform_bones_used.add(k)
            d = abs(struct.unpack("<f", struct.pack("<f", want.get(k, 0.0)))[0] - have.get(k, 0.0))
            if d > 0:
                weight_bad += 1
                weight_err = max(weight_err, d)
    check(weight_err <= 6e-8, "vertex group weights differ from PMX by %g (%d entries)" % (weight_err, weight_bad))
    C["skin_weight_max_abs_diff_vs_pmx_float32"] = weight_err
    C["skin_weight_entries_not_bit_equal"] = weight_bad
    nodeform = [pbones[k]["name"] for k in deform_bones_used if not blb[k].bone.use_deform]
    check(not nodeform, "weighted bones with use_deform off: %r" % nodeform)
    curved = [b.name for b in arm.data.bones if b.use_deform and b.bbone_segments != 1]
    check(not curved, "deforming B-bones (curved skinning): %r" % curved[:10])
    check(all(not pb.mmd_bone.transform_after_dynamics for pb in blb), "a bone transforms after physics")

    # how mmd_tools set up each inherited rotation (verify_ref.py models it from this)
    appends = {}
    for pb, b in zip(pbones, blb):
        cons = [c for c in b.constraints if c.name == "mmd_additional_rotation"]
        if "inherit_parent" not in pb:
            check(not cons, "%s has an inherit constraint but no inherit in the PMX" % pb["name"])
            continue
        check(len(cons) == 1 and cons[0].type == "TRANSFORM" and not cons[0].mute and cons[0].influence == 1.0,
              "%s: inherited rotation constraint missing or disabled" % pb["name"])
        c = cons[0]
        sub = pose_bones[c.subtarget]
        if sub.is_mmd_shadow_bone:
            dummy = pose_bones["_dummy_" + b.name]
            src = dummy.parent
            read_rest, read_dummy = sub.bone.matrix_local.to_3x3(), dummy.bone.matrix_local.to_3x3()
        else:
            src = sub
            read_rest = read_dummy = sub.bone.matrix_local.to_3x3()
        check(src.mmd_bone.name_j == pbones[pb["inherit_parent"]]["name"],
              "%s inherits from %s in Blender, %s in the PMX" % (pb["name"], src.mmd_bone.name_j, pbones[pb["inherit_parent"]]["name"]))
        check(c.map_from == "ROTATION" and c.map_to == "ROTATION" and c.owner_space == "LOCAL" and c.target_space == "LOCAL"
              and (c.map_to_x_from, c.map_to_y_from, c.map_to_z_from) == ("X", "Y", "Z") and c.use_motion_extrapolate,
              "%s: unexpected Transform constraint settings" % pb["name"])
        scale = (c.to_max_x_rot - c.to_min_x_rot) / (c.from_max_x_rot - c.from_min_x_rot)
        check(all(abs((getattr(c, "to_max_%s_rot" % k) - getattr(c, "to_min_%s_rot" % k)) /
                      (getattr(c, "from_max_%s_rot" % k) - getattr(c, "from_min_%s_rot" % k)) - pb["inherit_weight"]) < 1e-6
                  for k in "xyz"), "%s: Transform constraint scale %g != PMX weight %g" % (pb["name"], scale, pb["inherit_weight"]))
        appends[pb["name"]] = {
            "source": pbones[pb["inherit_parent"]]["name"], "weight": pb["inherit_weight"], "via_shadow_bone": sub.is_mmd_shadow_bone,
            "from_rotation_mode": c.from_rotation_mode, "to_euler_order": c.to_euler_order, "mix_mode_rot": c.mix_mode_rot,
            "owner_rest": [list(r) for r in b.bone.matrix_local.to_3x3()],
            "read_rest": [list(r) for r in read_rest], "read_dummy_rest": [list(r) for r in read_dummy],
        }
    diag["appends"] = appends

    # ---- pose -> VMD -> mmd_tools VMD importer
    os.makedirs(work_dir, exist_ok=True)
    vmd_path = os.path.join(work_dir, pose_name + ".vmd")
    vmd_bones = list(bones)
    if iks and not bones:
        # mmd_tools' VMD importer returns before reading IK on/off keys when the VMD
        # has no bone keys (VMDImporter.__assignToArmature). A rest key on the IK bones
        # means nothing in MMD and makes it read them.
        vmd_bones = [(n, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) for n, _ in iks]
        diag["note_added_rest_keys_for_ik_toggle"] = [n for n, _ in iks]
    write_vmd(vmd_path, vmd_bones, morphs, iks)
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    root.select_set(True)
    bpy.context.view_layer.objects.active = root
    r = bpy.ops.mmd_tools.import_vmd(
        filepath=vmd_path, scale=SCALE, margin=0, bone_mapper="PMX", use_pose_mode=False,
        use_mirror=False, update_scene_settings=False, create_new_action=False, use_nla=False,
        log_level="WARNING", save_log=False)
    check(r == {"FINISHED"}, "import_vmd returned %r" % (r,))
    scene.frame_set(FRAME)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()

    # ---- confirm every pose entry landed where intended
    rot_err, loc_err = 0.0, 0.0
    for name, t, q in bones:
        b = by_name_j[name]
        check(b.rotation_mode == "QUATERNION", "%s rotation mode %s" % (name, b.rotation_mode))
        B = b.bone.matrix_local.to_3x3()
        want_q = mmd_quat_to_blender_local(q, B)
        rot_err = max(rot_err, quat_angle_between(want_q, b.rotation_quaternion))
        want_t = B.transposed() @ S3 @ Vector(t) * SCALE
        loc_err = max(loc_err, (want_t - b.location).length)
    check(rot_err < 1e-5 and loc_err < 1e-5, "mmd_tools' VMD conversion differs from B^T S R S B: rot %g rad loc %g" % (rot_err, loc_err))
    C["vmd_rotation_vs_own_conversion_max_rad"] = rot_err
    C["vmd_location_vs_own_conversion_max"] = loc_err
    moved = {b.name for b in pose_bones
             if quat_angle_between(b.rotation_quaternion, Quaternion()) > 1e-6 or b.location.length > 1e-7
             or tuple(b.scale) != (1.0, 1.0, 1.0)}
    want_moved = {by_name_j[n].name for n, t, q in bones if any(t) or tuple(q) != (0.0, 0.0, 0.0, 1.0)}
    check(moved == want_moved, "posed bones differ from the pose file: extra %r missing %r"
          % (sorted(moved - want_moved), sorted(want_moved - moved)))

    key_blocks = mesh.data.shape_keys.key_blocks if mesh.data.shape_keys else {}
    want_m = dict(morphs)
    for kb in key_blocks:
        if kb.name in ("Basis",) or kb.name.startswith("mmd_"):
            continue
        check(abs(kb.value - want_m.get(kb.name, 0.0)) < 1e-7, "shape key %s = %g, want %g" % (kb.name, kb.value, want_m.get(kb.name, 0.0)))
        check(kb.relative_key == key_blocks[0] and not kb.mute and kb.vertex_group == "" and kb.slider_min <= 0 and kb.slider_max >= 1,
              "shape key %s is not a plain relative key" % kb.name)
    for n in want_m:
        check(n in key_blocks, "morph %r has no shape key" % n)
    check(mesh.data.shape_keys is None or mesh.data.shape_keys.use_relative, "shape keys are not relative")

    want_ik = {pb["name"]: True for pb in pbones if "ik" in pb}
    want_ik.update(dict(iks))
    ik_state = {}
    for ikname, on in want_ik.items():
        owners = [(b, c) for b in pose_bones for c in b.constraints if c.type == "IK" and c.subtarget == by_name_j[ikname].name]
        check(len(owners) == 1, "IK %s has %d constraints" % (ikname, len(owners)))
        b, c = owners[0]
        check(not c.mute and c.influence == (1.0 if on else 0.0), "IK %s influence %g, want %s" % (ikname, c.influence, on))
        ik_state[ikname] = {"owner": b.mmd_bone.name_j, "influence": c.influence, "chain": c.chain_count, "iterations": c.iterations}
    diag["ik"] = ik_state

    # ---- evaluate and dump
    mesh_eval = mesh.evaluated_get(dg)
    me = mesh_eval.to_mesh()
    check(len(me.vertices) == nv, "evaluated mesh has %d vertices" % len(me.vertices))
    co = array.array("f", [0.0]) * (3 * nv)
    me.vertices.foreach_get("co", co)
    mesh_eval.to_mesh_clear()
    out = array.array("f", [0.0]) * (3 * nv)
    out[0::3] = co[0::3]
    out[1::3] = co[2::3]
    out[2::3] = co[1::3]
    check(SCALE == 1.0, "SCALE must stay 1.0 so the float32 axis swap is exact")
    if sys.byteorder != "little":
        out.byteswap()
    os.makedirs(ref_dir, exist_ok=True)
    with open(os.path.join(ref_dir, pose_name + ".verts.bin"), "wb") as f:
        out.tofile(f)

    arm_eval = arm.evaluated_get(dg)
    epb = arm_eval.pose.bones
    lines, mats = [], []
    for pb, b in zip(pbones, blb):
        e = epb[b.name]
        h = e.head
        lines.append("%d\t%s\t%.9g\t%.9g\t%.9g\n" % (pb["index"], pb["name"], h[0], h[2], h[1]))
        Rw = S3 @ (e.matrix.to_3x3() @ b.bone.matrix_local.to_3x3().transposed()) @ S3
        mats.append([pb["name"], [h[0], h[2], h[1]], [list(r) for r in Rw]])
    with open(os.path.join(ref_dir, pose_name + ".bones.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.writelines(lines)
    diag["bone_world"] = mats  # name, MMD position, MMD world rotation (3x3, column-vector convention)
    with open(os.path.join(work_dir, pose_name + ".diag.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump(diag, f, ensure_ascii=False, indent=0)
    print("ORACLE OK", pose_name, json.dumps(C, ensure_ascii=False))


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:]
    try:
        main(*argv)
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        os._exit(1)
