"""Physics reference: run one motion through Blender's rigid-body world (Bullet) via mmd_tools.

Runs inside Blender, started by build_physics_ref.py (see README.md, "Physics reference"):

    blender -b --factory-startup --offline-mode --python physics_blender.py -- build-rig <rig.blend> <diag.json>
    blender -b ... --python physics_blender.py -- run <motion.txt> <out_dir> <work_dir> <variant> [--rig <rig.blend>] [extra checks]

build-rig  imports the PMX (armature + physics, scale 1), runs mmd_tools' Build Rig at the
           rest pose and saves the result, so each motion run only loads it.
run        loads the built rig (or, with no --rig or variant "nophysics", imports the model
           itself), writes the motion as a VMD with a key on every whole frame and imports it
           through mmd_tools, applies the variant's world and joint settings, steps the scene
           frame by frame from the start frame and writes <out_dir>/<motion>.f<frame>.bones.txt
           at every sample. Diagnostics and per-frame traces go to <work_dir>.

Extra checks for `run` (used by verify_physics.py):
  --fresh        import + VMD + build in this process instead of loading the rig
  --restart N    after the run, go back to the start frame, step N frames again in the same process
                 and compare (per-frame differences go to the diag)
  --bake-first   bake the whole range with ptcache.bake before reading anything, then read every
                 frame from the bake instead of stepping
"""
import array
import json
import math
import os
import struct
import sys
import time

import addon_utils
import bpy
from mathutils import Euler, Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pmxphys  # noqa: E402  (independent PMX reader, not mmd_tools')

ADDON = "bl_ext.blender_org.mmd_tools"
PMX_PATH = os.path.join(os.path.dirname(HERE), "知更鸟", "知更鸟.pmx")
SCALE = 1.0
IK_LOOP_FACTOR = 5
START = 1            # Blender frame that holds motion frame 0
FPS = 30
S3 = Matrix(((1, 0, 0), (0, 0, 1), (0, 1, 0)))  # MMD <-> Blender axis swap (its own inverse)

# Variants. "primary" is the set-up judged closest to MMD's Bullet (README, "Physics reference",
# world settings); each other variant changes one thing for sensitivity.
#   substeps per 30 fps frame: 4 = 120 Hz Bullet steps, 2 = 60 Hz, 10 = 300 Hz (Blender's default)
#   SPRING1_D1: btGeneric6DofSpringConstraint with Bullet spring damping 1.0 (its default)
#   AS_BUILT:   what mmd_tools leaves, btGeneric6DofSpring2Constraint with damping 0.5
VARIANTS = {
    "nophysics": None,
    "primary": dict(gravity=98.0, substeps=4, iterations=10, spring="SPRING1_D1"),
    "hz60": dict(gravity=98.0, substeps=2, iterations=10, spring="SPRING1_D1"),
    "hz300": dict(gravity=98.0, substeps=10, iterations=10, spring="SPRING1_D1"),
    "spring2": dict(gravity=98.0, substeps=4, iterations=10, spring="AS_BUILT"),
}


class CheckFailed(Exception):
    pass


def check(cond, msg):
    if not cond:
        raise CheckFailed(msg)


# ---------------------------------------------------------------- motion file

def parse_motion(path):
    raw = open(path, "rb").read()
    check(b"\r" not in raw, "%s has CR characters (format says LF)" % path)
    length, samples, blocks = None, [], []
    for n, line in enumerate(raw.decode("utf-8").split("\n"), 1):
        if not line or line.startswith("#"):
            continue
        p = line.split("\t")
        k = p[0]
        if k == "length":
            check(len(p) == 2 and length is None, "%s:%d bad length line" % (path, n))
            length = int(p[1])
        elif k == "sample":
            check(len(p) == 2, "%s:%d bad sample line" % (path, n))
            samples.append(int(p[1]))
        elif k == "frame":
            check(len(p) == 2, "%s:%d bad frame line" % (path, n))
            blocks.append({"frame": int(p[1]), "bones": {}, "morphs": {}, "iks": {}})
        elif k == "bone":
            check(blocks and len(p) == 9 and p[1] not in blocks[-1]["bones"], "%s:%d bad bone line" % (path, n))
            v = [float(x) for x in p[2:]]
            blocks[-1]["bones"][p[1]] = (tuple(v[0:3]), tuple(v[3:7]))
        elif k == "morph":
            check(blocks and len(p) == 3 and p[1] not in blocks[-1]["morphs"], "%s:%d bad morph line" % (path, n))
            blocks[-1]["morphs"][p[1]] = float(p[2])
        elif k == "ik":
            check(blocks and len(p) == 3 and p[2] in ("0", "1"), "%s:%d bad ik line" % (path, n))
            blocks[-1]["iks"][p[1]] = p[2] == "1"
        else:
            raise CheckFailed("%s:%d unknown line kind %r" % (path, n, k))
    check(length is not None and blocks and blocks[0]["frame"] == 0, "%s: needs length and a first block at frame 0" % path)
    frames = [b["frame"] for b in blocks]
    check(frames == sorted(set(frames)), "%s: block frames must increase" % path)
    names = set(blocks[0]["bones"]), set(blocks[0]["morphs"])
    for b in blocks:
        check((set(b["bones"]), set(b["morphs"])) == names, "%s: block %d does not list the same bones and morphs" % (path, b["frame"]))
    check(all(0 <= s <= length for s in samples) and samples, "%s: samples outside 0..length" % path)
    name = os.path.basename(path)
    name = name[:-len(".motion.txt")] if name.endswith(".motion.txt") else os.path.splitext(name)[0]
    return {"name": name, "length": length, "samples": sorted(set(samples)), "blocks": blocks}


def slerp(q0, q1, t):
    """Shortest-arc slerp of xyzw quaternions, linear in t."""
    d = sum(a * b for a, b in zip(q0, q1))
    if d < 0:
        q1 = tuple(-c for c in q1)
        d = -d
    if d > 0.9999999:
        q = tuple(a + (b - a) * t for a, b in zip(q0, q1))
    else:
        th = math.acos(min(1.0, d))
        s = math.sin(th)
        w0, w1 = math.sin((1 - t) * th) / s, math.sin(t * th) / s
        q = tuple(w0 * a + w1 * b for a, b in zip(q0, q1))
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def eval_motion(mo, f):
    """The motion format's pose at time f (frames, may be fractional)."""
    blocks = mo["blocks"]
    i = 0
    while i + 1 < len(blocks) and blocks[i + 1]["frame"] <= f:
        i += 1
    b0 = blocks[i]
    if i + 1 == len(blocks):
        bones = {n: (t, tuple(q[k] / math.sqrt(sum(c * c for c in q)) for k in range(4))) for n, (t, q) in b0["bones"].items()}
        morphs = dict(b0["morphs"])
    else:
        b1 = blocks[i + 1]
        u = (f - b0["frame"]) / (b1["frame"] - b0["frame"])
        bones = {}
        for n, (t0, q0) in b0["bones"].items():
            t1, q1 = b1["bones"][n]
            n0 = math.sqrt(sum(c * c for c in q0))
            n1 = math.sqrt(sum(c * c for c in q1))
            bones[n] = (tuple(a + (b - a) * u for a, b in zip(t0, t1)),
                        slerp(tuple(c / n0 for c in q0), tuple(c / n1 for c in q1), u))
        morphs = {n: w + (b1["morphs"][n] - w) * u for n, w in b0["morphs"].items()}
    iks = {}
    for b in blocks:
        if b["frame"] <= f:
            iks.update(b["iks"])
    return bones, morphs, iks


# ---------------------------------------------------------------- VMD writer (keys on every frame)

def _name(s, size):
    b = s.encode("cp932")
    check(len(b) <= size, "name %r is %d bytes in cp932; VMD holds %d" % (s, len(b), size))
    return b.ljust(size, b"\0")


LINEAR_INTERP = bytes(([20] * 4 + [20] * 4 + [107] * 4 + [107] * 4) * 4)


def write_vmd(path, bone_keys, morph_keys, ik_keys):
    """bone_keys [(name, frame, t, q)], morph_keys [(name, frame, w)], ik_keys [(frame, [(name, on)])]."""
    out = bytearray()
    out += b"Vocaloid Motion Data 0002".ljust(30, b"\0")
    out += b"".ljust(20, b"\0")
    out += struct.pack("<I", len(bone_keys))
    for name, fr, t, q in bone_keys:
        out += _name(name, 15) + struct.pack("<I3f4f", fr, *t, *q) + LINEAR_INTERP
    out += struct.pack("<I", len(morph_keys))
    for name, fr, w in morph_keys:
        out += _name(name, 15) + struct.pack("<If", fr, w)
    out += struct.pack("<III", 0, 0, 0)  # camera, light, self shadow
    out += struct.pack("<I", len(ik_keys))
    for fr, states in ik_keys:
        out += struct.pack("<IBI", fr, 1, len(states))
        for name, on in states:
            out += _name(name, 20) + struct.pack("<B", 1 if on else 0)
    with open(path, "wb") as f:
        f.write(bytes(out))


def motion_vmd(mo, path):
    """Every keyed bone and morph gets a key on every whole frame 0..length, holding the motion
    format's exact value (slerp for rotations). IK switches are keyed at their blocks."""
    keyed_bones = list(mo["blocks"][0]["bones"])
    keyed_morphs = list(mo["blocks"][0]["morphs"])
    bone_keys, morph_keys = [], []
    for f in range(mo["length"] + 1):
        bones, morphs, _ = eval_motion(mo, f)
        for n in keyed_bones:
            t, q = bones[n]
            bone_keys.append((n, f, t, q))
        for n in keyed_morphs:
            morph_keys.append((n, f, morphs[n]))
    ik_keys = [(b["frame"], sorted(b["iks"].items())) for b in mo["blocks"] if b["iks"]]
    note = None
    if ik_keys and not bone_keys:
        # mmd_tools' VMD importer ignores IK keys in a VMD without bone keys (README, caveat 3).
        names = sorted({n for _, st in ik_keys for n, _ in st})
        bone_keys = [(n, 0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) for n in names]
        note = "added rest keys on %s so mmd_tools reads the IK keys" % names
    write_vmd(path, bone_keys, morph_keys, ik_keys)
    return bool(bone_keys or morph_keys or ik_keys), note


# ---------------------------------------------------------------- Blender helpers

def mmd_quat_to_blender_local(q_xyzw, bone_rest3):
    x, y, z, w = q_xyzw
    R = Quaternion((w, x, y, z)).normalized().to_matrix()
    return (bone_rest3.transposed() @ S3 @ R @ S3 @ bone_rest3).to_quaternion()


def quat_angle(a, b):
    d = a.normalized().conjugated() @ b.normalized()
    return 2.0 * math.atan2(math.sqrt(d.x * d.x + d.y * d.y + d.z * d.z), abs(d.w))


def mat_angle(A, B):
    return quat_angle(A.to_quaternion(), B.to_quaternion())


def mmd_rot(r):
    """My reading of a PMX rigid-body / joint rotation (rx, ry, rz): R = Ry Rx Rz in MMD axes."""
    rx, ry, rz = r
    return (Matrix.Rotation(ry, 3, "Y") @ Matrix.Rotation(rx, 3, "X") @ Matrix.Rotation(rz, 3, "Z"))


def enable_addon():
    bpy.context.preferences.use_preferences_save = False  # never write the user's preferences
    mod = addon_utils.enable(ADDON, default_set=False, persistent=False)
    check(mod is not None and hasattr(bpy.ops.mmd_tools, "import_model"), "mmd_tools did not enable")


def import_model(physics):
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    sc = bpy.context.scene
    sc.render.fps, sc.render.fps_base = FPS, 1.0
    sc.frame_set(START)
    types = {"ARMATURE"} | ({"PHYSICS"} if physics else set())
    bpy.ops.mmd_tools.import_model(
        filepath=PMX_PATH, types=types, scale=SCALE, clean_model=False, remove_doubles=False,
        import_adduv2_as_vertex_colors=False, fix_bone_order=True, fix_ik_links=False,
        ik_loop_factor=IK_LOOP_FACTOR, apply_bone_fixed_axis=False, rename_bones=False,
        use_underscore=False, use_mipmap=False, log_level="WARNING", save_log=False)
    roots = [o for o in bpy.data.objects if o.mmd_type == "ROOT"]
    check(len(roots) == 1, "import failed")
    if not physics:
        check(not any(o.rigid_body for o in bpy.data.objects) and sc.rigidbody_world is None, "physics objects exist in a no-physics run")
    return roots[0]


def find_model():
    root = next(o for o in bpy.data.objects if o.mmd_type == "ROOT")
    arm = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    return root, arm


def select_root(root):
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    root.select_set(True)
    bpy.context.view_layer.objects.active = root


def build_rig(root):
    select_root(root)
    t = time.time()
    r = bpy.ops.mmd_tools.build_rig(non_collision_distance_scale=1.5, collision_margin=1e-06)
    check(r == {"FINISHED"}, "build_rig returned %r" % (r,))
    check(root.mmd_root.is_built, "rig not marked built")
    return time.time() - t


def import_vmd(root, vmd_path):
    sc = bpy.context.scene
    sc.frame_set(START)  # mmd_tools puts VMD frame k at Blender frame k + frame_current (margin 0)
    select_root(root)
    r = bpy.ops.mmd_tools.import_vmd(
        filepath=vmd_path, scale=SCALE, margin=0, bone_mapper="PMX", use_pose_mode=False,
        use_mirror=False, update_scene_settings=False, create_new_action=False, use_nla=False,
        log_level="WARNING", save_log=False)
    check(r == {"FINISHED"}, "import_vmd returned %r" % (r,))


def pmx_bone_list(arm, pmx):
    by = {}
    for b in arm.pose.bones:
        if b.is_mmd_shadow_bone:
            continue
        check(b.mmd_bone.name_j not in by, "duplicate name_j %r" % b.mmd_bone.name_j)
        by[b.mmd_bone.name_j] = b.name
    check(len(by) == len(pmx["bones"]), "%d bones, PMX has %d" % (len(by), len(pmx["bones"])))
    return [by[pb["name"]] for pb in pmx["bones"]]


# ---------------------------------------------------------------- set-up checks (against my own PMX reader)

def setup_report(pmx, arm, variant):
    """Compare what mmd_tools built with the PMX, parameter by parameter. Raises on a mismatch
    the reference depends on; returns counts for the README."""
    R, J, B = pmx["rigids"], pmx["joints"], pmx["bones"]
    sc = bpy.context.scene
    rbw = sc.rigidbody_world
    rep = {}
    objs = [o for o in bpy.data.objects if o.mmd_type == "RIGID_BODY"]
    by_name = {}
    for o in objs:
        check(o.mmd_rigid.name_j not in by_name, "duplicate rigid name %r" % o.mmd_rigid.name_j)
        by_name[o.mmd_rigid.name_j] = o
    check(len(objs) == len(R) == len(by_name), "rigid count %d vs PMX %d" % (len(objs), len(R)))
    rb_world = set(rbw.collection.objects)
    f32 = lambda v: struct.unpack("<f", struct.pack("<f", v))[0]
    pos_err = rot_err = size_err = 0.0
    tracks = {"COPY_TRANSFORMS": 0, "COPY_ROTATION": 0}
    for r in R:
        o = by_name[r["name"]]
        rb = o.rigid_body
        check(o in rb_world and rb.enabled and rb.type == "ACTIVE", "%s not an active body in the world" % r["name"])
        check(rb.kinematic == (r["mode"] == 0), "%s kinematic=%s, PMX mode %d" % (r["name"], rb.kinematic, r["mode"]))
        check(rb.collision_shape == ("SPHERE", "BOX", "CAPSULE")[r["shape"]], "%s shape" % r["name"])
        for prop, key in (("mass", "mass"), ("friction", "friction"), ("restitution", "restitution"),
                          ("linear_damping", "lin_damp"), ("angular_damping", "ang_damp")):
            check(getattr(rb, prop) == f32(r[key]), "%s %s %r != PMX %r" % (r["name"], prop, getattr(rb, prop), r[key]))
        check(rb.use_margin and abs(rb.collision_margin - 1e-6) < 1e-12, "%s margin" % r["name"])
        check(not rb.use_deactivation and not rb.use_start_deactivated, "%s deactivation on" % r["name"])
        check(list(rb.collision_collections) == [True] + [False] * 19, "%s collision collections" % r["name"])
        # the collision shape Blender derives from the object's bound box (rigidbody_validate_sim_shape_helper)
        bb = [Vector(c) for c in o.bound_box]
        half = [(max(v[i] for v in bb) - min(v[i] for v in bb)) / 2 for i in range(3)]
        if r["shape"] == 0:
            got, want = [max(half)], [r["size"][0]]
        elif r["shape"] == 1:
            got, want = half, [r["size"][0], r["size"][2], r["size"][1]]  # Blender x, y, z = MMD x, z, y
        else:
            rad = max(half[0], half[1])
            got, want = [rad, max(0.0, (half[2] - rad) * 2)], [r["size"][0], r["size"][1]]
        size_err = max(size_err, max(abs(a - b) for a, b in zip(got, want)))
        # placement at the start frame, in MMD axes
        M = o.matrix_world
        p = (M[0][3], M[2][3], M[1][3])
        pos_err = max(pos_err, max(abs(a - b) for a, b in zip(p, r["pos"])))
        rot_err = max(rot_err, mat_angle(S3 @ M.to_3x3() @ S3, mmd_rot(r["rot"])))
        bone = B[r["bone"]]["name"] if r["bone"] >= 0 else None
        if r["mode"] == 0:
            if bone is not None:
                check(o.parent == arm and o.parent_type == "BONE" and arm.pose.bones[o.parent_bone].mmd_bone.name_j == bone,
                      "%s not parented to bone %s" % (r["name"], bone))
        elif bone is not None:
            pb = next(b for b in arm.pose.bones if b.mmd_bone.name_j == bone and not b.is_mmd_shadow_bone)
            c = pb.constraints.get("mmd_tools_rigid_track")
            want_t = "COPY_TRANSFORMS" if r["mode"] == 1 else "COPY_ROTATION"
            check(c is not None and c.type == want_t and not c.mute and c.influence == 1.0, "%s: bone %s lacks %s" % (r["name"], bone, want_t))
            check(c.target.parent == o, "%s: bone %s tracks %s" % (r["name"], bone, c.target.parent.name))
            check(c.owner_space == "WORLD" and c.target_space == "WORLD" and c.mix_mode in ("REPLACE",), "%s track constraint space/mix" % bone)
            if want_t == "COPY_ROTATION":
                check(c.use_x and c.use_y and c.use_z and not (c.invert_x or c.invert_y or c.invert_z), "%s copy rotation axes" % bone)
            tracks[want_t] += 1
    rep["rigid_bodies"] = len(R)
    rep["track_constraints"] = tracks
    rep["start_body_position_max_abs_diff_vs_pmx"] = pos_err
    rep["start_body_rotation_max_rad_vs_RyRxRz"] = rot_err
    rep["collision_shape_size_max_abs_diff_vs_pmx"] = size_err
    check(pos_err < 1e-4 and rot_err < 1e-4 and size_err < 1e-4, "body placement/size differs from PMX: %r" % rep)

    joints = [o for o in bpy.data.objects if o.mmd_type == "JOINT"]
    by_j = {}
    for o in joints:
        by_j.setdefault(o.mmd_joint.name_j, []).append(o)
    check(len(joints) == len(J), "joint count %d vs %d" % (len(joints), len(J)))
    cons_world = set(rbw.constraints.objects)
    lim_err = spr_err = jpos_err = jrot_err = 0.0
    used = set()
    spring_types = {}
    for j in J:
        cands = [o for o in by_j[j["name"]] if o not in used]
        o = next(c for c in cands if c.rigid_body_constraint.object1 == by_name[R[j["a"]]["name"]]
                 and c.rigid_body_constraint.object2 == by_name[R[j["b"]]["name"]])
        used.add(o)
        c = o.rigid_body_constraint
        check(o in cons_world and c.enabled and c.type == "GENERIC_SPRING", "joint %s not a live 6DOF spring" % j["name"])
        check(not c.use_breaking and not c.use_override_solver_iterations, "joint %s breaking/override" % j["name"])
        for ax in "xyz":
            check(getattr(c, "use_limit_lin_" + ax) and getattr(c, "use_limit_ang_" + ax)
                  and getattr(c, "use_spring_" + ax) and getattr(c, "use_spring_ang_" + ax), "joint %s axis %s flags" % (j["name"], ax))
        sw = lambda v: (v[0], v[2], v[1])
        want = dict(
            lin_lo=sw(j["lin_min"]), lin_hi=sw(j["lin_max"]),
            ang_lo=tuple(-a for a in sw(j["ang_max"])), ang_hi=tuple(-a for a in sw(j["ang_min"])))
        got = dict(
            lin_lo=(c.limit_lin_x_lower, c.limit_lin_y_lower, c.limit_lin_z_lower),
            lin_hi=(c.limit_lin_x_upper, c.limit_lin_y_upper, c.limit_lin_z_upper),
            ang_lo=(c.limit_ang_x_lower, c.limit_ang_y_lower, c.limit_ang_z_lower),
            ang_hi=(c.limit_ang_x_upper, c.limit_ang_y_upper, c.limit_ang_z_upper))
        for k in want:
            lim_err = max(lim_err, max(abs(a - b) for a, b in zip(want[k], got[k])))
        sl = (c.spring_stiffness_x, c.spring_stiffness_y, c.spring_stiffness_z)
        sa = (c.spring_stiffness_ang_x, c.spring_stiffness_ang_y, c.spring_stiffness_ang_z)
        spr_err = max(spr_err, max(abs(a - b) / max(1.0, abs(b)) for a, b in zip(sl + sa, sw(j["spring_lin"]) + sw(j["spring_ang"]))))
        dmp = (c.spring_damping_x, c.spring_damping_y, c.spring_damping_z, c.spring_damping_ang_x, c.spring_damping_ang_y, c.spring_damping_ang_z)
        key = (c.spring_type, tuple(sorted(set(round(d, 6) for d in dmp))))
        spring_types[str(key)] = spring_types.get(str(key), 0) + 1
        M = o.matrix_world
        jpos_err = max(jpos_err, max(abs(a - b) for a, b in zip((M[0][3], M[2][3], M[1][3]), j["pos"])))
        jrot_err = max(jrot_err, mat_angle(S3 @ M.to_3x3() @ S3, mmd_rot(j["rot"])))
    rep["joints"] = len(J)
    rep["joint_limit_max_abs_diff_vs_pmx_mapping"] = lim_err
    rep["joint_spring_max_rel_diff_vs_pmx"] = spr_err
    rep["joint_position_max_abs_diff_vs_pmx"] = jpos_err
    rep["joint_rotation_max_rad_vs_RyRxRz"] = jrot_err
    rep["joint_spring_type_and_damping"] = spring_types
    check(lim_err < 1e-6 and spr_err < 1e-6 and jpos_err < 1e-4 and jrot_err < 1e-4, "joint mapping differs: %r" % rep)

    # collision filtering: MMD's group/mask rule against what Blender disables
    idx = {by_name[r["name"]]: r["index"] for r in R}
    mmd_off = set()
    for a in R:
        for b in R:
            if a["index"] < b["index"]:
                if not (a["collide_mask"] >> b["group"] & 1 and b["collide_mask"] >> a["group"] & 1):
                    mmd_off.add((a["index"], b["index"]))
    bl_off_joint, bl_off_ncc, bl_on_joint = set(), set(), set()
    ncc = 0
    for o in rbw.constraints.objects:
        c = o.rigid_body_constraint
        pair = tuple(sorted((idx[c.object1], idx[c.object2])))
        if o.mmd_type == "NON_COLLISION_CONSTRAINT":
            check(c.type == "GENERIC" and c.disable_collisions and c.enabled and not any(
                getattr(c, "use_limit_%s_%s" % (k, a)) for k in ("lin", "ang") for a in "xyz"), "ncc %s not a free collision filter" % o.name)
            bl_off_ncc.add(pair)
            ncc += 1
        elif o.mmd_type == "JOINT":
            (bl_off_joint if c.disable_collisions else bl_on_joint).add(pair)
    bl_off = bl_off_joint | bl_off_ncc
    rep["mmd_noncolliding_pairs"] = len(mmd_off)
    rep["blender_disabled_pairs_by_joint"] = len(bl_off_joint)
    rep["blender_disabled_pairs_by_ncc"] = len(bl_off_ncc)
    rep["ncc_objects"] = ncc
    rep["blender_disabled_but_mmd_collides"] = len(bl_off - mmd_off)
    rep["mmd_noncolliding_but_blender_collides"] = len(mmd_off - bl_off)
    # of those, the pairs whose shapes are close at rest (bounding spheres within 1 unit)
    def brad(r):
        s = r["size"]
        return s[0] if r["shape"] == 0 else (math.sqrt(s[0] ** 2 + s[1] ** 2 + s[2] ** 2) if r["shape"] == 1 else s[0] + s[1] / 2)
    near = 0
    for a, b in mmd_off - bl_off:
        ra, rb_ = R[a], R[b]
        d = math.dist(ra["pos"], rb_["pos"]) - brad(ra) - brad(rb_)
        if d < 1.0:
            near += 1
    rep["mmd_noncolliding_but_blender_collides_within_1_unit_at_rest"] = near
    check(not (bl_off - mmd_off), "Blender disables collisions MMD keeps")
    rep["joint_pairs_colliding_in_both"] = len(bl_on_joint - mmd_off)

    rep["world"] = dict(
        enabled=rbw.enabled, gravity_blender=tuple(sc.gravity), use_gravity=sc.use_gravity,
        effector_gravity=rbw.effector_weights.gravity, effector_all=rbw.effector_weights.all,
        substeps_per_frame=rbw.substeps_per_frame, solver_iterations=rbw.solver_iterations,
        time_scale=rbw.time_scale, use_split_impulse=rbw.use_split_impulse,
        cache=(rbw.point_cache.frame_start, rbw.point_cache.frame_end), fps=sc.render.fps / sc.render.fps_base,
        step_hz=sc.render.fps / sc.render.fps_base * rbw.substeps_per_frame * rbw.time_scale)
    return rep


# ---------------------------------------------------------------- variant settings

def apply_variant(var, length):
    sc = bpy.context.scene
    rbw = sc.rigidbody_world
    sc.render.fps, sc.render.fps_base = FPS, 1.0
    sc.frame_start, sc.frame_end = START, START + length
    sc.use_gravity = True
    sc.gravity = (0.0, 0.0, -var["gravity"])  # MMD -Y is Blender -Z
    rbw.enabled = True
    rbw.time_scale = 1.0
    rbw.use_split_impulse = False
    rbw.substeps_per_frame = var["substeps"]
    rbw.solver_iterations = var["iterations"]
    rbw.point_cache.frame_start = START
    rbw.point_cache.frame_end = START + length
    rbw.effector_weights.gravity = 1.0
    rbw.effector_weights.all = 1.0
    if var["spring"] == "SPRING1_D1":
        # btGeneric6DofSpringConstraint with Bullet's own spring damping 1.0: Blender passes
        # 1 - damping to Bullet for this spring type (rb_bullet_api.cpp), so 0 here.
        for o in rbw.constraints.objects:
            if o.mmd_type == "JOINT":
                c = o.rigid_body_constraint
                c.spring_type = "SPRING1"
                for k in ("x", "y", "z", "ang_x", "ang_y", "ang_z"):
                    setattr(c, "spring_damping_" + k, 0.0)
    else:
        check(var["spring"] == "AS_BUILT", "unknown spring setting")


# ---------------------------------------------------------------- per-frame recording

def read_frame(arm, names, bodies, mats=None):
    """Bone heads and body positions in MMD axes. With `mats` (an array), also append every body's
    Blender-space world matrix (3 rows x 4) for the joint-limit analysis in verify_physics.py."""
    dg = bpy.context.evaluated_depsgraph_get()
    epb = arm.evaluated_get(dg).pose.bones
    bones = array.array("f")
    for n in names:
        h = epb[n].head
        bones.extend((h[0], h[2], h[1]))
    bod = array.array("f")
    for o in bodies:
        M = o.evaluated_get(dg).matrix_world
        bod.extend((M[0][3], M[2][3], M[1][3]))
        if mats is not None:
            mats.extend((M[0][0], M[0][1], M[0][2], M[0][3], M[1][0], M[1][1], M[1][2], M[1][3], M[2][0], M[2][1], M[2][2], M[2][3]))
    return bones, bod


def joint_table(pmx):
    """Per PMX joint, what Bullet is given: the joint's Blender world matrix at the start frame,
    the two bodies (PMX indices) and the limits/springs in Blender axes."""
    R = pmx["rigids"]
    rindex = {r["name"]: r["index"] for r in R}
    idx = {}
    by_jname = {}
    for o in bpy.data.objects:
        if o.mmd_type == "RIGID_BODY":
            idx[o] = rindex[o.mmd_rigid.name_j]
        elif o.mmd_type == "JOINT":
            by_jname.setdefault(o.mmd_joint.name_j, []).append(o)
    out = [None] * len(pmx["joints"])
    used = set()
    for j in pmx["joints"]:
        o = next(o for o in by_jname[j["name"]] if o not in used
                 and idx.get(o.rigid_body_constraint.object1) == j["a"] and idx.get(o.rigid_body_constraint.object2) == j["b"])
        used.add(o)
        c = o.rigid_body_constraint
        g = lambda pre: [getattr(c, pre % ax) for ax in "xyz"]
        out[j["index"]] = {
            "name": j["name"], "a": j["a"], "b": j["b"], "M": [list(r) for r in o.matrix_world],
            "lin_lo": g("limit_lin_%s_lower"), "lin_hi": g("limit_lin_%s_upper"),
            "ang_lo": g("limit_ang_%s_lower"), "ang_hi": g("limit_ang_%s_upper"),
            "k_lin": g("spring_stiffness_%s"), "k_ang": g("spring_stiffness_ang_%s"),
            "disable_collisions": c.disable_collisions}
    bodies = [None] * len(R)
    for o, i in idx.items():
        bodies[i] = {"name": R[i]["name"], "M": [list(r) for r in o.matrix_world], "mode": R[i]["mode"]}
    return {"joints": out, "bodies": bodies}


def write_dump(path, pmx, flat):
    lines = []
    for i, pb in enumerate(pmx["bones"]):
        x, y, z = flat[3 * i:3 * i + 3]
        lines.append("%d\t%s\t%.9g\t%.9g\t%.9g\n" % (pb["index"], pb["name"], x, y, z))
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.writelines(lines)


def check_keys(mo, arm, names_by_j):
    """At every whole frame, each keyed bone's Blender local rotation/location must equal my own
    conversion of the motion format's exact value. At every half frame, measure how far the
    animation (component-wise linear between the per-frame keys, normalised: nlerp) is from the
    format's slerp. Runs with the rigid-body world muted so nothing is simulated here."""
    sc = bpy.context.scene
    rbw = sc.rigidbody_world
    was = rbw.enabled if rbw else None
    if rbw:
        rbw.enabled = False
    keyed = list(mo["blocks"][0]["bones"])
    err = {"whole": [0.0, 0.0], "half": [0.0, 0.0]}
    for f in range(mo["length"] + 1):
        for sub, kind in ((0.0, "whole"), (0.5, "half")):
            if sub and f == mo["length"]:
                continue
            sc.frame_set(START + f, subframe=sub)
            bones, _, _ = eval_motion(mo, f + sub)
            for n in keyed:
                b = arm.pose.bones[names_by_j[n]]
                B3 = b.bone.matrix_local.to_3x3()
                t, q = bones[n]
                e = err[kind]
                e[0] = max(e[0], quat_angle(mmd_quat_to_blender_local(q, B3), b.rotation_quaternion))
                e[1] = max(e[1], (B3.transposed() @ S3 @ Vector(t) * SCALE - b.location).length)
    sc.frame_set(START)
    if rbw:
        rbw.enabled = was
    check(err["whole"][0] < 2e-6 and err["whole"][1] < 2e-6, "VMD keys differ from the motion: %r" % err)
    return {"whole_frame_rotation_max_rad": err["whole"][0], "whole_frame_location_max": err["whole"][1],
            "half_frame_rotation_max_rad_vs_slerp": err["half"][0], "half_frame_location_max": err["half"][1]}


def mark_outdated():
    """Force a rebuild of the Bullet world (new bodies, zero velocity) at the next START -> START+1
    step: any substeps change runs rna_RigidBodyWorld_reset, which flags the cache outdated."""
    rbw = bpy.context.scene.rigidbody_world
    n = rbw.substeps_per_frame
    rbw.substeps_per_frame = n + 1
    rbw.substeps_per_frame = n


# ---------------------------------------------------------------- commands

def cmd_build_rig(blend_out, diag_out):
    enable_addon()
    pmx = pmxphys.read(PMX_PATH)
    root = import_model(physics=True)
    t_build = build_rig(root)
    _, arm = find_model()
    bpy.context.scene.frame_set(START)
    rep = setup_report(pmx, arm, None)
    rep["build_seconds"] = t_build
    os.makedirs(os.path.dirname(blend_out), exist_ok=True)
    with open(os.path.join(os.path.dirname(diag_out), "rig_joints.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump(joint_table(pmx), f, ensure_ascii=False)
    bpy.ops.wm.save_as_mainfile(filepath=blend_out, copy=True, compress=False)
    with open(diag_out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(rep, f, ensure_ascii=False, indent=1)
    print("RIG OK", json.dumps({k: rep[k] for k in ("rigid_bodies", "joints", "ncc_objects", "build_seconds")}))


def cmd_run(motion_path, out_dir, work_dir, variant, rig=None, fresh=False, restart=0, bake_first=False):
    t0 = time.time()
    mo = parse_motion(motion_path)
    var = VARIANTS[variant]
    physics = var is not None
    enable_addon()
    pmx = pmxphys.read(PMX_PATH)
    if mo["blocks"][0]["morphs"] or any(b["morphs"] for b in mo["blocks"]):
        # morphs cannot move bones in this model: every morph is a vertex morph
        check(all(m["type"] == 1 for m in pmx["morphs"]), "motion has morphs and the model has non-vertex morphs")
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(work_dir, exist_ok=True)
    diag = {"motion": mo["name"], "variant": variant, "settings": var, "start_blender_frame": START}
    vmd_path = os.path.join(work_dir, mo["name"] + ".vmd")
    has_keys, note = motion_vmd(mo, vmd_path)
    if note:
        diag["vmd_note"] = note
    # the rig is built at the rest pose; that equals the frame-0 pose only if every keyed value is rest there
    b0, _, ik0 = eval_motion(mo, 0)
    rest0 = all(max(abs(c) for c in t) < 1e-12 and abs(abs(q[3]) - 1) < 1e-12 for t, q in b0.values()) and all(ik0.values())
    if physics and rig and not fresh:
        check(rest0, "frame 0 of %s is not the rest pose; run it with --fresh" % mo["name"])
        bpy.ops.wm.open_mainfile(filepath=rig)
        bpy.context.preferences.use_preferences_save = False
        check(hasattr(bpy.ops.mmd_tools, "import_vmd"), "mmd_tools not enabled after loading the rig")
        root, arm = find_model()
        check(root.mmd_root.is_built, "loaded rig is not built")
        diag["rig"] = "loaded " + os.path.basename(rig)
        if has_keys:
            import_vmd(root, vmd_path)
    else:
        root = import_model(physics)
        _, arm = find_model()
        if has_keys:
            import_vmd(root, vmd_path)
        if physics:
            bpy.context.scene.frame_set(START)
            diag["build_seconds"] = build_rig(root)
            diag["rig"] = "built in this process at the frame-0 pose"
    sc = bpy.context.scene
    sc.render.fps, sc.render.fps_base = FPS, 1.0
    sc.frame_start, sc.frame_end = START, START + mo["length"]
    for o in (root, arm):
        check(o.matrix_world == Matrix.Identity(4), "%s is not at the origin" % o.name)
    names = pmx_bone_list(arm, pmx)
    names_by_j = {pb["name"]: n for pb, n in zip(pmx["bones"], names)}
    for b in mo["blocks"][0]["bones"]:
        check(b in names_by_j, "motion bone %r not in model" % b)
    diag["key_check"] = check_keys(mo, arm, names_by_j) if has_keys else "no keys (rest throughout)"
    diag["ik_constraints"] = {pb.mmd_bone.name_j: [c.iterations, c.chain_count, c.mute, c.influence]
                              for pb in arm.pose.bones for c in pb.constraints if c.type == "IK"}
    bodies = []
    if physics:
        apply_variant(var, mo["length"])
        by_name = {o.mmd_rigid.name_j: o for o in bpy.data.objects if o.mmd_type == "RIGID_BODY"}
        bodies = [by_name[r["name"]] for r in pmx["rigids"]]

    # ---- simulate: start frame, then every frame in order
    sc.frame_set(START)
    if physics:
        diag["setup"] = setup_report(pmx, arm, variant)
        mark_outdated()
    sc.frame_set(START)
    t_sim = time.time()
    if physics and bake_first:
        # bake the whole range before reading anything; the loop below then reads the bake
        rbw = sc.rigidbody_world
        with bpy.context.temp_override(scene=sc, point_cache=rbw.point_cache):
            r = bpy.ops.ptcache.bake(bake=True)
        check(r == {"FINISHED"} and rbw.point_cache.is_baked, "bake failed: %r" % (r,))
        diag["bake_first"] = {"bake_seconds": time.time() - t_sim, "info": rbw.point_cache.info}
        sc.frame_set(START)
    trace_b, trace_r, mats = array.array("f"), array.array("f"), array.array("f")
    samples = set(mo["samples"])
    mat_frames = sorted(samples | {0, mo["length"]})
    for f in range(0, mo["length"] + 1):
        if f > 0:
            sc.frame_set(START + f)
        check(sc.frame_current == START + f, "frame did not advance")
        fb, fr = read_frame(arm, names, bodies, mats if (physics and f in mat_frames) else None)
        bad = [i for i, v in enumerate(fb) if not math.isfinite(v)] + [i for i, v in enumerate(fr) if not math.isfinite(v)]
        check(not bad, "non-finite values at frame %d" % f)
        trace_b.extend(fb)
        trace_r.extend(fr)
        if f in samples:
            write_dump(os.path.join(out_dir, "%s.f%04d.bones.txt" % (mo["name"], f)), pmx, fb)
    diag["sim_seconds"] = time.time() - t_sim
    if physics:
        diag["cache_after_run"] = dict(is_baked=sc.rigidbody_world.point_cache.is_baked, info=sc.rigidbody_world.point_cache.info)
    with open(os.path.join(work_dir, mo["name"] + ".bones.f32"), "wb") as f:
        trace_b.tofile(f)
    if bodies:
        with open(os.path.join(work_dir, mo["name"] + ".bodies.f32"), "wb") as f:
            trace_r.tofile(f)
        with open(os.path.join(work_dir, mo["name"] + ".bodymats.f32"), "wb") as f:
            mats.tofile(f)
        diag["bodymat_frames"] = mat_frames
    nb, nr = len(names), len(bodies)

    # ---- extra checks
    if physics and restart:
        sc.frame_set(START)
        mark_outdated()
        sc.frame_set(START)
        worst = 0.0
        per_frame = []
        t = time.time()
        for f in range(0, restart + 1):
            if f > 0:
                sc.frame_set(START + f)
            fb, fr = read_frame(arm, names, bodies)
            ref = trace_b[f * nb * 3:(f + 1) * nb * 3]
            refr = trace_r[f * nr * 3:(f + 1) * nr * 3]
            d = max(abs(a - b) for a, b in zip(fb, ref))
            per_frame.append([d, max(abs(a - b) for a, b in zip(fr, refr))])
            worst = max(worst, d)
        diag["restart_check"] = {"frames": restart, "max_abs_diff_vs_first_pass": worst,
                                 "per_frame_max_diff_bones_bodies": per_frame,
                                 "seconds_per_frame": (time.time() - t) / restart,
                                 "first_pass_seconds_per_frame": diag["sim_seconds"] / mo["length"]}
    diag["bones"], diag["bodies"], diag["frames"] = nb, nr, mo["length"] + 1
    diag["total_seconds"] = time.time() - t0
    with open(os.path.join(work_dir, mo["name"] + ".diag.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump(diag, f, ensure_ascii=False, indent=1)
    print("PHYSICS OK", variant, mo["name"], "%.1fs" % diag["total_seconds"])


def main(argv):
    if argv[0] == "build-rig":
        cmd_build_rig(argv[1], argv[2])
    elif argv[0] == "run":
        pos, opts = [], {}
        it = iter(argv[1:])
        for a in it:
            if a == "--rig":
                opts["rig"] = next(it)
            elif a == "--fresh":
                opts["fresh"] = True
            elif a == "--restart":
                opts["restart"] = int(next(it))
            elif a == "--bake-first":
                opts["bake_first"] = True
            else:
                pos.append(a)
        cmd_run(*pos, **opts)
    else:
        raise CheckFailed("unknown command %r" % argv[0])


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:]
    try:
        main(argv)
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        os._exit(1)
    # Leave without Blender's normal shutdown: freeing a scene with tens of thousands of rigid-body
    # constraints crashes Blender 5.2.3 at exit (btRigidBody::removeConstraintRef from
    # BKE_rigidbody_free_constraint, after every output is written). Nothing is left to save.
    sys.stdout.flush()
    os._exit(0)
