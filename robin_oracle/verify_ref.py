"""Check ref/ against the PMX and against hand computations (see README.md).

    python -I verify_ref.py [--no-blender]

Pure Python apart from the extra Blender runs it starts (check poses and a
second full build for the determinism check; --no-blender skips those).
Everything "expected" here comes from pmxread.py and the pose files, not from
Blender or mmd_tools. "Measured" values come from ref/ (and, for bone
rotations, from work/<pose>.diag.json, which oracle_blender.py writes).
"""
import argparse
import hashlib
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pmxread  # noqa: E402

PMX_PATH = os.path.join(os.path.dirname(HERE), "知更鸟", "知更鸟.pmx")
REF = os.path.join(HERE, "ref")
WORK = os.path.join(HERE, "work")
POSES = os.path.join(HERE, "poses")
POSE_NAMES = ["p0_rest", "p1_upper_fk", "p2_legs_fk", "p3_legs_ik", "p4_root_move", "p5_morphs", "p6_combo"]

# ------------------------------------------------------------------ math (MMD axes, quaternions (w, x, y, z))
QI = (1.0, 0.0, 0.0, 0.0)


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def qmat(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def mv(m, v):
    return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])


def qrot(q, v):
    return mv(qmat(q), v)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def qpow(q, t):
    """slerp(identity, q, t) = q^t along the short arc; t may be negative."""
    if q[0] < 0:
        q = tuple(-c for c in q)
    s = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if s < 1e-15:
        return QI
    half = math.atan2(s, q[0])
    k = math.sin(t * half) / s
    return (math.cos(t * half), q[1] * k, q[2] * k, q[3] * k)


def mat_to_q(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    return qnorm(q)


def qangle(a, b):
    d = qmul(qconj(a), b)
    return 2 * math.atan2(math.sqrt(d[1] ** 2 + d[2] ** 2 + d[3] ** 2), abs(d[0]))


def deg(r):
    return math.degrees(r)


def mm(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mt(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


S3 = ((1, 0, 0), (0, 0, 1), (0, 1, 0))  # MMD <-> Blender axis swap


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return ((1, 0, 0), (0, c, -s), (0, s, c))


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0, s), (0, 1, 0), (-s, 0, c))


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def euler_from_mat(m, order):
    """Blender's euler conventions: 'XYZ' is R = Rz Ry Rx, 'ZYX' is R = Rx Ry Rz (principal solution)."""
    if order == "XYZ":
        return (math.atan2(m[2][1], m[2][2]), math.atan2(-m[2][0], math.hypot(m[0][0], m[1][0])), math.atan2(m[1][0], m[0][0]))
    if order == "ZYX":
        return (math.atan2(-m[1][2], m[2][2]), math.atan2(m[0][2], math.hypot(m[0][0], m[0][1])), math.atan2(-m[0][1], m[0][0]))
    raise ValueError(order)


def euler_to_mat(e, order):
    if order == "XYZ":
        return mm(_rz(e[2]), mm(_ry(e[1]), _rx(e[0])))
    if order == "ZYX":
        return mm(_rx(e[0]), mm(_ry(e[1]), _rz(e[2])))
    raise ValueError(order)


def mmdtools_append(info, q_src):
    """mmd_tools' inherited rotation, as its constraints compute it (see README): the source's
    local rotation, read in a Blender bone frame, split into Euler angles, each angle times the
    weight, rebuilt as XYZ Euler and applied in the owner's frame."""
    R = qmat(q_src)
    L = mm(mt(info["read_rest"]), mm(S3, mm(R, mm(S3, info["read_dummy_rest"]))))
    e = euler_from_mat(L, info["from_rotation_mode"])
    A = euler_to_mat(tuple(info["weight"] * x for x in e), info["to_euler_order"])
    Bo = info["owner_rest"]
    return mat_to_q(mm(S3, mm(Bo, mm(A, mm(mt(Bo), S3)))))


# ------------------------------------------------------------------ data

def read_pose(path):
    bones, morphs, iks = {}, {}, {}
    for line in open(path, encoding="utf-8"):
        line = line.rstrip("\n")
        if not line or line.startswith("#"):
            continue
        p = line.split("\t")
        if p[0] == "bone":
            v = [float(x) for x in p[2:9]]
            bones[p[1]] = (tuple(v[0:3]), qnorm((v[6], v[3], v[4], v[5])))  # stored (w,x,y,z)
        elif p[0] == "morph":
            morphs[p[1]] = float(p[2])
        elif p[0] == "ik":
            iks[p[1]] = p[2] == "1"
    return bones, morphs, iks


def read_verts(path, n):
    d = open(path, "rb").read()
    assert len(d) == 12 * n, "%s: %d bytes, want %d" % (path, len(d), 12 * n)
    f = struct.unpack("<%df" % (3 * n), d)
    return [f[3 * i:3 * i + 3] for i in range(n)]


def read_bones(path, pmx):
    out = []
    lines = open(path, "rb").read().decode("utf-8").split("\n")
    assert lines[-1] == "", "bone file must end with LF"
    lines = lines[:-1]
    assert len(lines) == len(pmx["bones"]), "%s: %d lines" % (path, len(lines))
    for i, line in enumerate(lines):
        idx, name, x, y, z = line.split("\t")
        assert int(idx) == i and name == pmx["bones"][i]["name"], "line %d is %s %s" % (i, idx, name)
        out.append((float(x), float(y), float(z)))
    return out


def read_diag(pose):
    d = json.load(open(os.path.join(WORK, pose + ".diag.json"), encoding="utf-8"))
    return d, {name: (tuple(pos), mat_to_q(R)) for name, pos, R in d["bone_world"]}


# ------------------------------------------------------------------ own FK + skinning (MMD semantics as I understand them)

class FK:
    """World transforms from PMX rest positions + pose keys.

    local rotation = key rotation * (append source's local rotation)^weight   (append applied first)
    world rotation = parent world rotation * local rotation
    world position = parent world position + parent world rotation * (rest - parent rest + key translation)
    No IK solving: bones in `override` take their local rotation from there instead.
    """

    def __init__(self, pmx, pose_bones, override=None, appends=None):
        """appends=None: inherited rotation = slerp(identity, source, w) (MMD).
        appends=<diag['appends']>: mmd_tools' Euler-angle scaling instead."""
        self.B = pmx["bones"]
        self.idx = {b["name"]: b["index"] for b in self.B}
        self.key = {self.idx[n]: v for n, v in pose_bones.items()}
        self.override = override or {}
        self.appends = appends
        self._local = {}
        self.R = [None] * len(self.B)
        self.P = [None] * len(self.B)
        for i in range(len(self.B)):
            self.world(i)

    def local(self, i):
        if i in self._local:
            return self._local[i]
        if i in self.override:
            q = self.override[i]
        else:
            b = self.B[i]
            q = self.key.get(i, ((0, 0, 0), QI))[1]
            assert not b.get("inherit_loc"), "inherited translation not implemented"
            if b.get("inherit_rot"):
                src = b["inherit_parent"]
                if self.appends is None:
                    q = qmul(q, qpow(self.local(src), b["inherit_weight"]))
                else:
                    q = qmul(q, mmdtools_append(self.appends[b["name"]], self.local(src)))
        self._local[i] = q
        return q

    def world(self, i):
        if self.R[i] is not None:
            return self.R[i], self.P[i]
        b = self.B[i]
        t = self.key.get(i, ((0, 0, 0), QI))[0]
        if b["parent"] < 0:
            Rp, Pp, restp = QI, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        else:
            Rp, Pp = self.world(b["parent"])
            restp = self.B[b["parent"]]["pos"]
        self.P[i] = add(Pp, qrot(Rp, add(sub(b["pos"], restp), t)))
        self.R[i] = qmul(Rp, self.local(i))
        return self.R[i], self.P[i]


def skin(pmx, fk, morph_weights=None):
    pos = list(pmx["positions"])
    if morph_weights:
        by_name = {m["name"]: m for m in pmx["morphs"]}
        pos = [list(p) for p in pos]
        for name, w in morph_weights.items():
            for vi, off in by_name[name]["offsets"]:
                for k in range(3):
                    pos[vi][k] += w * off[k]
    mats = [qmat(r) for r in fk.R]
    out = []
    B = pmx["bones"]
    for v, (t, bs, ws) in zip(pos, pmx["skin"]):
        acc = [0.0, 0.0, 0.0]
        for bi, w in zip(bs, ws):
            if w == 0.0:
                continue
            p = add(fk.P[bi], mv(mats[bi], sub(v, B[bi]["pos"])))
            acc[0] += w * p[0]
            acc[1] += w * p[1]
            acc[2] += w * p[2]
        out.append(tuple(acc))
    return out


def descendants(pmx, roots):
    kids = {}
    for b in pmx["bones"]:
        kids.setdefault(b["parent"], []).append(b["index"])
    out, stack = set(), list(roots)
    while stack:
        i = stack.pop()
        if i in out:
            continue
        out.add(i)
        stack.extend(kids.get(i, []))
    return out


def fmt(v):
    return "(%.6f, %.6f, %.6f)" % tuple(v)


# ------------------------------------------------------------------ report pieces

def section(t):
    print("\n== " + t)


def rest_check(pmx, name, label):
    V = read_verts(os.path.join(REF if label is None else label, name + ".verts.bin"), len(pmx["positions"]))
    Bn = read_bones(os.path.join(REF if label is None else label, name + ".bones.txt"), pmx)
    errs = [max(abs(a - b) for a, b in zip(v, p)) for v, p in zip(V, pmx["positions"])]
    worst = max(range(len(errs)), key=errs.__getitem__)
    exact = sum(1 for e in errs if e == 0.0)
    srt = sorted(errs)
    print("  vertices: max |ref - PMX| = %.3g (vertex %d, bones %s); bit-equal %d of %d; median %.2g; 99th pct %.2g; >1e-5: %d"
          % (errs[worst], worst, [pmx["bones"][b]["name"] for b, w in zip(*pmx["skin"][worst][1:]) if w], exact, len(errs),
             srt[len(srt) // 2], srt[int(len(srt) * 0.99)], sum(1 for e in errs if e > 1e-5)))
    berr = [max(abs(a - b) for a, b in zip(p, bb["pos"])) for p, bb in zip(Bn, pmx["bones"])]
    order = sorted(range(len(berr)), key=lambda i: -berr[i])
    print("  bones:    max |ref - PMX| = %.3g (%s); bit-equal %d of %d; >1e-5: %d; worst: %s"
          % (berr[order[0]], pmx["bones"][order[0]]["name"], sum(1 for e in berr if e == 0.0), len(berr),
             sum(1 for e in berr if e > 1e-5), ", ".join("%s %.2g" % (pmx["bones"][i]["name"], berr[i]) for i in order[:6])))
    I = {b["name"]: b["index"] for b in pmx["bones"]}
    legs = descendants(pmx, [I["腰キャンセル左"], I["腰キャンセル右"]])
    legv = [any(w and bi in legs for bi, w in zip(bs, ws)) for t, bs, ws in pmx["skin"]]
    print("  split:    legs (%d bones below 腰キャンセル左/右, %d vertices weighted to them): vertex max %.2g, bone max %.2g | rest of the model: vertex max %.2g, bone max %.2g"
          % (len(legs), sum(legv), max(e for e, l in zip(errs, legv) if l), max(berr[i] for i in legs),
             max(e for e, l in zip(errs, legv) if not l), max(berr[i] for i in range(len(berr)) if i not in legs)))
    return errs[worst], berr[order[0]]


def fk_compare(pmx, pose, ref_dir=REF, ik_links_from_blender=False, diag_dir=None):
    bones, morphs, iks = read_pose(os.path.join(POSES if ref_dir == REF else ref_dir, pose + ".pose.txt"))
    V = read_verts(os.path.join(ref_dir, pose + ".verts.bin"), len(pmx["positions"]))
    Bp = read_bones(os.path.join(ref_dir, pose + ".bones.txt"), pmx)
    d, bw = read_diag(pose) if diag_dir is None else (None, {n: (tuple(p), mat_to_q(R)) for n, p, R in json.load(open(os.path.join(diag_dir, pose + ".diag.json"), encoding="utf-8"))["bone_world"]})
    B = pmx["bones"]
    override = {}
    if ik_links_from_blender:
        for b in B:
            if "ik" in b:
                for lk in b["ik"]["links"]:
                    i = lk["bone"]
                    par = B[i]["parent"]
                    override[i] = qnorm(qmul(qconj(bw[B[par]["name"]][1]), bw[B[i]["name"]][1]))
    appends = json.load(open(os.path.join(diag_dir or WORK, pose + ".diag.json"), encoding="utf-8"))["appends"]
    # (a) mmd_tools' own append rule modelled: should agree with Blender everywhere, to float noise
    fkm = FK(pmx, bones, override, appends=appends)
    Em = skin(pmx, fkm, morphs)
    bm = max((dist(Bp[i], fkm.P[i]), i) for i in range(len(B)))
    am = max((qangle(bw[b["name"]][1], fkm.R[i]), i) for i, b in enumerate(B))
    vm = max((dist(a, b), i) for i, (a, b) in enumerate(zip(V, Em)))
    print("    with mmd_tools' Euler-scaling append rule: all %d bones max pos diff %.3g (%s), max rot diff %.3g deg (%s); all %d verts max diff %.3g (vertex %d)"
          % (len(B), bm[0], B[bm[1]]["name"], deg(am[0]), B[am[1]]["name"], len(V), vm[0], vm[1]))
    # (b) MMD's slerp append rule
    fk = FK(pmx, bones, override)
    print("    with slerp (MMD) append rule:")
    # bones whose rotation uses a fractional/negative append of a rotated source (mmd_tools approximates these)
    frac = set()
    for b in B:
        if b.get("inherit_rot") and b["inherit_weight"] not in (1.0, -1.0) and qangle(fk.local(b["inherit_parent"]), QI) > 1e-9:
            frac.add(b["index"])
    frac_tree = descendants(pmx, frac)
    rows = []
    for i, b in enumerate(B):
        rows.append((dist(Bp[i], fk.P[i]), qangle(bw[b["name"]][1], fk.R[i]), i))
    E = skin(pmx, fk, morphs)
    verr = [dist(a, b) for a, b in zip(V, E)]
    touched = [any(w and bi in frac_tree for bi, w in zip(bs, ws)) for t, bs, ws in pmx["skin"]]
    # bones that depend on an IK solution (IK link bones, their descendants, and bones inheriting from those)
    ik_tree = set()
    if ik_links_from_blender:
        ik_tree = descendants(pmx, override.keys())
        while True:
            more = {b["index"] for b in B if b.get("inherit_rot") and b["inherit_parent"] in ik_tree} - ik_tree
            if not more:
                break
            ik_tree |= descendants(pmx, more)
    ik_touched = [any(w and bi in ik_tree for bi, w in zip(bs, ws)) for t, bs, ws in pmx["skin"]]
    approx = {"pose": pose,
              "inherit_approx_bones": sorted(frac_tree), "inherit_approx_vertices": [i for i, t in enumerate(touched) if t],
              "ik_solution_bones": sorted(ik_tree), "ik_solution_vertices": [i for i, t in enumerate(ik_touched) if t],
              "slerp_minus_ref_vertex_distance_max": max(verr) if verr else 0.0}
    rest_v = [i for i in range(len(V)) if not touched[i] and not ik_touched[i]]
    approx["other_vertices_max_distance_to_slerp_fk"] = max(verr[i] for i in rest_v)
    approx["other_bones_max_distance_to_slerp_fk"] = max(rows[i][0] for i in range(len(B)) if i not in frac_tree and i not in ik_tree)
    if ref_dir == REF:
        with open(os.path.join(WORK, pose + ".approx.json"), "w", encoding="utf-8", newline="\n") as f:
            json.dump(approx, f, ensure_ascii=False)
        # secondary dump: my own FK with slerp appends (IK link rotations copied from Blender in IK poses)
        sd = os.path.join(WORK, "slerp_fk")
        os.makedirs(sd, exist_ok=True)
        with open(os.path.join(sd, pose + ".verts.bin"), "wb") as f:
            f.write(struct.pack("<%df" % (3 * len(E)), *[c for v in E for c in v]))
        with open(os.path.join(sd, pose + ".bones.txt"), "w", encoding="utf-8", newline="\n") as f:
            f.writelines("%d\t%s\t%.9g\t%.9g\t%.9g\n" % (i, b["name"], *fk.P[i]) for i, b in enumerate(B))

    def summary(sel_b, sel_v, label):
        rb = [rows[i] for i in sel_b]
        if rb:
            wp = max(rb)
            wa = max(rb, key=lambda r: r[1])
            print("    %-34s bones %4d: max pos diff %.3g (%s), max rot diff %.3g deg (%s)"
                  % (label, len(rb), wp[0], B[wp[2]]["name"], deg(wa[1]), B[wa[2]]["name"]))
        vs = [verr[i] for i in sel_v]
        if vs:
            k = max(sel_v, key=verr.__getitem__)
            print("    %-34s verts %5d: max diff %.3g (vertex %d), >1e-4: %d"
                  % ("", len(vs), verr[k], k, sum(1 for e in vs if e > 1e-4)))

    allb = range(len(B))
    summary([i for i in allb if i not in frac_tree], [i for i in range(len(V)) if not touched[i]],
            "not downstream of a fractional append")
    if frac_tree:
        summary(sorted(frac_tree), [i for i in range(len(V)) if touched[i]], "downstream of a fractional append")
        top = sorted((r for r in rows if r[2] in frac), key=lambda r: -r[1])
        print("    fractional-append bones, Blender vs slerp: " +
              ", ".join("%s(w=%g) %.3f deg" % (B[i]["name"], B[i]["inherit_weight"], deg(a)) for p, a, i in top))
    return approx


# ------------------------------------------------------------------ main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-blender", action="store_true", help="skip the checks that start Blender")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    pmx = pmxread.read(PMX_PATH)
    B = pmx["bones"]
    I = {b["name"]: b["index"] for b in B}
    nv = len(pmx["positions"])

    section("0. Inputs")
    print("  PMX (pmxread.py, no Blender): %d vertices, %d bones, %d morphs" % (nv, len(B), len(pmx["morphs"])))
    for p in POSE_NAMES:
        vb = os.path.getsize(os.path.join(REF, p + ".verts.bin"))
        read_bones(os.path.join(REF, p + ".bones.txt"), pmx)
        print("  ref/%s: verts.bin %d bytes, bones.txt %d lines in PMX order" % (p, vb, len(B)))
    # Blender evaluates in dependency order; MMD in (transform layer, index) order. They agree when
    # every dependency points from earlier to later in MMD's order.
    order = lambda i: (B[i]["layer"], i)
    bad = []
    for b in B:
        i = b["index"]
        if b["parent"] >= 0 and order(b["parent"]) > order(i):
            bad.append("parent %s after child %s" % (B[b["parent"]]["name"], b["name"]))
        if b.get("inherit_rot") and order(b["inherit_parent"]) > order(i):
            bad.append("inherit source %s after %s" % (B[b["inherit_parent"]]["name"], b["name"]))
        if "ik" in b:
            for j in [b["ik"]["target"]] + [lk["bone"] for lk in b["ik"]["links"]]:
                if order(j) > order(i):
                    bad.append("IK target/link %s after IK bone %s" % (B[j]["name"], b["name"]))
    for b in B:
        if b.get("inherit_rot"):
            src = b["inherit_parent"]
            for ikb in B:
                if "ik" in ikb and src in [lk["bone"] for lk in ikb["ik"]["links"]] and order(ikb["index"]) > order(b["index"]):
                    bad.append("%s inherits from IK link %s but comes before IK bone %s" % (b["name"], B[src]["name"], ikb["name"]))
    print("  transform order (layer, index) vs dependencies: %s" % ("consistent (%d bones)" % len(B) if not bad else "%d conflicts: %s" % (len(bad), "; ".join(bad[:10]))))
    print("  bones transformed after physics: %d" % sum(1 for b in B if b["flags"] & 0x1000))

    section("1. Rest pose (ref/p0_rest vs positions stored in the PMX)")
    rest_check(pmx, "p0_rest", None)

    extra = os.path.join(WORK, "checks")
    if not a.no_blender:
        import build_ref
        os.makedirs(extra, exist_ok=True)
        ikoff = "".join("ik\t%s\t0\n" % b["name"] for b in B if "ik" in b)
        open(os.path.join(extra, "c0_rest_ikoff.pose.txt"), "w", encoding="utf-8", newline="\n").write(
            "# check pose: rest with every IK off\n" + ikoff)
        p3 = open(os.path.join(POSES, "p3_legs_ik.pose.txt"), encoding="utf-8").read()
        open(os.path.join(extra, "c3_legs_ik_off.pose.txt"), "w", encoding="utf-8", newline="\n").write(
            "# check pose: p3_legs_ik with every IK off\n" + p3 + ikoff)
        for n in ("c0_rest_ikoff", "c3_legs_ik_off"):
            ok, text = build_ref.run_pose(os.path.join(extra, n + ".pose.txt"), extra, extra)
            assert ok, text
    if os.path.exists(os.path.join(extra, "c0_rest_ikoff.verts.bin")):
        print("  same rest pose with all IK switched off (work/checks/c0_rest_ikoff):")
        rest_check(pmx, "c0_rest_ikoff", extra)

    section("2. Whole-model cross-check against my own FK + linear blend skinning (verify_ref.py, double precision)")
    print("  measured = ref/ and Blender's bone world matrices; expected = FK from PMX + pose file, run twice:")
    print("  once with mmd_tools' inherit rule modelled, once with MMD's slerp rule")
    print("  IK poses: the local rotations of IK link bones (足/ひざ/足首) are taken from Blender, everything else is FK")
    results = {}
    for p in POSE_NAMES:
        ikp = p in ("p3_legs_ik", "p4_root_move", "p6_combo")
        print("  %s%s" % (p, " (IK links from Blender)" if ikp else ""))
        results[p] = fk_compare(pmx, p, ik_links_from_blender=ikp)
    if os.path.exists(os.path.join(extra, "c3_legs_ik_off.verts.bin")):
        print("  work/checks/c3_legs_ik_off (p3 with IK off; pure FK, nothing taken from Blender)")
        fk_compare(pmx, "c3_legs_ik_off", ref_dir=extra, diag_dir=extra)

    section("3. Inherited rotation, computed by hand from the PMX and the pose files")
    q = lambda pose, n: read_pose(os.path.join(POSES, pose + ".pose.txt"))[0].get(n, ((0, 0, 0), QI))[1]
    P = lambda n: B[I[n]]["pos"]

    def bonepos(pose, n):
        return read_bones(os.path.join(REF, pose + ".bones.txt"), pmx)[I[n]]

    # 3a. weight -1 (腰キャンセル左 <- 腰) and +1 (左足D <- 左足), p2 (IK off)
    pose = "p2_legs_fk"
    qk, ql, qf = q(pose, "腰"), q(pose, "下半身"), q(pose, "左足")
    print("  [%s] 腰キャンセル左 <- 腰 (w=%g), 左足D <- 左足 (w=%g); 全ての親..グルーブ and 腰's ancestors at rest"
          % (pose, B[I["腰キャンセル左"]]["inherit_weight"], B[I["左足D"]]["inherit_weight"]))
    p_koshi = P("腰")
    p_low = add(p_koshi, qrot(qk, sub(P("下半身"), P("腰"))))
    R_low = qmul(qk, ql)
    p_cancel = add(p_low, qrot(R_low, sub(P("腰キャンセル左"), P("下半身"))))
    R_cancel = qmul(R_low, qconj(qk))                         # w = -1: 腰^-1
    R_leg = qmul(R_cancel, qf)
    R_legD = qmul(R_cancel, qf)                               # w = +1: 左足
    p_legD = add(p_cancel, qrot(R_cancel, sub(P("左足D"), P("腰キャンセル左"))))
    exp_kneeD = add(p_legD, qrot(R_legD, sub(P("左ひざD"), P("左足D"))))
    exp_knee = add(add(p_cancel, qrot(R_cancel, sub(P("左足"), P("腰キャンセル左")))), qrot(R_leg, sub(P("左ひざ"), P("左足"))))
    no_cancel = add(add(p_cancel, qrot(R_low, sub(P("左足"), P("腰キャンセル左")))), qrot(qmul(R_low, qf), sub(P("左ひざ"), P("左足"))))
    no_inherit = add(p_legD, qrot(R_cancel, sub(P("左ひざD"), P("左足D"))))
    _, bw = read_diag(pose)
    for label, n, e, alt, altlabel in (("w=-1", "左ひざ", exp_knee, no_cancel, "if 腰キャンセル had no inherit"),
                                       ("w=+1", "左ひざD", exp_kneeD, no_inherit, "if 左足D had no inherit")):
        m = bonepos(pose, n)
        print("    %s  %s position: expected %s measured %s |diff| %.3g   (%s: %s, %.3g away)"
              % (label, n, fmt(e), fmt(m), dist(e, m), altlabel, fmt(alt), dist(alt, m)))
    print("    w=-1  腰キャンセル左 world rotation: angle(expected 腰*下半身*腰^-1, Blender) = %.3g deg"
          % deg(qangle(R_cancel, bw["腰キャンセル左"][1])))
    print("    w=+1  左足D world rotation: angle(expected, Blender) = %.3g deg; angle(左足D, 左足) in Blender = %.3g deg"
          % (deg(qangle(R_legD, bw["左足D"][1])), deg(qangle(bw["左足D"][1], bw["左足"][1]))))

    # 3b. weight -1 (左肩C <- 左肩P), p1
    pose = "p1_upper_fk"
    q1, q2, qP, qS, qA = q(pose, "上半身"), q(pose, "上半身2"), q(pose, "左肩P"), q(pose, "左肩"), q(pose, "左腕")
    p_u = P("上半身")
    p_u1 = add(p_u, qrot(q1, sub(P("上半身1"), P("上半身"))))
    p_u2 = add(p_u1, qrot(q1, sub(P("上半身2"), P("上半身1"))))
    R_u2 = qmul(q1, q2)
    p_sP = add(p_u2, qrot(R_u2, sub(P("左肩P"), P("上半身2"))))
    R_sP = qmul(R_u2, qP)
    p_s = add(p_sP, qrot(R_sP, sub(P("左肩"), P("左肩P"))))
    R_s = qmul(R_sP, qS)
    p_sC = add(p_s, qrot(R_s, sub(P("左肩C"), P("左肩"))))
    R_sC = qmul(R_s, qconj(qP))                               # w = -1: 左肩P^-1
    p_arm = add(p_sC, qrot(R_sC, sub(P("左腕"), P("左肩C"))))
    R_arm = qmul(R_sC, qA)
    exp_tw = add(p_arm, qrot(R_arm, sub(P("左腕捩"), P("左腕"))))
    alt_tw = add(p_arm, qrot(qmul(R_s, qA), sub(P("左腕捩"), P("左腕"))))
    m = bonepos(pose, "左腕捩")
    _, bw1 = read_diag(pose)
    print("  [%s] 左肩C <- 左肩P (w=%g)" % (pose, B[I["左肩C"]]["inherit_weight"]))
    print("    w=-1  左腕捩 position: expected %s measured %s |diff| %.3g   (if 左肩C had no inherit: %s, %.3g away)"
          % (fmt(exp_tw), fmt(m), dist(exp_tw, m), fmt(alt_tw), dist(alt_tw, m)))
    print("    w=-1  左肩C world rotation: angle(expected, Blender) = %.3g deg" % deg(qangle(R_sC, bw1["左肩C"][1])))

    # 3c. fractional weights: 左目 <- 両目 (0.9) and 左腕捩1/2/3 <- 左腕捩 (0.25/0.5/0.75), p1
    qN, qH, qE, qT = q(pose, "首"), q(pose, "頭"), q(pose, "両目"), q(pose, "左腕捩")
    R_head = qmul(qmul(R_u2, qN), qH)
    print("  [%s] fractional weights; expected = parent world rotation * slerp(identity, source rotation, w)" % pose)
    for n, Rpar, qsrc in (("左目", R_head, qE), ("右目", R_head, qE),
                          ("左腕捩1", R_arm, qT), ("左腕捩2", R_arm, qT), ("左腕捩3", R_arm, qT)):
        w = B[I[n]]["inherit_weight"]
        e = qmul(Rpar, qpow(qsrc, w))
        print("    w=%-5g %-6s world rotation: angle(expected, Blender) = %.4f deg   (source rotation %.2f deg; no-inherit would be %.2f deg off)"
              % (w, n, deg(qangle(e, bw1[n][1])), deg(qangle(qsrc, QI)), deg(qangle(Rpar, bw1[n][1]))))
    # vertices bound only to 左目 (BDEF1): position check with the hand rotation
    V1 = read_verts(os.path.join(REF, pose + ".verts.bin"), nv)
    eye = I["左目"]
    p_head = bonepos(pose, "頭")
    p_eye = add(p_head, qrot(R_head, sub(P("左目"), P("頭"))))
    R_eye = qmul(R_head, qpow(qE, B[eye]["inherit_weight"]))
    ids = [i for i, (t, bs, ws) in enumerate(pmx["skin"]) if t == 0 and bs[0] == eye]
    worst = max(dist(V1[i], add(p_eye, qrot(R_eye, sub(pmx["positions"][i], P("左目"))))) for i in ids)
    worst_alt = max(dist(V1[i], add(p_eye, qrot(R_head, sub(pmx["positions"][i], P("左目"))))) for i in ids)
    print("    w=0.9   %d vertices bound only to 左目: max |expected - measured| = %.3g (without the inherit they would be up to %.3g off)"
          % (len(ids), worst, worst_alt))

    # 3d. inheritance of IK-solved rotation: D bones follow the IK legs
    for pose in ("p3_legs_ik", "p6_combo"):
        _, bwi = read_diag(pose)
        print("  [%s] D bones copy the IK-solved leg (w=1): " % pose + ", ".join(
            "angle(%s, %s) = %.3g deg" % (d, s, deg(qangle(bwi[d][1], bwi[s][1])))
            for d, s in (("左足D", "左足"), ("左ひざD", "左ひざ"), ("左足首D", "左足首"), ("右足D", "右足"), ("右ひざD", "右ひざ"), ("右足首D", "右足首"))
            if True) + "; 左ひざ rotated %.2f deg from rest" % deg(qangle(bwi["左ひざ"][1], bwi["左足"][1])))

    section("4. Morphs (p5_morphs: morphs only)")
    V0 = read_verts(os.path.join(REF, "p0_rest.verts.bin"), nv)
    V5 = read_verts(os.path.join(REF, "p5_morphs.verts.bin"), nv)
    _, morphs, _ = read_pose(os.path.join(POSES, "p5_morphs.pose.txt"))
    by_name = {m["name"]: m for m in pmx["morphs"]}
    delta = {}
    for name, w in morphs.items():
        for vi, off in by_name[name]["offsets"]:
            d = delta.setdefault(vi, [0.0, 0.0, 0.0])
            for k in range(3):
                d[k] += w * off[k]
    moved = [vi for vi, d in delta.items() if any(d)]
    e_pmx = max(dist(V5[vi], add(pmx["positions"][vi], delta[vi])) for vi in moved)
    e_rel = max(dist(sub(V5[vi], V0[vi]), delta[vi]) for vi in moved)
    big = max(math.sqrt(sum(c * c for c in delta[vi])) for vi in moved)
    untouched = [i for i in range(nv) if i not in delta]
    same = sum(1 for i in untouched if V5[i] == V0[i])
    print("  morphs: " + ", ".join("%s=%g (%d offsets)" % (n, w, len(by_name[n]["offsets"])) for n, w in morphs.items()))
    print("  %d vertices have a non-zero summed offset (largest %.4f)" % (len(moved), big))
    print("  max |measured - (PMX position + sum w*offset)| = %.3g" % e_pmx)
    print("  max |(p5 - p0) - sum w*offset| = %.3g   (same bones in both, so this isolates the morph)" % e_rel)
    print("  vertices in no listed morph: %d, bit-identical to p0_rest: %d" % (len(untouched), same))

    section("5. IK")

    def leg_report(pose, ref_dir=REF, diag_dir=None):
        bp = read_bones(os.path.join(ref_dir, pose + ".bones.txt"), pmx)
        for side in ("左", "右"):
            hip, knee, ank, toe = (bp[I[side + n]] for n in ("足", "ひざ", "足首", "つま先"))
            ikb, tikb = bp[I[side + "足ＩＫ"]], bp[I[side + "つま先ＩＫ"]]
            thigh = dist(P(side + "足"), P(side + "ひざ"))
            shin = dist(P(side + "ひざ"), P(side + "足首"))
            foot = dist(P(side + "足首"), P(side + "つま先"))
            reach = dist(hip, ikb)
            a = math.acos(max(-1, min(1, ((thigh ** 2 + shin ** 2 - reach ** 2) / (2 * thigh * shin)))))
            kn = math.acos(max(-1, min(1, sum(x * y for x, y in zip(sub(hip, knee), sub(ank, knee))) / (dist(hip, knee) * dist(ank, knee)))))

            def vang(u, v):
                return deg(math.acos(max(-1, min(1, sum(x * y for x, y in zip(u, v)) / (math.sqrt(sum(x * x for x in u)) * math.sqrt(sum(x * x for x in v)))))))
            treach = dist(ank, tikb)
            leg_ok = abs(thigh - shin) <= reach <= thigh + shin
            rest_span = dist(P(side + "足"), P(side + "足首"))  # the knee limit forbids straightening past the rest bend
            print("    %s足 leg: ankle-target %.4g | hip-target %.4f vs thigh+shin %.4f (%s) | aim angle(hip->ankle, hip->target) %.4f deg | knee angle %.3f deg (law of cosines: %s) | thigh %.6f->%.6f shin %.6f->%.6f"
                  % (side, dist(ank, ikb), reach, thigh + shin, "reachable" if leg_ok else
                     "UNREACHABLE: straight-leg bound %.4f, bound with the knee at its rest bend %.4f" % (reach - thigh - shin, reach - rest_span),
                     vang(sub(ank, hip), sub(ikb, hip)), deg(kn), "%.3f" % deg(a) if leg_ok else "n/a", thigh, dist(hip, knee), shin, dist(knee, ank)))
            # the foot is one rigid link: the toe can reach the toe target only if it lies at foot length from the ankle
            toe_ok = abs(treach - foot) < 1e-3
            print("    %s足 toe: toe-target %.3g | ankle-toe target %.4f vs foot %.4f (%s) | aim angle(ankle->toe, ankle->toe target) %.4f deg | foot %.6f->%.6f"
                  % (side, dist(toe, tikb), treach, foot, "reachable" if toe_ok else "UNREACHABLE, best possible %.4f" % abs(foot - treach),
                     vang(sub(toe, ank), sub(tikb, ank)), foot, dist(ank, toe)))
        return bp

    def ik_angles(pose):
        _, bwi = read_diag(pose)
        out = []
        for side in ("左", "右"):
            for n in ("足", "ひざ", "足首"):
                par = B[B[I[side + n]]["parent"]]["name"]
                loc = qmul(qconj(bwi[par][1]), bwi[side + n][1])
                out.append("%s%s %.2f" % (side, n, deg(qangle(loc, QI))))
        return ", ".join(out)

    print("  PMX IK settings: " + "; ".join("%s loop %d x unit angle %.3f rad (%.1f deg in total)"
                                           % (b["name"], b["ik"]["loop"], b["ik"]["limit"], deg(b["ik"]["loop"] * b["ik"]["limit"]))
                                           for b in B if "ik" in b))
    for pose in ("p0_rest", "p1_upper_fk", "p3_legs_ik", "p4_root_move", "p6_combo"):
        print("  [%s] IK on" % pose)
        leg_report(pose)
        print("    local rotation of IK links in Blender's solution (deg): " + ik_angles(pose))
    print("  [p2_legs_fk] IK off (legs rotated by FK; targets left at rest)")
    leg_report("p2_legs_fk")
    if os.path.exists(os.path.join(extra, "c3_legs_ik_off.bones.txt")):
        print("  [work/checks/c3_legs_ik_off] p3 with every IK off: the legs must not follow the moved targets")
        leg_report("c3_legs_ik_off", ref_dir=extra)
    for pose in ("p2_legs_fk",):
        d, _ = read_diag(pose)
        print("  [%s] IK constraint influence in Blender: %s" % (pose, {k: v["influence"] for k, v in d["ik"].items()}))
    # IK target bones themselves are plain FK bones: check them by hand in p3
    pose = "p3_legs_ik"
    bones3, _, _ = read_pose(os.path.join(POSES, pose + ".pose.txt"))
    t, qq = bones3["左足ＩＫ"]
    e = add(add(P("左足IK親"), sub(P("左足ＩＫ"), P("左足IK親"))), t)
    print("  [%s] 左足ＩＫ position: expected rest+key %s measured %s |diff| %.3g" % (pose, fmt(e), fmt(bonepos(pose, "左足ＩＫ")), dist(e, bonepos(pose, "左足ＩＫ"))))
    e2 = add(e, qrot(qq, sub(P("左つま先ＩＫ"), P("左足ＩＫ"))))
    print("  [%s] 左つま先ＩＫ position (child of 左足ＩＫ, rotated with it): expected %s measured %s |diff| %.3g" % (pose, fmt(e2), fmt(bonepos(pose, "左つま先ＩＫ")), dist(e2, bonepos(pose, "左つま先ＩＫ"))))

    section("6. Exact vs approximate, per pose (index lists in work/<pose>.approx.json)")
    print("  inherit-approx: weighted to a bone at or below a fractional-weight inherit whose source is rotated (mmd_tools Euler rule != slerp)")
    print("  IK-solution:    weighted to a bone at or below an IK link, or inheriting from one (Blender's IK solver, not MMD's)")
    print("  other:          everything else; 'max to slerp FK' is the float noise of the Blender path against my double-precision FK")
    for p in POSE_NAMES:
        ap_ = results[p]
        both = len(set(ap_["inherit_approx_vertices"]) & set(ap_["ik_solution_vertices"]))
        nother = nv - len(set(ap_["inherit_approx_vertices"]) | set(ap_["ik_solution_vertices"]))
        print("  %-13s vertices: inherit-approx %5d, IK-solution %5d (overlap %d), other %5d (max to slerp FK %.2g) | bones: inherit-approx %3d, IK-solution %3d, other max to slerp FK %.2g"
              % (p, len(ap_["inherit_approx_vertices"]), len(ap_["ik_solution_vertices"]), both, nother,
                 ap_["other_vertices_max_distance_to_slerp_fk"], len(ap_["inherit_approx_bones"]), len(ap_["ik_solution_bones"]),
                 ap_["other_bones_max_distance_to_slerp_fk"]))

    if not a.no_blender:
        section("7. Determinism (second full build into work/run2, byte comparison)")
        import build_ref
        run2 = os.path.join(WORK, "run2")
        os.makedirs(run2, exist_ok=True)
        for p in POSE_NAMES:
            ok, text = build_ref.run_pose(os.path.join(POSES, p + ".pose.txt"), run2, os.path.join(run2, "work"))
            assert ok, text
            for ext in (".verts.bin", ".bones.txt"):
                h1 = hashlib.sha256(open(os.path.join(REF, p + ext), "rb").read()).hexdigest()
                h2 = hashlib.sha256(open(os.path.join(run2, p + ext), "rb").read()).hexdigest()
                print("  %-26s %s %s" % (p + ext, h1[:16], "identical" if h1 == h2 else "DIFFERENT " + h2[:16]))


if __name__ == "__main__":
    main()
