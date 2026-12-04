"""Compare the C project's pose dumps with the references in this folder.

Usage: python -I judge_compare.py <dir holding the C dumps: <pose>.verts.bin and <pose>.bones.txt>

For each pose, vertices and bones fall into three classes (index lists in work/<pose>.approx.json):
  exact    - Blender/mmd_tools computes MMD's rule here; compared against ref/
  inherit  - downstream of a fractional inherited rotation, where mmd_tools scales Euler angles
             instead of slerping; compared against work/slerp_fk/ (slerp rule) and, for
             information, against ref/
  ik       - depends on the IK solution, where Blender's solver is not MMD's CCD; reported
             for information, and judged by geometric invariants instead
Exit code 1 if an exact-class or inherit-class comparison exceeds its tolerance.
"""
import json, math, os, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOL_EXACT = 2e-4      # reference noise is up to about 1.2e-4 (float32 through Blender constraints)
TOL_INHERIT = 2e-4    # against the slerp reference
IK_PAIRS = [(5, 45, 43, 44), (8, 78, 76, 77)]   # (ik bone, target ankle, hip, knee) left, right
TOE_PAIRS = [(6, 46), (9, 79)]                   # (toe ik bone, toe target)
POSES = ["p0_rest", "p1_upper_fk", "p2_legs_fk", "p3_legs_ik", "p4_root_move", "p5_morphs", "p6_combo"]


def verts(path):
    d = open(path, "rb").read()
    n = len(d) // 12
    f = struct.unpack("<%df" % (n * 3), d[:n * 12])
    return [(f[i], f[i + 1], f[i + 2]) for i in range(0, n * 3, 3)], len(d)


def bones(path):
    out = []
    for ln in open(path, encoding="utf-8").read().splitlines():
        if not ln.strip():
            continue
        p = ln.split("\t")
        out.append((p[1], (float(p[2]), float(p[3]), float(p[4]))))
    return out


def dist(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def stats(a, b, idx):
    if not idx:
        return None
    ds = sorted((dist(a[i], b[i]), i) for i in idx)
    return dict(n=len(ds), max=ds[-1][0], worst=ds[-1][1], p99=ds[min(len(ds) - 1, int(len(ds) * 0.99))][0],
                median=ds[len(ds) // 2][0])


def fmt(s):
    if s is None:
        return "none"
    return "n=%-5d max %.3g (index %d)  p99 %.3g  median %.3g" % (s["n"], s["max"], s["worst"], s["p99"], s["median"])


def angle_at(b, a, c):
    """angle at point b in triangle a-b-c, degrees"""
    u = [a[k] - b[k] for k in range(3)]
    v = [c[k] - b[k] for k in range(3)]
    nu = math.sqrt(sum(x * x for x in u))
    nv = math.sqrt(sum(x * x for x in v))
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(u[k] * v[k] for k in range(3)) / (nu * nv)))))


def main():
    cdir = sys.argv[1]
    sys.stdout.reconfigure(encoding="utf-8")
    bad = 0
    for pose in POSES:
        print("== %s" % pose)
        cv_path = os.path.join(cdir, pose + ".verts.bin")
        cb_path = os.path.join(cdir, pose + ".bones.txt")
        if not (os.path.exists(cv_path) and os.path.exists(cb_path)):
            print("  MISSING C dump")
            bad += 1
            continue
        cv, size = verts(cv_path)
        cb = bones(cb_path)
        rv, _ = verts(os.path.join(HERE, "ref", pose + ".verts.bin"))
        rb = bones(os.path.join(HERE, "ref", pose + ".bones.txt"))
        sv, _ = verts(os.path.join(HERE, "work", "slerp_fk", pose + ".verts.bin"))
        sb = bones(os.path.join(HERE, "work", "slerp_fk", pose + ".bones.txt"))
        if len(cv) != len(rv) or size != len(rv) * 12 or len(cb) != len(rb):
            print("  SIZE MISMATCH: C has %d vertices (%d bytes), %d bones; reference %d, %d" % (
                len(cv), size, len(cb), len(rv), len(rb)))
            bad += 1
            continue
        names_differ = sum(1 for i in range(len(cb)) if cb[i][0] != rb[i][0])
        if names_differ:
            print("  BONE NAMES DIFFER on %d lines" % names_differ)
            bad += 1
        ap = json.load(open(os.path.join(HERE, "work", pose + ".approx.json"), encoding="utf-8"))
        ik_v, inh_v = set(ap["ik_solution_vertices"]), set(ap["inherit_approx_vertices"])
        ik_b, inh_b = set(ap["ik_solution_bones"]), set(ap["inherit_approx_bones"])
        ex_v = [i for i in range(len(cv)) if i not in ik_v and i not in inh_v]
        ex_b = [i for i in range(len(cb)) if i not in ik_b and i not in inh_b]
        io_v = sorted(inh_v - ik_v)
        io_b = sorted(inh_b - ik_b)
        cbp = [p for _, p in cb]
        rbp = [p for _, p in rb]
        sbp = [p for _, p in sb]

        s = stats(cv, rv, ex_v)
        ok = s is None or s["max"] <= TOL_EXACT
        print("  exact   vertices vs ref      : %s  %s" % (fmt(s), "ok" if ok else "FAIL"))
        bad += not ok
        s = stats(cbp, rbp, ex_b)
        ok = s is None or s["max"] <= TOL_EXACT
        print("  exact   bones    vs ref      : %s  %s" % (fmt(s), "ok" if ok else "FAIL"))
        bad += not ok
        if io_v or io_b:
            s = stats(cv, sv, io_v)
            ok = s is None or s["max"] <= TOL_INHERIT
            print("  inherit vertices vs slerp FK : %s  %s" % (fmt(s), "ok" if ok else "FAIL"))
            bad += not ok
            s = stats(cbp, sbp, io_b)
            ok = s is None or s["max"] <= TOL_INHERIT
            print("  inherit bones    vs slerp FK : %s  %s" % (fmt(s), "ok" if ok else "FAIL"))
            bad += not ok
            print("  inherit vertices vs ref      : %s  (information: mmd_tools' Euler rule)" % fmt(stats(cv, rv, io_v)))
        if ik_v or ik_b:
            print("  ik      vertices vs ref      : %s  (information: different solvers)" % fmt(stats(cv, rv, sorted(ik_v))))
            print("  ik      bones    vs ref      : %s  (information)" % fmt(stats(cbp, rbp, sorted(ik_b))))
        for (ikb, tgt, hip, knee), side in zip(IK_PAIRS, ("left", "right")):
            c_reach = dist(cbp[ikb], cbp[tgt])
            r_reach = dist(rbp[ikb], rbp[tgt])
            c_knee = angle_at(cbp[knee], cbp[hip], cbp[tgt])
            r_knee = angle_at(rbp[knee], rbp[hip], rbp[tgt])
            thigh = dist(cbp[hip], cbp[knee])
            shin = dist(cbp[knee], cbp[tgt])
            print("  %-5s leg: ankle-to-target C %.4g / ref %.4g | knee angle C %.3f / ref %.3f deg | "
                  "thigh %.4f shin %.4f | IK bone C-ref %.2g" % (
                      side, c_reach, r_reach, c_knee, r_knee, thigh, shin, dist(cbp[ikb], rbp[ikb])))
        for (ikb, tgt), side in zip(TOE_PAIRS, ("left", "right")):
            print("  %-5s toe: toe-to-target   C %.4g / ref %.4g" % (side, dist(cbp[ikb], cbp[tgt]), dist(rbp[ikb], rbp[tgt])))
    print("\nRESULT: %s" % ("all exact-class and inherit-class comparisons within tolerance" if not bad
                            else "%d comparison(s) outside tolerance or missing" % bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
