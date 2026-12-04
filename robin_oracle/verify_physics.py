"""Checks of the physics reference (see README.md, "Physics reference").

    python -I verify_physics.py               # every check; starts Blender for the extra runs (~4 min)
    python -I verify_physics.py --no-blender  # only the checks of the existing outputs (~20 s)

Extra Blender runs (into work_physics/run2 and work_physics/checks), all of the primary variant:
  run2        a second, independent full build (new rig build too): must be byte-identical
  fresh       m4_headshake built inside its own process at the frame-0 pose, not loaded from the
              saved rig: must be identical
  bake_first  m4_headshake baked with ptcache.bake before anything is read, then read from the
              bake: must be identical to stepping frame by frame
  restart     m4_headshake, then back to the start frame and 30 frames simulated again in the same
              process: reported, not required to match (see README)
Writes work_physics/verify_output.txt (this script's output) and work_physics/summary.json.
"""
import argparse
import array
import glob
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pmxphys  # noqa: E402

PMX_PATH = os.path.join(os.path.dirname(HERE), "知更鸟", "知更鸟.pmx")
WORK = os.path.join(HERE, "work_physics")
VARIANTS = {"primary": "ref_physics", "hz60": "ref_physics_variants/hz60", "hz300": "ref_physics_variants/hz300",
            "spring2": "ref_physics_variants/spring2"}
FAMILIES = [("Hair", "hair"), ("Skirt", "skirt"), ("Tape", "ribbon"), ("Wings", "wings"), ("Sleeve", "sleeve"),
            ("BowTie", "bowtie"), ("Earrings", "earrings"), ("胸", "chest")]
OUT = []


def say(*a):
    s = " ".join(str(x) for x in a)
    OUT.append(s)
    print(s, flush=True)


def motion_names():
    return sorted(os.path.basename(p)[:-len(".motion.txt")] for p in glob.glob(os.path.join(HERE, "motions", "*.motion.txt")))


def parse_samples(name):
    length, samples = None, []
    for ln in open(os.path.join(HERE, "motions", name + ".motion.txt"), encoding="utf-8"):
        p = ln.rstrip("\n").split("\t")
        if p[0] == "length":
            length = int(p[1])
        elif p[0] == "sample":
            samples.append(int(p[1]))
    return length, sorted(set(samples))


def load_dump(path):
    rows = []
    for ln in open(path, encoding="utf-8").read().split("\n"):
        if ln:
            p = ln.split("\t")
            rows.append((int(p[0]), p[1], (float(p[2]), float(p[3]), float(p[4]))))
    return rows


def load_f32(path):
    a = array.array("f")
    with open(path, "rb") as f:
        a.frombytes(f.read())
    return a


def frame_of(trace, f, n):
    return [(trace[(f * n + i) * 3], trace[(f * n + i) * 3 + 1], trace[(f * n + i) * 3 + 2]) for i in range(n)]


def family(name):
    for key, fam in FAMILIES:
        if key in name:
            return fam
    return "other"


def physics_bones(pmx):
    """Bones driven by a simulated body (mode 1 or 2) and every bone below them."""
    B = pmx["bones"]
    direct = {r["bone"] for r in pmx["rigids"] if r["mode"] != 0 and r["bone"] >= 0}
    driven = set()
    for b in B:
        i = b["index"]
        while i >= 0:
            if i in direct:
                driven.add(b["index"])
                break
            i = B[i]["parent"]
    return driven, direct


def pct(vals, q):
    if not vals:
        return float("nan")
    s = sorted(vals)
    return s[min(len(s) - 1, int(q * len(s)))]


# ---------------------------------------------------------------- 3x3 helpers (Blender-space matrices)

def m3(M):
    """Rotation part of a 4x4 (or 3x4) matrix, columns normalised (Bullet gets no scale)."""
    n = [math.sqrt(sum(M[r][c] ** 2 for r in range(3))) for c in range(3)]
    return [[M[r][c] / n[c] for c in range(3)] for r in range(3)]


def mt(A):
    return [[A[c][r] for c in range(3)] for r in range(3)]


def mm(A, B):
    return [[sum(A[r][k] * B[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def mv(A, v):
    return [sum(A[r][k] * v[k] for k in range(3)) for r in range(3)]


def bt_euler_xyz(m):
    """Bullet's matrixToEulerXYZ (btGeneric6DofConstraint.cpp, same in 2.75 and 3.07):
    btGetMatrixElem(m, i) = m[i % 3][i // 3]."""
    e = lambda i: m[i % 3][i // 3]
    fi = max(-1.0, min(1.0, e(2)))
    if -1.0 < fi < 1.0:
        return (math.atan2(-e(5), e(8)), math.asin(fi), math.atan2(-e(1), e(0)))
    if fi <= -1.0:
        return (-math.atan2(e(3), e(4)), -math.pi / 2, 0.0)
    return (math.atan2(e(3), e(4)), math.pi / 2, 0.0)


def norm_angle(a):
    a = math.fmod(a, 2 * math.pi)
    if a < -math.pi:
        a += 2 * math.pi
    elif a > math.pi:
        a -= 2 * math.pi
    return a


def limit_excess(v, lo, hi, angular):
    if lo > hi:
        return 0.0  # free axis
    if angular and lo < hi:  # btAdjustAngleToLimits
        if v < lo and abs(norm_angle(hi - v)) < abs(norm_angle(lo - v)):
            v += 2 * math.pi
        elif v > hi and abs(norm_angle(v - lo)) < abs(norm_angle(v - hi)):
            v -= 2 * math.pi
    return max(lo - v, v - hi, 0.0)


def joint_errors(jt, mats, frame_slot, nbody):
    """Per joint: how far the simulated pair is outside its limits, measured the way Bullet's
    btGeneric6DofConstraint measures it (frames fixed at the start-frame placement)."""
    def body(slot, i):
        o = (slot * nbody + i) * 12
        v = mats[o:o + 12]
        return m3([[v[0], v[1], v[2]], [v[4], v[5], v[6]], [v[8], v[9], v[10]]]), [v[3], v[7], v[11]]
    out = []
    for j in jt["joints"]:
        J = j["M"]
        Jr, Jp = m3(J), [J[0][3], J[1][3], J[2][3]]
        A0r, A0p = body(0, j["a"])
        B0r, B0p = body(0, j["b"])
        Ar, Ap = body(frame_slot, j["a"])
        Br, Bp = body(frame_slot, j["b"])
        # frameInA = A0^-1 J0; calculated transform A = A frameInA
        fa_r = mm(mt(A0r), Jr)
        fa_p = mv(mt(A0r), [Jp[k] - A0p[k] for k in range(3)])
        fb_r = mm(mt(B0r), Jr)
        fb_p = mv(mt(B0r), [Jp[k] - B0p[k] for k in range(3)])
        cA_r = mm(Ar, fa_r)
        cA_p = [Ap[k] + v for k, v in enumerate(mv(Ar, fa_p))]
        cB_r = mm(Br, fb_r)
        cB_p = [Bp[k] + v for k, v in enumerate(mv(Br, fb_p))]
        rel = mm(mt(cA_r), cB_r)
        ang = bt_euler_xyz(rel)
        lin = mv(mt(cA_r), [cB_p[k] - cA_p[k] for k in range(3)])
        le = math.sqrt(sum(limit_excess(lin[k], j["lin_lo"][k], j["lin_hi"][k], False) ** 2 for k in range(3)))
        ae = max(limit_excess(ang[k], j["ang_lo"][k], j["ang_hi"][k], True) for k in range(3))
        # The same relative rotation decomposed the way a Bullet fed MMD axes would (X, Y, Z in MMD
        # axes), written back in Blender axis order: Blender (x, y, z) <- MMD (-x, -z, -y).
        swap = [[rel[p][q] for q in (0, 2, 1)] for p in (0, 2, 1)]
        a, b, c = bt_euler_xyz(swap)
        ang_m = (-a, -c, -b)
        ae_m = max(limit_excess(ang_m[k], j["ang_lo"][k], j["ang_hi"][k], True) for k in range(3))
        out.append((le, ae, ae_m, max(abs(norm_angle(ang[k] - ang_m[k])) for k in range(3))))
    return out


# ---------------------------------------------------------------- Blender extra runs

def blender_runs(rig):
    bl = os.path.join(HERE, "build_physics_ref.py")
    phys = os.path.join(HERE, "physics_blender.py")
    blender = r"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"
    motion = os.path.join(HERE, "motions", "m4_headshake.motion.txt")
    procs = []
    tmp = os.path.join(WORK, "tmp")
    os.makedirs(tmp, exist_ok=True)
    env = dict(os.environ, PYTHONUNBUFFERED="1", TEMP=tmp, TMP=tmp)
    procs.append(("run2", subprocess.Popen([sys.executable, "-I", bl, "--variants", "primary", "--jobs", "5",
                                            "--dest", os.path.join(WORK, "run2")],
                                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)))
    for name, extra in (("fresh", ["--fresh"]), ("bake_first", ["--rig", rig, "--bake-first"]),
                        ("restart", ["--rig", rig, "--restart", "30"])):
        d = os.path.join(WORK, "checks", name)
        os.makedirs(d, exist_ok=True)
        cmd = [blender, "-b", "--factory-startup", "--offline-mode", "--python-exit-code", "1", "--python", phys, "--",
               "run", motion, os.path.join(d, "out"), d, "primary"] + extra
        procs.append((name, subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)))
    ok = True
    for name, p in procs:
        text = p.communicate()[0].decode("utf-8", errors="replace")
        good = p.returncode == 0
        with open(os.path.join(WORK, "checks", name + ".log"), "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        say("  extra run %-12s %s" % (name, "ok" if good else "FAILED (see work_physics/checks/%s.log)" % name))
        ok = ok and good
    # Blender leaves an empty temp folder behind when physics_blender.py exits early
    for d in [os.path.join(tmp, x) for x in os.listdir(tmp)] + [tmp]:
        if os.path.isdir(d) and not os.listdir(d):
            os.rmdir(d)
    return ok


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-blender", action="store_true")
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    t0 = time.time()
    os.makedirs(os.path.join(WORK, "checks"), exist_ok=True)
    summary = {}
    fails = []

    def need(cond, msg):
        if not cond:
            fails.append(msg)
            say("  FAIL:", msg)

    if not a.no_blender:
        say("== Extra Blender runs")
        need(blender_runs(os.path.join(WORK, "rig_built.blend")), "an extra Blender run failed")

    pmx = pmxphys.read(PMX_PATH)
    B, R = pmx["bones"], pmx["rigids"]
    nb, nr = len(B), len(R)
    driven, direct = physics_bones(pmx)
    fam_of = {i: family(B[i]["name"]) for i in driven}
    fams = sorted(set(fam_of.values()))
    motions = motion_names()
    say("== Model")
    say("  bones %d, rigid bodies %d (mode 0/1/2: %d/%d/%d), joints %d" % (
        nb, nr, sum(r["mode"] == 0 for r in R), sum(r["mode"] == 1 for r in R), sum(r["mode"] == 2 for r in R), len(pmx["joints"])))
    say("  physics-driven bones %d (%d carry a simulated body, the rest hang below them); by family: %s" % (
        len(driven), len(direct), ", ".join("%s %d" % (f, sum(1 for v in fam_of.values() if v == f)) for f in fams)))
    say("  'other' family bones:", ", ".join(sorted(B[i]["name"] for i, f in fam_of.items() if f == "other")))

    # ---- set-up as built
    say("== Set-up as built by mmd_tools (work_physics/rig_setup.json and each run's diag)")
    rs = json.load(open(os.path.join(WORK, "rig_setup.json"), encoding="utf-8"))
    for k, v in rs.items():
        if k != "world":
            say("  %s: %s" % (k, v))
    say("  world as left by mmd_tools:", json.dumps(rs["world"], ensure_ascii=False))
    for v in VARIANTS:
        d = json.load(open(os.path.join(WORK, v, "m0_settle.diag.json"), encoding="utf-8"))
        say("  variant %-8s world: %s; joints %s" % (v, json.dumps({k: d["setup"]["world"][k] for k in (
            "gravity_blender", "substeps_per_frame", "solver_iterations", "step_hz", "time_scale", "use_split_impulse", "cache")}),
            d["setup"]["joint_spring_type_and_damping"]))
    summary["setup"] = rs

    # ---- files and traces
    say("== Dump files")
    traces = {}
    nfiles = 0
    for v in ["nophysics"] + list(VARIANTS):
        d = VARIANTS.get(v, "ref_nophysics")
        for m in motions:
            length, samples = parse_samples(m)
            tr = load_f32(os.path.join(WORK, v, m + ".bones.f32"))
            need(len(tr) == (length + 1) * nb * 3, "%s %s trace length" % (v, m))
            traces[(v, m)] = tr
            if v != "nophysics":
                bt = load_f32(os.path.join(WORK, v, m + ".bodies.f32"))
                need(len(bt) == (length + 1) * nr * 3, "%s %s body trace length" % (v, m))
                traces[(v, m, "bodies")] = bt
                need(all(math.isfinite(x) for x in bt), "%s %s body trace not finite" % (v, m))
            need(all(math.isfinite(x) for x in tr), "%s %s trace not finite" % (v, m))
            for f in samples:
                rows = load_dump(os.path.join(HERE, d, "%s.f%04d.bones.txt" % (m, f)))
                nfiles += 1
                need(len(rows) == nb and all(r[0] == i and r[1] == B[i]["name"] for i, r in enumerate(rows)),
                     "%s %s f%d: bone order/names" % (v, m, f))
                fr = frame_of(tr, f, nb)
                need(all(tuple(array.array("f", r[2])) == fr[i] for i, r in enumerate(rows)),
                     "%s %s f%d: dump differs from trace" % (v, m, f))
                need(all(math.isfinite(c) for r in rows for c in r[2]), "%s %s f%d not finite" % (v, m, f))
    say("  %d dump files: 1067 lines each in PMX order, all values finite, each equal to the per-frame trace at its frame" % nfiles)

    # ---- start state
    say("== Start state (frame 0)")
    p0 = load_dump(os.path.join(HERE, "ref", "p0_rest.bones.txt"))
    for m in motions:
        nf0 = frame_of(traces[("nophysics", m)], 0, nb)
        d_old = max(math.dist(nf0[i], p0[i][2]) for i in range(nb))
        line = ["%s: no-physics f0 vs ref/p0_rest %.2g" % (m, d_old)]
        for v in VARIANTS:
            pf0 = frame_of(traces[(v, m)], 0, nb)
            d = max(math.dist(pf0[i], nf0[i]) for i in range(nb))
            line.append("%s f0 vs no-physics %.2g" % (v, d))
            need(d < 2e-4, "%s %s frame 0 differs from no-physics by %g" % (v, m, d))
        say("  " + "; ".join(line))
    for v in VARIANTS:
        d = json.load(open(os.path.join(WORK, v, "m0_settle.diag.json"), encoding="utf-8"))["setup"]
        say("  %s: simulated bodies at start vs PMX placement: position %.2g, rotation %.2g rad (R = Ry Rx Rz); shapes %.2g" % (
            v, d["start_body_position_max_abs_diff_vs_pmx"], d["start_body_rotation_max_rad_vs_RyRxRz"], d["collision_shape_size_max_abs_diff_vs_pmx"]))

    # ---- bones that physics does not drive
    say("== Bones not driven by physics vs no-physics (every frame)")
    for v in VARIANTS:
        worst, where = 0.0, None
        for m in motions:
            length, _ = parse_samples(m)
            tp, tn = traces[(v, m)], traces[("nophysics", m)]
            for f in range(length + 1):
                for i in range(nb):
                    if i in driven:
                        continue
                    o = (f * nb + i) * 3
                    d = math.sqrt((tp[o] - tn[o]) ** 2 + (tp[o + 1] - tn[o + 1]) ** 2 + (tp[o + 2] - tn[o + 2]) ** 2)
                    if d > worst:
                        worst, where = d, (m, f, B[i]["name"])
        say("  %s: %d bones, max difference %.3g (%s)" % (v, nb - len(driven), worst, where))
        need(worst < 2e-4, "%s: non-physics bones moved by %g" % (v, worst))

    # ---- keys
    say("== Motion keys (every whole frame and every half frame, keyed bones only)")
    for m in motions:
        k = json.load(open(os.path.join(WORK, "primary", m + ".diag.json"), encoding="utf-8"))["key_check"]
        say("  %s: %s" % (m, json.dumps(k)))

    # ---- liveness by family
    say("== Physics displacement from no-physics, by family (max / median over the family's bones, units)")
    disp = {}
    for v in VARIANTS:
        for m in motions:
            length, samples = parse_samples(m)
            for f in samples:
                fp, fn = frame_of(traces[(v, m)], f, nb), frame_of(traces[("nophysics", m)], f, nb)
                for fam in fams:
                    ds = [math.dist(fp[i], fn[i]) for i in driven if fam_of[i] == fam]
                    disp[(v, m, f, fam)] = (max(ds), pct(ds, 0.5))
    for m in motions:
        length, samples = parse_samples(m)
        say("  %s (primary)" % m)
        say("    frame " + "".join("%14s" % fam for fam in fams))
        for f in samples:
            say("    %5d " % f + "".join("%14s" % ("%.2f / %.2f" % disp[("primary", m, f, fam)]) for fam in fams))
    # nothing flies off
    for v in VARIANTS:
        big = 0.0
        far = 0.0
        for m in motions:
            length, _ = parse_samples(m)
            tp, tn = traces[(v, m)], traces[("nophysics", m)]
            for f in range(length + 1):
                for i in driven:
                    o = (f * nb + i) * 3
                    big = max(big, math.sqrt((tp[o] - tn[o]) ** 2 + (tp[o + 1] - tn[o + 1]) ** 2 + (tp[o + 2] - tn[o + 2]) ** 2))
            bt = traces[(v, m, "bodies")]
            far = max(far, max(abs(x) for x in bt))
        say("  %s: largest displacement of any bone at any frame of any motion %.2f units; largest body coordinate %.1f" % (v, big, far))
        need(big < 25 and far < 60, "%s: something flew off" % v)

    # ---- settling of m0
    say("== m0_settle: speeds (units/s, from consecutive frames)")
    m = "m0_settle"
    length, _ = parse_samples(m)
    for v in VARIANTS:
        tp = traces[(v, m)]
        rows = []
        for f in (15, 30, 60, 90, 120, 149, 150):
            a_, b_ = frame_of(tp, f - 1, nb), frame_of(tp, f, nb)
            sp = {fam: max(math.dist(a_[i], b_[i]) * 30 for i in driven if fam_of[i] == fam) for fam in fams}
            rows.append((f, sp))
        bt = traces[(v, m, "bodies")]
        dyn = [k for k in range(nr) if R[k]["mode"] != 0]
        bsp = max(math.dist(frame_of(bt, length - 1, nr)[k], frame_of(bt, length, nr)[k]) * 30 for k in dyn)
        say("  %s: max speed per family at frame:" % v)
        for f, sp in rows:
            say("    f%-4d %s" % (f, "  ".join("%s %.3g" % (fam, sp[fam]) for fam in fams)))
        say("    fastest simulated body at frame 150: %.3g units/s" % bsp)
        summary.setdefault("settle_speed_f150", {})[v] = {fam: rows[-1][1][fam] for fam in fams}

    # ---- probes: tips of the longest chains
    say("== Probe bones (chain tips): position relative to no-physics")
    children = {}
    for b in B:
        children.setdefault(b["parent"], []).append(b["index"])

    def depth(i):
        d = 0
        while i >= 0 and i in driven:
            d += 1
            i = B[i]["parent"]
        return d
    probes = {}
    for fam in fams:
        leaves = [i for i in driven if fam_of[i] == fam]
        if leaves:
            probes[fam] = max(leaves, key=lambda i: (depth(i), -i))
    for fam, i in probes.items():
        say("  %s tip: %s (chain of %d physics bones)" % (fam, B[i]["name"], depth(i)))
    summary["probes"] = {fam: B[i]["name"] for fam, i in probes.items()}
    for m in motions:
        length, samples = parse_samples(m)
        say("  %s (primary): offset (x, y, z) of each tip from its no-physics position" % m)
        tp, tn = traces[("primary", m)], traces[("nophysics", m)]
        for f in samples:
            parts = []
            for fam, i in probes.items():
                o = (f * nb + i) * 3
                parts.append("%s (%+.2f %+.2f %+.2f)" % (fam, tp[o] - tn[o], tp[o + 1] - tn[o + 1], tp[o + 2] - tn[o + 2]))
            say("    f%-4d %s" % (f, "  ".join(parts)))
    # settle time of the tips in m0: last frame after which they stay within 0.05 of the final position
    say("  m0_settle: frame after which each tip stays within 0.05 units of its frame-150 position")
    for v in VARIANTS:
        tp = traces[(v, "m0_settle")]
        parts = []
        for fam, i in probes.items():
            fin = frame_of(tp, 150, nb)[i]
            last = 0
            for f in range(151):
                if math.dist(frame_of(tp, f, nb)[i], fin) >= 0.05:
                    last = f
            parts.append("%s %d" % (fam, last + 1 if last < 150 else 150))
        say("    %-8s %s" % (v, "  ".join(parts)))
    say("  m0_settle frame 150: offset (x, y, z) of each tip from its no-physics position, per variant")
    for v in VARIANTS:
        tp, tn = traces[(v, "m0_settle")], traces[("nophysics", "m0_settle")]
        parts = []
        for fam, i in probes.items():
            o = (150 * nb + i) * 3
            parts.append("%s (%+.2f %+.2f %+.2f)" % (fam, tp[o] - tn[o], tp[o + 1] - tn[o + 1], tp[o + 2] - tn[o + 2]))
        say("    %-8s %s" % (v, "  ".join(parts)))

    # ---- motion responses relative to the settled state at frame 30
    say("== Response to the motion: change of (physics - no-physics) since frame 30, family mean x / mean |change| (units)")
    for m in ("m1_shift", "m2_turn", "m3_crouch", "m4_headshake"):
        length, samples = parse_samples(m)
        tp, tn = traces[("primary", m)], traces[("nophysics", m)]
        base = {i: [tp[(30 * nb + i) * 3 + k] - tn[(30 * nb + i) * 3 + k] for k in range(3)] for i in driven}
        say("  %s" % m)
        for f in samples:
            parts = []
            for fam in fams:
                ch = []
                for i in driven:
                    if fam_of[i] != fam:
                        continue
                    o = (f * nb + i) * 3
                    ch.append([tp[o + k] - tn[o + k] - base[i][k] for k in range(3)])
                mx = sum(c[0] for c in ch) / len(ch)
                ma = sum(math.sqrt(c[0] ** 2 + c[1] ** 2 + c[2] ** 2) for c in ch) / len(ch)
                parts.append("%s %+.2f/%.2f" % (fam, mx, ma))
            say("    f%-4d %s" % (f, "  ".join(parts)))

    # ---- joint limits as Bullet measures them
    say("== Joint limits held? (excess beyond the limit, Bullet's own angle convention; by family of body B)")
    jt = json.load(open(os.path.join(WORK, "rig_joints.json"), encoding="utf-8"))
    jfam = [family(R[j["b"]]["name"]) for j in jt["joints"]]
    order_diff = [0.0, 0.0, 0, 0]
    for v in VARIANTS:
        for m in motions:
            diag = json.load(open(os.path.join(WORK, v, m + ".diag.json"), encoding="utf-8"))
            frames = diag["bodymat_frames"]
            mats = load_f32(os.path.join(WORK, v, m + ".bodymats.f32"))
            worst_l, worst_a = {}, {}
            n_l = n_a = 0
            for slot in range(1, len(frames)):
                errs = joint_errors(jt, mats, slot, nr)
                for (le, ae, ae_m, dang), fam in zip(errs, jfam):
                    worst_l[fam] = max(worst_l.get(fam, 0.0), le)
                    worst_a[fam] = max(worst_a.get(fam, 0.0), ae)
                    if v == "primary":
                        order_diff[0] = max(order_diff[0], dang)
                        order_diff[1] = max(order_diff[1], abs(ae - ae_m))
                        order_diff[2] += 1 if abs(ae - ae_m) > math.radians(1) else 0
                        order_diff[3] += 1
                if slot == len(frames) - 1:
                    n_l = sum(1 for e in errs if e[0] > 0.1)
                    n_a = sum(1 for e in errs if e[1] > math.radians(5))
            if v == "primary" and m == motions[0]:
                e0 = joint_errors(jt, mats, 0, nr)
                say("  at frame 0 (rest), %d joints already sit outside their linear limits (max %.2f units) and %d outside their angular limits (max %.1f deg): the PMX puts the rest pose there" % (
                    sum(1 for e in e0 if e[0] > 1e-4), max(e[0] for e in e0), sum(1 for e in e0 if e[1] > 1e-4), math.degrees(max(e[1] for e in e0))))
            say("  %-8s %-13s worst over samples: lin %s | ang(deg) %s; at the last frame %d joints >0.1 units, %d joints >5 deg" % (
                v, m, " ".join("%s %.2f" % (f, worst_l[f]) for f in sorted(worst_l)),
                " ".join("%s %.1f" % (f, math.degrees(worst_a[f])) for f in sorted(worst_a)), n_l, n_a))
            summary.setdefault("joint_excess", {})["%s/%s" % (v, m)] = {"lin": worst_l, "ang_deg": {f: math.degrees(x) for f, x in worst_a.items()}}
    say("  Euler order (primary, all samples after frame 0): decomposing each joint's relative rotation in MMD axes instead of Blender axes changes an angle by up to %.1f deg and a joint's limit excess by up to %.1f deg; the excess differs by more than 1 deg in %d of %d joint-samples" % (
        math.degrees(order_diff[0]), math.degrees(order_diff[1]), order_diff[2], order_diff[3]))

    # ---- sensitivity: variants against primary
    say("== Variants against primary: max distance between the two references over the family's bones")
    for m in motions:
        length, samples = parse_samples(m)
        for v in ("hz60", "hz300", "spring2"):
            parts = []
            for f in (samples[len(samples) // 2], samples[-1]):
                a_, b_ = frame_of(traces[("primary", m)], f, nb), frame_of(traces[(v, m)], f, nb)
                parts.append("f%d: " % f + " ".join("%s %.2f" % (fam, max(math.dist(a_[i], b_[i]) for i in driven if fam_of[i] == fam)) for fam in fams))
            say("  %-13s %-8s %s" % (m, v, " | ".join(parts)))

    # ---- determinism and the extra runs
    say("== Determinism and run-path checks")
    run2 = os.path.join(WORK, "run2", "ref_physics")
    if os.path.isdir(run2):
        same = diff = 0
        worst = 0.0
        for p in sorted(glob.glob(os.path.join(HERE, "ref_physics", "*.bones.txt"))):
            q = os.path.join(run2, os.path.basename(p))
            if open(p, "rb").read() == open(q, "rb").read():
                same += 1
            else:
                diff += 1
                worst = max(worst, max(math.dist(x[2], y[2]) for x, y in zip(load_dump(p), load_dump(q))))
        say("  second independent build (new rig build, new processes): %d files byte-identical, %d differ (max %.3g)" % (same, diff, worst))
        need(diff == 0, "the second build differs")
        summary["determinism"] = {"identical": same, "different": diff, "max": worst}
    else:
        say("  (no work_physics/run2: run without --no-blender)")
    for name in ("fresh", "bake_first", "restart"):
        d = os.path.join(WORK, "checks", name)
        dj = os.path.join(d, "m4_headshake.diag.json")
        if not os.path.exists(dj):
            say("  (no %s check output)" % name)
            continue
        worst, same, n = 0.0, 0, 0
        for p in sorted(glob.glob(os.path.join(d, "out", "*.bones.txt"))):
            q = os.path.join(HERE, "ref_physics", os.path.basename(p))
            n += 1
            same += open(p, "rb").read() == open(q, "rb").read()
            worst = max(worst, max(math.dist(x[2], y[2]) for x, y in zip(load_dump(p), load_dump(q))))
        dd = json.load(open(dj, encoding="utf-8"))
        say("  %s: m4_headshake, %d of %d sample files byte-identical to ref_physics, max difference %.3g (%s%s)" % (
            name, same, n, worst, dd.get("rig"), "; baked before reading" if "bake_first" in dd else ""))
        if name in ("fresh", "bake_first"):
            need(same == n and n > 0, "%s differs from ref_physics by %g" % (name, worst))
        if "restart_check" in dd:
            rc = dd["restart_check"]
            pf = rc["per_frame_max_diff_bones_bodies"]
            say("    second pass in the same process (back to the start frame, cache reset, %d frames again): max bone difference per frame %s" % (
                rc["frames"], " ".join("f%d %.1e" % (f, b[0]) for f, b in enumerate(pf) if f in (0, 1, 2, 5, 10, 15, 20, 25, 29, 30))))
            summary["restart_second_pass"] = pf

    # ---- timings
    say("== Timings (seconds per Blender run: total / simulation only)")
    for v in ["nophysics"] + list(VARIANTS):
        parts = []
        for m in motions:
            d = json.load(open(os.path.join(WORK, v, m + ".diag.json"), encoding="utf-8"))
            parts.append("%s %.0f/%.0f" % (m, d["total_seconds"], d["sim_seconds"]))
        say("  %-9s %s" % (v, "  ".join(parts)))

    say("== %s (%.0f s)" % ("ALL CHECKS PASSED" if not fails else "%d CHECKS FAILED" % len(fails), time.time() - t0))
    with open(os.path.join(WORK, "verify_output.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(OUT) + "\n")
    with open(os.path.join(WORK, "summary.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
