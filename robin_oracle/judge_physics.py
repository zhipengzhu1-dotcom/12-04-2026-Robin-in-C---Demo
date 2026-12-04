"""Compare the C physics dumps with the Bullet references in this folder.

Usage: python -I judge_physics.py <C physics dump dir> <C no-physics dump dir> [--brief]

Simulations diverge in detail, and the reference itself moves a lot with Bullet's step rate
(variants hz60 / primary 120 Hz / hz300), so this prints, per motion, sample frame and bone family:

  how far physics moved the family away from the rigid (no-physics) result, as a mean offset
  vector and a mean distance, for the C engine and for each reference variant; and the mean
  distance between the C result and the primary reference, beside the reference's own spread
  (largest mean distance between a variant and the primary).

"inside" means the C result is no further from the primary reference than 1.5 x that spread.
"""
import math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
FAMILIES = [("Hair", "hair"), ("Skirt", "skirt"), ("Tape", "ribbon"), ("Wings", "earwings"),
            ("Chest", "chest"), ("胸", "chest"), ("Sleeve", "sleeve"), ("BowTie", "bowtie")]
ORDER = ["hair", "skirt", "ribbon", "earwings", "chest", "sleeve", "bowtie"]


def family(name):
    for key, fam in FAMILIES:
        if key in name:
            return fam
    return None


def load(path):
    out = []
    for ln in open(path, encoding="utf-8").read().splitlines():
        if ln.strip():
            p = ln.split("\t")
            out.append((p[1], float(p[2]), float(p[3]), float(p[4])))
    return out


def motions():
    res = {}
    for fn in sorted(os.listdir(os.path.join(HERE, "ref_physics"))):
        m, f, _, _ = fn.split(".")
        res.setdefault(m, []).append(int(f[1:]))
    return res


def mean_offset(a, b, idx):
    n = len(idx)
    dx = sum(a[i][1] - b[i][1] for i in idx) / n
    dy = sum(a[i][2] - b[i][2] for i in idx) / n
    dz = sum(a[i][3] - b[i][3] for i in idx) / n
    md = sum(math.dist(a[i][1:], b[i][1:]) for i in idx) / n
    return dx, dy, dz, md


def main():
    cdir, cnodir = sys.argv[1], sys.argv[2]
    brief = "--brief" in sys.argv
    sys.stdout.reconfigure(encoding="utf-8")
    inside = total = 0
    missing = 0
    worst = []
    for m, frames in motions().items():
        print("== %s" % m)
        for f in frames:
            fn = "%s.f%04d.bones.txt" % (m, f)
            cp, cn = os.path.join(cdir, fn), os.path.join(cnodir, fn)
            if not (os.path.exists(cp) and os.path.exists(cn)):
                print("  f%04d  MISSING C dump" % f)
                missing += 1
                continue
            C, CN = load(cp), load(cn)
            P = load(os.path.join(HERE, "ref_physics", fn))
            N = load(os.path.join(HERE, "ref_nophysics", fn))
            V = {v: load(os.path.join(HERE, "ref_physics_variants", v, fn)) for v in ("hz60", "hz300")}
            if len(C) != len(P):
                print("  f%04d  SIZE MISMATCH" % f)
                missing += 1
                continue
            fam_idx = {}
            for i, row in enumerate(P):
                fam = family(row[0])
                if fam:
                    fam_idx.setdefault(fam, []).append(i)
            rigid_gap = max(math.dist(CN[i][1:], N[i][1:]) for i in range(len(N)))
            if not brief:
                print("  f%04d  (no-physics C vs reference: max %.2g)" % (f, rigid_gap))
            for fam in ORDER:
                idx = fam_idx.get(fam)
                if not idx:
                    continue
                c = mean_offset(C, CN, idx)
                p = mean_offset(P, N, idx)
                v60 = mean_offset(V["hz60"], N, idx)
                v300 = mean_offset(V["hz300"], N, idx)
                d_cp = sum(math.dist(C[i][1:], P[i][1:]) for i in idx) / len(idx)
                spread = max(sum(math.dist(V[k][i][1:], P[i][1:]) for i in idx) / len(idx) for k in V)
                ok = d_cp <= 1.5 * spread + 0.05
                total += 1
                inside += ok
                if not ok:
                    worst.append((d_cp - 1.5 * spread, m, f, fam, d_cp, spread))
                if not brief:
                    print("    %-8s C (%+5.2f %+5.2f %+5.2f) |%4.2f|   ref120 (%+5.2f %+5.2f %+5.2f) |%4.2f|   "
                          "ref60 |%4.2f| ref300 |%4.2f|   C-ref120 %.2f  spread %.2f  %s" % (
                              fam, c[0], c[1], c[2], c[3], p[0], p[1], p[2], p[3], v60[3], v300[3],
                              d_cp, spread, "inside" if ok else "OUTSIDE"))
    print("\n%d of %d family-samples inside 1.5 x the reference's own spread; %d sample files missing" % (inside, total, missing))
    for w in sorted(worst, reverse=True)[:15]:
        print("  outside: %-13s f%04d %-8s C-ref120 %.2f vs spread %.2f" % (w[1], w[2], w[3], w[4], w[5]))


if __name__ == "__main__":
    main()
