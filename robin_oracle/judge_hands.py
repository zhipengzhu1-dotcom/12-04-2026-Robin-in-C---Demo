"""Do her forearms and hands pass through her body, clothes or hair?

Usage (needs numpy; Blender's bundled Python has it):
  python -I judge_hands.py <model.pmx> <dir or file of *.verts.bin> [--top N] [--quiet]

A *.verts.bin file is float32 little-endian xyz per vertex in PMX order (rv_posedump --verts,
rv_alivedump --verts-dir). For every file this counts where the surface of a forearm-and-hand
crosses another surface of the model:

  arm surface  = triangles skinned (every vertex at least half) to the elbow, forearm twist,
                 wrist and finger bones of one side;
  obstacles    = every triangle with no vertex skinned to that side's shoulder subtree
                 (so the arm's own upper arm, sleeve and bracelets are not counted),
                 grouped by material; the other hand is reported separately as "other hand".

A crossing is an edge of one surface passing through a triangle of the other. Zero means the
two surfaces do not intersect anywhere; a hand resting on cloth gives none or a handful; a hand
sunk into the dress gives dozens to hundreds.
"""
import os, struct, sys
import numpy as np

SIDES = (("L", "左"), ("R", "右"))
LOWER = ["ひじ", "手捩", "手捩1", "手捩2", "手捩3", "ひじ補助", "手首", "手首補助", "手先",
         "親指０", "親指１", "親指２", "人指１", "人指２", "人指３", "中指１", "中指２", "中指３",
         "薬指１", "薬指２", "薬指３", "小指１", "小指２", "小指３"]


class Reader:
    def __init__(self, data):
        self.d, self.o = data, 0

    def un(self, fmt):
        v = struct.unpack_from("<" + fmt, self.d, self.o)
        self.o += struct.calcsize("<" + fmt)
        return v

    def skip(self, n):
        self.o += n


def read_pmx(path):
    r = Reader(open(path, "rb").read())
    assert r.d[:4] == b"PMX "
    r.skip(4)
    r.un("f")
    (n,) = r.un("B")
    g = r.un("%dB" % n)
    enc = "utf-16-le" if g[0] == 0 else "utf-8"
    add_uv, vsz, tsz, msz, bsz = g[1], g[2], g[3], g[4], g[5]

    def text():
        (k,) = r.un("i")
        s = r.d[r.o:r.o + k].decode(enc)
        r.skip(k)
        return s

    bfmt = {1: "b", 2: "h", 4: "i"}[bsz]
    vfmt = {1: "B", 2: "H", 4: "i"}[vsz]
    for _ in range(4):
        text()
    (nv,) = r.un("i")
    skin = []
    for _ in range(nv):
        r.skip(4 * (3 + 3 + 2 + 4 * add_uv))
        (kind,) = r.un("B")
        if kind == 0:
            skin.append(((r.un(bfmt)[0],), (1.0,)))
        elif kind == 1:
            b = r.un("2" + bfmt)
            (w,) = r.un("f")
            skin.append((b, (w, 1.0 - w)))
        elif kind in (2, 4):
            b = r.un("4" + bfmt)
            skin.append((b, r.un("4f")))
        elif kind == 3:
            b = r.un("2" + bfmt)
            (w,) = r.un("f")
            r.skip(36)
            skin.append((b, (w, 1.0 - w)))
        else:
            raise ValueError("unknown skinning type %d" % kind)
        r.skip(4)
    (ni,) = r.un("i")
    faces = np.frombuffer(r.d, dtype={1: "<u1", 2: "<u2", 4: "<i4"}[vsz], count=ni, offset=r.o).astype(np.int64).reshape(-1, 3)
    r.skip(ni * vsz)
    (nt,) = r.un("i")
    for _ in range(nt):
        text()
    (nm,) = r.un("i")
    mats = []
    for _ in range(nm):
        name = text()
        text()
        r.skip(4 * (4 + 3 + 1 + 3) + 1 + 4 * (4 + 1) + 2 * tsz + 1)
        (toon_ref,) = r.un("B")
        r.skip(1 if toon_ref else tsz)
        text()
        (count,) = r.un("i")
        mats.append((name, count // 3))
    (nb,) = r.un("i")
    bones = []
    for _ in range(nb):
        name = text()
        text()
        r.skip(12)
        (parent,) = r.un(bfmt)
        r.skip(4)
        (flags,) = r.un("H")
        r.skip(bsz if flags & 0x0001 else 12)
        if flags & 0x0300:
            r.skip(bsz + 4)
        if flags & 0x0400:
            r.skip(12)
        if flags & 0x0800:
            r.skip(24)
        if flags & 0x2000:
            r.skip(4)
        if flags & 0x0020:
            r.skip(bsz + 8)
            (links,) = r.un("i")
            for _ in range(links):
                r.skip(bsz)
                (lim,) = r.un("B")
                if lim:
                    r.skip(24)
        bones.append((name, parent))
    return skin, faces, mats, bones


def unique_edges(tris):
    e = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
    e.sort(axis=1)
    return np.unique(e, axis=0)


def crossings(P0, P1, T0, T1, T2, chunk=192):
    """Segments (E) against triangles (T): boolean (E, T), true where the segment passes through."""
    out = np.zeros((len(P0), len(T0)), dtype=bool)
    if len(P0) == 0 or len(T0) == 0:
        return out
    e1, e2 = T1 - T0, T2 - T0
    for s in range(0, len(P0), chunk):
        p0 = P0[s:s + chunk]
        d = P1[s:s + chunk] - p0
        h = np.cross(d[:, None, :], e2[None, :, :])
        a = np.einsum("tk,etk->et", e1, h)
        ok = np.abs(a) > 1e-14
        f = 1.0 / np.where(ok, a, 1.0)
        sv = p0[:, None, :] - T0[None, :, :]
        u = f * np.einsum("etk,etk->et", sv, h)
        q = np.cross(sv, e1[None, :, :])
        v = f * np.einsum("ek,etk->et", d, q)
        t = f * np.einsum("tk,etk->et", e2, q)
        out[s:s + chunk] = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    quiet = "--quiet" in sys.argv
    top = int(sys.argv[sys.argv.index("--top") + 1]) if "--top" in sys.argv else 8
    if "--top" in sys.argv:
        args.remove(str(top))
    sys.stdout.reconfigure(encoding="utf-8")
    skin, faces, mats, bones = read_pmx(args[0])
    nv, nb = len(skin), len(bones)
    names = [b[0] for b in bones]
    parent = [b[1] for b in bones]
    tri_mat = np.concatenate([np.full(c, i) for i, (_, c) in enumerate(mats)])
    assert len(tri_mat) == len(faces)

    def subtree(root):
        inside = np.zeros(nb, dtype=bool)
        inside[root] = True
        for i in range(nb):  # parents precede children in this model; loop until stable anyway
            pass
        changed = True
        while changed:
            changed = False
            for i in range(nb):
                if not inside[i] and parent[i] >= 0 and inside[parent[i]]:
                    inside[i] = True
                    changed = True
        return inside

    def weight_on(mask):
        w = np.zeros(nv)
        for i, (bs, ws) in enumerate(skin):
            w[i] = sum(wt for b, wt in zip(bs, ws) if b >= 0 and mask[b])
        return w

    sets = {}
    for tag, jp in SIDES:
        lower = np.zeros(nb, dtype=bool)
        for n in LOWER:
            lower[names.index(jp + n)] = True
        w_low = weight_on(lower)
        w_arm = weight_on(subtree(names.index(jp + "肩")))
        arm_tri = np.all(w_low[faces] >= 0.5, axis=1)
        free_tri = np.all(w_arm[faces] <= 0.0, axis=1)
        sets[tag] = (arm_tri, free_tri)
    other_hand = {"L": sets["R"][0], "R": sets["L"][0]}
    if not quiet:
        print("model: %d vertices, %d triangles; arm surface L %d, R %d triangles" % (
            nv, len(faces), sets["L"][0].sum(), sets["R"][0].sum()))

    src = args[1]
    files = sorted(os.path.join(src, f) for f in os.listdir(src) if f.endswith(".verts.bin")) if os.path.isdir(src) else [src]
    results = []
    for path in files:
        V = np.fromfile(path, dtype="<f4").astype(np.float64).reshape(-1, 3)
        assert len(V) == nv, path
        row = {"file": os.path.basename(path), "total": 0, "by": {}}
        for tag, _ in SIDES:
            arm_tri, free_tri = sets[tag]
            A = faces[arm_tri]
            lo, hi = V[A].min(axis=(0, 1)), V[A].max(axis=(0, 1))
            cand = np.nonzero(free_tri)[0]
            B = faces[cand]
            bl, bh = V[B].min(axis=1), V[B].max(axis=1)
            near = np.all(bh >= lo, axis=1) & np.all(bl <= hi, axis=1)
            cand, B = cand[near], B[near]
            if len(B) == 0:
                continue
            ea, eb = unique_edges(A), unique_edges(B)
            hit_ab = crossings(V[ea[:, 0]], V[ea[:, 1]], V[B[:, 0]], V[B[:, 1]], V[B[:, 2]])
            per_tri = hit_ab.sum(axis=0)
            hit_ba = crossings(V[eb[:, 0]], V[eb[:, 1]], V[A[:, 0]], V[A[:, 1]], V[A[:, 2]])
            # obstacle edges through the arm: attribute to the material of a triangle holding the edge
            edge_owner = {}
            for ti, t in zip(cand, B):
                for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                    edge_owner.setdefault((min(a, b), max(a, b)), ti)
            for ti, c in zip(cand, per_tri):
                if c:
                    key = "other hand" if other_hand[tag][ti] else mats[tri_mat[ti]][0]
                    row["by"][(tag, key)] = row["by"].get((tag, key), 0) + int(c)
            for e, c in zip(eb, hit_ba.sum(axis=1)):
                if c:
                    ti = edge_owner[(e[0], e[1])]
                    key = "other hand" if other_hand[tag][ti] else mats[tri_mat[ti]][0]
                    row["by"][(tag, key)] = row["by"].get((tag, key), 0) + int(c)
        row["total"] = sum(v for (tag, k), v in row["by"].items() if k != "other hand")
        row["hands"] = sum(v for (tag, k), v in row["by"].items() if k == "other hand") // 2
        results.append(row)
        if not quiet:
            detail = ", ".join("%s %s %d" % (tag, k, v) for (tag, k), v in sorted(row["by"].items(), key=lambda kv: -kv[1]))
            print("%-28s crossings %4d  hand-hand %3d  %s" % (row["file"], row["total"], row["hands"], detail))

    n = len(results)
    tot = np.array([r["total"] for r in results])
    print("\n%d samples: clean (0 crossings) %d, 1-9: %d, 10-49: %d, 50 or more: %d; worst %d; mean %.1f" % (
        n, (tot == 0).sum(), ((tot > 0) & (tot < 10)).sum(), ((tot >= 10) & (tot < 50)).sum(), (tot >= 50).sum(),
        tot.max() if n else 0, tot.mean() if n else 0.0))
    agg = {}
    for r in results:
        for (tag, k), v in r["by"].items():
            agg[k] = agg.get(k, 0) + v
    print("by what is crossed (summed over samples): " + ", ".join("%s %d" % kv for kv in sorted(agg.items(), key=lambda kv: -kv[1])))
    print("worst samples: " + ", ".join("%s (%d)" % (r["file"], r["total"]) for r in sorted(results, key=lambda r: -r["total"])[:top]))


if __name__ == "__main__":
    main()
