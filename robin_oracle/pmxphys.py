"""Independent reader for the physics sections of a PMX 2.0/2.1 file.

Pure Python, no mmd_tools, no Blender. `read(path)` returns what pmxread.read
returns (bones, vertices, morphs) plus:

  rigids: list of dicts  name, bone (-1 = none), group (0..15), collide_mask (u16 as
          stored: bit n set = may collide with group n), shape (0 sphere, 1 box,
          2 capsule), size, pos, rot (radians, MMD axes), mass, lin_damp, ang_damp,
          restitution, friction, mode (0 follow bone, 1 physics, 2 physics + bone position)
  joints: list of dicts  name, type, a, b (rigid indices), pos, rot, lin_min, lin_max,
          ang_min, ang_max (radians), spring_lin, spring_ang

It re-reads the file after the morph section; pmxread.py is unchanged.
"""
import struct

import pmxread


def read(path):
    m = pmxread.read(path)
    data = open(path, "rb").read()
    o = [0]

    def take(n):
        b = data[o[0]:o[0] + n]
        if len(b) != n:
            raise EOFError("PMX truncated at byte %d" % o[0])
        o[0] += n
        return b

    def unpack(fmt):
        s = struct.Struct("<" + fmt)
        v = s.unpack_from(data, o[0])
        o[0] += s.size
        return v

    if take(4) != b"PMX ":
        raise ValueError("not a PMX file")
    (version,) = unpack("f")
    (n,) = unpack("B")
    g = take(n)
    enc = "utf-16-le" if g[0] == 0 else "utf-8"
    add_uv, vsz, tsz, msz, bsz, mosz, rsz = g[1], g[2], g[3], g[4], g[5], g[6], g[7]
    sfmt = {1: "b", 2: "h", 4: "i"}
    ufmt = {1: "B", 2: "H", 4: "i"}

    def text():
        (k,) = unpack("i")
        return take(k).decode(enc)

    def idx(size, signed=True):
        return unpack((sfmt if signed else ufmt)[size])[0]

    for _ in range(4):
        text()
    # vertices
    (nv,) = unpack("i")
    for _ in range(nv):
        o[0] += 32 + 16 * add_uv
        (t,) = unpack("B")
        o[0] += {0: bsz, 1: 2 * bsz + 4, 2: 4 * bsz + 16, 3: 2 * bsz + 4 + 36, 4: 4 * bsz + 16}[t]
        o[0] += 4
    (ni,) = unpack("i")
    o[0] += ni * vsz
    (nt,) = unpack("i")
    for _ in range(nt):
        text()
    (nm,) = unpack("i")
    for _ in range(nm):
        text(); text()
        o[0] += 16 + 12 + 4 + 12 + 1 + 16 + 4
        o[0] += 2 * tsz
        o[0] += 1
        (shared,) = unpack("B")
        o[0] += 1 if shared else tsz
        text()
        o[0] += 4
    (nb,) = unpack("i")
    for _ in range(nb):
        text(); text()
        o[0] += 12 + bsz + 4
        (fl,) = unpack("H")
        o[0] += bsz if fl & 0x0001 else 12
        if fl & 0x0300:
            o[0] += bsz + 4
        if fl & 0x0400:
            o[0] += 12
        if fl & 0x0800:
            o[0] += 24
        if fl & 0x2000:
            o[0] += 4
        if fl & 0x0020:
            o[0] += bsz + 8
            (nl,) = unpack("i")
            for _ in range(nl):
                o[0] += bsz
                (lim,) = unpack("B")
                if lim:
                    o[0] += 24
    (nmo,) = unpack("i")
    for _ in range(nmo):
        text(); text()
        _, t = unpack("BB")
        (k,) = unpack("i")
        per = {0: mosz + 4, 9: mosz + 4, 1: vsz + 12, 2: bsz + 28, 8: msz + 1 + 112, 10: rsz + 1 + 24}
        if t in per:
            o[0] += k * per[t]
        elif 3 <= t <= 7:
            o[0] += k * (vsz + 16)
        else:
            raise ValueError("bad morph type %d" % t)
    # display frames
    (nd,) = unpack("i")
    for _ in range(nd):
        text(); text()
        unpack("B")
        (k,) = unpack("i")
        for _ in range(k):
            (et,) = unpack("B")
            o[0] += bsz if et == 0 else msz
    # rigid bodies
    (nr,) = unpack("i")
    rigids = []
    for i in range(nr):
        r = {"index": i, "name": text(), "name_en": text()}
        r["bone"] = idx(bsz)
        r["group"], r["collide_mask"], r["shape"] = unpack("BHB")
        r["size"] = unpack("3f")
        r["pos"] = unpack("3f")
        r["rot"] = unpack("3f")
        r["mass"], r["lin_damp"], r["ang_damp"], r["restitution"], r["friction"] = unpack("5f")
        (r["mode"],) = unpack("B")
        rigids.append(r)
    (nj,) = unpack("i")
    joints = []
    for i in range(nj):
        j = {"index": i, "name": text(), "name_en": text()}
        (j["type"],) = unpack("B")
        j["a"] = idx(rsz)
        j["b"] = idx(rsz)
        j["pos"] = unpack("3f")
        j["rot"] = unpack("3f")
        j["lin_min"] = unpack("3f")
        j["lin_max"] = unpack("3f")
        j["ang_min"] = unpack("3f")
        j["ang_max"] = unpack("3f")
        j["spring_lin"] = unpack("3f")
        j["spring_ang"] = unpack("3f")
        joints.append(j)
    m["rigids"] = rigids
    m["joints"] = joints
    m["physics_end_offset"] = o[0]
    m["file_size"] = len(data)
    return m
