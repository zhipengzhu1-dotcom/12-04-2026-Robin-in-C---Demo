"""Minimal independent PMX 2.0/2.1 reader used by the oracle's checks.

It does not use mmd_tools or Blender. It reads what the checks need: vertex
positions and skin weights, bones (all fields) and vertex morph offsets, and it
skips the rest. Pure Python, so it runs under the system Python with -I.
"""
import struct


class _R:
    def __init__(self, data):
        self.d = data
        self.o = 0

    def take(self, n):
        b = self.d[self.o:self.o + n]
        if len(b) != n:
            raise EOFError("PMX truncated at byte %d" % self.o)
        self.o += n
        return b

    def unpack(self, fmt):
        s = struct.Struct("<" + fmt)
        v = s.unpack_from(self.d, self.o)
        self.o += s.size
        return v


def read(path):
    data = open(path, "rb").read()
    r = _R(data)
    if r.take(4) != b"PMX ":
        raise ValueError("not a PMX file")
    (version,) = r.unpack("f")
    (n,) = r.unpack("B")
    g = r.take(n)
    enc = "utf-16-le" if g[0] == 0 else "utf-8"
    add_uv, vsz, tsz, msz, bsz, mosz, rsz = g[1], g[2], g[3], g[4], g[5], g[6], g[7]

    def text():
        (k,) = r.unpack("i")
        return r.take(k).decode(enc)

    sfmt = {1: "b", 2: "h", 4: "i"}
    ufmt = {1: "B", 2: "H", 4: "i"}

    def bidx():
        return r.unpack(sfmt[bsz])[0]

    def vidx():
        return r.unpack(ufmt[vsz])[0]

    m = {"version": version, "encoding": enc}
    m["name"] = text(); text(); text(); text()

    (nv,) = r.unpack("i")
    pos = [None] * nv
    skin = [None] * nv  # (type, [bones], [weights])
    for i in range(nv):
        pos[i] = r.unpack("3f")
        r.unpack("3f2f")  # normal, uv
        r.o += 16 * add_uv
        (t,) = r.unpack("B")
        if t == 0:
            skin[i] = (0, [bidx()], [1.0])
        elif t == 1:
            b0, b1 = bidx(), bidx()
            (w,) = r.unpack("f")
            skin[i] = (1, [b0, b1], [w, 1.0 - w])
        elif t in (2, 4):
            bs = [bidx() for _ in range(4)]
            ws = list(r.unpack("4f"))
            skin[i] = (t, bs, ws)
        elif t == 3:
            b0, b1 = bidx(), bidx()
            (w,) = r.unpack("f")
            r.unpack("9f")
            skin[i] = (3, [b0, b1], [w, 1.0 - w])
        else:
            raise ValueError("bad deform type %d at vertex %d" % (t, i))
        r.unpack("f")  # edge scale
    m["positions"] = pos
    m["skin"] = skin

    (ni,) = r.unpack("i")
    r.o += ni * vsz
    (nt,) = r.unpack("i")
    for _ in range(nt):
        text()
    (nm,) = r.unpack("i")
    for _ in range(nm):
        text(); text()
        r.unpack("4f3ff3fB4ff")
        r.o += 2 * tsz
        r.unpack("B")
        (shared,) = r.unpack("B")
        r.o += 1 if shared else tsz
        text()
        r.unpack("i")

    (nb,) = r.unpack("i")
    bones = []
    for i in range(nb):
        b = {"index": i, "name": text(), "name_en": text()}
        b["pos"] = r.unpack("3f")
        b["parent"] = bidx()
        (b["layer"],) = r.unpack("i")
        (fl,) = r.unpack("H")
        b["flags"] = fl
        if fl & 0x0001:
            b["tail_bone"] = bidx()
        else:
            b["tail_offset"] = r.unpack("3f")
        if fl & 0x0300:
            b["inherit_rot"] = bool(fl & 0x0100)
            b["inherit_loc"] = bool(fl & 0x0200)
            b["inherit_parent"] = bidx()
            (b["inherit_weight"],) = r.unpack("f")
        if fl & 0x0400:
            b["fixed_axis"] = r.unpack("3f")
        if fl & 0x0800:
            b["local_x"] = r.unpack("3f")
            b["local_z"] = r.unpack("3f")
        if fl & 0x2000:
            (b["ext_parent"],) = r.unpack("i")
        if fl & 0x0020:
            ik = {"target": bidx()}
            ik["loop"], ik["limit"] = r.unpack("if")
            (nl,) = r.unpack("i")
            ik["links"] = []
            for _ in range(nl):
                lk = {"bone": bidx()}
                (lim,) = r.unpack("B")
                if lim:
                    lk["min"] = r.unpack("3f")
                    lk["max"] = r.unpack("3f")
                ik["links"].append(lk)
            b["ik"] = ik
        bones.append(b)
    m["bones"] = bones

    (nmo,) = r.unpack("i")
    morphs = []
    for _ in range(nmo):
        mo = {"name": text(), "name_en": text()}
        mo["panel"], t = r.unpack("BB")
        mo["type"] = t
        (k,) = r.unpack("i")
        offs = []
        for _ in range(k):
            if t in (0, 9):
                r.o += mosz; r.unpack("f")
            elif t == 1:
                vi = vidx()
                offs.append((vi, r.unpack("3f")))
            elif t == 2:
                r.o += bsz; r.unpack("3f4f")
            elif 3 <= t <= 7:
                r.o += vsz; r.unpack("4f")
            elif t == 8:
                r.o += msz; r.unpack("B28f")
            elif t == 10:
                r.o += rsz; r.unpack("B6f")
            else:
                raise ValueError("bad morph type %d" % t)
        mo["offsets"] = offs
        morphs.append(mo)
    m["morphs"] = morphs
    return m
