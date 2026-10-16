"""Disassemble a VU micro image with lower-op operands: vu_dis.py IMAGE FIRST LAST (instruction indices, hex)."""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from ps2rc.vu.micro_gen_isa import decode_program  # noqa: E402

XYZW = "xyzw"


def dst(d):
    return "".join(c for i, c in enumerate(XYZW) if d & (8 >> i))


def lower(o):
    if o is None:
        return "(loi)"
    n = o.name
    f = lambda a: getattr(o, a, None)
    if n in ("LQ", "SQ"):
        return "%s.%s vf%d, %d(vi%d)" % (n.lower(), dst(o.dest), o.ft if n == "LQ" else o.fs, o.imm,
                                        o.is_ if n == "LQ" else o.it)
    if n in ("LQI", "LQD"):
        return "%s.%s vf%d, (vi%d)" % (n.lower(), dst(o.dest), o.ft, o.is_)
    if n in ("SQI", "SQD"):
        return "%s.%s vf%d, (vi%d)" % (n.lower(), dst(o.dest), o.fs, o.it)
    if n in ("ILW", "ISW"):
        return "%s.%s vi%d, %d(vi%d)" % (n.lower(), dst(o.dest), o.it, o.imm, o.is_)
    if n in ("ILWR", "ISWR"):
        return "%s.%s vi%d, (vi%d)" % (n.lower(), dst(o.dest), o.it, o.is_)
    if n in ("IADDIU", "ISUBIU", "IADDI"):
        return "%s vi%d, vi%d, %d" % (n.lower(), o.it, o.is_, o.imm)
    if n in ("IADD", "ISUB", "IAND", "IOR"):
        return "%s vi%d, vi%d, vi%d" % (n.lower(), o.id_, o.is_, o.it)
    if n in ("MOVE", "MR32"):
        return "%s.%s vf%d, vf%d" % (n.lower(), dst(o.dest), o.ft, o.fs)
    if n in ("MTIR",):
        return "mtir vi%d, vf%d" % (o.it, o.fs)
    if n in ("MFIR",):
        return "mfir.%s vf%d, vi%d" % (dst(o.dest), o.ft, o.is_)
    if o.is_branch:
        return "%s vi%s vi%s -> %s" % (n.lower(), f("it"), f("is_"), f("imm"))
    return n.lower()


def main():
    code = open(sys.argv[1], "rb").read()
    p = decode_program(code)
    a, b = int(sys.argv[2], 16), int(sys.argv[3], 16)
    for pc in range(a, b + 1):
        m = p[pc]
        u = m.up
        ut = u.name.lower() if u.base != "NOP" else "nop"
        if u.base != "NOP":
            ut += ".%s vf%d, vf%d, vf%d" % (dst(u.dest), getattr(u, "fd", 0) or 0, u.fs or 0, u.ft or 0)
            if getattr(u, "bc", None) is not None:
                ut += " bc%s" % XYZW[u.bc]
        print("%03x: %-44s %s" % (pc, ut, lower(m.lo)))


if __name__ == "__main__":
    main()
