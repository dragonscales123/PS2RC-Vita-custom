"""VU0 macro mode (COP2) for the C back-end: C statements for the macro instructions and the EE<->VU0 transfers, and
the clean-lane analysis of back-end v3+ (operands known to be finite and not denormal skip the input clamp).

The C side lives in runtime/r5900_rt.h ("VU0 macro mode"): VU0 state in R5900Ctx.vu0, always_inline helpers
(vu0_fmac & co) that fold to straight-line code for the constant arguments emitted here. Semantics and the PCSX2
references: the "VU0 macro mode" section of r5900_rt.h.

Supported: FMAC add/sub/mul/madd/msub in every form (lane-wise, x/y/z/w broadcast, I, Q; Fd and ACC destinations),
VMOVE, VMR32, VABS, VNOP, VWAITQ, VRINIT/VRGET/VRNEXT/VRXOR, VCALLMS/VCALLMSR (rt_vu0_callms hook), LQC2, SQC2,
QMTC2, QMFC2, CFC2, CTC2 (+ .I/.NI), MAX/MINI (lane-wise, broadcast, I), OPMULA/OPMSUB, CLIPw (into the clip flag
VI18), ITOF0/4/12/15, FTOI0/4/12/15, DIV/SQRT/RSQRT (into Q), MFIR, MTIR, the VU0 data-memory LQI/LQD/SQI/SQD/ILWR/ISWR
(rt_vu0_mem). Everything else (the other integer instructions, BC2x, CTC2 to CMSAR1) is reported unsupported (stmt
returns None).
"""
FIELDS = "xyzw"
_FAMILIES = ("vmadd", "vmsub", "vmul", "vadd", "vsub")          # longest prefixes first
_OP = {"vadd": "VU0_ADD", "vsub": "VU0_SUB", "vmul": "VU0_MUL", "vmadd": "VU0_MADD", "vmsub": "VU0_MSUB"}
_XFER = {"lqc2", "sqc2", "qmtc2", "qmfc2", "cfc2", "ctc2"}
ACC = 32                                                        # lane-state register index of ACC


def base_mnem(m):
    """Mnemonic without the dest suffix / interlock suffix: 'vmulax.xyz' -> 'vmulax', 'cfc2.i' -> 'cfc2'."""
    return m.split(".")[0]


def fmac(base):
    """(family, acc, kind) of an FMAC mnemonic base, else None. kind: '' lane-wise, 'x'..'w' broadcast, 'q', 'i'."""
    for fam in _FAMILIES:
        if base.startswith(fam):
            rest = base[len(fam):]
            acc = rest.startswith("a")
            kind = rest[1:] if acc else rest
            return (fam, acc, kind) if kind in ("", "x", "y", "z", "w", "q", "i") else None
    return None


def handles(insn):
    """True for the instructions this module translates (or rejects): COP2 macro mode and the VU0 transfers."""
    m = insn.mnem
    return m.startswith("v") or base_mnem(m) in _XFER


def _lanes(comps):
    return [FIELDS.index(ch) for ch in comps]


def _dest(comps):
    """C dest field mask: x = 8, y = 4, z = 2, w = 1 (the instruction's bits 24..21)."""
    return sum(8 >> i for i in _lanes(comps))


def _clean(st, n, i):
    return n == 0 or bool(st >> (4 * n + i) & 1)


_CONV = {"vitof0": ("itof", 0), "vitof4": ("itof", 4), "vitof12": ("itof", 12), "vitof15": ("itof", 15),
         "vftoi0": ("ftoi", 0), "vftoi4": ("ftoi", 4), "vftoi12": ("ftoi", 12), "vftoi15": ("ftoi", 15)}
_MINMAX = {"vmax": ("max", ""), "vmaxi": ("max", "i"), "vmini": ("mini", ""), "vminii": ("mini", "i")}
_MINMAX.update({"vmax" + f: ("max", f) for f in FIELDS})
_MINMAX.update({"vmini" + f: ("mini", f) for f in FIELDS})


def _extra(insn, get, put):
    """C for the instructions that work lane by lane on raw values through the runtime's vu0_* helpers, or None.
    get(n, i): C expression of lane i of VF[n] (n = ACC: the accumulator); put(n, i, expr): C statement writing it
    (n = 0: dropped). Every lane is computed before any is written."""
    m, o = insn.mnem, insn.ops
    base = base_mnem(m)

    def lanes(dst, comps, exprs):
        ls = _lanes(comps)
        if dst == 0 or not ls:
            return ";"
        return "{ uint32_t %s; %s }" % (", ".join("x%d_ = %s" % (i, exprs(i)) for i in ls),
                                       " ".join(put(dst, i, "x%d_" % i) for i in ls))

    if base in ("vdiv", "vrsqrt"):
        s, t = o[1], o[2]
        return "c->vu0.vi[22] = vu0_%s(%s, %s);" % (base[1:], get(s[1], FIELDS.index(s[2])),
                                                    get(t[1], FIELDS.index(t[2])))
    if base == "vsqrt":
        t = o[1]
        return "c->vu0.vi[22] = vu0_sqrt(%s);" % get(t[1], FIELDS.index(t[2]))
    if base in _CONV:
        fn, n = _CONV[base]
        t, s = o[0][1], o[1][1]
        return lanes(t, o[0][2], lambda i: "vu0_%s(%s, %d)" % (fn, get(s, i), n))
    if base in _MINMAX:
        fn, kind = _MINMAX[base]
        d, s = o[0][1], o[1][1]
        if kind == "i":
            tv = lambda i: "c->vu0.vi[21]"
        elif kind:
            tv = lambda i: get(o[2][1], FIELDS.index(kind))
        else:
            tv = lambda i: get(o[2][1], i)
        return lanes(d, o[0][2], lambda i: "vu0_%s(%s, %s)" % (fn, get(s, i), tv(i)))
    if base in ("vopmula", "vopmsub"):
        s, t = o[1][1], o[2][1]
        perm = {0: (1, 2), 1: (2, 0), 2: (0, 1)}                # x = s.y * t.z, y = s.z * t.x, z = s.x * t.y
        if base == "vopmula":
            return lanes(ACC, "xyz", lambda i: "vu0_fmac1(VU0_MUL, 0u, %s, %s, 0, 0)" % (
                get(s, perm[i][0]), get(t, perm[i][1])))
        return lanes(o[0][1], "xyz", lambda i: "vu0_fmac1(VU0_MSUB, %s, %s, %s, 0, 0)" % (
            get(ACC, i), get(s, perm[i][0]), get(t, perm[i][1])))
    if base == "vclipw":
        s, t = o[0][1], o[1][1]
        return "vu0_clip(c, vu0_clipj(%s, %s, %s, %s));" % (get(s, 0), get(s, 1), get(s, 2), get(t, 3))
    if base == "vmtir":                                  # VI[it] = the low 16 bits of fs.fsf
        it, s = o[0][1], o[1]
        return "c->vu0.vi[%d] = %s & 0xFFFFu;" % (it, get(s[1], FIELDS.index(s[2]))) if it else ";"
    if base == "vmfir":
        t, vi = o[0][1], o[1][1]
        v = "(uint32_t)(int32_t)(int16_t)c->vu0.vi[%d]" % vi if vi else "0u"
        return lanes(t, o[0][2], lambda i: v)
    if base in _VUMEM:
        # VU0 data memory (rt_vu0_mem), as the micro translator: quadword (VI & 0xFFFF), bit 0x400 = VU1's registers
        # (not modelled: rt_fatal), else & 0xFF. LQI/SQI post-increment, LQD/SQD pre-decrement the VI register.
        vi = o[1][1]
        step = o[1][2]
        cur = "c->vu0.vi[%d]" % vi if vi else "0u"
        addr = "(%s - 1u)" % cur if step == "--" else cur
        pc = getattr(insn, "pc", getattr(insn, "addr", 0))
        pre = ("uint32_t a0_ = %s & 0xFFFFu; if (a0_ & 0x400u) rt_fatal(c, \"vu0 data address in the VU1 register "
               "window\", 0x%08xu, a0_); uint32_t a_ = a0_ & 0xFFu;" % (addr, pc))
        post = ""
        if step and vi:
            post = " c->vu0.vi[%d] = (%s %s 1u) & 0xFFFFu;" % (vi, cur, "+" if step == "++" else "-")
        if base in ("vlqi", "vlqd"):
            t = o[0][1]
            ls = _lanes(o[0][2]) if t else []
            body = " ".join(put(t, i, "x%d_" % i) for i in ls)
            loads = " ".join("uint32_t x%d_; memcpy(&x%d_, rt_vu0_mem + a_ * 16u + %du, 4);" % (i, i, 4 * i)
                             for i in ls)
            return "{ %s %s %s%s }" % (pre, loads, body, post)
        if base in ("vsqi", "vsqd"):
            s = o[0][1]
            st_ = " ".join("{ uint32_t x_ = %s; memcpy(rt_vu0_mem + a_ * 16u + %du, &x_, 4); }" % (get(s, i), 4 * i)
                           for i in _lanes(o[0][2]))
            return "{ %s %s%s }" % (pre, st_, post)
        lane = _lanes(m.split(".")[1])[0] if "." in m else 0
        it = o[0][1]
        if base == "vilwr":
            if not it:
                return "{ %s (void)a_; }" % pre
            return "{ %s uint32_t x_; memcpy(&x_, rt_vu0_mem + a_ * 16u + %du, 4); c->vu0.vi[%d] = x_ & 0xFFFFu; }" % (
                pre, 4 * lane, it)
        v = "(c->vu0.vi[%d] & 0xFFFFu)" % it if it else "0u"
        return "{ %s uint32_t x_ = %s; memcpy(rt_vu0_mem + a_ * 16u + %du, &x_, 4); }" % (pre, v, 4 * lane)
    return None


_VUMEM = ("vlqi", "vlqd", "vsqi", "vsqd", "vilwr", "viswr")


def _ctx_get(n, i):
    return "c->vu0.acc.w[%d]" % i if n == ACC else "vu0_lane(c, %d, %d)" % (n, i)


def _ctx_put(n, i, e):
    if n == ACC:
        return "c->vu0.acc.w[%d] = %s;" % (i, e)
    return "c->vu0.vf[%d].w[%d] = %s;" % (n, i, e) if n else ";"


def _loc_get(n, i):
    return "va_%d" % i if n == ACC else _lv(n, i)


def _loc_put(n, i, e):
    if n == ACC:
        return "va_%d = %s;" % (i, e)
    return "v%d_%d = %s;" % (n, i, e) if n else ";"


def stmt(insn, st, R, W, mem_addr):
    """C statement(s) for one VU0 instruction, or None when unsupported. st: clean-lane state before the instruction
    (int bit 4*n+i = lane i of VF[n], ACC = n 32) or None (no knowledge: clamp every operand, clamp results).
    R/W/mem_addr: the back-end's GPR read / GPR write / effective-address helpers."""
    m, o = insn.mnem, insn.ops
    base = base_mnem(m)
    # ---- transfers
    if base == "lqc2":
        t = o[0][1]
        return "rt_lq(c, %s, &c->vu0.vf[%d]);" % (mem_addr(o[1]), t) if t else ";"
    if base == "sqc2":
        t = o[0][1]
        if t == 0:
            return "{ const R5900Reg128 t_ = vu0_vf(c, 0); rt_sq(c, %s, &t_); }" % mem_addr(o[1])
        return "rt_sq(c, %s, &c->vu0.vf[%d]);" % (mem_addr(o[1]), t)
    if base == "qmtc2":
        rt, d = o[0][1], o[1][1]
        if d == 0:
            return ";"
        if rt == 0:
            return "c->vu0.vf[%d].d[0] = 0; c->vu0.vf[%d].d[1] = 0;" % (d, d)
        return "c->vu0.vf[%d] = c->r[%d];" % (d, rt)
    if base == "qmfc2":
        rt, d = o[0][1], o[1][1]
        return "c->r[%d] = vu0_vf(c, %d);" % (rt, d) if rt else ";"
    if base == "cfc2":
        return W(o[0][1], "vu0_cfc2(c, %d)" % o[1][1]) or ";"
    if base == "ctc2":
        if o[1][1] == 31:                          # CMSAR1: starts a VU1 micro program (not modelled)
            return None
        return "vu0_ctc2(c, %d, (uint32_t)%s);" % (o[1][1], R(o[0][1]))
    # ---- macro instructions
    f = fmac(base)
    if f is not None:
        fam, acc, kind = f
        comps = o[0][1] if o[0][0] == "acc" else o[0][2]
        d = ACC if o[0][0] == "acc" else o[0][1]
        if d == 0:
            return ";"                             # VF00 is read-only (flags are not modelled)
        s = o[1][1]
        if kind == "q":
            t, bc = "VU0_QREG", 0
        elif kind == "i":
            t, bc = "VU0_IREG", 0
        else:
            t, bc = o[2][1], (FIELDS.index(kind) if kind else -1)
        cl, fast = 0, 0
        if st is not None:
            lanes = _lanes(comps)
            fast = 1
            if all(_clean(st, s, i) for i in lanes):
                cl |= 1
            if kind in ("q", "i"):
                pass
            elif kind and _clean(st, t, bc):
                cl |= 2
            elif not kind and all(_clean(st, t, i) for i in lanes):
                cl |= 2
            if fam in ("vmadd", "vmsub") and all(_clean(st, ACC, i) for i in lanes):
                cl |= 4
        return "vu0_fmac(c, %s, %s, 0x%x, %d, %s, %d, %d, %d);" % (
            _OP[fam], "VU0_ACC" if d == ACC else d, _dest(comps), s, t, bc, cl, fast)
    if base in ("vmove", "vmr32", "vabs"):
        t, s = o[0][1], o[1][1]
        if t == 0:
            return ";"
        return "vu0_move(c, 0x%x, %d, %d, %d, %d);" % (_dest(o[0][2]), t, s, base == "vmr32", base == "vabs")
    if base in ("vnop", "vwaitq"):
        return ";"
    if base in ("vrinit", "vrxor"):
        s, fsf = o[1][1], FIELDS.index(o[1][2])
        return "vu0_%s(c, vu0_lane(c, %d, %d));" % (base[1:], s, fsf)
    if base == "vrget":
        t = o[0][1]
        return "vu0_fill(c, 0x%x, %d, c->vu0.vi[20]);" % (_dest(o[0][2]), t) if t else ";"
    if base == "vrnext":                           # the LFSR advances even when the result goes to VF00 (microVU)
        t = o[0][1]
        if t == 0:
            return "(void)vu0_rnext(c);"
        return "{ uint32_t r_ = vu0_rnext(c); vu0_fill(c, 0x%x, %d, r_); }" % (_dest(o[0][2]), t)
    # flush kind "vcm": the back-end's full ("fatal") flush, or with the lever vcm only the VU0 lanes
    if base == "vcallms":
        return "{ /*FLUSH@i%08x|vcm*/ rt_vu0_callms(c, 0x%08xu, 0x%xu); }" % (insn.pc, insn.pc, o[0][1])
    if base == "vcallmsr":
        return ("{ /*FLUSH@i%08x|vcm*/ rt_vu0_callms(c, 0x%08xu, (c->vu0.vi[27] & 0xFFFFu) * 8u); }"
                % (insn.pc, insn.pc))
    return _extra(insn, _ctx_get, _ctx_put)


# ---------------------------------------------------------------- lever vfloc
# VF01-VF31 and ACC lanes in C locals v<n>_<lane> / va_<lane> (uint32_t raw bits) inside an ABI-mode function; the
# back-end writes the lanes the function writes back to c->vu0 at every boundary (calls, returns, syscalls, fatal
# points, VCALLMS) and reloads them after calls and VCALLMS - the context holds the guest VU0 state wherever anything
# else can observe it. VF00, I, Q, R and the VI registers stay in the context.
def _lv(n, i):
    """Local (or constant) for lane i of VF[n]."""
    if n == 0:
        return "0x3F800000u" if i == 3 else "0u"
    return "v%d_%d" % (n, i)


def vf_writes(insn):
    """VF registers (32 = ACC) an instruction writes; -1 for VCALLMS (the micro subroutine may write any)."""
    m, o = insn.mnem, insn.ops
    base = base_mnem(m)
    if base in ("vcallms", "vcallmsr"):
        return -1
    if base == "lqc2":
        return {o[0][1]} - {0}
    if base == "qmtc2":
        return {o[1][1]} - {0}
    f = fmac(base) if m.startswith("v") else None
    if f is not None:
        return {ACC if o[0][0] == "acc" else o[0][1]} - {0}
    if base in ("vmove", "vmr32", "vabs", "vrget", "vrnext", "vmfir", "vlqi", "vlqd") or base in _CONV or             base in _MINMAX:
        return {o[0][1]} - {0}
    if base == "vopmula":
        return {ACC}
    if base == "vopmsub":
        return {o[0][1]} - {0}
    return set()


def stmt_loc(insn, st, R, W, mem_addr):
    """stmt() with the VF / ACC lanes in C locals (lever vfloc)."""
    m, o = insn.mnem, insn.ops
    base = base_mnem(m)
    if base == "lqc2":
        t = o[0][1]
        if not t:
            return ";"
        return "{ R5900Reg128 q_; rt_lq(c, %s, &q_); %s }" % (
            mem_addr(o[1]), " ".join("v%d_%d = q_.w[%d];" % (t, i, i) for i in range(4)))
    if base == "sqc2":
        t = o[0][1]
        return "{ R5900Reg128 q_; %s rt_sq(c, %s, &q_); }" % (
            " ".join("q_.w[%d] = %s;" % (i, _lv(t, i)) for i in range(4)), mem_addr(o[1]))
    if base == "qmtc2":
        rt, d = o[0][1], o[1][1]
        if d == 0:
            return ";"
        return " ".join("v%d_%d = %s;" % (d, i, "0u" if rt == 0 else "c->r[%d].w[%d]" % (rt, i)) for i in range(4))
    if base == "qmfc2":
        rt, d = o[0][1], o[1][1]
        return " ".join("c->r[%d].w[%d] = %s;" % (rt, i, _lv(d, i)) for i in range(4)) if rt else ";"
    if base in ("cfc2", "ctc2", "vnop", "vwaitq", "vcallms", "vcallmsr"):
        s = stmt(insn, st, R, W, mem_addr)
        if s is not None and base in ("vcallms", "vcallmsr"):
            s = s[:-1] + "/*VRELOAD*/ }"                 # the micro subroutine works on c->vu0
        return s
    f = fmac(base)
    if f is not None:
        fam, acc, kind = f
        comps = o[0][1] if o[0][0] == "acc" else o[0][2]
        d = ACC if o[0][0] == "acc" else o[0][1]
        if d == 0:
            return ";"
        s = o[1][1]
        if kind == "q":
            t, bc = "Q", 0
        elif kind == "i":
            t, bc = "I", 0
        else:
            t, bc = o[2][1], (FIELDS.index(kind) if kind else -1)
        cl, fast = 0, 0
        if st is not None:
            lanes = _lanes(comps)
            fast = 1
            if all(_clean(st, s, i) for i in lanes):
                cl |= 1
            if kind in ("q", "i"):
                pass
            elif kind and _clean(st, t, bc):
                cl |= 2
            elif not kind and all(_clean(st, t, i) for i in lanes):
                cl |= 2
            if fam in ("vmadd", "vmsub") and all(_clean(st, ACC, i) for i in lanes):
                cl |= 4
        calc, assign = [], []
        for i in _lanes(comps):
            tv = ("c->vu0.vi[21]" if t == "I" else "c->vu0.vi[22]" if t == "Q" else
                  _lv(t, i if bc < 0 else bc))
            calc.append("x%d_ = vu0_fmac1(%s, va_%d, %s, %s, %d, %d)" % (i, _OP[fam], i, _lv(s, i), tv, cl, fast)
                        if fam in ("vmadd", "vmsub") else
                        "x%d_ = vu0_fmac1(%s, 0u, %s, %s, %d, %d)" % (i, _OP[fam], _lv(s, i), tv, cl, fast))
            assign.append("%s = x%d_;" % ("va_%d" % i if d == ACC else "v%d_%d" % (d, i), i))
        return "{ uint32_t %s; %s }" % (", ".join(calc), " ".join(assign))
    if base in ("vmove", "vmr32", "vabs"):
        t, s = o[0][1], o[1][1]
        if t == 0:
            return ";"
        rot = 1 if base == "vmr32" else 0
        mask = " & 0x7FFFFFFFu" if base == "vabs" else ""
        lanes = _lanes(o[0][2])
        return "{ uint32_t %s; %s }" % (", ".join("x%d_ = %s%s" % (i, _lv(s, (i + rot) & 3), mask) for i in lanes),
                                       " ".join("v%d_%d = x%d_;" % (t, i, i) for i in lanes))
    if base in ("vrinit", "vrxor"):
        s, fsf = o[1][1], FIELDS.index(o[1][2])
        return "vu0_%s(c, %s);" % (base[1:], _lv(s, fsf))
    if base == "vrget":
        t = o[0][1]
        return " ".join("v%d_%d = c->vu0.vi[20];" % (t, i) for i in _lanes(o[0][2])) if t else ";"
    if base == "vrnext":
        t = o[0][1]
        if t == 0:
            return "(void)vu0_rnext(c);"
        return "{ uint32_t r_ = vu0_rnext(c); %s }" % " ".join("v%d_%d = r_;" % (t, i) for i in _lanes(o[0][2]))
    return _extra(insn, _loc_get, _loc_put)


# ---------------------------------------------------------------- clean-lane analysis (back-end v3+)
def transfer(insn, st):
    """Clean-lane state after `insn`. Clean = finite and not denormal (the input clamp is the identity): FMAC results
    (round-toward-zero cannot overflow to Inf, flush-to-zero removes denormals), R-register values (1.0 + mantissa),
    moves of clean lanes. LQC2/QMTC2 load unknown bits; a micro subroutine may write anything."""
    m, o = insn.mnem, insn.ops
    base = base_mnem(m)
    if base == "lqc2" and o[0][1]:
        return st & ~(0xF << 4 * o[0][1])
    if base == "qmtc2" and o[1][1]:
        return st & ~(0xF << 4 * o[1][1])
    if base in ("vcallms", "vcallmsr"):
        return 0
    if not m.startswith("v"):
        return st
    if fmac(base) is not None:
        n = ACC if o[0][0] == "acc" else o[0][1]
        comps = o[0][1] if o[0][0] == "acc" else o[0][2]
        if n == 0:
            return st
        return st | sum(1 << (4 * n + i) for i in _lanes(comps))
    if base in ("vmove", "vmr32", "vabs"):
        t, s = o[0][1], o[1][1]
        if t == 0:
            return st
        rot = 1 if base == "vmr32" else 0
        new = st
        for i in _lanes(o[0][2]):
            bit = 1 << (4 * t + i)
            new = new | bit if _clean(st, s, (i + rot) & 3) else new & ~bit
        return new
    if base in ("vrget", "vrnext") and o[0][1]:
        return st | sum(1 << (4 * o[0][1] + i) for i in _lanes(o[0][2]))
    # FMAC-like results (clamped products, integer conversions) are clean; raw-bit results (FTOI words, MAX/MINI
    # of unknown lanes, MFIR integers) are not
    if base == "vopmula":
        return st | sum(1 << (4 * ACC + i) for i in range(3))
    if base == "vopmsub" and o[0][1]:
        return st | sum(1 << (4 * o[0][1] + i) for i in range(3))
    if (base in _CONV or base in _MINMAX or base in ("vmfir", "vlqi", "vlqd")) and o[0][1]:
        bits = sum(1 << (4 * o[0][1] + i) for i in _lanes(o[0][2]))
        return st | bits if _CONV.get(base, ("",))[0] == "itof" else st & ~bits
    return st


def clean_states(img, start, addrs, jump_tables, func_starts, safe=None):
    """{address: clean-lane state before the instruction} (None: unreachable) for one function, or None when the
    function has no VU0 instruction. Function entry and every call return start with nothing known."""
    import heapq

    from ..backend_c import fn_cfg
    if not any(img.word(a) >> 26 in (0x12, 0x36, 0x3E) for a in addrs):     # no COP2 / LQC2 / SQC2 word
        return None
    f = fn_cfg(img, start, addrs, jump_tables, func_starts)
    din = {a: None for a in f.addrs}
    if start not in din:
        return din
    din[start] = 0
    work, pending = [start], {start}
    while work:
        a = heapq.heappop(work)
        pending.discard(a)
        out = transfer(f.insn[a], din[a])
        for t, e in f.succ[a]:                      # safe (lever vshx): the calls of vu0-safe callees keep the state
            v = out if e is None or (safe and e[1] is not None and e[1] in safe) else 0
            cur = din[t]
            new = v if cur is None else cur & v
            if new != cur:
                din[t] = new
                if t not in pending:
                    pending.add(t)
                    heapq.heappush(work, t)
    return din


# ---------------------------------------------------------------- lever vsh (lane XV): clamped operand shadows
# An FMAC operand lane that is not known clean is clamped (VU0_OPCL) at its use. With lever vsh the first such use in a
# function stores the clamped lane in a C local vs<n>_<i> and later uses read the local, while no instruction of the
# function has written that lane since (shadow_states: forward dataflow, intersection at joins; every call return and
# the function entry start empty, VCALLMS empties it, any write of VF[n] drops its lanes). Exact: the local holds
# VU0_OPCL of the very word every later use would clamp (the soundness class of clean_states: the context's VF
# registers change only through this function's own instructions between calls). Emitted through the header macros
# VSH_SRC / VSH_CL (runtime/r5900_rt.h): without XV_VSH the shadow holds the raw word and the use clamps it as before.
def _sh_uses(insn, st, stx=None):
    """bits (4*n+i) of the FMAC operand lanes the instruction reads unclamped-unknown (clean state st), else 0"""
    m, o = insn.mnem, insn.ops
    if not m.startswith("v"):
        return 0
    f = fmac(base_mnem(m))
    if f is None:
        return 0
    fam, acc, kind = f
    comps = o[0][1] if o[0][0] == "acc" else o[0][2]
    d = ACC if o[0][0] == "acc" else o[0][1]
    if d == 0:
        return 0
    bits = 0
    s = o[1][1]
    unk = (lambda n, i: not _clean(st, n, i) and not (stx is not None and _clean(stx, n, i)))
    for i in _lanes(comps):
        if s and unk(s, i):
            bits |= 1 << (4 * s + i)
    if kind not in ("q", "i"):
        t = o[2][1]
        if t:
            for i in ([FIELDS.index(kind)] if kind else _lanes(comps)):
                if unk(t, i):
                    bits |= 1 << (4 * t + i)
    return bits


_SH_KILL = ("syscall", "break", "eret", "mfc0", "mtc0", "bc0f", "bc0t", "bc0fl", "bc0tl", "ei", "di", "cache")


def _sh_transfer(insn, st, sh, stx=None):
    if insn.mnem in _SH_KILL:                      # the HLE runs here (syscalls, DMA polls): it may touch c->vu0
        return 0
    w = vf_writes(insn) if handles(insn) else set()
    if w == -1:
        return 0
    sh |= _sh_uses(insn, st, stx)
    for n in w:
        if n != ACC:
            sh &= ~(0xF << 4 * n)
    return sh


def shadow_states(img, start, addrs, jump_tables, func_starts, cstates, safe=None, xstates=None):
    """{address: shadow bits before the instruction} for one function (cstates: clean_states of it, not None)"""
    import heapq

    from ..backend_c import fn_cfg
    f = fn_cfg(img, start, addrs, jump_tables, func_starts)
    din = {a: None for a in f.addrs}
    if start not in din:
        return din
    din[start] = 0
    work, pending = [start], {start}
    while work:
        a = heapq.heappop(work)
        pending.discard(a)
        cs = cstates.get(a)
        xs = xstates.get(a) if xstates else None
        out = _sh_transfer(f.insn[a], cs if cs is not None else 0, din[a], xs)
        for t, e in f.succ[a]:                      # lever vshx: a call of a vu0-safe callee keeps the shadows
            v = out if e is None or (safe and e[1] is not None and e[1] in safe) else 0
            cur = din[t]
            new = v if cur is None else cur & v
            if new != cur:
                din[t] = new
                if t not in pending:
                    pending.add(t)
                    heapq.heappush(work, t)
    return din


def stmt_sh(insn, st, sh, stx=None):
    """FMAC with lever vsh (context form), or None for every other instruction (the caller uses stmt()). stx (lever
    vshx): the clean state with the vu0-safe calls kept - a lane clean there but not in st reads the context word with
    the clamp skipped only under XV_VSH (VSH_CL)"""
    if st is None or sh is None:
        return None
    m, o = insn.mnem, insn.ops
    f = fmac(base_mnem(m)) if m.startswith("v") else None
    if f is None:
        return None
    fam, acc, kind = f
    comps = o[0][1] if o[0][0] == "acc" else o[0][2]
    d = ACC if o[0][0] == "acc" else o[0][1]
    if d == 0:
        return ";"
    need = _sh_uses(insn, st, stx)
    new = need & ~sh
    pre = ["vs%d_%d = VSH_SRC(c->vu0.vf[%d].w[%d]);" % (b // 4, b % 4, b // 4, b % 4)
           for b in range(128) if new >> b & 1]
    have = sh | need

    def opnd(n, i):                       # (C expression, clean without the shadow, shadowed)
        if n == 0:
            return ("0x3F800000u" if i == 3 else "0u"), True, False
        if _clean(st, n, i):
            return "c->vu0.vf[%d].w[%d]" % (n, i), True, False
        if have >> (4 * n + i) & 1:
            return "vs%d_%d" % (n, i), False, True
        if stx is not None and _clean(stx, n, i):
            return "c->vu0.vf[%d].w[%d]" % (n, i), False, True
        return "c->vu0.vf[%d].w[%d]" % (n, i), False, False
    calc, assign = [], []
    s = o[1][1]
    for i in _lanes(comps):
        se, sc, ss = opnd(s, i)
        if kind == "q":
            te, tc, ts = "c->vu0.vi[22]", False, False
        elif kind == "i":
            te, tc, ts = "c->vu0.vi[21]", False, False
        else:
            te, tc, ts = opnd(o[2][1], FIELDS.index(kind) if kind else i)
        base_cl = (1 if sc else 0) | (2 if tc else 0)
        sh_cl = base_cl | (1 if ss else 0) | (2 if ts else 0)
        if fam in ("vmadd", "vmsub"):
            a = "c->vu0.acc.w[%d]" % i
            if _clean(st, ACC, i):
                base_cl |= 4
                sh_cl |= 4
        else:
            a = "0u"
        clx = ("%d" % base_cl) if sh_cl == base_cl else "VSH_CL(%d, %d)" % (sh_cl, base_cl)
        calc.append("x%d_ = vu0_fmac1(%s, %s, %s, %s, %s, 1)" % (i, _OP[fam], a, se, te, clx))
        assign.append(("c->vu0.acc.w[%d] = x%d_;" if d == ACC else "c->vu0.vf[%d].w[%%d] = x%%d_;" % d) % (i, i))
    return "{ %s uint32_t %s; %s }" % (" ".join(pre), ", ".join(calc), " ".join(assign))
