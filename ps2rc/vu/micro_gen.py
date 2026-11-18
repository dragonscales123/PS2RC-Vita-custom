"""VU0 micro-program translator: VU microcode -> C that runs a VCALLMS subroutine to completion on the EE runtime's
VU0 register file (R5900Ctx.vu0, ps2rc runtime header r5900_rt.h).

How (all decided at translation time, nothing interpreted at run time):
  1. Timing. Every entry point is expanded into a graph of instruction instances by an abstract run of the micro-mode
     pipeline (one instruction per cycle; FMAC-pipe results usable 4 cycles after issue, readers of those lanes
     stall; ACC bypassed; MAC / clip flags seen by FMAND / FCAND & co. are those of the newest FMAC / CLIP issued at
     least 4 cycles earlier; Q 7 cycles after DIV/SQRT, 13 after RSQRT, upper Q reads not interlocked, WAITQ and a
     second FDIV op wait; upper and lower read their operands before either writes; I is read before the LOI of the
     same instruction; branches and the E bit have one delay slot). The state of that pipeline is part of a node's
     identity, so an instruction reached with different timing becomes two nodes and every flag / Q read in the
     output names its producer statically. Data values never influence timing (only branch outcomes, which fork).
  2. Arithmetic (the EE runtime's VU0 model = PCSX2's interpreter with clamping): operands with exponent 0 -> +-0,
     exponent 255 -> +-FLT_MAX; IEEE single with the runtime's FPU in round-toward-zero + flush-to-zero; products
     rounded before MADD/MSUB/OPMSUB accumulate; DIV/RSQRT by +-0 -> +-FLT_MAX (sign of s ^ t; RSQRT 0/0 -> signed 0);
     SQRT of |t|; CLIP compares raw bit patterns; MAC = Z/S of the dest lanes (OPMULA/OPMSUB keep the w bits).
     A dataflow pass knows which lanes hold values computed by the program (always finite and normal or zero) and
     clamps only the others (caller's registers, raw copies).
  3. Output: one C function per entry with every VF/ACC/VI lane in a local (loaded at the start, stored at each exit
     only where the paths to that exit may have written it), the flag / Q producers as locals; a dispatcher
     `int SYM(R5900Ctx *c, uint32_t addr)` (byte address of the entry, as VCALLMS passes it; returns 0 when the program
     ended, 1 for an unknown address, 2 when the runaway guard ended it) and
     `int SYM_is_code(const void *code, uint32_t nbytes)` (FNV-1a check of an uploaded copy).
  VU data memory: LQ/SQ/ILW/ISW and the I/D/R forms on the 4 KB at rt_vu0_mem (quadword index & 0xFF; loads into VF
  take the FMAC pipe as MOVE, the stepped / loaded VI registers the integer pipe). An address with bit 0x400 (VU0's
  window on VU1's registers) is rt_fatal("vu0 data address in the VU1 register window", byte pc, address).
  FTOI0/4/12/15: truncation toward zero, saturating (exponent-255 operands as +-FLT_MAX first); raw-bit results.
  Status flag: the sticky Z / S bits (ZS 0x40, SS 0x80) collect the Z / S of every flag-setting FMAC when it retires
  (as its MAC becomes visible), FSSET writes the sticky bits at issue; FSAND / FSOR / FSEQ read sticky Z/S and the
  visible MAC's Z / S (bits 0, 1); any other status bit (U, O, I, D and their sticky bits) is refused.
  VU1 (vu=1): data memory = the 16 KB at rt_vu1_mem (quadword & 0x3FF), XGKICK = rt_vu1_xgkick(c, quadword),
  XTOP / XITOP = rt_vu1_top / rt_vu1_itop (set by the embedding's VIF1; on VU0, XITOP = rt_vu0_itop, set by the
  embedding's VIF0); the register file is c->vu0 of the context
  the caller passes (the VU1 registers, a context of their own).
  MAX / MINI: the runtime's vu0_max / vu0_mini on the raw lanes (raw-bit results). R register: RINIT / RXOR / RGET /
  RNEXT on c->vu0.vi[20] (the runtime's vu0_rinit / vu0_rxor / vu0_rnext). A branch right after an integer op that
  writes one of its VI registers reads the new value, as PCSX2's microVU does (its VU interpreter reads the old one
  for conditional branches; the hardware's behaviour is not known here); JR / JALR targets are known from BAL / JALR
  links and from constants (IADDIU / ISUBIU / IADDI from VI00).
  EFU (VU1): ESADD ERSADD ELENG ERLENG ESUM ESQRT ERSQRT ERCPR into P (latencies of the VU manual; a second EFU op
  and WAITP wait for the one in flight; MFP reads the visible P), the arithmetic of PCSX2's VU interpreter
  (operands clamped, float). ESIN / EATAN* / EEXP are refused.
  FCSET writes the clip flag like a CLIP (visible 4 cycles later). JR / JALR through a VI with no value known at
  translation time (set before the call, or a return into code reached another way) ends the entry function after
  its delay slot: the registers and the visible flags / Q / P are stored as at an E-bit exit and the dispatcher
  continues at the VI's value; every possible target (each BAL / JALR return point writing that VI, each constant
  loaded into it) is translated as an entry of its own (pipeline drained there: results in flight at the jump count
  as retired - an approximation). The possible values (jr_candidates) also follow moves between VIs and spills to a
  fixed data-memory word (ISW ... ILW off VI00). A value without a translation is rt_fatal("vu jr target", 0, the
  instruction index) - with the runaway guard on (in a program that has such jumps), the program ends there instead
  (the registers as stored by the jump, TPC = that value) and the dispatcher returns 3, for the caller to log.
  Timing: a function whose timing expansion exceeds STATIC_NODES instances (timing="auto") is generated with the
  pipeline timed at run time instead (timing="dynamic"): one node per instruction; a cycle counter and the ready
  cycle of each VF lane the function writes give the stalls, 4-entry histories (issue cycle, value) give the
  visible MAC / clip, single pending slots give Q / P - the same model, decided while running, with linear code.
  Runaway guard (backedge_limit, default BACKEDGE_LIMIT; 0 = off): every retreating jump of the generated code (each
  cycle of the instance graph has one) and every JR hop of the dispatcher adds 1 to c->vu_backedges (set to 0 when the
  dispatcher starts); above the limit (MG_BACKEDGE_LIMIT, a -D can change it) the program ends there as at an E-bit
  (the registers stored, TPC = the jump's target, flags / Q / P as at the entry) and the dispatcher returns 2, so a
  program that would loop forever on unexpected data cannot hang its caller. c->vu_backedges after a call = its count.
  Dispatcher results: 0 ended, 1 entry not translated, 2 runaway, 3 JR / JALR to a value with no translation (guard on).
  Not supported (refused with a message, never guessed): a branch in a delay slot, D/T bits,
  programs whose expansion does not converge; XGKICK / XTOP on VU0 (VU0 has neither).
The output is code translated from the microcode it was generated from: generate it on the user's machine.
"""
import collections
import io
import os
from dataclasses import dataclass, field

from .micro_gen_isa import decode_program, text, XYZW

MEMOPS = ("LQ", "SQ", "ILW", "ISW", "LQI", "SQI", "LQD", "SQD", "ILWR", "ISWR")
FDIV_LAT = {"DIV": 7, "SQRT": 7, "RSQRT": 13}
EFU_LAT = {"ESADD": 11, "ERSADD": 18, "ELENG": 18, "ERLENG": 24, "ESUM": 12, "ESQRT": 12, "ERSQRT": 18,
           "ERCPR": 12}                           # P visible this many cycles after issue (VU user's manual)
MAX_NODES = 60000
STATIC_NODES = 4000                                  # timing="auto": above this, run-time timing
BACKEDGE_LIMIT = 1 << 16                             # runaway guard: backward jumps per program call (0 = no guard)
SHADOWS = os.environ.get("MG_SHADOWS", "1") != "0"     # locals: an operand clamp once per value (<lane>_c), not per use


class Unsupported(Exception):
    pass


# ---------------------------------------------------------------------------------------------- timing expansion
@dataclass(frozen=True)
class St:
    pc: int
    br: tuple = ()                 # (countdown, target)
    eb: int = 0                    # E-bit countdown
    fmac: tuple = ()               # entries (age, ((reg, mask), ...), MAC snapshot, own pc if a CLIP else -2, own pc,
                                   #          sets MAC)
    mac_vis: int = -1              # pc of the FMAC whose MAC flags are visible (-1 = the caller's)
    clip_vis: int = -1
    run_mac: int = -1              # newest FMAC executed / CLIP executed
    run_clip: int = -1
    fdiv: tuple = ()               # (age, latency, producer pc)
    efu: tuple = ()                # the same for the EFU (P)
    p_vis: int = -1
    p_run: int = -1
    q_vis: int = -1
    q_run: int = -1
    links: tuple = ()              # ((vi, value), ...) VI registers holding BAL links
    last_ialu: int = 0             # VI written by an integer op in the previous instruction


@dataclass
class Node:
    id: int
    st: St
    m: object                      # Micro
    mac_src: int = -1              # resolved flag / Q producers seen by this instance's readers
    clip_src: int = -1
    q_src: int = -1
    mac_prev: int = -1             # run_mac before this instruction (OPMULA/OPMSUB keep-w)
    key_mac: int = -1              # producer keys this instance writes (pc | slot << 16)
    key_clip: int = -1
    key_q: int = -1
    p_src: int = -1
    key_p: int = -1
    dyn_reg: int = 0               # JR / JALR to an unknown target: the VI (its value is kept in jrt_)
    dyn: bool = False              # this instance ends the function: continue at jrt_
    succ: list = field(default_factory=list)   # [(kind, node id or None)] kind: "next", "taken", "fall", "exit"
    retired: list = field(default_factory=list)  # flag-setting FMAC pcs whose results retire at this instance
    exit_st: St = None             # pipeline drained at an exit
    tpc: int = 0
    cond: str = ""                 # branch condition (C) for "taken"


def _pc(key):
    return key & 0xFFFF


def _slot(used, pc):
    """the producer key for a new instance of pc: the smallest slot no live reference to pc uses"""
    taken = {k >> 16 for k in used if k >= 0 and (k & 0xFFFF) == pc}
    s = 0
    while s in taken:
        s += 1
    return pc | (s << 16)


def pname(prefix, key):
    """C name of a producer's value: mac_045, mac_045_1 (slot 1), ..."""
    return "%s_%03x" % (prefix, key & 0xFFFF) + ("_%d" % (key >> 16) if key >> 16 else "")


def _age(fmac, d):
    return tuple((e[0] + d,) + e[1:] for e in fmac)


def jr_candidates(prog):
    """VI -> the values a JR / JALR through it may jump to: each BAL / JALR return point written into it, each constant
    loaded into it (IADDIU / IADDI / ISUBIU from VI00), and - flow-insensitively, to a fixed point - those values moved
    into it through another VI (IADD / IOR with VI00, IADDIU / IADDI / ISUBIU of 0) or spilled to and reloaded from a
    fixed data-memory word (ISW / ISWR to an address off VI00, ILW / ILWR of the same address and lane): a program that
    picks a routine by its set-up flags, stores the routine's address in data memory and jumps to it from its vertex loop
    (iaddiu vi12, vi00, 0x150 / isw.x vi12, 27(vi00) ... ilw.x vi07, 27(vi00) / jr vi07). Only values inside the
    program are kept."""
    vals = collections.defaultdict(set)
    moves = []                                            # (destination VI, source VI)
    stores, loads = [], []                                # (VI, (address, lane)) of ISW(R) / ILW(R) off VI00
    for m in prog:
        lo = m.lo
        if lo is None:
            continue
        nm = lo.name
        if nm in ("BAL", "JALR") and lo.it:
            vals[lo.it].add(m.index + 2)
        elif nm in ("IADDIU", "IADDI", "ISUBIU") and lo.it:
            if lo.is_ == 0:
                vals[lo.it].add((-lo.imm if nm == "ISUBIU" else lo.imm) & 0xFFFF)
            elif lo.imm == 0:
                moves.append((lo.it, lo.is_))
        elif nm in ("IADD", "IOR") and lo.id_ and (lo.is_ == 0 or lo.it == 0):
            moves.append((lo.id_, lo.is_ or lo.it))
        elif nm in ("ISW", "ISWR", "ILW", "ILWR") and lo.is_ == 0 and lo.it:
            addr = (lo.imm if nm in ("ISW", "ILW") else 0) & 0x3FF
            for lane in range(4):
                if lo.dest & (8 >> lane):
                    (stores if nm in ("ISW", "ISWR") else loads).append((lo.it, (addr, lane)))
    mem = collections.defaultdict(set)
    changed = True
    while changed:
        changed = False
        for r, a in stores:
            if not vals[r] <= mem[a]:
                mem[a] |= vals[r]
                changed = True
        for r, a in loads:
            if not mem[a] <= vals[r]:
                vals[r] |= mem[a]
                changed = True
        for d, r in moves:
            if not vals[r] <= vals[d]:
                vals[d] |= vals[r]
                changed = True
    return {r: {t for t in v if 0 <= t < len(prog)} for r, v in vals.items() if r}


STATUS_OK = 0xC3                     # status bits modelled: Z, S, ZS, SS


class Expander:
    def __init__(self, prog, vu=0, dyn=False):
        self.p = prog
        self.vu = vu
        self.dyn = dyn                                    # run-time timing: no pipeline state in the nodes
        self.nodes = []
        self.key = {}
        self.dyn_targets = set()
        self.uses_status = any(m.lo is not None and m.lo.name in ("FSSET", "FSAND", "FSOR", "FSEQ") for m in prog)
        self.jr_regs = {m.lo.is_ for m in prog if m.lo is not None and m.lo.name in ("JR", "JALR")}
        self.jr_cands = jr_candidates(prog)               # VI -> possible JR targets (return points, constants)

    def node(self, st):
        n = self.key.get(st)
        if n is not None:
            return n
        if len(self.nodes) >= MAX_NODES:
            raise Unsupported("the timing expansion does not converge (more than %d instruction instances)" % MAX_NODES)
        if not 0 <= st.pc < len(self.p):
            raise Unsupported("execution leaves the microcode at 0x%03x" % st.pc)
        n = Node(len(self.nodes), st, self.p[st.pc])
        self.nodes.append(n)
        self.key[st] = n.id
        self.work.append(n.id)
        return n.id

    def expand(self, entry):
        self.work = []
        root = self.node(St(pc=entry))
        while self.work:
            self.step(self.nodes[self.work.pop()])
        return root

    @staticmethod
    def _stall(fmac, reads):
        need = 0
        for reg, mask in reads:
            if reg == 0 or not mask:
                continue
            for a, ws, *_ in fmac:
                if a >= 4:
                    continue
                for r, m in ws:
                    if r == reg and m & mask:
                        need = max(need, 4 - a)
        return need

    def step(self, n):
        s, m = n.st, n.m
        if m.unknown:
            raise Unsupported("0x%03x: unknown instruction (%s)" % (m.index, ", ".join(m.unknown)))
        if m.dbit or m.tbit:
            raise Unsupported("0x%03x: D/T bit (debug break) not supported" % m.index)
        u, lo = m.up, m.lo
        lname = lo.name if lo is not None else "LOI"
        if (lname.startswith("E") and lname not in EFU_LAT) or \
                (self.vu == 0 and lname in ("XTOP", "XGKICK")):
            raise Unsupported("0x%03x: %s not supported%s" % (m.index, lname, " on VU0" if lname[0] == "X" else ""))
        if lname in ("FSAND", "FSOR", "FSEQ") and lo.imm & ~STATUS_OK & 0xFFF:
            raise Unsupported("0x%03x: %s 0x%x reads status bits that are not modelled (U/O/I/D)" % (
                m.index, lname, lo.imm))
        if s.br and s.br[0] == 1 and lo is not None and lo.is_branch:
            raise Unsupported("0x%03x: branch in a branch delay slot" % m.index)
        # 1. a new cycle; stalls
        fmac, fdiv = _age(s.fmac, 1), ((s.fdiv[0] + 1,) + s.fdiv[1:]) if s.fdiv else ()
        efu = ((s.efu[0] + 1,) + s.efu[1:]) if s.efu else ()
        up_fmac = u.base != "NOP"
        reads = list(u.vf_reads()) if up_fmac else []
        lo_pipe = None
        if lo is not None:
            if lname in ("MOVE", "MR32", "MFIR", "LQ", "LQI", "LQD", "RGET", "RNEXT", "MFP", "FMAND", "FMOR", "FMEQ",
                         "FCAND", "FCOR", "FCEQ", "FCGET", "FCSET"):
                lo_pipe = "fmac"                          # loads into VF: the FMAC pipe, as MOVE
                if lname in ("MOVE", "MR32", "MFIR", "LQ", "LQI", "LQD", "RGET", "RNEXT", "MFP") and lo.ft == 0:
                    lo_pipe = None
            elif lname in FDIV_LAT or lname == "WAITQ":
                lo_pipe = "fdiv"
            elif lname in EFU_LAT or lname == "WAITP":
                lo_pipe = "efu"
            reads += lo.vf_reads() if lo_pipe in ("fmac", "fdiv", "efu") or lname in ("MTIR", "SQ", "SQI", "SQD", "RINIT",
                                                                                 "RXOR") else []
        d = self._stall(fmac, reads)
        if lo_pipe == "fdiv" and fdiv and fdiv[0] + d < fdiv[1]:
            d = fdiv[1] - fdiv[0]
        if lo_pipe == "efu" and efu and efu[0] + d < efu[1]:
            d = efu[1] - efu[0]
        if d:
            fmac = _age(fmac, d)
            fdiv = ((fdiv[0] + d,) + fdiv[1:]) if fdiv else ()
            efu = ((efu[0] + d,) + efu[1:]) if efu else ()
        # 2. retire
        mac_vis, clip_vis, q_vis = s.mac_vis, s.clip_vis, s.q_vis
        keep = []
        n.retired = []
        for e in fmac:
            if e[0] >= 4:
                mac_vis = e[2]
                if e[3] != -2:
                    clip_vis = e[3]
                if e[5]:
                    n.retired.append(e[4])                # its Z / S reach the sticky status bits now
            else:
                keep.append(e)

        fmac = tuple(keep)
        if fdiv and fdiv[0] >= fdiv[1]:
            q_vis, fdiv = fdiv[2], ()
        p_vis, p_run = s.p_vis, s.p_run
        if efu and efu[0] >= efu[1]:
            p_vis, efu = efu[2], ()
        n.mac_src, n.clip_src, n.q_src, n.p_src = mac_vis, clip_vis, q_vis, p_vis
        n.mac_prev = s.run_mac
        # 3. execute (static effects)
        run_mac, run_clip, q_run = s.run_mac, s.run_clip, s.q_run
        # a new producer instance takes a slot that no live reference (visible, newest, in flight, snapshots) uses:
        # readers name (pc, slot), so pipelined loops whose newer instance is in flight stay unambiguous
        if u.sets_mac():
            n.key_mac = _slot({mac_vis, run_mac} | {e[2] for e in fmac} | {e[4] for e in fmac}, m.index)
            run_mac = n.key_mac
        if u.base == "CLIP" or lname == "FCSET":
            if u.base == "CLIP" and lname == "FCSET":
                raise Unsupported("0x%03x: CLIP and FCSET in one instruction" % m.index)
            n.key_clip = _slot({clip_vis, run_clip} | {e[3] for e in fmac}, m.index)
            run_clip = n.key_clip
        links = dict(s.links)
        last_ialu = 0
        vi_written = None
        if lo is not None:
            if lname in ("IADD", "ISUB", "IADDI", "IAND", "IOR"):
                vi_written = lo.id_ if lname != "IADDI" else lo.it
            elif lname in ("IADDIU", "ISUBIU"):
                vi_written = lo.it
            elif lname in ("FMAND", "FMOR"):
                vi_written = lo.it
            elif lname in ("FMEQ", "FCAND", "FCOR", "FCEQ"):
                vi_written = 1
            elif lname == "FCGET" or lname == "MTIR":
                vi_written = lo.it
            elif lname in ("BAL", "JALR"):
                vi_written = lo.it
            elif lname in ("ILW", "ILWR"):
                vi_written = lo.it
            elif lname in ("LQI", "LQD"):                 # the address register steps
                vi_written = lo.is_
            elif lname in ("SQI", "SQD"):
                vi_written = lo.it
            elif lname in ("XTOP", "XITOP", "FSAND", "FSOR"):
                vi_written = lo.it
            elif lname == "FSEQ":
                vi_written = 1
            if lname in ("IADD", "ISUB", "IADDI", "IAND", "IOR", "IADDIU", "ISUBIU", "MTIR", "ILW", "ILWR", "LQI", "LQD",
                         "SQI", "SQD") and vi_written:
                last_ialu = vi_written
            if vi_written:
                links.pop(vi_written, None)
                if lname in ("IADDIU", "ISUBIU", "IADDI") and lo.is_ == 0 and vi_written in self.jr_regs:
                    links[vi_written] = (lo.imm if lname != "ISUBIU" else -lo.imm) & 0xFFFF
            if lname in ("IBEQ", "IBNE", "IBLTZ", "IBGTZ", "IBLEZ", "IBGEZ", "JR", "JALR"):
                srcs = [lo.is_] + ([lo.it] if lname in ("IBEQ", "IBNE") else [])
                pass                                      # a VI written right before: the new value (microVU)
        if lo_pipe == "fdiv" and lname != "WAITQ":
            n.key_q = _slot({q_vis, q_run} | ({fdiv[2]} if fdiv else set()), m.index)
            fdiv = (0, FDIV_LAT[lname], n.key_q)
            q_run = n.key_q
        if lo_pipe == "efu" and lname != "WAITP":
            n.key_p = _slot({p_vis, p_run} | ({efu[2]} if efu else set()), m.index)
            efu = (0, EFU_LAT[lname], n.key_p)
            p_run = n.key_p
        if up_fmac or lo_pipe == "fmac":
            ws = []
            w = u.vf_write() if up_fmac else None
            if w and w[0]:
                ws.append(w)
            if lo_pipe == "fmac":
                w2 = lo.vf_write()
                if w2 and w2[0]:
                    if w and w[0] == w2[0]:
                        raise Unsupported("0x%03x: upper and lower write vf%02d" % (m.index, w2[0]))
                    ws.append(w2)
            fmac = fmac + ((0, tuple(ws), run_mac, n.key_clip if (u.base == "CLIP" or lname == "FCSET") else -2,
                            n.key_mac if u.sets_mac() else m.index, u.sets_mac()),)
        # 4. control flow
        br = s.br
        eb = s.eb
        if m.ebit:
            eb = 2
        succ_states = []
        if lo is not None and lo.is_branch:
            tgt = None
            if lname in ("B", "BAL"):
                tgt = m.index + 1 + lo.imm
            elif lname in ("JR", "JALR"):
                known = dict(s.links)
                if lo.is_ in known:
                    tgt = known[lo.is_]
                else:
                    cands = sorted(self.jr_cands.get(lo.is_, ()))
                    if not cands:
                        raise Unsupported("0x%03x: %s through vi%02d with no known value" % (m.index, lname, lo.is_))
                    self.dyn_targets |= set(cands)
                    n.dyn_reg = lo.is_
                    tgt = "DYN"
            if lname in ("BAL", "JALR") and lo.it:
                links[lo.it] = m.index + 2
            if tgt is not None:
                succ_states.append(("next", (2, tgt)))
            else:
                t = m.index + 1 + lo.imm
                succ_states.append(("taken", (2, t)))
                succ_states.append(("fall", ()))
        else:
            succ_states.append(("next", None))
        base = dict(fmac=fmac, mac_vis=mac_vis, clip_vis=clip_vis, run_mac=run_mac, run_clip=run_clip, fdiv=fdiv,
                    q_vis=q_vis, q_run=q_run, efu=efu, p_vis=p_vis, p_run=p_run, links=tuple(sorted(links.items())), last_ialu=last_ialu)
        for kind, newbr in succ_states:
            b = br if newbr is None else (newbr if newbr else br)
            npc = m.index + 1
            if b:
                cnt, t = b
                cnt -= 1
                if cnt == 0:
                    npc, b = t, ()
                else:
                    b = (cnt, t)
            if npc == "DYN":                              # the delay slot done: back to the dispatcher
                n.exit_st = St(pc=0, **base)
                n.tpc = -1
                n.dyn = True
                n.succ.append((kind, None))
                continue
            e2 = eb
            if e2:
                e2 -= 1
                if e2 == 0:                                       # the E-bit delay slot was this instruction
                    n.exit_st = St(pc=npc, **base)
                    n.tpc = npc
                    n.succ.append((kind, None))
                    continue
            if self.dyn:
                base = dict(base, fmac=(), fdiv=(), efu=(), mac_vis=-1, clip_vis=-1, run_mac=-1, run_clip=-1,
                            q_vis=-1, q_run=-1, p_vis=-1, p_run=-1)
            n.succ.append((kind, self.node(St(pc=npc, br=b, eb=e2, **base))))


# ---------------------------------------------------------------------------------------------- dataflow
def _lanes(mask):
    return [i for i in range(4) if mask & (8 >> i)]


def _defs(m):
    """VF lanes / ACC lanes / VI regs / other state an instruction writes: set of keys"""
    out = set()
    u, lo = m.up, m.lo
    w = u.vf_write() if u.base != "NOP" else None
    if w and w[0]:
        out |= {("vf", w[0], i) for i in _lanes(w[1])}
    if u.writes_acc():
        out |= {("acc", 0, i) for i in _lanes(u.dest if u.base != "OPMULA" else 0xE)}
    if lo is not None:
        w2 = lo.vf_write()
        if w2 and w2[0]:
            out |= {("vf", w2[0], i) for i in _lanes(w2[1])}
        nm = lo.name
        vi = None
        if nm in ("IADD", "ISUB", "IAND", "IOR"):
            vi = lo.id_
        elif nm in ("IADDI", "IADDIU", "ISUBIU", "FMAND", "FMOR", "FCGET", "MTIR", "BAL", "JALR"):
            vi = lo.it
        elif nm in ("FMEQ", "FCAND", "FCOR", "FCEQ"):
            vi = 1
        elif nm in ("ILW", "ILWR", "SQI", "SQD", "XTOP", "XITOP", "FSAND", "FSOR"):
            vi = lo.it
        elif nm in ("LQI", "LQD"):
            vi = lo.is_
        elif nm == "FSEQ":
            vi = 1
        if vi:
            out.add(("vi", vi, 0))
        if nm in ("SQ", "SQI", "SQD", "ISW", "ISWR"):
            out.add(("mem", 0, 0))
    if m.ibit:
        out.add(("I", 0, 0))
    if u.base == "CLIP" or (lo is not None and lo.name == "FCSET"):
        out.add(("clip", 0, 0))
    return out


def _clean_out(m, inset, raw_out=None):
    """must-be-clean set after the instruction: keys ("vf", r, lane) / ("acc", 0, lane) holding program results
    (raw_out: a set that receives the lanes written with bits not computed here)"""
    s = set(inset)
    u, lo = m.up, m.lo
    produced, raw = set(), {}
    if u.base in ("ADD", "SUB", "MUL", "MADD", "MSUB", "ITOF"):
        dst = ("acc", 0) if u.acc_dst else ("vf", u.ft if u.base == "ITOF" else u.fd)
        produced |= {dst + (i,) for i in _lanes(u.dest)}
    elif u.base == "OPMULA":
        produced |= {("acc", 0, i) for i in range(3)}
    elif u.base == "OPMSUB":
        produced |= {("vf", u.fd, i) for i in range(3)}
    elif u.base == "ABS":
        for i in _lanes(u.dest):
            raw[("vf", u.ft, i)] = ("vf", u.fs, i)
    elif u.base == "FTOI":
        for i in _lanes(u.dest):
            raw[("vf", u.ft, i)] = None                   # integer bits
    elif u.base in ("MAX", "MINI") and not u.acc_dst:
        for i in _lanes(u.dest):
            raw[("vf", u.fd, i)] = None                   # raw-bit comparison results
    if lo is not None and lo.name in ("MOVE", "MR32") and lo.ft:
        for i in _lanes(lo.dest):
            raw[("vf", lo.ft, i)] = ("vf", lo.fs, i if lo.name == "MOVE" else (i + 1) & 3)
    if lo is not None and lo.name in ("MFIR", "LQ", "LQI", "LQD", "RGET", "RNEXT", "MFP") and lo.ft:
        for i in _lanes(lo.dest):
            raw[("vf", lo.ft, i)] = None                  # integers / memory bits: not known to be clean
    new = set(s)
    if raw_out is not None:
        raw_out |= set(raw)
    for k, src in raw.items():                    # raw copies: clean iff the source lane is clean (VF00 is)
        if src is not None and (src[1] == 0 or src in s):
            new.add(k)
        else:
            new.discard(k)
    for k in produced:
        if k[0] == "vf" and k[1] == 0:
            continue
        new.add(k)
    return new


def dataflow(nodes, root):
    """per node: clean-in (must), written-in (may)"""
    preds = {n.id: [] for n in nodes}
    order = []
    seen = set()
    stack = [(root, 0)]
    while stack:                                   # reverse post-order
        v, i = stack.pop()
        if i == 0:
            if v in seen:
                continue
            seen.add(v)
        succ = [t for _, t in nodes[v].succ if t is not None]
        if i < len(succ):
            stack.append((v, i + 1))
            stack.append((succ[i], 0))
        else:
            order.append(v)
    order.reverse()
    for v in order:
        for _, t in nodes[v].succ:
            if t is not None:
                preds[t].append(v)
    ALL = None
    cin = {v: ALL for v in order}
    win = {v: set() for v in order}
    cin[root] = set()
    changed = True
    while changed:
        changed = False
        for v in order:
            if v != root:
                ps = [p for p in preds[v] if cin[p] is not None]
                c = None
                for p in ps:
                    o = _clean_out(nodes[p].m, cin[p])
                    c = set(o) if c is None else c & o
                w = set()
                for p in preds[v]:
                    w |= win[p] | _defs(nodes[p].m)
                if c != cin[v] or w != win[v]:
                    cin[v], win[v] = c, w
                    changed = True
    return order, cin, win


def _shadow_writes(m, cin):
    """the lanes an instruction leaves not clean from a raw write: each gets its clamped copy after it"""
    raw = set()
    out = _clean_out(m, cin, raw)
    return sorted(k for k in raw if k not in out and not (k[0] == "vf" and k[1] == 0))


def shadow_flow(nodes, order, root, cin, entry):
    """per node: the lanes whose clamped copy (<lane>_c = CLF(<lane>)) is current at its start (must). A copy is
    made at the entry (`entry`) and after each raw write that leaves a lane not clean; any other write ends it."""
    preds = {v: [] for v in order}
    for v in order:
        for _, t in nodes[v].succ:
            if t is not None and t in preds:
                preds[t].append(v)

    def out_of(v, sin):
        m = nodes[v].m
        o = set(sin) - _defs(m)
        o |= set(_shadow_writes(m, cin[v]))
        return o
    sh = {v: None for v in order}
    sh[root] = set(entry)
    changed = True
    while changed:
        changed = False
        for v in order:
            c = set(entry) if v == root else None
            for p in preds[v]:
                if sh[p] is None:
                    continue
                o = out_of(p, sh[p])
                c = set(o) if c is None else c & o
            if c is not None and c != sh[v]:
                sh[v] = c
                changed = True
    return {v: (sh[v] or set()) for v in order}


# ---------------------------------------------------------------------------------------------- C emission
def _v(r, i):
    return "vf%d%s" % (r, XYZW[i])


class Emit:
    def __init__(self, prog, sym, code, mode="memory", vu=0, timing="static", backedge_limit=None):
        if mode not in ("memory", "locals"):
            raise ValueError("mode is 'memory' or 'locals'")
        self.backedge_limit = BACKEDGE_LIMIT if backedge_limit is None else int(backedge_limit)
        self.p = prog
        self.sym = sym
        self.code = code
        self.mode = mode
        self.vu = vu
        self.timing = timing

    def lane(self, key, clean):
        kind, r, i = key
        if kind == "vf":
            if r == 0:
                return "1.0f" if i == 3 else "0.0f"
            v = _v(r, i)
        else:
            v = "acc" + XYZW[i]
        if key in clean:
            return v
        if key in getattr(self, "shadow", ()):
            return v + "_c"
        return "CLF(%s)" % v

    def entry_fn(self, entry):
        global MAX_NODES
        self.dyn = self.timing == "dynamic"
        ex = None
        if not self.dyn:
            saved = MAX_NODES
            if self.timing == "auto":
                MAX_NODES = STATIC_NODES
            try:
                ex = Expander(self.p, self.vu)
                root = ex.expand(entry)
            except Unsupported as e:
                if self.timing != "auto" or "does not converge" not in str(e):
                    raise
                self.dyn = True
            finally:
                MAX_NODES = saved
        if self.dyn:
            ex = Expander(self.p, self.vu, dyn=True)
            root = ex.expand(entry)
        nodes = ex.nodes
        order, cin, win = dataflow(nodes, root)
        self.shadows = self.mode == "locals" and SHADOWS
        uses = set()
        for v in order:
            n = nodes[v]
            uses |= _defs(n.m)
            for r, mk in n.m.up.vf_reads() + (n.m.lo.vf_reads() if n.m.lo is not None else []):
                if r:
                    uses |= {("vf", r, i) for i in _lanes(mk)}
            if n.m.up.reads_acc():
                uses |= {("acc", 0, i) for i in range(4)}
            if n.m.lo is not None:
                lo = n.m.lo
                for r in (lo.is_, lo.it):
                    if r and lo.name in ("IADD", "ISUB", "IAND", "IOR", "IADDI", "IADDIU", "ISUBIU", "IBEQ", "IBNE",
                                         "IBLTZ", "IBGTZ", "IBLEZ", "IBGEZ", "JR", "JALR", "FMAND", "FMOR",
                                         "FMEQ", "MFIR", "XGKICK") + MEMOPS:
                        uses.add(("vi", r, 0))
        # producers referenced; for MAC also which bits (a lane's Z/S bits: x 0x88, y 0x44, z 0x22, w 0x11)
        mac_bits, clip_need, q_need, p_need = {}, set(), set(), set()
        for v in order:
            n = nodes[v]
            lo = n.m.lo
            if lo is not None and lo.name in ("FMAND", "FMOR", "FMEQ"):
                mac_bits[n.mac_src] = 0xFF
            if lo is not None and lo.name in ("FCAND", "FCOR", "FCEQ", "FCGET"):
                clip_need.add(n.clip_src)
            if n.m.up.src2 == "q" and n.m.up.base != "NOP":
                q_need.add(n.q_src)
            if lo is not None and lo.name == "MFP":
                p_need.add(n.p_src)
            if n.exit_st is not None:
                mac_bits[n.exit_st.run_mac] = 0xFF
                q_need.add(n.exit_st.q_run)
                p_need.add(n.exit_st.p_run)
        # status: sticky Z / S from every retiring flag-setting FMAC (and those still in flight at an exit)
        self.status = any(nodes[v].m.lo is not None and nodes[v].m.lo.name in ("FSSET", "FSAND", "FSOR", "FSEQ")
                          for v in order)
        if self.status:
            for v in order:
                n = nodes[v]
                for pc in n.retired:
                    mac_bits[pc] = 0xFF
                if n.m.lo is not None and n.m.lo.name in ("FSAND", "FSOR", "FSEQ"):
                    mac_bits[n.mac_src] = 0xFF
                if n.exit_st is not None:
                    for e in n.exit_st.fmac:
                        if e[5]:
                            mac_bits[e[4]] = 0xFF
        # OPMULA/OPMSUB keep the w bits of the previous MAC: that producer is needed for its w bits only
        changed = True
        while changed:
            changed = False
            for v in order:
                n = nodes[v]
                need = mac_bits.get(n.key_mac, 0)
                if need & 0x11 and n.m.up.base in ("OPMULA", "OPMSUB"):
                    old = mac_bits.get(n.mac_prev, 0)
                    if old | (need & 0x11) != old:
                        mac_bits[n.mac_prev] = old | (need & 0x11)
                        changed = True
        self.mac_bits = mac_bits
        mac_need = set(mac_bits)
        out = io.StringIO()
        w = out.write
        fn = "%s_e%03x" % (self.sym, entry)
        self.dyn_targets |= ex.dyn_targets
        w("static int %s(R5900Ctx *c)\n{\n" % fn)
        vfl = sorted(k for k in uses if k[0] == "vf")
        accl = sorted(k for k in uses if k[0] == "acc")
        vil = sorted(k for k in uses if k[0] == "vi")
        undef = []
        if self.mode == "locals":                      # the register file in locals: loaded here, stored at exits
            for k in vfl:
                w("    float %s = LDF(c->vu0.vf[%d].w[%d]);\n" % (_v(k[1], k[2]), k[1], k[2]))
            for k in accl:
                w("    float acc%s = LDF(c->vu0.acc.w[%d]);\n" % (XYZW[k[2]], k[2]))
            for k in vil:
                w("    u32 vi%d = c->vu0.vi[%d] & 0xFFFFu;\n" % (k[1], k[1]))
            w("    u32 ireg = c->vu0.vi[21];\n")
            if self.shadows:                           # operand clamps once per value, not per use
                for k in vfl:
                    w("    float %s_c = CLF(%s);\n" % (_v(k[1], k[2]), _v(k[1], k[2])))
                for k in accl:
                    w("    float acc%s_c = CLF(acc%s);\n" % (XYZW[k[2]], XYZW[k[2]]))
        else:                                          # the register file stays in memory (names = its fields)
            for k in vfl:
                undef.append(_v(k[1], k[2]))
                w("#define %s (*(mg_f32a *)(void *)&c->vu0.vf[%d].w[%d])\n" % (undef[-1], k[1], k[2]))
            for k in accl:
                undef.append("acc" + XYZW[k[2]])
                w("#define %s (*(mg_f32a *)(void *)&c->vu0.acc.w[%d])\n" % (undef[-1], k[2]))
            for k in vil:
                undef.append("vi%d" % k[1])
                w("#define %s (c->vu0.vi[%d])\n" % (undef[-1], k[1]))
            undef.append("ireg")
            w("#define ireg (c->vu0.vi[21])\n")
        self.undef = undef
        w("    int br_ = 0;\n    u32 jrt_ = 0;\n")
        helpers = ["ireg", "br_", "jrt_"]
        if -1 in mac_need:
            w("    const u32 mac_entry = c->vu0.vi[17];\n")
            helpers.append("mac_entry")
        if self.status:
            w("    u32 stky = c->vu0.vi[16] & 0xFC0u;\n")
            helpers.append("stky")
        if any(n.m.up.base == "CLIP" or (n.m.lo is not None and n.m.lo.name == "FCSET") for n in nodes) or clip_need:
            w("    u32 clip = c->vu0.vi[18];\n")
            helpers.append("clip")
        if -1 in clip_need:
            w("    const u32 clip_entry = c->vu0.vi[18];\n")
            helpers.append("clip_entry")
        if -1 in p_need:
            w("    const u32 p_entry = c->vu0.vi[23];\n")
            helpers.append("p_entry")
        for k in sorted(x for x in p_need if x >= 0):
            w("    float %s = 0.0f;\n" % pname("p", k))
            helpers.append(pname("p", k))
        if -1 in q_need:
            w("    const u32 q_entry = c->vu0.vi[22];\n")
            helpers.append("q_entry")
        for k in sorted(x for x in mac_need if x >= 0):
            w("    u32 %s = 0;\n" % pname("mac", k))
            helpers.append(pname("mac", k))
        for k in sorted(x for x in clip_need if x >= 0):
            w("    u32 %s = 0;\n" % pname("clip", k))
            helpers.append(pname("clip", k))
        for k in sorted(x for x in q_need if x >= 0):
            w("    float %s = 0.0f;\n" % pname("q", k))
            helpers.append(pname("q", k))
        if self.dyn:
            self.dyn_decl(nodes, order, w, helpers)
        w("    %s;\n" % "; ".join("(void)%s" % h for h in helpers))
        self.mac_need, self.clip_need, self.q_need, self.p_need = mac_need, clip_need, q_need, p_need

        # body: nodes in reverse post-order, fall-through where possible; labels only where something jumps
        body = []
        targets = set()
        shin = shadow_flow(nodes, order, root, cin, set(vfl) | set(accl)) if self.shadows else {}
        pos = {v: k for k, v in enumerate(order)}
        n_back = 0

        def go(t, k):
            """a jump to node t from the k-th node; a retreating one (every cycle has one) is counted (runaway guard)"""
            nonlocal n_back
            if self.backedge_limit and pos[t] <= k:
                n_back += 1
                return "{ MG_BACK(0x%xu); goto N%d; }" % (nodes[t].m.index, t)
            return "goto N%d;" % t
        for k, v in enumerate(order):
            n = nodes[v]
            b = io.StringIO()
            b.write("/* %s */\n" % text(n.m))
            self.shadow = shin.get(v, ())
            self.node(n, cin[v], b.write)
            self.shadow = ()
            if self.shadows:
                for key in _shadow_writes(n.m, cin[v]):
                    nm_ = _v(key[1], key[2]) if key[0] == "vf" else "acc" + XYZW[key[2]]
                    b.write("    %s_c = CLF(%s);\n" % (nm_, nm_))
            nxt = order[k + 1] if k + 1 < len(order) else None
            succ = n.succ
            if len(succ) == 1:
                kind, t = succ[0]
                if t is None:
                    self.exit(n, win[v] | _defs(n.m), b.write)
                elif t != nxt:
                    b.write("    %s\n" % go(t, k))
                    targets.add(t)
            else:
                (k1, t1), (k2, t2) = succ
                if t1 is None or t2 is None:
                    raise Unsupported("0x%03x: conditional branch at the end of the program" % n.m.index)
                b.write("    if (br_) %s\n" % go(t1, k))
                targets.add(t1)
                if t2 != nxt:
                    b.write("    %s\n" % go(t2, k))
                    targets.add(t2)
            body.append((v, b.getvalue()))
        for v, s in body:
            if v in targets:
                w("N%d:;" % v)
            w(s)
        if n_back:                                     # runaway: the program ends here, as at an E-bit exit
            w("runaway_:\n")
            written = set()
            for v in order:
                written |= _defs(nodes[v].m)
            self.store_regs(written, w)
            if self.dyn:
                w("    c->vu0.vi[18] = clipr;\n")
            w("    return -2;\n")
        w("}\n")
        for name in self.undef:
            w("#undef %s\n" % name)
        w("\n")
        return fn, out.getvalue(), len(order)

    # ---------------------------------------------------------------- run-time timing (self.dyn)
    def dyn_decl(self, nodes, order, w, helpers):
        """locals of the run-time pipeline: cycle, lane ready cycles, MAC / clip histories, Q / P pending"""
        prog = [nodes[v].m for v in order]
        self.dyn_lanes = set()
        for m in prog:
            for wr in ([m.up.vf_write()] if m.up.base != "NOP" else []) + ([m.lo.vf_write()] if m.lo is not None else []):
                if wr and wr[0]:
                    self.dyn_lanes |= {(wr[0], i) for i in _lanes(wr[1])}
        names = lambda m: m.lo.name if m.lo is not None else ""
        self.dyn_mac = any(names(m) in ("FMAND", "FMOR", "FMEQ", "FSAND", "FSOR", "FSEQ", "FSSET") for m in prog) or \
            any(m.up.base in ("OPMULA", "OPMSUB") for m in prog)
        self.dyn_mac = True                               # the MAC at the exit is exact too
        if self.status:
            raise Unsupported("run-time timing does not model the status flag")
        w("    u32 cyc = 0;\n")
        helpers.append("cyc")
        for r, i in sorted(self.dyn_lanes):
            w("    u32 rdy%d%s = 0;\n" % (r, XYZW[i]))
            helpers.append("rdy%d%s" % (r, XYZW[i]))
        w("    VuHist mh = {{0, 0, 0, 0}, {0, 0, 0, 0}, 0, c->vu0.vi[17]}, ch = {{0, 0, 0, 0}, {0, 0, 0, 0}, 0, c->vu0.vi[18]};\n")
        w("    u32 clipr = c->vu0.vi[18] & 0xFFFFFFu;\n")
        w("    float qcur = CLU(c->vu0.vi[22]), qval = 0.0f, pcur = CLU(c->vu0.vi[23]), pval = 0.0f;\n")
        w("    u32 qready = 0, qpend = 0, pready = 0, ppend = 0, qdone = 0, pdone = 0;\n")
        helpers += ["mh", "ch", "clipr", "qcur", "qval", "pcur", "pval", "qready", "qpend", "pready", "ppend", "qdone",
                    "pdone"]

    def dyn_pre(self, n, w):
        """issue: the cycle, stalls, the Q / P results that retire"""
        m, u, lo = n.m, n.m.up, n.m.lo
        nm = lo.name if lo is not None else "LOI"
        reads = list(u.vf_reads()) if u.base != "NOP" else []
        if lo is not None and (nm in ("MOVE", "MR32", "MFIR", "LQ", "LQI", "LQD", "RGET", "RNEXT", "MFP", "MTIR", "SQ",
                                      "SQI", "SQD", "RINIT", "RXOR") or nm in FDIV_LAT or nm in EFU_LAT):
            reads += lo.vf_reads()
        w("    cyc++;\n")
        for r, mk in reads:
            for i in _lanes(mk):
                if r and (r, i) in self.dyn_lanes:
                    w("    if (rdy%d%s > cyc) cyc = rdy%d%s;\n" % (r, XYZW[i], r, XYZW[i]))
        if nm in FDIV_LAT or nm == "WAITQ":
            w("    if (qpend && qready > cyc) cyc = qready;\n")
        if nm in EFU_LAT or nm == "WAITP":
            w("    if (ppend && pready > cyc) cyc = pready;\n")
        w("    if (qpend && qready <= cyc) { qcur = qval; qpend = 0; qdone = 1; }\n")
        w("    if (ppend && pready <= cyc) { pcur = pval; ppend = 0; pdone = 1; }\n")

    def dyn_post(self, n, tmp, w):
        """after the commit: the ready cycles of the written lanes, the MAC / clip pushed with the issue cycle"""
        m, u, lo = n.m, n.m.up, n.m.lo
        for wr in ([u.vf_write()] if u.base != "NOP" else []) + ([lo.vf_write()] if lo is not None else []):
            if wr and wr[0]:
                for i in _lanes(wr[1]):
                    w("    rdy%d%s = cyc + 4;\n" % (wr[0], XYZW[i]))
        if u.sets_mac():
            parts = ["macl(B(u%d), %d)" % (i, i) for _, _, _, i in tmp]
            if u.base in ("OPMULA", "OPMSUB"):
                parts.append("(vh_newest(&mh) & 0x1111u)")
            w("    vh_push(&mh, cyc, %s);\n" % (" | ".join(parts) or "0u"))
            if self.status:
                pass
        if u.base == "CLIP" or (lo is not None and lo.name == "FCSET"):
            w("    vh_push(&ch, cyc, clipr);\n")

    # one instruction instance
    def node(self, n, clean, w):
        m, u, lo = n.m, n.m.up, n.m.lo
        L = lambda key: self.lane(key, clean)
        tmp = []
        mac_parts = []
        dyn = getattr(self, "dyn", False)
        if dyn:
            self.dyn_pre(n, w)
        if self.status and n.retired:
            w("    stky |= %s;\n" % " | ".join("stsk(%s)" % pname("mac", k) for k in n.retired))
        # ---------------------------------------------------------------- upper: compute into temporaries
        if u.base in ("ADD", "SUB", "MUL", "MADD", "MSUB"):
            for i in _lanes(u.dest):
                a = L(("vf", u.fs, i))
                if u.src2 == "i":
                    b = "CLU(ireg)"
                elif u.src2 == "q":
                    b = "qcur" if dyn else (pname("q", n.q_src) if n.q_src >= 0 else "CLU(q_entry)")
                else:
                    b = L(("vf", u.ft, u.bc if u.bc >= 0 else i))
                if u.base == "ADD":
                    e = "%s + %s" % (a, b)
                elif u.base == "SUB":
                    e = "%s - %s" % (a, b)
                elif u.base == "MUL":
                    e = "%s * %s" % (a, b)
                else:
                    acc = L(("acc", 0, i))
                    e = "%s %s (%s * %s)" % (acc, "+" if u.base == "MADD" else "-", a, b)
                tmp.append(("u%d" % i, e, ("acc%s" % XYZW[i]) if u.acc_dst else (_v(u.fd, i) if u.fd else None), i))
        elif u.base in ("OPMULA", "OPMSUB"):
            rot = ((1, 2), (2, 0), (0, 1))
            for i in range(3):
                a = L(("vf", u.fs, rot[i][0]))
                b = L(("vf", u.ft, rot[i][1]))
                if u.base == "OPMULA":
                    tmp.append(("u%d" % i, "%s * %s" % (a, b), "acc%s" % XYZW[i], i))
                else:
                    tmp.append(("u%d" % i, "%s - (%s * %s)" % (L(("acc", 0, i)), a, b),
                                _v(u.fd, i) if u.fd else None, i))
        elif u.base == "ITOF":
            for i in _lanes(u.dest):
                src = ("vf", u.fs, i)
                x = "0u" if u.fs == 0 and i < 3 else ("0x3F800000u" if u.fs == 0 else "B(%s)" % _v(u.fs, i))
                e = "(float)(int32_t)%s" % x
                if u.shift:
                    e = "(%s * %s)" % (e, {4: "0.0625f", 12: "(1.0f / 4096.0f)", 15: "(1.0f / 32768.0f)"}[u.shift])
                tmp.append(("u%d" % i, e, _v(u.ft, i) if u.ft else None, i))
        elif u.base == "ABS":
            for i in _lanes(u.dest):
                x = ("B(%s)" % _v(u.fs, i)) if u.fs else ("0x3F800000u" if i == 3 else "0u")
                tmp.append(("u%d" % i, "U(%s & 0x7FFFFFFFu)" % x, _v(u.ft, i) if u.ft else None, i))
        elif u.base in ("MAX", "MINI"):
            fn = "vu0_max" if u.base == "MAX" else "vu0_mini"
            raw = lambda reg, i: ("B(%s)" % _v(reg, i)) if reg else ("0x3F800000u" if i == 3 else "0u")
            for i in _lanes(u.dest):
                b = "ireg" if u.src2 == "i" else raw(u.ft, u.bc if u.bc >= 0 else i)
                tmp.append(("u%d" % i, "U(%s(%s, %s))" % (fn, raw(u.fs, i), b), _v(u.fd, i) if u.fd else None, i))
        elif u.base == "FTOI":
            for i in _lanes(u.dest):
                x = ("B(%s)" % _v(u.fs, i)) if u.fs else ("0x3F800000u" if i == 3 else "0u")
                tmp.append(("u%d" % i, "U(ftoi(%s, %d))" % (x, u.shift), _v(u.ft, i) if u.ft else None, i))
        w("    {\n")
        for name, e, dst, i in tmp:
            w("        const float %s = %s;\n" % (name, e))
        if u.base == "CLIP":
            r = lambda reg, i: ("B(%s)" % _v(reg, i)) if reg else ("0x3F800000u" if i == 3 else "0u")
            w("        const u32 cj = clipj(%s, %s, %s, %s);\n" % (r(u.fs, 0), r(u.fs, 1), r(u.fs, 2), r(u.ft, 3)))
        # ---------------------------------------------------------------- lower (reads the old registers)
        post = []
        br = None
        if lo is not None:
            nm = lo.name
            vi = lambda r: "vi%d" % r if r else "0u"
            if nm in ("MOVE", "MR32") and lo.ft:
                for i in _lanes(lo.dest):
                    j = i if nm == "MOVE" else (i + 1) & 3
                    src = _v(lo.fs, j) if lo.fs else ("1.0f" if j == 3 else "0.0f")
                    w("        const float l%d = %s;\n" % (i, src))
                    post.append("%s = l%d;" % (_v(lo.ft, i), i))
            elif nm == "MFIR" and lo.ft:
                for i in _lanes(lo.dest):
                    post.append("%s = U((u32)(int32_t)(int16_t)%s);" % (_v(lo.ft, i), vi(lo.is_)))
            elif nm == "MTIR" and lo.it:
                x = ("B(%s)" % _v(lo.fs, lo.fsf)) if lo.fs else ("0x3F800000u" if lo.fsf == 3 else "0u")
                w("        vi%d = %s & 0xFFFFu;\n" % (lo.it, x))
            elif nm in ("IADD", "ISUB", "IAND", "IOR") and lo.id_:
                op = {"IADD": "+", "ISUB": "-", "IAND": "&", "IOR": "|"}[nm]
                w("        vi%d = (%s %s %s) & 0xFFFFu;\n" % (lo.id_, vi(lo.is_), op, vi(lo.it)))
            elif nm == "IADDI" and lo.it:
                w("        vi%d = (%s + %du) & 0xFFFFu;\n" % (lo.it, vi(lo.is_), lo.imm & 0xFFFF))
            elif nm in ("IADDIU", "ISUBIU") and lo.it:
                w("        vi%d = (%s %s %du) & 0xFFFFu;\n" % (lo.it, vi(lo.is_), "+" if nm == "IADDIU" else "-",
                                                         lo.imm))
            elif nm in ("FMAND", "FMOR", "FMEQ"):
                mac = "vh_vis(&mh, cyc)" if dyn else (pname("mac", n.mac_src) if n.mac_src >= 0 else "mac_entry")
                if nm == "FMAND" and lo.it:
                    w("        vi%d = %s & %s & 0xFFFFu;\n" % (lo.it, vi(lo.is_), mac))
                elif nm == "FMOR" and lo.it:
                    w("        vi%d = (%s | %s) & 0xFFFFu;\n" % (lo.it, vi(lo.is_), mac))
                elif nm == "FMEQ":
                    w("        vi1 = (%s & 0xFFFFu) == %s;\n" % (mac, vi(lo.is_)))
            elif nm in ("FCAND", "FCOR", "FCEQ", "FCGET"):
                cl = "vh_vis(&ch, cyc)" if dyn else (pname("clip", n.clip_src) if n.clip_src >= 0 else "clip_entry")
                if nm == "FCAND":
                    w("        vi1 = (%s & 0x%xu) != 0;\n" % (cl, lo.imm))
                elif nm == "FCOR":
                    w("        vi1 = ((%s | 0x%xu) & 0xFFFFFFu) == 0xFFFFFFu;\n" % (cl, lo.imm))
                elif nm == "FCEQ":
                    w("        vi1 = (%s & 0xFFFFFFu) == 0x%xu;\n" % (cl, lo.imm))
                elif lo.it:
                    w("        vi%d = %s & 0xFFFu;\n" % (lo.it, cl))
            elif nm in ("DIV", "SQRT", "RSQRT"):
                t = self.lane(("vf", lo.ft, lo.ftf), clean)
                if nm == "SQRT":
                    e = "fsqrtq(%s)" % t
                else:
                    s_ = self.lane(("vf", lo.fs, lo.fsf), clean)
                    e = "%s(%s, %s)" % ("fdivq" if nm == "DIV" else "frsqrt", s_, t)
                if dyn:
                    w("        qval = %s; qready = cyc + %du; qpend = 1;\n" % (e, FDIV_LAT[nm]))
                elif n.key_q in self.q_need:                  # computed only when a reader / an exit uses it
                    w("        const float qn = %s;\n" % e)
                    post.append("%s = qn;" % pname("q", n.key_q))
            elif nm in ("IBEQ", "IBNE", "IBLTZ", "IBGTZ", "IBLEZ", "IBGEZ"):
                a = "(int16_t)%s" % vi(lo.is_)
                br = {"IBEQ": "%s == %s" % (vi(lo.is_), vi(lo.it)), "IBNE": "%s != %s" % (vi(lo.is_), vi(lo.it)),
                      "IBLTZ": "%s < 0" % a, "IBGTZ": "%s > 0" % a, "IBLEZ": "%s <= 0" % a,
                      "IBGEZ": "%s >= 0" % a}[nm]
            elif nm in ("BAL", "JALR") and lo.it:
                post.append("vi%d = %du;" % (lo.it, m.index + 2))
            if nm in ("JR", "JALR") and n.dyn_reg:          # the target read with the jump (before the link write)
                w("        jrt_ = vi%d & 0xFFFFu;\n" % n.dyn_reg)
            elif nm in EFU_LAT:
                if dyn or n.key_p in self.p_need:
                    if nm in ("ESADD", "ERSADD", "ELENG", "ERLENG", "ESUM"):
                        ls = [self.lane(("vf", lo.fs, i), clean) for i in range(4 if nm == "ESUM" else 3)]
                        e = " + ".join(ls) if nm == "ESUM" else " + ".join("%s * %s" % (x, x) for x in ls)
                        e = {"ESADD": "(%s)", "ERSADD": "efu_rcp(%s)", "ELENG": "efu_sqrt(%s)",
                             "ERLENG": "efu_rsqrt(%s)", "ESUM": "(%s)"}[nm] % e
                    else:
                        x = self.lane(("vf", lo.fs, lo.fsf), clean)
                        e = {"ESQRT": "efu_sqrt(%s)", "ERSQRT": "efu_rsqrt(%s)", "ERCPR": "efu_rcp(%s)"}[nm] % x
                    if dyn:
                        w("        pval = %s; pready = cyc + %du; ppend = 1;\n" % (e, EFU_LAT[nm]))
                    else:
                        w("        const float pn = %s;\n" % e)
                        post.append("%s = pn;" % pname("p", n.key_p))
            elif nm == "MFP" and lo.ft:
                pv = "pcur" if dyn else (pname("p", n.p_src) if n.p_src >= 0 else "CLU(p_entry)")
                for i in _lanes(lo.dest):
                    post.append("%s = %s;" % (_v(lo.ft, i), pv))
            elif nm == "FCSET" and dyn:
                post.append("clipr = 0x%xu;" % (lo.imm & 0xFFFFFF))
            elif nm == "FCSET":
                post.append("clip = 0x%xu;" % (lo.imm & 0xFFFFFF))
                if n.key_clip in self.clip_need:
                    post.append("%s = clip;" % pname("clip", n.key_clip))
            elif nm in ("RINIT", "RXOR"):
                x = ("B(%s)" % _v(lo.fs, lo.fsf)) if lo.fs else ("0x3F800000u" if lo.fsf == 3 else "0u")
                w("        vu0_%s(c, %s);\n" % (nm.lower(), x))
            elif nm in ("RGET", "RNEXT"):
                w("        const u32 rn = %s;\n" % ("vu0_rnext(c)" if nm == "RNEXT" else "c->vu0.vi[20]"))
                if lo.ft:
                    for i in _lanes(lo.dest):
                        post.append("%s = U(rn);" % _v(lo.ft, i))
            elif nm == "XGKICK":                              # VU1: the GIF packet at VI[is] (synchronous here)
                w("        rt_vu1_xgkick(c, %s & 0x3FFu);\n" % vi(lo.is_))
            elif nm in ("XTOP", "XITOP") and lo.it:
                w("        vi%d = %s & 0x3FFu;\n" % (lo.it, "rt_vu1_top" if nm == "XTOP" else
                                            "rt_vu1_itop" if self.vu == 1 else "rt_vu0_itop"))
            elif nm == "FSSET":
                w("        stky = 0x%xu;\n" % (lo.imm & 0xFC0))
            elif nm in ("FSAND", "FSOR", "FSEQ"):
                mac = pname("mac", n.mac_src) if n.mac_src >= 0 else "mac_entry"
                st_ = "(stky | stzs(%s))" % mac
                if nm == "FSAND" and lo.it:
                    w("        vi%d = %s & 0x%xu;\n" % (lo.it, st_, lo.imm & 0xFFF))
                elif nm == "FSOR" and lo.it:
                    w("        vi%d = (%s | 0x%xu) & 0xFFFu;\n" % (lo.it, st_, lo.imm & 0xFFF))
                elif nm == "FSEQ":
                    w("        vi1 = (%s & 0xFFFu) == 0x%xu;\n" % (st_, lo.imm & 0xFFF))
            elif nm in MEMOPS:
                # VU0 data memory (rt_vu0_mem): quadword index (VI + imm) & 0xFF; loads / stores read the old registers
                if nm in ("LQ", "ILW", "ISW"):
                    a = "(%s + %du)" % (vi(lo.is_), lo.imm & 0xFFFF)
                elif nm == "SQ":
                    a = "(%s + %du)" % (vi(lo.it), lo.imm & 0xFFFF)
                elif nm in ("LQI", "ILWR", "ISWR"):
                    a = vi(lo.is_)
                elif nm == "LQD":
                    a = "(%s - 1u)" % vi(lo.is_)
                elif nm == "SQI":
                    a = vi(lo.it)
                else:                                     # SQD
                    a = "(%s - 1u)" % vi(lo.it)
                # VU0 quadword addresses with bit 0x400 reach VU1's registers (not modelled): stop, never wrap
                fatal = "rt_fatal(c, \"vu0 data address in the VU1 register window\", 0x%xu, " % (8 * m.index)
                base = lo.it if nm in ("SQ", "SQI", "SQD") else lo.is_
                if self.vu == 1:                          # VU1: 16 KB, the address wraps
                    w("        const u32 ma = %s & 0x3FFu;\n" % a)
                elif base == 0:                           # VI00: the address is known here
                    k = ((lo.imm if nm in ("LQ", "SQ", "ILW", "ISW") else 0) - (nm in ("LQD", "SQD"))) & 0xFFFF
                    if k & 0x400:
                        w("        %s0x%xu);\n" % (fatal, k))
                    w("        const u32 ma = 0x%xu;\n" % (k & 0xFF))
                else:
                    w("        const u32 ma0 = %s & 0xFFFFu;\n" % a)
                    w("        if (ma0 & 0x400u) %sma0);\n" % fatal)
                    w("        const u32 ma = ma0 & 0xFFu;\n")
                if nm in ("LQ", "LQI", "LQD") and lo.ft:
                    for i in _lanes(lo.dest):
                        post.append("%s = U(VML(ma, %d));" % (_v(lo.ft, i), i))
                elif nm in ("SQ", "SQI", "SQD"):
                    for i in _lanes(lo.dest):
                        x = ("B(%s)" % _v(lo.fs, i)) if lo.fs else ("0x3F800000u" if i == 3 else "0u")
                        w("        VMS(ma, %d, %s);\n" % (i, x))
                elif nm in ("ILW", "ILWR") and lo.it:
                    i = _lanes(lo.dest)[0] if lo.dest else 0
                    w("        vi%d = VML(ma, %d) & 0xFFFFu;\n" % (lo.it, i))
                elif nm in ("ISW", "ISWR"):
                    for i in _lanes(lo.dest):
                        w("        VMS(ma, %d, %s & 0xFFFFu);\n" % (i, vi(lo.it)))
                if nm in ("LQI", "LQD") and lo.is_:
                    w("        vi%d = (%s %s 1u) & 0xFFFFu;\n" % (lo.is_, vi(lo.is_), "+" if nm == "LQI" else "-"))
                elif nm in ("SQI", "SQD") and lo.it:
                    w("        vi%d = (%s %s 1u) & 0xFFFFu;\n" % (lo.it, vi(lo.it), "+" if nm == "SQI" else "-"))
        # ---------------------------------------------------------------- commit
        for name, e, dst, i in tmp:
            if dst:
                w("        %s = %s;\n" % (dst, name))
        for p in post:
            if p:
                w("        %s\n" % p)
        if u.base == "CLIP" and dyn:
            w("        clipr = ((clipr << 6) | cj) & 0xFFFFFFu;\n")
        elif u.base == "CLIP":
            w("        clip = ((clip << 6) | cj) & 0xFFFFFFu;\n")
            if n.key_clip in self.clip_need:
                w("        %s = clip;\n" % pname("clip", n.key_clip))
        if dyn:
            pass
        elif u.sets_mac() and n.key_mac in self.mac_need:
            need = self.mac_bits[n.key_mac]
            parts = ["macl(B(u%d), %d)" % (i, i) for _, _, _, i in tmp if (0x88 >> i) & need]
            if u.base in ("OPMULA", "OPMSUB") and need & 0x11:
                prev = pname("mac", n.mac_prev) if n.mac_prev >= 0 else "mac_entry"
                parts.append("(%s & 0x1111u)" % prev)
            w("        %s = %s;\n" % (pname("mac", n.key_mac), " | ".join(parts) or "0u"))
        if m.ibit:
            w("        ireg = 0x%08xu;\n" % m.lower)
        if br is not None:
            w("        br_ = %s;\n" % br)
        if dyn:
            self.dyn_post(n, tmp, w)
        w("    }\n")

    def store_regs(self, written, w):
        """the register file from the locals (locals mode) and the clip flag (static timing) - the runaway exit"""
        for kind, r, i in sorted(written):
            if self.mode != "locals" and kind in ("vf", "acc", "vi", "I"):
                continue                               # already in the register file
            if kind == "vf" and r:
                w("    STF(c->vu0.vf[%d].w[%d], %s);\n" % (r, i, _v(r, i)))
            elif kind == "acc":
                w("    STF(c->vu0.acc.w[%d], acc%s);\n" % (i, XYZW[i]))
            elif kind == "vi" and r:
                w("    c->vu0.vi[%d] = vi%d;\n" % (r, r))
            elif kind == "I":
                w("    c->vu0.vi[21] = ireg;\n")
            elif kind == "clip" and not self.dyn:
                w("    c->vu0.vi[18] = clip;\n")

    def exit(self, n, written, w):
        st = n.exit_st
        if getattr(self, "dyn", False):                   # drain: the pending Q / P, the newest MAC / clip
            w("    if (qpend) { qcur = qval; qdone = 1; }\n    if (ppend) { pcur = pval; pdone = 1; }\n")
            w("    if (qdone) c->vu0.vi[22] = B(qcur);\n    if (pdone) c->vu0.vi[23] = B(pcur);\n")
            w("    c->vu0.vi[17] = vh_newest(&mh);\n    c->vu0.vi[18] = clipr;\n")
            for kind, r, i in sorted(written):
                if self.mode != "locals":
                    break                                  # the register file is already in the context
                if kind == "vf" and r:
                    w("    STF(c->vu0.vf[%d].w[%d], %s);\n" % (r, i, _v(r, i)))
                elif kind == "acc":
                    w("    STF(c->vu0.acc.w[%d], acc%s);\n" % (i, XYZW[i]))
                elif kind == "vi" and r:
                    w("    c->vu0.vi[%d] = vi%d;\n" % (r, r))
                elif kind == "I":
                    w("    c->vu0.vi[21] = ireg;\n")
            if n.dyn:
                w("    c->vu0.vi[26] = jrt_;\n    return (int)jrt_;\n")
            else:
                w("    c->vu0.vi[26] = 0x%xu;\n    return -1;\n" % n.tpc)
            return
        for kind, r, i in sorted(written):
            if self.mode != "locals" and kind in ("vf", "acc", "vi", "I"):
                continue                               # already in the register file
            if kind == "vf" and r:
                w("    STF(c->vu0.vf[%d].w[%d], %s);\n" % (r, i, _v(r, i)))
            elif kind == "acc":
                w("    STF(c->vu0.acc.w[%d], acc%s);\n" % (i, XYZW[i]))
            elif kind == "vi" and r:
                w("    c->vu0.vi[%d] = vi%d;\n" % (r, r))
            elif kind == "I":
                w("    c->vu0.vi[21] = ireg;\n")
            elif kind == "clip":
                w("    c->vu0.vi[18] = clip;\n")
        if st.run_mac >= 0:
            w("    c->vu0.vi[17] = %s;\n" % pname("mac", st.run_mac))
        if st.q_run >= 0:
            w("    c->vu0.vi[22] = B(%s);\n" % pname("q", st.q_run))
        if st.p_run >= 0:
            w("    c->vu0.vi[23] = B(%s);\n" % pname("p", st.p_run))
        if self.status:                                   # the pipeline drains: in-flight FMACs reach the flags
            late = [e[4] for e in st.fmac if e[5]]
            last = late[-1] if late else st.mac_vis
            mac = pname("mac", last) if last >= 0 else "mac_entry"
            w("    c->vu0.vi[16] = (stky%s) | stzs(%s);\n" % ("".join(" | stsk(%s)" % pname("mac", p) for p in late),
                                                         mac))
        if n.dyn:
            w("    c->vu0.vi[26] = jrt_;\n    return (int)jrt_;\n")
        else:
            w("    c->vu0.vi[26] = 0x%xu;\n    return -1;\n" % n.tpc)

    def file(self, entries):
        out = io.StringIO()
        w = out.write
        h = 0xCBF29CE484222325
        for b in self.code:
            h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
        w("/* %s.c - GENERATED by ps2rc.vu.micro_gen (VU0 microcode translator) from %d bytes of VU0 microcode\n"
          " * (FNV-1a 64 %016x). It contains code translated from that microcode: it is made on the user's machine\n"
          " * from the user's own copy and must not be distributed. Do not edit - regenerate.\n"
          " * Needs the EE runtime's FPU mode (round toward zero + flush-to-zero) and -ffp-contract=off. */\n"
          % (self.sym, len(self.code), h))
        w("#include <string.h>\n#include \"r5900_rt.h\"\n\n")
        w(PRELUDE.replace("rt_vu0_mem", "rt_vu0_mem" if self.vu == 0 else "rt_vu1_mem"))
        if self.backedge_limit:
            w(GUARD % self.backedge_limit)
        fns = []
        stats = []
        self.dyn_targets = set()
        todo, done = list(entries), set()
        while todo:                                       # the entries + every dynamic jump target
            e = todo.pop(0)
            if e in done:
                continue
            done.add(e)
            name, src, n = self.entry_fn(e)
            fns.append((e, name))
            if e in entries:
                stats.append((e, n))
            w(src)
            todo += sorted(self.dyn_targets - done)
        w("int %s(R5900Ctx *c, uint32_t addr)\n{\n    int pc = (int)(addr >> 3), r;\n" % self.sym)
        if self.backedge_limit:                           # the hops count as back-edges (a loop through JR)
            w("    c->vu_backedges = 0;\n    for (int hop = 0; ; hop++) {\n        switch (pc) {\n")
        else:
            w("    for (int hop = 0; hop < 65536; hop++) {\n        switch (pc) {\n")
        for e, name in sorted(fns):
            w("        case 0x%x: r = %s(c); break;\n" % (e, name))
        w("        default:\n            if (!hop) return 1;\n")
        if self.backedge_limit and self.dyn_targets:      # guarded: a target with no translation ends the program
            w("            c->vu0.vi[26] = (uint32_t)pc;\n            return 3;\n        }\n")
        else:
            w("            rt_fatal(c, \"vu jr target\", 0, (uint32_t)pc);\n            return 0;\n        }\n")
        if self.backedge_limit:
            w("        if (r == -2) return 2;\n        if (r < 0) return 0;\n        pc = r;\n")
            w("        if (++c->vu_backedges > MG_BACKEDGE_LIMIT) { c->vu0.vi[26] = (uint32_t)pc; return 2; }\n"
              "    }\n}\n\n")
        else:
            w("        if (r < 0) return 0;\n        pc = r;\n    }\n    return 0;\n}\n\n")
        w("int %s_is_code(const void *code, uint32_t nbytes)\n{\n" % self.sym)
        w("    const unsigned char *p = (const unsigned char *)code;\n    uint64_t h = 0xCBF29CE484222325ull;\n")
        w("    if (nbytes != %du) return 0;\n" % len(self.code))
        w("    for (uint32_t k = 0; k < nbytes; k++) h = (h ^ p[k]) * 0x100000001B3ull;\n")
        w("    return h == 0x%016xull;\n}\n" % h)
        return out.getvalue(), stats


PRELUDE = r"""typedef uint32_t u32;
typedef float mg_f32a __attribute__((may_alias));
#define MG_INLINE static inline __attribute__((always_inline))
MG_INLINE float U(u32 x) { float f; memcpy(&f, &x, 4); return f; }
MG_INLINE u32 B(float f) { u32 u; memcpy(&u, &f, 4); return u; }
MG_INLINE u32 VML(u32 qw, int lane) { u32 v; memcpy(&v, rt_vu0_mem + (qw << 4) + 4 * lane, 4); return v; }
MG_INLINE void VMS(u32 qw, int lane, u32 v) { memcpy(rt_vu0_mem + (qw << 4) + 4 * lane, &v, 4); }
MG_INLINE float LDF(u32 x) { return U(x); }
#define STF(dst, f) ((dst) = B(f))
MG_INLINE float CLF(float x) { return U(vu0_clamp(B(x))); }      /* operand clamp of a value not computed here */
MG_INLINE float CLU(u32 x) { return U(vu0_clamp(x)); }           /* the same for a raw register (I, the caller's Q) */
MG_INLINE float fdivq(float s, float t)
{
    if ((B(t) & 0x7FFFFFFFu) == 0) return U(((B(s) ^ B(t)) & 0x80000000u) | 0x7F7FFFFFu);
    return s / t;
}
MG_INLINE float fsqrtq(float t) { return __builtin_sqrtf(U(B(t) & 0x7FFFFFFFu)); }
MG_INLINE float frsqrt(float s, float t)
{
    if ((B(t) & 0x7FFFFFFFu) == 0)
        return U((B(s) & 0x7FFFFFFFu) ? (((B(s) ^ B(t)) & 0x80000000u) | 0x7F7FFFFFu) : ((B(s) ^ B(t)) & 0x80000000u));
    return s / fsqrtq(t);
}
MG_INLINE u32 clipj(u32 x, u32 y, u32 z, u32 w)
{
    u32 a = (w & 0x7F800000u) ? (w & 0x7FFFFFFFu) : 0x007FFFFFu, r = 0;
    if ((x & 0x7FFFFFFFu) > a) r |= (x >> 31) ? 2u : 1u;
    if ((y & 0x7FFFFFFFu) > a) r |= (y >> 31) ? 8u : 4u;
    if ((z & 0x7FFFFFFFu) > a) r |= (z >> 31) ? 32u : 16u;
    return r;
}
MG_INLINE u32 ftoi(u32 x, int shift)          /* toward zero, saturating; exponent 255 = +-FLT_MAX */
{
    if ((x & 0x7F800000u) == 0x7F800000u) x = (x & 0x80000000u) | 0x7F7FFFFFu;
    float f = U(x) * (shift == 0 ? 1.0f : shift == 4 ? 16.0f : shift == 12 ? 4096.0f : 32768.0f);
    const u32 b = B(f);                       /* |f| >= 2^31 by its bits: no float compare (a VMRS on ARM) */
    if ((b & 0x7FFFFFFFu) >= 0x4F000000u) return (b >> 31) ? 0x80000000u : 0x7FFFFFFFu;
    return (u32)(int32_t)f;
}
MG_INLINE float efu_rcp(float x) { return x != 0.0f ? 1.0f / x : 0.0f; }          /* PCSX2: 0 stays 0 */
MG_INLINE float efu_sqrt(float x) { return x > 0.0f ? __builtin_sqrtf(x) : 0.0f; }
MG_INLINE float efu_rsqrt(float x) { float r = efu_sqrt(x); return r != 0.0f ? 1.0f / r : 0.0f; }
typedef struct { u32 c[4], v[4]; u32 n, base; } VuHist;           /* newest first */
MG_INLINE void vh_push(VuHist *h, u32 cyc, u32 v)
{
    if (h->n == 4) h->base = h->v[3];             /* the evicted entry issued >= 4 cycles ago: visible */
    for (int k = 3; k > 0; k--) { h->c[k] = h->c[k - 1]; h->v[k] = h->v[k - 1]; }
    h->c[0] = cyc;
    h->v[0] = v;
    if (h->n < 4) h->n++;
}
MG_INLINE u32 vh_vis(const VuHist *h, u32 cyc)       /* the newest value issued at least 4 cycles ago */
{
    for (u32 k = 0; k < h->n; k++)
        if (h->c[k] + 4 <= cyc) return h->v[k];
    return h->base;
}
MG_INLINE u32 vh_newest(const VuHist *h) { return h->n ? h->v[0] : h->base; }
MG_INLINE u32 stsk(u32 mac) { return ((mac & 0xFu) ? 0x40u : 0u) | ((mac & 0xF0u) ? 0x80u : 0u); }  /* ZS, SS */
MG_INLINE u32 stzs(u32 mac) { return ((mac & 0xFu) ? 1u : 0u) | ((mac & 0xF0u) ? 2u : 0u); }        /* Z, S */
MG_INLINE u32 macl(u32 r, int lane)
{
    u32 sh = 3u - (u32)lane;
    return (((r & 0x7FFFFFFFu) == 0) << sh) | ((r >> 31) << (4 + sh));
}

"""

GUARD = r"""/* runaway guard: a program call that takes more than MG_BACKEDGE_LIMIT backward jumps (and JR hops) ends there as at
   an E-bit (TPC = the jump's target) and the dispatcher returns 2; c->vu_backedges = the count of the call */
#ifndef MG_BACKEDGE_LIMIT
#define MG_BACKEDGE_LIMIT %du
#endif
#define MG_BACK(tpc) do { if (__builtin_expect(++c->vu_backedges > MG_BACKEDGE_LIMIT, 0)) { c->vu0.vi[26] = (tpc); \
        goto runaway_; } } while (0)

"""


def translate(code, entries, sym, mode="memory", vu=0, timing="static", backedge_limit=None):
    """microcode bytes, entry instruction indices, C name -> (C source, [(entry, instances)]).
    mode "memory": the VU0 register file stays in R5900Ctx (each lane read / written there, like the EE runtime's
    macro mode - cheap on the Allegrex's D-cache); "locals": every lane in a C local (loaded at the start, stored at
    the exits) - fewer memory operations, more live values."""
    prog = decode_program(code)
    return Emit(prog, sym, code, mode, vu, timing, backedge_limit).file(entries)


# ---------------------------------------------------------------------------------------------- VIF0 chain
def extract_mpg(read, chain, limit=4096):
    """Follow a DMA source chain at `chain` (read(addr, n) -> bytes) and collect the MPG uploads of its VIF codes:
    returns micro memory bytes (as written). Supports CNT/NEXT/REF/REFE/END tags with the VIF codes in the tag
    (TTE) and in the data; NOP/STCYCL/OFFSET/BASE/ITOP/STMOD/MSKPATH3/MARK/FLUSH*/MSCNT/STMASK/STROW/STCOL/MPG/UNPACK."""
    mem = bytearray()
    addr = chain
    stream = bytearray()
    for _ in range(limit):
        tag = read(addr, 16)
        t0 = int.from_bytes(tag[0:8], "little")
        qwc, tid, nxt = t0 & 0xFFFF, (t0 >> 28) & 7, (t0 >> 32) & 0x7FFFFFF0
        stream += tag[8:16]                         # TTE: the upper 64 bits are VIF codes
        if tid == 1:                                # CNT: data follows the tag
            stream += read(addr + 16, 16 * qwc)
            addr = addr + 16 + 16 * qwc
        elif tid == 2:                              # NEXT
            stream += read(addr + 16, 16 * qwc)
            addr = nxt
        elif tid in (3, 4):                         # REF / REFS
            stream += read(nxt, 16 * qwc)
            addr += 16
        elif tid == 0:                              # REFE
            stream += read(nxt, 16 * qwc)
            break
        elif tid == 7:                              # END
            stream += read(addr + 16, 16 * qwc)
            break
        else:
            raise Unsupported("DMA tag id %d (CALL/RET) not supported" % tid)
    k = 0
    cl, wl = 1, 1
    while k + 4 <= len(stream):
        code = int.from_bytes(stream[k:k + 4], "little")
        cmd, num, imm = (code >> 24) & 0x7F, (code >> 16) & 0xFF, code & 0xFFFF
        k += 4
        if cmd == 0x4A:                             # MPG: num (256 if 0) instructions at imm * 8
            n = (num or 256) * 8
            data = stream[k:k + n]
            if len(data) < n:
                raise Unsupported("MPG runs past the chain")
            end = imm * 8 + n
            if len(mem) < end:
                mem += bytes(end - len(mem))
            mem[imm * 8:end] = data
            k += n
        elif cmd in (0x30, 0x31):                   # STROW / STCOL
            k += 16
        elif cmd == 0x20:                           # STMASK
            k += 4
        elif cmd == 0x01:                           # STCYCL
            cl, wl = imm & 0xFF, (imm >> 8) & 0xFF
        elif cmd >= 0x60:                           # UNPACK: skip its data
            vn, vl = (cmd >> 2) & 3, cmd & 3
            n = num or 256
            bits = (32 >> vl) * (vn + 1)
            if cl < wl:
                n = cl * (n // wl) + min(n % wl, cl)
            k += ((bits * n + 31) // 32) * 4
        elif cmd in (0x50, 0x51):                   # DIRECT / DIRECTHL
            k += 16 * (imm or 65536)
    return bytes(mem)


# ---------------------------------------------------------------------------------------------- converter entry point
def generate(input_path, out_path, log=print, chain=None, entries=None, sym="vu0p", mode="memory", code_fnv64=None):
    """ps2rc.convert "python" generator: input = the game's EE ELF (with `chain`, the VIF0 DMA chain address) or a raw
    microcode file (no chain); entries = VCALLMS byte addresses; writes the C file to out_path. code_fnv64 (hex
    string): refuse microcode with another FNV-1a 64 (another game version)."""
    if chain is not None:
        from ..image import load_elf
        code = extract_mpg(load_elf(input_path).read, int(chain, 0) if isinstance(chain, str) else chain)
    else:
        code = open(input_path, "rb").read()
    if code_fnv64 is not None:
        h = 0xCBF29CE484222325
        for b in code:
            h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
        if h != int(str(code_fnv64), 16):
            raise Unsupported("microcode FNV-1a 64 %016X, expected %s" % (h, code_fnv64))
    ents = []
    for e in entries or []:
        v = int(e, 0) if isinstance(e, str) else int(e)
        if v % 8:
            raise Unsupported("entry 0x%x is not a multiple of 8" % v)
        ents.append(v // 8)
    if not ents:
        raise Unsupported("no entries given")
    src, stats = translate(code, ents, sym, mode)
    with open(out_path, "w", newline=chr(10)) as f:
        f.write(src)
    log("micro_gen: %d bytes of microcode, %s -> %s" % (len(code), ", ".join("entry 0x%x: %d instances" % (8 * e, n)
                                                                         for e, n in stats), out_path))


# ---------------------------------------------------------------------------------------------- command line
def main(argv=None):
    """python -m ps2rc.vu.micro_gen (--elf FILE --chain ADDR | --code FILE) --entries A,B,... --sym NAME -o OUT.c
    [--mode memory|locals] [--listing FILE] [--save-code FILE]. Entries are VCALLMS byte addresses (imm15 * 8)."""
    import argparse
    ap = argparse.ArgumentParser(prog="python -m ps2rc.vu.micro_gen", description="VU0 microcode -> C translator")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--elf", help="EE ELF that holds the VIF0 DMA chain uploading the microcode")
    src.add_argument("--code", help="raw microcode bytes (micro memory image from address 0)")
    ap.add_argument("--chain", help="address of the DMA chain in the ELF")
    ap.add_argument("--entries", required=True, help="comma-separated VCALLMS byte addresses, e.g. 0x20,0x68")
    ap.add_argument("--sym", required=True, help="C name of the dispatcher (int SYM(R5900Ctx *, uint32_t))")
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("--vu", type=int, default=0, choices=(0, 1), help="1: VU1 microcode")
    ap.add_argument("--mode", default="memory", choices=("memory", "locals"))
    ap.add_argument("--listing")
    ap.add_argument("--save-code")
    ap.add_argument("--backedge-limit", type=int, default=BACKEDGE_LIMIT,
                    help="runaway guard: backward jumps per call before the program is ended (0: no guard)")
    a = ap.parse_args(argv)
    if a.elf:
        if not a.chain:
            ap.error("--elf needs --chain")
        from ..image import load_elf
        img = load_elf(a.elf)
        code = extract_mpg(img.read, int(a.chain, 0))
    else:
        code = open(a.code, "rb").read()
    entries = []
    for e in a.entries.split(","):
        v = int(e, 0)
        if v % 8:
            ap.error("entry 0x%x is not a multiple of 8" % v)
        entries.append(v // 8)
    if a.save_code:
        open(a.save_code, "wb").write(code)
    if a.listing:
        with open(a.listing, "w") as f:
            for m in decode_program(code):
                f.write(text(m) + "\n")
    try:
        c_src, stats = translate(code, entries, a.sym, a.mode, a.vu, backedge_limit=a.backedge_limit)
    except Unsupported as ex:
        print("cannot translate: %s" % ex)
        return 1
    with open(a.output, "w", newline="\n") as f:
        f.write(c_src)
    print("%d bytes of microcode, entries %s -> %s (%s)" % (len(code), ", ".join("0x%x: %d instances" % (8 * e, n)
                                                                                 for e, n in stats), a.output, a.mode))
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
