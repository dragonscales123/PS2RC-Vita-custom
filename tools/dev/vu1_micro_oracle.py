"""Check a translated VU1 micro program (ps2rc.vu.micro_gen --vu 1) against PCSX2's VU1: random data memory and
register states go through one entry of the program on both sides; the whole data memory and every VF / VI / ACC,
Q, I, MAC, clip (12 bits) and status (12 bits) are compared.

  python3 tools/dev/vu1_micro_oracle.py build IMAGE ENTRY OUT [--cases N] [--seed S] [--floats]  (WSL: guest ELF)
  python  tools/dev/vu1_micro_oracle.py run-oracle OUT                                            (Windows: PCSX2)
  python3 tools/dev/vu1_micro_oracle.py host OUT TRANSLATED.c SYM                                 (WSL: host + compare)

IMAGE is a 16 KB VU1 micro-memory image, ENTRY the byte address the program is called at. The guest copy of the
image gets a loader and a dumper in a free 1 KB within branch range of the entry, and its XGKICKs become NOPs (the
GS of the oracle never sees random packets; the host's XGKICK hook changes no state). The loader sets VF01-VF31,
VI01-VI15 and ACC from the top 1 KB of the data memory (qw 0x3C0..), I = 0, Q = 0, clip = 0, then MAC = 0x000F and
status = 0x41 (FSSET 0; SUB vf00, vf00, vf00), and branches to the entry. VIF1 TOP / ITOP (XTOP / XITOP) are read
by the guest and given to the host. A game's image and all outputs stay in the work directory."""
import json
import os
import random
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests", "vu_micro"))

MEM = 16384
R = 0x3C0                                    # register area (quadwords) at the top of the data memory
OUT_SZ = MEM + 1024 + 16                     # data memory after the program, the dump area, TOP / ITOP
PRE_MAC, PRE_CLIP, PRE_STATUS = 0x000F, 0, 0x41


def rand_word(r, floats):
    k = r.random()
    if k < 0.55 or (floats and k < 0.7):
        return (r.getrandbits(1) << 31) | (r.randrange(110, 145) << 23) | r.getrandbits(23)
    if k < 0.7:
        return r.randrange(-300, 300) & 0xFFFFFFFF
    if k < 0.8:
        return r.choice([0, 0x80000000, 0x3F800000, 0xBF800000, 0x40000000])
    return r.randrange(0, 0x400)                     # small integers: addresses, counters, VI values


def loader_dumper(entry_ins, free_ins):
    """(lower, upper) words of the loader at free_ins and the dumper after it"""
    from vu_testlib import up, lo, LOWER_NOP
    N = up("NOP")
    L = [(lo("LQ", dest=15, ft=1, is_=0, imm=R + 0x20), N),                      # ACC value (qw R+0x20)
         (LOWER_NOP, up("MULA", 15, 0, 1, 0, bc=3))]                            # ACC = vf1 * vf0.w (1.0)
    L += [(lo("LQ", dest=15, ft=r, is_=0, imm=R + r), N) for r in range(1, 32)]
    L += [(lo("ILW", dest=8, it=r, is_=0, imm=R + 0x20 + r), N) for r in range(1, 16)]
    L += [(0, N | (1 << 31))]                                                  # LOI 0
    L += [(lo("DIV", fs=0, fsf=0, ft=0, ftf=3), N), (lo("WAITQ"), N)]           # Q = 0 / 1
    L += [(LOWER_NOP, up("CLIP", 14, 0, 0, 0))] * 4                            # clip history 0
    L += [(LOWER_NOP, N)] * 6
    L += [(lo("FSSET", imm=0), N), (LOWER_NOP, up("SUB", 15, 0, 0, 0))]       # MAC 0x000F, status Z
    L += [(LOWER_NOP, N)] * 6
    b_at = free_ins + len(L)
    L += [(lo("B", imm=entry_ins - (b_at + 1)), N), (LOWER_NOP, N)]
    D = [(lo("SQ", dest=15, fs=r, it=0, imm=R + r), N) for r in range(1, 32)]
    D += [(lo("ISW", dest=8, it=r, is_=0, imm=R + 0x20 + r), N) for r in range(1, 16)]
    D += [(lo("FMOR", it=1, is_=0), N), (lo("ISW", dest=8, it=1, is_=0, imm=R + 0x30), N),
          (lo("FCGET", it=1), N), (lo("ISW", dest=8, it=1, is_=0, imm=R + 0x31), N),
          (lo("FSOR", it=1, imm=0), N), (lo("ISW", dest=8, it=1, is_=0, imm=R + 0x32), N),
          (LOWER_NOP, up("ADDq", 8, 1, 0, 0)), (LOWER_NOP, up("ADDi", 4, 1, 0, 0)),
          (LOWER_NOP, up("MADD", 15, 2, 0, 0, bc=0))]                             # vf1.x = Q, vf1.y = I, vf2 = ACC
    D += [(LOWER_NOP, N)] * 4
    D += [(lo("SQ", dest=15, fs=1, it=0, imm=R + 0x33), N), (lo("SQ", dest=15, fs=2, it=0, imm=R + 0x34), N)]
    D += [(LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, N)]
    return L, D


def build(image, entry, out, cases=64, seed=1, floats=False):
    from ps2rc.vu.micro_gen_isa import decode_program
    sys.path.insert(0, os.path.join(ROOT, "tests", "poc_vu0"))
    from vu0enc import word as W
    os.makedirs(out, exist_ok=True)
    img = bytearray(open(image, "rb").read())
    assert len(img) == MEM, "a 16 KB micro-memory image"
    prog = decode_program(bytes(img))
    for m in prog:                                   # XGKICK -> NOP in the oracle's copy
        if m.lo is not None and m.lo.name == "XGKICK":
            struct.pack_into("<I", img, 8 * m.index, 0x8000033C)
    ent = entry // 8
    free = None
    for start in range(0, 2048 - 128, 16):           # 128 zero instructions within branch range of the entry
        if abs(start + 80 - ent) < 1000 and not any(img[8 * start:8 * (start + 128)]):
            free = start
            break
    if free is None:
        sys.exit("no free 1 KB within branch range of the entry")
    L, D = loader_dumper(ent, free)
    for k, (lw, uw) in enumerate(L + D):
        struct.pack_into("<II", img, 8 * (free + k), lw, uw)
    dumper = free + len(L)
    r = random.Random(seed)
    blob = bytearray()
    for _ in range(cases):
        blob += struct.pack("<4096I", *[rand_word(r, floats) for _ in range(4096)])
    open(os.path.join(out, "cases.bin"), "wb").write(blob)
    open(os.path.join(out, "image.bin"), "wb").write(img)
    A = ["\t.set noreorder", "\t.set noat", "\t.text", "\t.globl _start", "\t.ent _start", "_start:",
         "\tlui $29, %hi(stack_top)", "\taddiu $29, $29, %lo(stack_top)",
         "\tlui $8, %hi(image)", "\taddiu $8, $8, %lo(image)", "\tlui $9, 0x1100", "\tori $9, $9, 0x8000",
         "\taddiu $10, $0, 1024",
         "1:\tlq $11, 0($8)", "\tsq $11, 0($9)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
         "\tbne $10, $0, 1b", "\taddiu $9, $9, 16",
         "\tlui $16, %hi(cases)", "\taddiu $16, $16, %lo(cases)", "\tlui $17, %hi(outputs)",
         "\taddiu $17, $17, %lo(outputs)", "\taddiu $18, $0, %d" % cases,
         "2:", "\taddiu $8, $16, 0", "\tlui $9, 0x1100", "\tori $9, $9, 0xC000", "\taddiu $10, $0, 1024",
         "3:\tlq $11, 0($8)", "\tsq $11, 0($9)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
         "\tbne $10, $0, 3b", "\taddiu $9, $9, 16",
         "\tlui $9, 0x1000", "\tlw $8, 0x3CE0($9)", "\tsw $8, %d($17)" % (MEM + 1024),       # VIF1 TOP, ITOP
         "\tlw $8, 0x3CD0($9)", "\tsw $8, %d($17)" % (MEM + 1028),
         "\taddiu $8, $0, %d" % free, "\tctc2 $8, $31", "\tnop", "\tnop",                       # CMSAR1: VU1 runs
         "4:\tcfc2 $8, $29", "\tandi $8, $8, 0x100", "\tbne $8, $0, 4b", "\tnop",
         "\tlui $9, 0x1100", "\tori $9, $9, 0xC000", "\taddiu $8, $17, 0", "\taddiu $10, $0, 1024",
         "5:\tlq $11, 0($9)", "\tsq $11, 0($8)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
         "\tbne $10, $0, 5b", "\taddiu $9, $9, 16",
         "\taddiu $8, $0, %d" % dumper, "\tctc2 $8, $31", "\tnop", "\tnop",
         "6:\tcfc2 $8, $29", "\tandi $8, $8, 0x100", "\tbne $8, $0, 6b", "\tnop",
         "\tlui $9, 0x1100", "\tori $9, $9, 0x%x" % (0xC000 + 16 * R), "\taddiu $8, $17, %d" % MEM,
         "\taddiu $10, $0, 64",
         "7:\tlq $11, 0($9)", "\tsq $11, 0($8)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
         "\tbne $10, $0, 7b", "\taddiu $9, $9, 16",
         "\taddiu $16, $16, %d" % MEM, "\taddiu $17, $17, %d" % OUT_SZ, "\taddiu $18, $18, -1",
         "\tbne $18, $0, 2b", "\tnop",
         "\tlui $8, %hi(done_flag)", "\taddiu $8, $8, %lo(done_flag)", "\tlui $9, 0x600D", "\tori $9, $9, 0xF00D",
         "\tsw $9, 0($8)", "\tsync", "8:\tbeq $0, $0, 8b", "\tnop", "\t.end _start",
         "\t.data", "\t.align 6", "image:", '\t.incbin "image.bin"', "\t.align 6", "cases:", '\t.incbin "cases.bin"',
         "\t.globl done_flag", "done_flag:", "\t.word 0", "\t.bss", "\t.align 6", "\t.globl outputs", "outputs:",
         "\t.space %d" % (cases * OUT_SZ), "\t.align 4", "\t.space 65536", "stack_top:", "\t.space 64"]
    open(os.path.join(out, "vu1m.S"), "w", newline="\n").write("\n".join(A) + "\n")
    ld = os.path.join(ROOT, "tests", "poc_vu0", "guest", "vu0.ld")
    env = dict(os.environ, PATH=os.path.expanduser("~/pspdev/bin") + os.pathsep + os.environ.get("PATH", ""))
    subprocess.run(["psp-as", "-march=r5900", "-EL", "-mabi=eabi", "-mgp64", "-o", "vu1m.o", "vu1m.S"], cwd=out,
                   check=True, env=env)
    subprocess.run(["psp-ld", "-nostdlib", "-T", ld, "-o", "vu1m.elf", "vu1m.o"], cwd=out, check=True, env=env)
    syms = subprocess.run(["psp-nm", "-n", "vu1m.elf"], cwd=out, check=True, env=env, capture_output=True,
                          text=True).stdout
    open(os.path.join(out, "vu1m.syms"), "w").write(syms)
    json.dump({"cases": cases, "entry": entry, "seed": seed, "floats": floats, "loader": free, "dumper": dumper},
              open(os.path.join(out, "meta.json"), "w"))
    print("built %d cases -> %s (loader at 0x%x, dumper at 0x%x)" % (cases, os.path.join(out, "vu1m.elf"),
                                                                     8 * free, 8 * dumper))


def run_oracle(out, vu_interp=False):
    from ps2rc.oracle.pcsx2 import Pcsx2Runner
    meta = json.load(open(os.path.join(out, "meta.json")))
    syms = {}
    for line in open(os.path.join(out, "vu1m.syms")):
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    r = Pcsx2Runner().run_elf(os.path.join(out, "vu1m.elf"), syms["done_flag"], 0x600DF00D, timeout_s=900,
                              ee_interpreter=False, reads={"out": (syms["outputs"], meta["cases"] * OUT_SZ)},
                              log_path=os.path.join(out, "pcsx2.log"),
                              overrides={("EmuCore/CPU/Recompiler", "EnableVU1"): "false"} if vu_interp else None)
    open(os.path.join(out, "pcsx2_vuinterp.bin" if vu_interp else "pcsx2.bin"), "wb").write(r["blocks"]["out"])
    print("PCSX2:", r["cpu_mode"], {k: round(v, 2) for k, v in r["timings"].items()})


DRIVER = r"""
#include <fenv.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <xmmintrin.h>
#include "r5900_rt.h"
int %(sym)s(R5900Ctx *c, uint32_t addr);
static jmp_buf fatal_jb;
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t value)
{
    (void)c; fprintf(stderr, "fatal: %%s pc %%08x value %%08x\n", what, pc, value);
    longjmp(fatal_jb, 1);
}
static unsigned long kicks;
void rt_vu1_xgkick(R5900Ctx *c, uint32_t qw) { (void)c; (void)qw; kicks++; }
static void put32(uint8_t *m, uint32_t qw, int lane, uint32_t v) { memcpy(m + 16 * qw + 4 * lane, &v, 4); }
int main(int argc, char **argv)
{
    fesetround(FE_TOWARDZERO);
    _mm_setcsr((_mm_getcsr() & ~0x0040u) | 0x8000u);
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *in = malloc(n); if (fread(in, 1, n, f) != (size_t)n) return 1; fclose(f);
    int cases = (int)(n / %(mem)d);
    f = fopen(argv[3], "rb");
    uint8_t *ref = malloc((size_t)cases * %(outsz)d);
    if (fread(ref, %(outsz)d, cases, f) != (size_t)cases) return 1;
    fclose(f);
    uint8_t *out = calloc(cases, %(outsz)d);
    static uint8_t mem[%(mem)d];
    static R5900Ctx c;
    FILE *fz = fopen("fatal.txt", "w");
    rt_vu1_mem = mem;
    for (int k = 0; k < cases; k++) {
        const uint8_t *s = in + (size_t)k * %(mem)d;
        uint8_t *o = out + (size_t)k * %(outsz)d;
        memcpy(mem, s, %(mem)d);
        memset(&c.vu0, 0, sizeof c.vu0);
        for (int r = 1; r < 32; r++) memcpy(c.vu0.vf[r].w, mem + 16 * (%(R)d + r), 16);
        for (int r = 1; r < 16; r++) { uint32_t v; memcpy(&v, mem + 16 * (%(R)d + 0x20 + r), 4); c.vu0.vi[r] = v & 0xFFFFu; }
        memcpy(c.vu0.acc.w, mem + 16 * (%(R)d + 0x20), 16);
        for (int i = 0; i < 4; i++) c.vu0.acc.w[i] = vu0_clamp(c.vu0.acc.w[i]) ;
        c.vu0.vi[17] = %(mac)du; c.vu0.vi[18] = %(clip)du; c.vu0.vi[16] = %(status)du; c.vu0.vi[22] = 0; c.vu0.vi[21] = 0;
        const uint8_t *g = ref + (size_t)k * %(outsz)d + %(mem)d + 1024;
        memcpy(&rt_vu1_top, g, 4); memcpy(&rt_vu1_itop, g + 4, 4);
        memcpy(o + %(mem)d + 1024, g, 16);
        if (setjmp(fatal_jb)) { fprintf(fz, "%%d\n", k); memset(o, 0xFF, %(mem)d + 1024); continue; }
        if (%(sym)s(&c, %(entry)du)) { fprintf(stderr, "entry not translated\n"); return 2; }
        memcpy(o, mem, %(mem)d);
        uint8_t *dm = o + %(mem)d;                       /* the dumper's view: the top 1 KB, then the stores */
        memcpy(dm, mem + 16 * %(R)d, 1024);
        for (int r = 1; r < 32; r++) memcpy(dm + 16 * r, c.vu0.vf[r].w, 16);
        for (int r = 1; r < 16; r++) put32(dm, 0x20 + r, 0, c.vu0.vi[r] & 0xFFFFu);
        put32(dm, 0x30, 0, c.vu0.vi[17] & 0xFFFFu);
        put32(dm, 0x31, 0, c.vu0.vi[18] & 0xFFFu);
        put32(dm, 0x32, 0, c.vu0.vi[16] & 0xFFFu);
        memcpy(dm + 16 * 0x33, c.vu0.vf[1].w, 16);
        put32(dm, 0x33, 0, vu0_clamp(c.vu0.vi[22])); put32(dm, 0x33, 1, vu0_clamp(c.vu0.vi[21]));
        memcpy(dm + 16 * 0x34, c.vu0.acc.w, 16);
        for (int i = 0; i < 4; i++) {                    /* the dumper reads ACC as ACC + 0: -0 becomes +0 */
            uint32_t v; memcpy(&v, dm + 16 * 0x34 + 4 * i, 4);
            if (v == 0x80000000u) put32(dm, 0x34, i, 0);
        }
    }
    f = fopen(argv[2], "wb"); fwrite(out, %(outsz)d, cases, f); fclose(f); fclose(fz);
    fprintf(stderr, "%%lu XGKICKs\n", kicks);
    return 0;
}
"""


def host(out, translated, sym, ref="pcsx2.bin"):
    meta = json.load(open(os.path.join(out, "meta.json")))
    open(os.path.join(out, "driver.c"), "w").write(DRIVER % {
        "sym": sym, "mem": MEM, "outsz": OUT_SZ, "entry": meta["entry"], "R": R, "mac": PRE_MAC, "clip": PRE_CLIP,
        "status": PRE_STATUS})
    rt = os.path.join(ROOT, "runtime")
    subprocess.run(["gcc", "-O1", "-std=gnu11", "-frounding-math", "-ffp-contract=off", "-fno-fast-math", "-w",
                    "-I" + rt, "-o", "vu1m_host", "driver.c", translated, os.path.join(rt, "r5900_rt.c"), "-lm"],
                   cwd=out, check=True)
    subprocess.run(["./vu1m_host", "cases.bin", "host.bin", ref], cwd=out, check=True)
    a = open(os.path.join(out, "host.bin"), "rb").read()
    b = open(os.path.join(out, ref), "rb").read()
    names = ["mem+%04x" % (4 * k) for k in range(MEM // 4)]
    reg = {}
    for r in range(1, 32):
        for i in range(4):
            reg[16 * r + 4 * i] = "vf%02d.%s" % (r, "xyzw"[i])
    for r in range(1, 16):
        reg[16 * (0x20 + r)] = "vi%02d" % r
    reg.update({16 * 0x30: "MAC", 16 * 0x31: "clip", 16 * 0x32: "status", 16 * 0x33: "Q", 16 * 0x33 + 4: "I"})
    for i in range(4):
        reg[16 * 0x34 + 4 * i] = "acc.%s" % "xyzw"[i]
    names += [reg.get(4 * k, "dump+%03x" % (4 * k)) for k in range(256)] + ["TOP", "ITOP", "-", "-"]
    fatal = {int(x) for x in open(os.path.join(out, "fatal.txt")).read().split()}
    if fatal:
        print("%d cases stop in the translated program (rt_fatal): %s" % (len(fatal), sorted(fatal)[:20]))
    skip = set()
    src = open(translated).read()
    fn = src[src.find("static void %s_e%03x(" % (sym, meta["entry"] // 8)):]
    fn = fn[:fn.find("\n}\n")]
    if "stky" not in fn:                             # no status instruction: the status flag is not modelled
        skip.add("status")
        print("status not compared: the program has no status-flag instruction (not modelled then)")
    bad = {}
    for k in range(meta["cases"]):
        if k in fatal:
            continue
        for w in range(OUT_SZ // 4):
            if names[w] in skip:
                continue
            x = a[k * OUT_SZ + 4 * w:k * OUT_SZ + 4 * w + 4]
            y = b[k * OUT_SZ + 4 * w:k * OUT_SZ + 4 * w + 4]
            if x != y:
                bad.setdefault(names[w], []).append((k, x[::-1].hex(), y[::-1].hex()))
    compared = meta["cases"] - len(fatal)
    if not compared:
        print("NOTHING COMPARED: every case stopped")
        return 1
    if not bad:
        print("PASS: %d cases, the data memory and every VF / VI / ACC / Q / I / MAC / clip / status equal PCSX2"
              % compared)
        return 0
    cases_bad = sorted({k for v in bad.values() for k, _, _ in v})
    print("FAIL: %d words differ in %d of %d cases: %s" % (sum(len(v) for v in bad.values()), len(cases_bad),
                                                            compared, cases_bad[:20]))
    for nm, v in sorted(bad.items(), key=lambda kv: -len(kv[1]))[:25]:
        print("  %-10s %3d cases, e.g. case %d host %s pcsx2 %s" % (nm, len(v), v[0][0], v[0][1], v[0][2]))
    return 1


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "build":
        kw = {}
        if "--cases" in a:
            kw["cases"] = int(a[a.index("--cases") + 1])
        if "--seed" in a:
            kw["seed"] = int(a[a.index("--seed") + 1])
        kw["floats"] = "--floats" in a
        build(a[1], int(a[2], 0), a[3], **kw)
    elif a and a[0] == "run-oracle":
        run_oracle(a[1], "--vu-interp" in a)        # --vu-interp: PCSX2's VU1 interpreter (every flag computed)
    elif a and a[0] == "host":
        sys.exit(host(a[1], a[2], a[3], "pcsx2_vuinterp.bin" if "--vu-interp" in a else "pcsx2.bin"))
    else:
        sys.exit(__doc__)
