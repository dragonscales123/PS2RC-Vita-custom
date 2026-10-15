"""Check a translated VU0 micro program (ps2rc.vu.micro_gen output) against PCSX2's VU0: random register states and
VU0 data memory go through the micro program on both sides, every VF / VI register, Q, MAC, clip and the whole data
memory are compared.

  python3 tools/dev/vu0_micro_oracle.py build IMAGE ENTRY OUT [--cases N] [--seed S] [--floats] [--vi-max N]   (WSL / Linux: guest ELF)
  python  tools/dev/vu0_micro_oracle.py run-oracle OUT                                  (Windows: PCSX2 oracle)
  python3 tools/dev/vu0_micro_oracle.py host OUT TRANSLATED.c SYM                       (WSL / Linux: host + compare)

IMAGE is a 4 KB VU0 micro-memory image, ENTRY the VCALLMS byte address. A game's image and every output of this tool
are made from the user's copy of the game: keep OUT in the work directory, never in a repository."""
import json
import os
import random
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests", "poc_vu0"))

IN_VF, IN_VI, IN_MEM = 0, 512, 576          # input case: VF0-31 (512), VI0-15 (64), data memory (4096)
IN_SZ = 576 + 4096
OUT_SZ = 576 + 16 + 4096 + 16                # output: VF (512), VI (64), Q, MAC, clip, status (16), data memory,
PRE = 576 + 16 + 4096                        # and Q, MAC, clip, status as they were at VCALLMS (the host starts there)


def rand_word(r, floats=False):
    k = r.random()
    if k < 0.5 or (floats and 0.5 <= k < 0.6):
        return (r.getrandbits(1) << 31) | (r.randrange(115, 140) << 23) | r.getrandbits(23)
    if k < 0.6:
        return r.randrange(-300, 300) & 0xFFFFFFFF
    if k < 0.7:
        return r.choice([0, 0x80000000, 0x3F800000, 0xBF800000, 0x40000000])
    return (r.getrandbits(1) << 31) | (r.randrange(100, 155) << 23) | r.getrandbits(23)


def build(image, entry, out, cases=64, seed=1, floats=False, vi_max=0x10000):
    from vu0enc import word as W
    os.makedirs(out, exist_ok=True)
    code = open(image, "rb").read()
    assert len(code) == 4096, "a 4 KB micro-memory image"
    r = random.Random(seed)
    blob = bytearray()
    for _ in range(cases):
        vf = [0, 0, 0, 0x3F800000] + [rand_word(r, floats) for _ in range(4 * 31)]
        vi = [0] + [r.randrange(vi_max) for _ in range(15)]
        mem = [rand_word(r, floats) for _ in range(1024)]
        blob += struct.pack("<128I", *vf) + struct.pack("<16I", *vi) + struct.pack("<1024I", *mem)
    open(os.path.join(out, "cases.bin"), "wb").write(blob)
    open(os.path.join(out, "image.bin"), "wb").write(code)
    L = ["\t.set noreorder", "\t.set noat", "\t.text", "\t.globl _start", "\t.ent _start", "_start:",
         "\tlui $29, %hi(stack_top)", "\taddiu $29, $29, %lo(stack_top)",
         # the micro image -> VU0 micro memory (0x11000000), the way games copy it
         "\tlui $8, %hi(image)", "\taddiu $8, $8, %lo(image)", "\tlui $9, 0x1100", "\taddiu $10, $0, 256",
         "1:\tlq $11, 0($8)", "\tsq $11, 0($9)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
         "\tbne $10, $0, 1b", "\taddiu $9, $9, 16",
         "\tlui $16, %hi(cases)", "\taddiu $16, $16, %lo(cases)", "\tlui $17, %hi(outputs)",
         "\taddiu $17, $17, %lo(outputs)", "\taddiu $18, $0, %d" % cases,
         "2:"]
    # data memory in
    L += ["\taddiu $8, $16, %d" % IN_MEM, "\tlui $9, 0x1100", "\tori $9, $9, 0x4000", "\taddiu $10, $0, 256",
          "3:\tlq $11, 0($8)", "\tsq $11, 0($9)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
          "\tbne $10, $0, 3b", "\taddiu $9, $9, 16"]
    L += ["\t" + W("lqc2", n, IN_VF + 16 * n, 16) for n in range(1, 32)]
    for n in range(1, 16):
        L += ["\tlw $8, %d($16)" % (IN_VI + 4 * n), "\t" + W("ctc2", 8, n)]
    for k, reg in enumerate((22, 17, 18, 16)):
        L += ["\t" + W("cfc2", 8, reg), "\tsw $8, %d($17)" % (PRE + 4 * k)]
    L += ["\t" + W("vcallms", entry), "\t" + W("cfc2.i", 8, 1)]          # .i: waits for the micro program's end
    L += ["\t" + W("sqc2", n, 16 * n, 17) for n in range(1, 32)]
    for n in range(1, 16):
        L += ["\t" + W("cfc2", 8, n), "\tsw $8, %d($17)" % (IN_VI + 4 * n)]
    for k, reg in enumerate((22, 17, 18, 16)):                            # Q, MAC, clip, status
        L += ["\t" + W("cfc2", 8, reg), "\tsw $8, %d($17)" % (576 + 4 * k)]
    L += ["\tlui $9, 0x1100", "\tori $9, $9, 0x4000", "\taddiu $8, $17, 592", "\taddiu $10, $0, 256",
          "4:\tlq $11, 0($9)", "\tsq $11, 0($8)", "\taddiu $8, $8, 16", "\taddiu $10, $10, -1",
          "\tbne $10, $0, 4b", "\taddiu $9, $9, 16",
          "\taddiu $16, $16, %d" % IN_SZ, "\taddiu $17, $17, %d" % OUT_SZ, "\taddiu $18, $18, -1",
          "\tbne $18, $0, 2b", "\tnop",
          "\tlui $8, %hi(done_flag)", "\taddiu $8, $8, %lo(done_flag)", "\tlui $9, 0x600D", "\tori $9, $9, 0xF00D",
          "\tsw $9, 0($8)", "\tsync", "8:\tbeq $0, $0, 8b", "\tnop", "\t.end _start",
          "\t.data", "\t.align 6", "image:", '\t.incbin "image.bin"', "\t.align 6", "cases:", '\t.incbin "cases.bin"',
          "\t.globl done_flag", "done_flag:", "\t.word 0", "\t.bss", "\t.align 6", "\t.globl outputs", "outputs:",
          "\t.space %d" % (cases * OUT_SZ), "\t.align 4", "\t.space 65536", "stack_top:", "\t.space 64"]
    open(os.path.join(out, "vu0m.S"), "w", newline="\n").write("\n".join(L) + "\n")
    ld = os.path.join(ROOT, "tests", "poc_vu0", "guest", "vu0.ld")
    env = dict(os.environ, PATH=os.path.expanduser("~/pspdev/bin") + os.pathsep + os.environ.get("PATH", ""))
    subprocess.run(["psp-as", "-march=r5900", "-EL", "-mabi=eabi", "-mgp64", "-o", "vu0m.o", "vu0m.S"], cwd=out,
                   check=True, env=env)
    subprocess.run(["psp-ld", "-nostdlib", "-T", ld, "-o", "vu0m.elf", "vu0m.o"], cwd=out, check=True, env=env)
    syms = subprocess.run(["psp-nm", "-n", "vu0m.elf"], cwd=out, check=True, env=env, capture_output=True,
                          text=True).stdout
    open(os.path.join(out, "vu0m.syms"), "w").write(syms)
    json.dump({"cases": cases, "entry": entry, "seed": seed, "floats": floats}, open(os.path.join(out, "meta.json"), "w"))
    print("built %d cases -> %s" % (cases, os.path.join(out, "vu0m.elf")))


def run_oracle(out):
    from ps2rc.oracle.pcsx2 import Pcsx2Runner
    meta = json.load(open(os.path.join(out, "meta.json")))
    syms = {}
    for line in open(os.path.join(out, "vu0m.syms")):
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    r = Pcsx2Runner().run_elf(os.path.join(out, "vu0m.elf"), syms["done_flag"], 0x600DF00D, timeout_s=600,
                              ee_interpreter=False, reads={"out": (syms["outputs"], meta["cases"] * OUT_SZ)},
                              log_path=os.path.join(out, "pcsx2.log"))
    open(os.path.join(out, "pcsx2.bin"), "wb").write(r["blocks"]["out"])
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
int main(int argc, char **argv)
{
    fesetround(FE_TOWARDZERO);
    _mm_setcsr((_mm_getcsr() & ~0x0040u) | 0x8000u);
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *in = malloc(n); if (fread(in, 1, n, f) != (size_t)n) return 1; fclose(f);
    int cases = (int)(n / %(insz)d);
    uint8_t *out = calloc(cases, %(outsz)d);
    static uint8_t mem[4096];
    static R5900Ctx c;
    f = fopen(argv[3], "rb");                          /* the reference: the VU0 state at each call */
    uint8_t *ref = malloc((size_t)cases * %(outsz)d);
    if (fread(ref, %(outsz)d, cases, f) != (size_t)cases) return 1;
    fclose(f);
    FILE *fz = fopen("fatal.txt", "w");                /* cases the translated program stopped in */
    rt_vu0_mem = mem;
    for (int k = 0; k < cases; k++) {
        const uint8_t *s = in + (size_t)k * %(insz)d;
        uint8_t *o = out + (size_t)k * %(outsz)d;
        uint32_t pre[4];                               /* Q, MAC, clip, status at the reference's VCALLMS */
        memcpy(pre, ref + (size_t)k * %(outsz)d + %(pre)d, 16);
        c.vu0.vi[22] = pre[0]; c.vu0.vi[17] = pre[1]; c.vu0.vi[18] = pre[2]; c.vu0.vi[16] = pre[3];
        memcpy(o + %(pre)d, pre, 16);
        for (int r = 1; r < 32; r++) memcpy(c.vu0.vf[r].w, s + 16 * r, 16);
        for (int r = 1; r < 16; r++) { uint32_t v; memcpy(&v, s + 512 + 4 * r, 4); c.vu0.vi[r] = v & 0xFFFFu; }
        memcpy(mem, s + 576, 4096);
        if (setjmp(fatal_jb)) { fprintf(fz, "%%d\n", k); memset(o, 0xFF, %(outsz)d); continue; }
        if (%(sym)s(&c, %(entry)du)) { fprintf(stderr, "entry not translated\n"); return 2; }
        for (int r = 1; r < 32; r++) memcpy(o + 16 * r, c.vu0.vf[r].w, 16);
        for (int r = 1; r < 16; r++) { uint32_t v = c.vu0.vi[r] & 0xFFFFu; memcpy(o + 512 + 4 * r, &v, 4); }
        uint32_t x[4] = {c.vu0.vi[22], c.vu0.vi[17] & 0xFFFFu, c.vu0.vi[18] & 0xFFFFFFu, c.vu0.vi[16]};
        memcpy(o + 576, x, 16);
        memcpy(o + 592, mem, 4096);
    }
    f = fopen(argv[2], "wb"); fwrite(out, %(outsz)d, cases, f); fclose(f); fclose(fz);
    return 0;
}
"""


def host(out, translated, sym):
    meta = json.load(open(os.path.join(out, "meta.json")))
    open(os.path.join(out, "driver.c"), "w").write(DRIVER % {"sym": sym, "insz": IN_SZ, "outsz": OUT_SZ, "pre": PRE,
                                                              "entry": meta["entry"]})
    rt = os.path.join(ROOT, "runtime")
    subprocess.run(["gcc", "-O2", "-std=gnu11", "-frounding-math", "-ffp-contract=off", "-fno-fast-math", "-w",
                    "-I" + rt, "-o", "vu0m_host", "driver.c", translated, os.path.join(rt, "r5900_rt.c"), "-lm"],
                   cwd=out, check=True)
    subprocess.run(["./vu0m_host", "cases.bin", "host.bin", "pcsx2.bin"], cwd=out, check=True)
    a = open(os.path.join(out, "host.bin"), "rb").read()
    b = open(os.path.join(out, "pcsx2.bin"), "rb").read()
    names = ["vf%02d.%s" % (r, "xyzw"[i]) for r in range(32) for i in range(4)] + \
        ["vi%02d" % r for r in range(16)] + ["Q", "MAC", "clip", "status"] + ["mem+%03x" % (4 * k) for k in range(1024)] + \
        ["pre-Q", "pre-MAC", "pre-clip", "pre-status"]
    fatal = {int(x) for x in open(os.path.join(out, "fatal.txt")).read().split()}
    if fatal:
        print("%d cases stop in the translated program (rt_fatal): not compared: %s" % (len(fatal), sorted(fatal)[:20]))
    bad = {}
    for k in range(meta["cases"]):
        if k in fatal:
            continue
        for w in range(OUT_SZ // 4):
            if names[w] == "status":                     # not modelled by the translator
                continue
            x = a[k * OUT_SZ + 4 * w:k * OUT_SZ + 4 * w + 4]
            y = b[k * OUT_SZ + 4 * w:k * OUT_SZ + 4 * w + 4]
            if x != y:
                bad.setdefault(names[w], []).append((k, x[::-1].hex(), y[::-1].hex()))
    if len(fatal) == meta["cases"]:
        print("NOTHING COMPARED: every case stopped")
        return 1
    if not bad:
        print("PASS: %d cases, every VF / VI / Q / MAC / clip / data-memory word equals PCSX2"
              % (meta["cases"] - len(fatal)))
        return 0
    cases_bad = sorted({k for v in bad.values() for k, _, _ in v})
    print("FAIL: %d words differ in %d of %d cases: %s" % (sum(len(v) for v in bad.values()), len(cases_bad),
                                                            meta["cases"], cases_bad[:30]))
    for nm, v in sorted(bad.items(), key=lambda kv: -len(kv[1]))[:20]:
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
        if "--vi-max" in a:                     # VI inputs below this (keeps addresses out of the VU1 window)
            kw["vi_max"] = int(a[a.index("--vi-max") + 1], 0)
        kw["floats"] = "--floats" in a          # no NaN / infinity bit patterns (PCSX2 clamps those unlike a PS2)
        build(a[1], int(a[2], 0), a[3], **kw)
    elif a and a[0] == "run-oracle":
        run_oracle(a[1])
    elif a and a[0] == "host":
        sys.exit(host(a[1], a[2], a[3]))
    else:
        sys.exit(__doc__)
