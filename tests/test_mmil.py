"""Lever mmil (lane XMMI): the scalar local-form MMI helpers mq_<op> (runtime/r5900_rt.h) against the by-value 128-bit
helpers mmi_<op> they replace, on random operands (with edge words mixed in), every shift amount, every QFSRV shift and
both HI / LO inputs; and the generated code of variant v5s4ksuhxm against v0 (every instruction on the context) for
hand-encoded functions that use every MMI instruction the lever converts.
"""
import os
import struct
import subprocess

import pytest
from ps2rc import backend_c, config
from ps2rc.analysis.functions import discover_functions
from ps2rc.analysis.width import argument_livein, narrowing_plan
from ps2rc.backend_c import emit_program
from ps2rc.image import Image, Segment
from ps2rc.r5900 import decode
from r5900_enc import A0, A1, NOP, RA, jr, lq, mmi, sq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "build", "unit_mmil")

# mq_<op> vs mmi_<op>: kind 2 = (a, b), 1 = (t), s = (t, sa), q = qfsrv, h = HI/LO products, f = PMFHL, z = plzcw
OPS2 = ["pand", "por", "pxor", "pnor", "pcpyld", "pcpyud", "pextlw", "pextuw", "ppacw", "pextlh", "pinteh", "ppach",
        "pextlb", "pextub", "ppacb", "paddw", "psubw", "paddh", "psubh", "psubb", "paddsw", "psubsw", "padduw",
        "pminw", "pmaxw", "pcgtw", "pceqw", "pminh", "pmaxh", "pcgth", "psllvw"]
OPS1 = ["prot3w", "pexew", "pexcw", "pcpyh", "prevh", "pabsw", "ppac5"]
OPSS = ["psllw", "psrlw", "psraw", "psllh", "psrlh", "psrah"]
OPSH = ["pmulth", "pmaddh", "phmadh", "pmultw"]

CHECK = r"""
#include <stdio.h>
#include <stdint.h>
#include "r5900_rt.h"
static uint64_t st = 0x9E3779B97F4A7C15ull;
static uint32_t rnd32(void)
{
    static const uint32_t edge[] = {0, 1, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu, 0x7FFF7FFFu, 0x80008000u, 0xFFFF0000u,
                                    0x0000FFFFu, 0x00008000u, 0x7FFF8000u, 0x80007FFFu, 0x7F7F7F7Fu, 0x80808080u,
                                    0x00FF00FFu, 0xFF00FF00u, 0x00010001u, 0x8000FFFFu};
    st ^= st << 13; st ^= st >> 7; st ^= st << 17;
    if ((st & 7) == 0) return edge[(st >> 8) % (sizeof edge / sizeof edge[0])];
    if ((st & 7) == 1) return (uint32_t)(st >> 20) & 0x0000FFFFu | ((st >> 50) & 1 ? 0xFFFF0000u : 0u);
    return (uint32_t)(st >> 16);
}
static uint64_t rnd64(void) { uint64_t a = rnd32(); return a | (uint64_t)rnd32() << 32; }
static long bad;
static void chk(const char *op, int k, R5900Reg128 r, uint64_t nl, uint64_t nu)
{
    if (r.d[0] != nl || r.d[1] != nu) {
        if (bad++ < 20) printf("MISMATCH %s %d: want %016llx %016llx got %016llx %016llx\n", op, k,
                               (unsigned long long)r.d[1], (unsigned long long)r.d[0], (unsigned long long)nu,
                               (unsigned long long)nl);
    }
}
#define T2(op) { R5900Reg128 r = mmi_##op(a, b); uint64_t nl, nu; mq_##op(&nl, &nu, a.d[0], a.d[1], b.d[0], b.d[1]); chk(#op, 0, r, nl, nu); }
#define T1(op) { R5900Reg128 r = mmi_##op(a); uint64_t nl, nu; mq_##op(&nl, &nu, a.d[0], a.d[1]); chk(#op, 0, r, nl, nu); }
#define TS(op) for (int sa = 0; sa < 32; sa++) { R5900Reg128 r = mmi_##op(a, sa); uint64_t nl, nu; mq_##op(&nl, &nu, a.d[0], a.d[1], sa); chk(#op, sa, r, nl, nu); }
#define TH(op) { R5900Reg128 d, h = hh, l = ll; mmi_##op(a, b, &d, &h, &l); uint64_t nl, nu, h0 = hh.d[0], h1 = hh.d[1], l0 = ll.d[0], l1 = ll.d[1]; \
    mq_##op(&nl, &nu, a.d[0], a.d[1], b.d[0], b.d[1], &h0, &h1, &l0, &l1); chk(#op, 0, d, nl, nu); \
    chk(#op "_hi", 1, h, h0, h1); chk(#op "_lo", 2, l, l0, l1); }
int main(void)
{
    long n = N_ITER;
    for (long it = 0; it < n; it++) {
        R5900Reg128 a, b, hh, ll;
        a.d[0] = rnd64(); a.d[1] = rnd64(); b.d[0] = rnd64(); b.d[1] = rnd64();
        hh.d[0] = rnd64(); hh.d[1] = rnd64(); ll.d[0] = rnd64(); ll.d[1] = rnd64();
        if ((it & 15) == 0) b = a;
/*TESTS*/
        { R5900Reg128 r = mmi_qfsrv(a, b, (uint32_t)it); uint64_t nl, nu; mq_qfsrv(&nl, &nu, a.d[0], a.d[1], b.d[0], b.d[1], (uint32_t)it); chk("qfsrv", (int)(it & 127), r, nl, nu); }
        { R5900Reg128 r = mmi_plzcw(a, b); uint64_t nl, nu; mq_plzcw(&nl, &nu, a.d[0], a.d[1], b.d[0], b.d[1]); chk("plzcw", 0, r, nl, nu); }
        { R5900Reg128 r = mmi_pmfhl_lh(hh, ll); uint64_t nl, nu; mq_pmfhl_lh(&nl, &nu, hh.d[0], hh.d[1], ll.d[0], ll.d[1]); chk("pmfhl_lh", 0, r, nl, nu); }
        { R5900Reg128 r = mmi_pmfhl_sh(hh, ll); uint64_t nl, nu; mq_pmfhl_sh(&nl, &nu, hh.d[0], hh.d[1], ll.d[0], ll.d[1]); chk("pmfhl_sh", 0, r, nl, nu); }
    }
    printf("checked %ld mismatches %ld\n", n, bad);
    return bad != 0;
}
"""


def _wsl(p):
    return config.posix_path(p)


def _run(script):
    return subprocess.run(config.bash_argv(script), env=dict(os.environ, MSYS_NO_PATHCONV="1"), capture_output=True)


@pytest.mark.wsl
def test_mq_helpers_equal_mmi(n_iter=200000):
    os.makedirs(OUT, exist_ok=True)
    tests = "\n".join(["        T2(%s)" % o for o in OPS2] + ["        T1(%s)" % o for o in OPS1] +
                      ["        TS(%s)" % o for o in OPSS] + ["        TH(%s)" % o for o in OPSH])
    open(os.path.join(OUT, "check.c"), "w", newline="\n").write(CHECK.replace("/*TESTS*/", tests))
    script = os.path.join(OUT, "check.sh")
    open(script, "w", newline="\n").write(
        "cd %s\ngcc -O2 -std=gnu11 -w -DN_ITER=%dL -I%s check.c -o check || exit 99\n./check\n"
        % (_wsl(OUT), n_iter, _wsl(os.path.join(ROOT, "runtime"))))
    p = _run(script)
    assert p.returncode == 0, (p.stdout + p.stderr).decode(errors="replace")[-3000:]
    assert b"mismatches 0" in p.stdout


# ---- generated code: v5s4ksuhxm vs v0 ---------------------------------------------------------------------------------
BASE, SIZE = 0x1000, 0x1000
T0, T1, T2, T3, T4, T5 = 8, 9, 10, 11, 12, 13
F = {  # mnemonic: (funct, sub) of the MMI encodings (r5900 decoder), rd, rs, rt
    "paddw": (0x08, 0x00), "psubw": (0x08, 0x01), "pcgtw": (0x08, 0x02), "pmaxw": (0x08, 0x03), "paddh": (0x08, 0x04),
    "psubh": (0x08, 0x05), "pcgth": (0x08, 0x06), "pmaxh": (0x08, 0x07), "psubb": (0x08, 0x09),
    "paddsw": (0x08, 0x10), "psubsw": (0x08, 0x11), "pextlw": (0x08, 0x12), "ppacw": (0x08, 0x13),
    "pextlh": (0x08, 0x16), "ppach": (0x08, 0x17), "pextlb": (0x08, 0x1A), "ppacb": (0x08, 0x1B),
    "padduw": (0x28, 0x10), "pextuw": (0x28, 0x12), "pextub": (0x28, 0x1A), "pceqw": (0x28, 0x02),
    "pminw": (0x28, 0x03), "pminh": (0x28, 0x07), "paddub": (0x28, 0x18), "psubub": (0x28, 0x19),
    "padduh": (0x28, 0x14), "pand": (0x09, 0x12), "pxor": (0x09, 0x13), "pcpyld": (0x09, 0x0E),
    "por": (0x29, 0x12), "pnor": (0x29, 0x13), "pcpyud": (0x29, 0x0E), "pinteh": (0x29, 0x0A),
    "pmulth": (0x09, 0x1C), "pmaddh": (0x09, 0x10), "phmadh": (0x09, 0x11), "pmultw": (0x09, 0x0C),
}
F1 = {"prot3w": (0x09, 0x1F), "pexew": (0x09, 0x1E), "prevh": (0x09, 0x1B), "pcpyh": (0x29, 0x1B),
      "pexcw": (0x29, 0x1E), "pabsw": (0x28, 0x01), "ppac5": (0x08, 0x1F)}


def op2(m, d, s, t):
    fn, sub = F[m]
    return mmi(fn, sub, d, s, t)


def op1(m, d, t):
    fn, sub = F1[m]
    return mmi(fn, sub, d, 0, t)


def mmi_shift(funct, d, t, sa):                          # PSLLH ... (MMI opcode 0x1C, funct, rt, rd, sa)
    return (0x1C << 26) | (t << 16) | (d << 11) | (sa << 6) | funct


SH = {"psllh": 0x34, "psrlh": 0x36, "psrah": 0x37, "psllw": 0x3C, "psrlw": 0x3E, "psraw": 0x3F}


def pmfhl(d, fmt):                                       # PMFHL.fmt rd (MMI0 funct 0x30, sa = fmt)
    return (0x1C << 26) | (d << 11) | (fmt << 6) | 0x30


def pmthi(s): return mmi(0x29, 0x08, 0, s, 0)
def pmtlo(s): return mmi(0x29, 0x09, 0, s, 0)
def pmfhi(d): return mmi(0x09, 0x08, d, 0, 0)
def pmflo(d): return mmi(0x09, 0x09, d, 0, 0)
def plzcw(d, s): return (0x1C << 26) | (s << 21) | (d << 11) | 0x04
def mtsab(s, imm): return (0x01 << 26) | (s << 21) | (0x18 << 16) | (imm & 0xFFFF)
def qfsrv(d, s, t): return mmi(0x29, 0x1B, d, s, t) if False else (0x1C << 26) | (s << 21) | (t << 16) | (d << 11) | (0x1B << 6) | 0x28
def psllvw(d, t, s): return (0x1C << 26) | (s << 21) | (t << 16) | (d << 11) | (0x02 << 6) | 0x09


def _case2(names):
    """lq T0/T1 from the pattern area, each op into T2, stored; plus an in-place form (d = s)."""
    code = [lq(T0, 0, A0), lq(T1, 16, A0)]
    k = 0
    for m in names:
        code += [op2(m, T2, T0, T1), sq(T2, 16 * k, A1)]
        k += 1
    code += [op2(names[0], T0, T0, T1), sq(T0, 16 * k, A1), jr(RA), NOP]
    return code


ALL2 = [m for m in F if m not in ("pmulth", "pmaddh", "phmadh", "pmultw")]
CASES = {
    "A": (0x1000, _case2(ALL2[:18])),
    "B": (0x1200, _case2(ALL2[18:])),
    "C": (0x1400, [lq(T0, 0, A0), lq(T1, 32, A0)] +
          sum(([op1(m, T2, T0), sq(T2, 16 * k, A1)] for k, m in enumerate(F1)), []) +
          sum(([mmi_shift(f, T3, T1, sa), sq(T3, 16 * (len(F1) + k), A1)]
               for k, (f, sa) in enumerate((f, sa) for f in SH.values() for sa in (0, 5, 15))), []) +
          [jr(RA), NOP]),
    "D": (0x1600, [lq(T0, 0, A0), lq(T1, 48, A0), lq(T4, 16, A0), pmthi(T4), lq(T5, 32, A0), pmtlo(T5),
                   op2("pmaddh", T2, T0, T1), sq(T2, 0, A1), pmfhi(T3), sq(T3, 16, A1), pmflo(T3), sq(T3, 32, A1),
                   op2("pmulth", T2, T1, T0), sq(T2, 48, A1), pmfhl(T3, 3), sq(T3, 64, A1),
                   pmfhl(T3, 4), sq(T3, 80, A1), op2("phmadh", T2, T0, T0), sq(T2, 96, A1), pmfhi(T3), sq(T3, 112, A1),
                   op2("pmultw", T2, T0, T1), sq(T2, 128, A1), pmflo(T3), sq(T3, 144, A1), pmfhi(T3),
                   sq(T3, 160, A1), op2("pmaddh", 0, T1, T1), pmfhl(T3, 3), sq(T3, 176, A1), jr(RA), NOP]),
    "E": (0x1800, [lq(T0, 0, A0), lq(T1, 16, A0), lq(T2, 32, A0), plzcw(T2, T0), sq(T2, 0, A1),
                   mtsab(0, 3), qfsrv(T3, T0, T1), sq(T3, 16, A1), mtsab(0, 13), qfsrv(T3, T1, T0), sq(T3, 32, A1),
                   psllvw(T4, T0, T1), sq(T4, 48, A1), op2("paddw", T0, T0, T0), op2("pextlb", T1, T0, T1),
                   op2("pcpyud", T1, T1, T1), sq(T1, 64, A1), jr(RA), NOP]),
}
SEEDS = sorted(a for a, _c in CASES.values())
CODE = [(0x1000, 0x1A00)]

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fenv.h>
#include "r5900_rt.h"
#include "unit_image.h"
#include "unit_rc.h"
#ifdef RMB_CHECK
void rmb_mismatch(uint32_t base, int32_t off) { (void)base; (void)off; }
#endif
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t val)
{ (void)c; printf("FATAL %s %x %x\n", what, pc, val); exit(1); }
#define WIN 0x02000000u
static uint8_t *buf;
static R5900Ctx c __attribute__((aligned(16)));
static void run(const char *tag, void (*fn)(R5900Ctx *))
{
    uint8_t *ram = buf + RMB_GUARD;
    memset(ram, 0, 0x8000);
    memcpy(ram + 0x1000, unit_image, sizeof unit_image);
    static const uint32_t pat[16] = {0x7FFF8001u, 0x80000000u, 0xC0400000u, 0x80000001u, 0x12345678u, 0x9ABCDEF0u,
                                     0x0F0F0F0Fu, 0xF0F0F0F0u, 0x41200000u, 0xBF000000u, 0x7F7FFFFFu, 0x00000001u,
                                     0xDEADBEEFu, 0x01234567u, 0x89ABCDEFu, 0x7FFFFFFFu};
    memcpy(ram + 0x4000, pat, sizeof pat);
    memset(&c, 0, sizeof c);
    c.ram = ram; c.ram_mask = WIN - 1;
    c.r[29].d[0] = 0x8000; c.r[31].d[0] = 0xDEAD0000;
    c.r[4].d[0] = 0x4000; c.r[5].d[0] = 0x6000;
    fn(&c);
    printf("%s out=", tag);
    for (int j = 0; j < 768; j++) printf("%02x", ram[0x6000 + j]);
    printf(" hilo=%016llx%016llx%016llx%016llx\n", (unsigned long long)c.hi.d[0], (unsigned long long)c.hi.d[1],
           (unsigned long long)c.lo.d[0], (unsigned long long)c.lo.d[1]);
}
int main(void)
{
    fesetround(FE_TOWARDZERO);
    buf = malloc(RMB_GUARD + WIN + RMB_GUARD);
    if (!buf) return 2;
/*CALLS*/
    return 0;
}
"""


def image():
    mem = bytearray(SIZE)
    for a, code in CASES.values():
        for k, w in enumerate(code):
            struct.pack_into("<I", mem, a - BASE + 4 * k, w)
    seg = Segment(vaddr=BASE, filesz=SIZE, memsz=SIZE, flags=7, data=bytes(mem))
    return Image(path="<unit>", entry=BASE, gp=0, segments=[seg], overlay_slots=[])


def options(variant, img, funcs):
    if variant == "v0":
        return {}
    return {"cache": True, "fpu_fast": True, "abi": True, "narrow": narrowing_plan(img, funcs, abi=True,
            roots=set(SEEDS)), "livein": argument_livein(img, funcs), "v5": backend_c.V5_STEPS[variant]}


def generate(variant):
    img = image()
    fs = discover_functions(img, CODE, extra_seeds=SEEDS)
    return img, emit_program(img, fs, roots=SEEDS, **options(variant, img, fs.functions))


def test_encodings():
    seen = set()
    for _n, (a, code) in CASES.items():
        seen.update(decode(w, a + 4 * k).mnem for k, w in enumerate(code))
    want = set(F) | set(F1) | set(SH) | {"pmthi", "pmtlo", "pmfhi", "pmflo", "pmfhl.lh", "pmfhl.sh", "plzcw", "qfsrv",
                                         "psllvw", "mtsab"}
    assert want <= seen, sorted(want - seen)


def test_local_forms_in_the_generated_code():
    _img, (src, _h) = generate("v5s4ksuhxm")
    _img, (ref, _h) = generate("v5s4ksuhx")
    assert "mmi_pextlb(c->r[" in ref                                       # the base variant is unchanged
    for m in set(F) | set(F1) | set(SH):
        assert "mmi_%s(c->r" % m not in src, m
    assert "mq_pextlb(" in src and "mq_pmaddh(" in src and "x_ = mmi_paddub(" in src


def build_and_run(tag, variant):
    img, (src, header) = generate(variant)
    out = os.path.join(OUT, tag)
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "unit_rc.c"), "w", newline="\n", encoding="ascii").write(src)
    open(os.path.join(out, "unit_rc.h"), "w", newline="\n", encoding="ascii").write(header)
    data = img.read(BASE, SIZE)
    open(os.path.join(out, "unit_image.h"), "w", newline="\n", encoding="ascii").write(
        "static const unsigned char unit_image[%d] = {%s};\n" % (SIZE, ",".join(str(b) for b in data)))
    calls = "\n".join('    run("%s", fn_%08x);' % (n, a) for n, (a, _c) in CASES.items())
    open(os.path.join(out, "unit_main.c"), "w", newline="\n", encoding="ascii").write(
        HARNESS.replace("/*CALLS*/", calls))
    script = os.path.join(out, "run.sh")
    open(script, "w", newline="\n", encoding="ascii").write(
        "cd %s\nrm -f unit\ngcc -O2 -std=gnu11 -w -frounding-math -ffp-contract=off -DRMB_CHECK -I%s -I. unit_main.c "
        "unit_rc.c %s -lm -o unit || exit 99\n./unit\n" % (
            _wsl(out), _wsl(os.path.join(ROOT, "runtime")), _wsl(os.path.join(ROOT, "runtime", "r5900_rt.c"))))
    p = _run(script)
    assert p.returncode == 0, (p.stdout + p.stderr).decode(errors="replace")[-3000:]
    # memory only: HI / LO are no ABI state (v5 keeps them in locals; the case stores PMFHI / PMFLO / PMFHL results)
    return dict(ln.split(" hilo=")[0].split(" ", 1) for ln in p.stdout.decode().splitlines())


@pytest.mark.wsl
def test_mmil_equals_v0():
    ref = build_and_run("v0", "v0")
    assert len(ref) == len(CASES)
    for variant in ("v5s4ksuhx", "v5s4ksuhxm"):
        assert build_and_run(variant, variant) == ref, variant
