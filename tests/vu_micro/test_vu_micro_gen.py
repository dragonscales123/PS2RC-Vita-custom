"""VU0 microcode translator (ps2rc.vu.micro_gen): decoder, VIF-chain extraction, timing resolution, and the generated
C (both register modes) against a cycle-level reference simulator with exact arithmetic on random microprograms and
random register states. Synthetic only."""
import os
import shutil
import struct
import subprocess

import pytest

from ps2rc import config
from ps2rc.vu import micro_gen as G
from ps2rc.vu.micro_gen_isa import decode, decode_program, text
from vu_testlib import (up, lo, LOWER_NOP, to_bytes, random_program, random_state, Sim, Vu1Window, rnd, ONE, fmul,
                        fadd)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))


def wsl_path(p):
    """The path a shell script sees: as it is on Linux, /mnt/<drive>/... through WSL (Windows)."""
    return config.posix_path(os.path.abspath(p))


# ---------------------------------------------------------------------------------------------- decoder / chain
def test_encoder_and_decoder_agree():
    m = decode(lo("IADDIU", it=6, is_=0, imm=0xE0), up("MADD", 1, 10, 0, 10, bc=2))
    assert "maddbc.w vf10, vf00, vf10z" in text(m) and "iaddiu vi06, vi00, 0xe0" in text(m)
    m = decode(0x3F000000, up("MUL", 14, 10, 17, 12, i=True))
    assert m.ibit and m.lo is None and "loi 0x3f000000" in text(m)
    m = decode(lo("DIV", fs=9, fsf=3, ft=8, ftf=3), up("CLIP", 14, 0, 17, 3, e=True))
    assert m.ebit and "div Q, vf09w, vf08w" in text(m) and "clipw.xyz vf17, vf03w" in text(m)
    assert decode(LOWER_NOP, up("OPMULA", 14, 0, 8, 5)).up.base == "OPMULA"
    assert decode(lo("FMAND", it=5, is_=6), up("NOP")).lo.name == "FMAND"
    assert decode(lo("BAL", it=15, imm=-3), up("NOP")).lo.imm == -3


def test_mr32_reads_the_next_lane():
    # mask bits: x 8, y 4, z 2, w 1; lane i reads lane (i + 1) & 3: z <- w, w <- x, x <- y
    assert decode(lo("MR32", dest=2, ft=5, fs=20), up("NOP")).lo.vf_reads() == [(20, 1)]
    assert decode(lo("MR32", dest=1, ft=5, fs=20), up("NOP")).lo.vf_reads() == [(20, 8)]
    assert decode(lo("MR32", dest=12, ft=5, fs=20), up("NOP")).lo.vf_reads() == [(20, 6)]


def test_vif_chain_extraction():
    prog = [(LOWER_NOP, up("NOP")) for _ in range(5)]
    code = to_bytes(prog)
    mem = bytearray(0x100)
    # CNT tag (qwc covering MPG data), TTE upper half: VIF NOP + MPG num 5 addr 2
    qwc = (len(code) + 15) // 16
    struct.pack_into("<QII", mem, 0, (1 << 28) | qwc, 0, (0x4A << 24) | (5 << 16) | 2)
    mem[16:16 + len(code)] = code
    end = 16 + 16 * qwc
    struct.pack_into("<Q", mem, end, 7 << 28)
    out = G.extract_mpg(lambda a, n: bytes(mem[a:a + n]), 0)
    assert out[16:] == code and out[:16] == bytes(16)


def _fmand_src(prog):
    ex = G.Expander(decode_program(to_bytes(prog)))
    ex.expand(0)
    rd = [n for n in ex.nodes if n.m.lo is not None and n.m.lo.name == "FMAND"]
    assert len(rd) == 1
    return rd[0].mac_src


def test_static_flag_resolution_reads_the_producer_four_cycles_back():
    end = [(LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, up("NOP"))]
    # A, B, C, nop, FMAND: the reader issues 4 cycles after A -> A's flags (pc 0)
    p1 = [(LOWER_NOP, up("ADD", 15, 1, 4, 5)), (LOWER_NOP, up("ADD", 15, 2, 4, 5)),
          (LOWER_NOP, up("ADD", 15, 3, 4, 5)), (LOWER_NOP, up("NOP")), (lo("FMAND", it=1, is_=7), up("NOP"))]
    assert _fmand_src(p1 + end) == 0
    # A, B, MOVE (independent), FMAND: issued 3 cycles after A -> still the caller's MAC (-1)
    p2 = [(LOWER_NOP, up("ADD", 15, 1, 4, 5)), (LOWER_NOP, up("ADD", 15, 2, 4, 5)),
          (lo("MOVE", dest=15, ft=20, fs=9), up("NOP")), (lo("FMAND", it=1, is_=7), up("NOP"))]
    assert _fmand_src(p2 + end) == -1
    # the MOVE reads B's result: it stalls 3 cycles, so the reader then sees B (pc 1)
    p3 = list(p2)
    p3[2] = (lo("MOVE", dest=15, ft=20, fs=2), up("NOP"))
    assert _fmand_src(p3 + end) == 1


def test_unsupported_is_reported():
    from vu_testlib import lo_sp
    prog = [(lo_sp(124, fs=1), up("NOP")), (LOWER_NOP, up("NOP", e=True)),      # ESIN (EFU): refused
            (LOWER_NOP, up("NOP"))]
    with pytest.raises(G.Unsupported):
        G.translate(to_bytes(prog), [0], "t")


def test_reference_arithmetic_rounds_toward_zero():
    from fractions import Fraction
    from vu_testlib import bits
    third = bits(Fraction(1, 3))                   # 1/3 toward zero: mantissa ...AAA, not ...AAB
    assert third & 0x7FFFFF == int("10" * 11, 2) and fmul(third, ONE) == third
    assert fadd(ONE, (127 - 24) << 23) == ONE      # 1 + 2^-24: toward zero
    assert fmul(1 << 23, 126 << 23) == 0           # 2^-126 * 0.5: flushed
    assert fmul(0x7F7FFFFF, 128 << 23) == 0x7F7FFFFF


# ---------------------------------------------------------------------------------------------- generated C vs reference
DRIVER = r"""
#include <fenv.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <xmmintrin.h>
#include "r5900_rt.h"
#include "cases.h"
int tprog(R5900Ctx *c, uint32_t addr);
uint8_t *rt_vu0_mem;
static jmp_buf fatal_jb;
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t value)
{
    (void)c; (void)what; (void)pc; (void)value;
    longjmp(fatal_jb, 1);
}
int main(void)
{
    fesetround(FE_TOWARDZERO);
    _mm_setcsr((_mm_getcsr() & ~0x0040u) | 0x8000u);         /* flush to zero, no denormals-are-zero */
    static R5900Ctx c;
    static uint8_t mem[4096];
    rt_vu0_mem = mem;
    for (int k = 0; k < NCASES; k++) {
        const uint32_t *s = cases[k];
        memset(&c.vu0, 0, sizeof c.vu0);
        for (int r = 1; r < 32; r++) for (int i = 0; i < 4; i++) c.vu0.vf[r].w[i] = s[4 * r + i];
        for (int i = 0; i < 4; i++) c.vu0.acc.w[i] = s[128 + i];
        for (int r = 1; r < 16; r++) c.vu0.vi[r] = s[132 + r];
        c.vu0.vi[21] = s[148]; c.vu0.vi[22] = s[149]; c.vu0.vi[17] = s[150]; c.vu0.vi[18] = s[151];
        c.vu0.vi[16] = s[152];
        memcpy(mem, s + 153, 4096);
        if (setjmp(fatal_jb)) { printf("K%d fatal\n", k); continue; }
        if (tprog(&c, 0)) { printf("K%d unknown entry\n", k); continue; }
        printf("K%d", k);
        for (int r = 1; r < 32; r++) for (int i = 0; i < 4; i++) printf(" %08x", c.vu0.vf[r].w[i]);
        for (int i = 0; i < 4; i++) printf(" %08x", c.vu0.acc.w[i]);
        for (int r = 1; r < 16; r++) printf(" %04x", c.vu0.vi[r] & 0xFFFFu);
        printf(" %08x %08x %04x %06x %x", c.vu0.vi[21], c.vu0.vi[22], c.vu0.vi[17] & 0xFFFFu,
               c.vu0.vi[18] & 0xFFFFFFu, c.vu0.vi[26]);
        for (int i = 0; i < 1024; i++) { uint32_t v; memcpy(&v, mem + 4 * i, 4); printf(" %08x", v); }
        printf("\n");
    }
    return 0;
}
"""


def _expect(o):
    return " ".join(["%08x" % o["vf"][r][i] for r in range(1, 32) for i in range(4)] +
                    ["%08x" % v for v in o["acc"]] + ["%04x" % (o["vi"][r] & 0xFFFF) for r in range(1, 16)] +
                    ["%08x" % o["i"], "%08x" % o["q"], "%04x" % (o["mac"] & 0xFFFF), "%06x" % (o["clip"] & 0xFFFFFF),
                     "%x" % o["tpc"]] + ["%08x" % v for v in o["mem"]])


def _flat(st):
    w = [0] * (153 + 1024)
    for r in range(32):
        for i in range(4):
            w[4 * r + i] = st["vf"][r][i]
    w[128:132] = st["acc"]
    for r in range(16):
        w[132 + r] = st["vi"][r]
    w[148], w[149], w[150], w[151], w[152] = st["i"], st["q"], st["mac"], st["clip"], st["status"]
    w[153:] = st["mem"]
    return w


@pytest.mark.wsl
@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5, 6])
@pytest.mark.parametrize("mode", ["memory", "locals", "dynamic"])
@pytest.mark.parametrize("mem,loop", [(0.0, 0), (0.4, 0), (0.0, 3)], ids=["mixed", "memory-dense", "loop"])
def test_generated_c_matches_the_reference(tmp_path, seed, mode, mem, loop):
    r = rnd(seed)
    prog = None
    for attempt in range(20):                       # skip the (rare) programs the translator refuses
        prog = random_program(r, n=40 if loop else 80, mem=mem, loop=loop)
        code = to_bytes(prog)
        try:
            src, stats = G.translate(code, [0], "tprog", "memory" if mode == "dynamic" else mode,
                                     timing="dynamic" if mode == "dynamic" else "static")
            break
        except G.Unsupported:
            prog = None
    assert prog is not None
    sim = Sim(code)
    cases, exp = [], {}
    for k in range(64):
        st = random_state(r)
        cases.append(_flat(st))
        try:
            exp["K%d" % k] = _expect(sim.run(st, 0))
        except Vu1Window:
            exp["K%d" % k] = "fatal"
    d = tmp_path
    (d / "tprog.c").write_text(src, newline="\n")
    (d / "driver.c").write_text(DRIVER, newline="\n")
    NL = chr(10)
    with open(d / "cases.h", "w", newline=NL) as f:
        f.write("#define NCASES %d" % len(cases) + NL)
        f.write("static const uint32_t cases[][153 + 1024] = {%s};" % ",".join(
            "{%s}" % ",".join("0x%xu" % v for v in c) for c in cases) + NL)
    rt = wsl_path(os.path.join(ROOT, "runtime"))
    script = ("set -e\ncd %s\ngcc -O2 -std=gnu11 -frounding-math -ffp-contract=off -fno-fast-math -fno-math-errno "
              "-Wall -Wno-unused-label -I%s -I. -o t driver.c tprog.c -lm\n./t\n" % (wsl_path(str(d)), rt))
    (d / "run.sh").write_text(script, newline="\n")
    if os.name == "nt" and not shutil.which("wsl.exe"):
        pytest.skip("needs WSL")
    p = subprocess.run(config.bash_argv(str(d / "run.sh")),
                       env=dict(os.environ, MSYS_NO_PATHCONV="1"), capture_output=True)
    assert p.returncode == 0, p.stderr.decode(errors="replace")[-3000:]
    got = dict(l.split(" ", 1) for l in p.stdout.decode().splitlines() if l.startswith("K"))
    bad = [k for k in exp if got.get(k) != exp[k]]
    if bad:
        a, b = exp[bad[0]].split(), got.get(bad[0], "").split()
        names = ["vf%02d%s" % (r_, "xyzw"[i]) for r_ in range(1, 32) for i in range(4)] + \
            ["acc" + c for c in "xyzw"] + ["vi%02d" % r_ for r_ in range(1, 16)] + ["I", "Q", "MAC", "clip", "TPC"] + \
            ["mem%03x" % (4 * i) for i in range(1024)]
        diff = [(names[i], a[i], b[i] if i < len(b) else None) for i in range(len(a)) if i >= len(b) or a[i] != b[i]]
        pytest.fail("%d of %d states differ; first %s: %s" % (len(bad), len(exp), bad[0], diff[:8]))


# ---------------------------------------------------------------------------------------------- runaway guard
GUARD_DRIVER = r"""
#include <stdio.h>
#include <string.h>
#include "r5900_rt.h"
int tprog(R5900Ctx *c, uint32_t addr);
uint8_t *rt_vu0_mem, *rt_vu1_mem;
uint32_t rt_vu1_top, rt_vu1_itop, rt_vu0_itop;
void rt_vu1_xgkick(R5900Ctx *c, uint32_t qw) { (void)c; (void)qw; }
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t value)
{
    (void)c; printf("fatal %s %x %x\n", what, pc, value);
}
int main(void)
{
    static R5900Ctx c;
    static uint8_t mem[16384];
    rt_vu1_mem = mem;
    for (int k = 0; k < 2; k++) {                     /* twice: the count starts again at each call */
        memset(&c.vu0, 0, sizeof c.vu0);
        c.vu0.vi[2] = 50;
        c.vu_backedges = 12345;
        int r = tprog(&c, 0);
        printf("r=%d n=%u vi1=%u tpc=%x\n", r, c.vu_backedges, c.vu0.vi[1] & 0xFFFFu, c.vu0.vi[26]);
    }
    return 0;
}
"""


def _guard_run(tmp_path, prog, mode, limit):
    code = to_bytes(prog)
    src, _ = G.translate(code, [0], "tprog", "memory" if mode == "dynamic" else mode, vu=1,
                         timing="dynamic" if mode == "dynamic" else "static", backedge_limit=limit)
    d = tmp_path
    (d / "tprog.c").write_text(src, newline="\n")
    (d / "driver.c").write_text(GUARD_DRIVER, newline="\n")
    rt = wsl_path(os.path.join(ROOT, "runtime"))
    script = ("set -e\ncd %s\ngcc -O2 -std=gnu11 -ffp-contract=off -Wall -Wno-unused-label -I%s -I. -o t driver.c "
              "tprog.c -lm\ntimeout 20 ./t\n" % (wsl_path(str(d)), rt))
    (d / "run.sh").write_text(script, newline="\n")
    p = subprocess.run(config.bash_argv(str(d / "run.sh")), env=dict(os.environ, MSYS_NO_PATHCONV="1"),
                       capture_output=True)
    assert p.returncode == 0, (p.stdout + p.stderr).decode(errors="replace")[-3000:]
    lines = p.stdout.decode().split()
    return src, [dict(f.split("=") for f in lines[k:k + 4]) for k in range(0, len(lines), 4)]


@pytest.mark.wsl
@pytest.mark.parametrize("mode", ["memory", "locals", "dynamic"])
def test_runaway_guard_ends_an_endless_loop(tmp_path, mode):
    # 0: vi1 += 1, vf1 += vf2   1: B back to 0   2: delay slot   3: E-bit (never reached)
    prog = [(lo("IADDIU", it=1, is_=1, imm=1), up("ADD", 15, 1, 1, 2)),
            (lo("B", imm=0 - 2), up("NOP")),
            (LOWER_NOP, up("NOP")),
            (LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, up("NOP"))]
    src, runs = _guard_run(tmp_path, prog, mode, 1000)
    assert "MG_BACK(" in src and "runaway_:" in src
    for r in runs:                                   # ended by the guard, the count = the limit + 1, the registers kept
        assert r["r"] == "2" and r["n"] == "1001" and r["tpc"] in ("0", "1")    # TPC: in the loop
        assert 1000 < int(r["vi1"]) < 5000 and r == runs[0]    # (one counted jump may close several iterations)


@pytest.mark.wsl
@pytest.mark.parametrize("mode", ["memory", "locals", "dynamic"])
def test_runaway_guard_lets_a_finite_loop_end(tmp_path, mode):
    # 0: vi1 += 1   1: IBNE vi1, vi2 (= 50) back to 0   2: delay slot   3: E-bit
    prog = [(lo("IADDIU", it=1, is_=1, imm=1), up("NOP")),
            (lo("IBNE", it=2, is_=1, imm=0 - 2), up("NOP")),
            (LOWER_NOP, up("NOP")),
            (LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, up("NOP"))]
    _, runs = _guard_run(tmp_path, prog, mode, 1000)
    for r in runs:
        assert r["r"] == "0" and r["vi1"] == "50" and 0 < int(r["n"]) < 50 and r["tpc"] == "5"
    _, runs = _guard_run(tmp_path, prog, mode, 10)    # a limit below the loop's count ends it early
    assert all(r["r"] == "2" and r["n"] == "11" and int(r["vi1"]) < 50 for r in runs)


def test_runaway_guard_off_keeps_the_old_output():
    prog = [(lo("IADDIU", it=1, is_=1, imm=1), up("NOP")), (lo("B", imm=0 - 2), up("NOP")), (LOWER_NOP, up("NOP")),
            (LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, up("NOP"))]
    src, _ = G.translate(to_bytes(prog), [0], "tprog", vu=1, backedge_limit=0)
    assert "MG_BACK" not in src and "vu_backedges" not in src and "hop < 65536" in src


# ---------------------------------------------------------------------------------------------- JR targets
JR_DRIVER = r"""
#include <stdio.h>
#include <string.h>
#include "r5900_rt.h"
int tprog(R5900Ctx *c, uint32_t addr);
uint8_t *rt_vu0_mem, *rt_vu1_mem;
uint32_t rt_vu1_top, rt_vu1_itop, rt_vu0_itop;
void rt_vu1_xgkick(R5900Ctx *c, uint32_t qw) { (void)c; (void)qw; }
void rt_fatal(R5900Ctx *c, const char *what, uint32_t pc, uint32_t value)
{
    (void)c; printf("fatal %s %x %x\n", what, pc, value);
}
int main(void)
{
    static R5900Ctx c;
    static uint8_t mem[16384];
    rt_vu0_mem = rt_vu1_mem = mem;
    for (unsigned t = 4; t <= 6; t += 2) {            /* the word the program jumps through: 4 (no translation), 6 */
        memset(&c.vu0, 0, sizeof c.vu0);
        memcpy(mem + 27 * 16, &t, 4);
        int r = tprog(&c, 0);
        printf("r=%d vi1=%x tpc=%x\n", r, c.vu0.vi[1] & 0xFFFFu, c.vu0.vi[26]);
    }
    return 0;
}
"""


def _jr_spill_prog():
    # 0: ilw.x vi07, 27(vi00)   2: jr vi07   4: vi01 = 0x11, E   6: vi01 = 0x22, E
    # 8: iaddiu vi12, vi00, 6 / 9: isw.x vi12, 27(vi00) - never run: the only source of vi07's value 6 (a spill)
    return [(lo("ILW", it=7, is_=0, imm=27, dest=8), up("NOP")), (LOWER_NOP, up("NOP")),
            (lo("JR", is_=7), up("NOP")), (LOWER_NOP, up("NOP")),
            (lo("IADDIU", it=1, is_=0, imm=0x11), up("NOP", e=True)), (LOWER_NOP, up("NOP")),
            (lo("IADDIU", it=1, is_=0, imm=0x22), up("NOP", e=True)), (LOWER_NOP, up("NOP")),
            (lo("IADDIU", it=12, is_=0, imm=6), up("NOP")), (lo("ISW", it=12, is_=0, imm=27, dest=8), up("NOP")),
            (LOWER_NOP, up("NOP", e=True)), (LOWER_NOP, up("NOP"))]


def test_jr_candidates_follow_moves_and_spills():
    prog = decode_program(to_bytes(_jr_spill_prog()))
    assert G.jr_candidates(prog)[7] == {6}
    p2 = decode_program(to_bytes([(lo("IADDIU", it=3, is_=0, imm=2), up("NOP")),
                                  (lo("IADD", id_=5, is_=3, it=0), up("NOP")),
                                  (lo("IOR", id_=6, is_=0, it=5), up("NOP")),
                                  (lo("IADDIU", it=7, is_=6, imm=0), up("NOP")),
                                  (lo("JR", is_=7), up("NOP")), (LOWER_NOP, up("NOP", e=True)),
                                  (LOWER_NOP, up("NOP"))]))
    c = G.jr_candidates(p2)
    assert c[5] == c[6] == c[7] == {2}


@pytest.mark.wsl
@pytest.mark.parametrize("mode", ["memory", "locals", "dynamic"])
def test_jr_through_a_spilled_target(tmp_path, mode):
    # the target stored to data memory and loaded back (a routine picked by set-up flags, called from the vertex loop):
    # translated; a value with no translation ends the program (guard on: result 3, TPC = the value)
    src, runs = _guard_run_jr(tmp_path, _jr_spill_prog(), mode, 1000)
    assert "case 0x6:" in src and "fatal" not in "".join(str(r) for r in runs)
    assert runs[0] == {"r": "3", "vi1": "0", "tpc": "4"}
    assert runs[1]["r"] == "0" and runs[1]["vi1"] == "22"
    src, runs = _guard_run_jr(tmp_path, _jr_spill_prog(), mode, 0)    # guard off: the old fatal
    assert "rt_fatal(c, \"vu jr target\"" in src and runs[0] == {"fatal": "vu jr target 0 4"}
    assert runs[-1]["r"] == "0" and runs[-1]["vi1"] == "22"


def _guard_run_jr(tmp_path, prog, mode, limit):
    src, _ = G.translate(to_bytes(prog), [0], "tprog", "memory" if mode == "dynamic" else mode, vu=1,
                         timing="dynamic" if mode == "dynamic" else "static", backedge_limit=limit)
    d = tmp_path
    (d / "tprog.c").write_text(src, newline="\n")
    (d / "driver.c").write_text(JR_DRIVER, newline="\n")
    rt = wsl_path(os.path.join(ROOT, "runtime"))
    script = ("set -e\ncd %s\ngcc -O2 -std=gnu11 -ffp-contract=off -Wall -Wno-unused-label -I%s -I. -o t driver.c "
              "tprog.c -lm\ntimeout 20 ./t\n" % (wsl_path(str(d)), rt))
    (d / "run.sh").write_text(script, newline="\n")
    p = subprocess.run(config.bash_argv(str(d / "run.sh")), env=dict(os.environ, MSYS_NO_PATHCONV="1"),
                       capture_output=True)
    assert p.returncode == 0, (p.stdout + p.stderr).decode(errors="replace")[-3000:]
    out = p.stdout.decode()
    runs = [dict(f.split("=") for f in l.split()) for l in out.splitlines() if l.startswith("r=")]
    if "fatal" in out:
        runs.insert(0, {"fatal": out.split("fatal", 1)[1].split("\n")[0].strip()})
    return src, runs
