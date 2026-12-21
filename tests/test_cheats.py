"""The cheat engine (hle/core/hle_cheats.c): PCSX2 .pnach codes applied to guest RAM, against values worked out from
PCSX2's pcsx2/Patch.cpp (handle_extended_t); the code-range guard and the built-in program patches (rc_cheat_bits);
and the translator side's list parser (ps2rc/pipeline/cheats.py; its function versions are checked on a real
translation: host RAMHASH / frames with every flag off, each cheat on its own).

The engine is compiled standalone with a stub hle.h: 1 MB of guest RAM, the translated code at [0x10000, 0x20000).
"""
import os
import shutil
import struct
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "build", "unit_cheats")

STUB_H = r"""
#ifndef HLE_H
#define HLE_H
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define HLE_SPR_SIZE 0x4000u
#define HLE_CODE_LO 0x10000u
#define HLE_CODE_HI 0x20000u
extern uint8_t *hle_ram, *hle_spr;
extern uint32_t hle_ram_end;
extern uint64_t hle_frame;
extern int n_writes;
#define LOG(...) printf(__VA_ARGS__)
static inline void hle_ram_writing(const void *p, uint32_t n) { (void)p; (void)n; }
static inline void hle_ram_wrote(const void *p, uint32_t n) { (void)p; n_writes += (int)n; }
#endif
"""

MAIN_C = r"""
#include <stdlib.h>
#include "hle.h"
#include "hle_cheats.h"
uint8_t *hle_ram, *hle_spr;
uint32_t hle_ram_end = 0x100000;
uint64_t hle_frame;
int n_writes;
#ifdef WITH_PROG
const uint32_t *rc_cheat_prog(int *nwords, int *ncheats, const char *const **names)
{
    static const uint32_t w[] = {0x10100u, 0x24020001u, 0x8c820000u, 0u,  0x10104u, 0x00000000u, 0x10400003u, 0u,
                                 0x10200u, 0x3c01461cu, 0x3c014334u, 1u};
    static const char *const n[] = {"two words", "one word"};
    *nwords = 3; *ncheats = 2; *names = n;
    return w;
}
int nat_on[2];
const HleCheatNative *hle_pack_cheat_natives(int *n)
{
    static const HleCheatNative t[] = {{"By Name", 0, 0, &nat_on[0]}, {"by word", 0x10300u, 0u, &nat_on[1]}};
    *n = 2;
    return t;
}
#endif
int main(int argc, char **argv)
{
    hle_ram = calloc(1, 0x100000);
    hle_spr = calloc(1, 0x4000);
    for (int i = 0; i < 0x100000; i++) hle_ram[i] = (uint8_t)(i * 7 + 3);
    int nv = atoi(argv[2]);
    char *av[] = {"x", "--pnach", argv[1], "--cheats", argv[3]};
    for (int i = 1; i < 5; i++) hle_cheats_arg(5, av, &i);
    hle_cheats_init(NULL);
    for (int f = 0; f < nv; f++) { hle_frame++; if (hle_cheats_active) hle_cheats_vblank(); }
    printf("BITS %08x\n", rc_cheat_bits);
#ifdef WITH_PROG
    printf("NATIVE %d %d\n", nat_on[0], nat_on[1]);
#endif
    FILE *o = fopen(argv[4], "wb");
    fwrite(hle_ram, 1, 0x100000, o);
    fwrite(hle_spr, 1, 0x4000, o);
    fclose(o);
    return 0;
}
"""


def _build(prog):
    d = os.path.join(OUT, "prog" if prog else "plain")
    os.makedirs(d, exist_ok=True)
    for f in ("hle_cheats.c", "hle_cheats.h"):
        shutil.copy(os.path.join(ROOT, "hle", "core", f), d)
    open(os.path.join(d, "hle.h"), "w").write(STUB_H)
    open(os.path.join(d, "main.c"), "w").write(MAIN_C)
    exe = os.path.join(d, "eng")
    r = subprocess.run(["gcc", "-O1", "-std=gnu11", "-Wall", "-Wno-unused-variable", "-I" + d, "-o", exe,
                        os.path.join(d, "main.c"), os.path.join(d, "hle_cheats.c")] + (["-DWITH_PROG"] if prog else []),
                       capture_output=True, text=True)
    if r.returncode:
        pytest.fail(r.stderr)
    return exe


@pytest.fixture(scope="module")
def eng():
    if not shutil.which("gcc"):
        pytest.skip("no gcc")
    return {False: _build(False), True: _build(True)}


def init(a):
    return (a * 7 + 3) & 0xFF


def w8(m, a):
    return m[a]


def w16(m, a):
    return struct.unpack_from("<H", m, a)[0]


def w32(m, a):
    return struct.unpack_from("<I", m, a)[0]


def i32(a):
    return init(a) | init(a + 1) << 8 | init(a + 2) << 16 | init(a + 3) << 24


def run(eng, text, frames=1, on="1", prog=False, tmp=None):
    d = os.path.join(OUT, "runs")
    os.makedirs(d, exist_ok=True)
    pn = os.path.join(d, "t.pnach")
    open(pn, "w").write(text)
    dump = os.path.join(d, "ram.bin")
    r = subprocess.run([eng[prog], pn, str(frames), on, dump], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    data = open(dump, "rb").read()
    bits = int([ln for ln in r.stdout.splitlines() if ln.startswith("BITS")][0].split()[1], 16)
    return data[:0x100000], data[0x100000:], bits, r.stdout


def test_plain_writes(eng):
    m, _s, _b, _o = run(eng, """
[w]
patch=1,EE,00030001,extended,000000AB
patch=1,EE,10030010,extended,0000BEEF
patch=1,EE,20030020,extended,DEADBEEF
patch=1,EE,00030030,word,11223344
patch=1,EE,00030040,short,5566
patch=1,EE,00030050,byte,77
patch=1,EE,00030060,beword,11223344
patch=1,EE,00030070,double,0102030405060708
""")
    assert w8(m, 0x30001) == 0xAB and w8(m, 0x30000) == init(0x30000) and w8(m, 0x30002) == init(0x30002)
    assert w16(m, 0x30010) == 0xBEEF and w32(m, 0x30020) == 0xDEADBEEF
    assert w32(m, 0x30030) == 0x11223344 and w16(m, 0x30040) == 0x5566 and w8(m, 0x30050) == 0x77
    assert w32(m, 0x30060) == 0x44332211
    assert struct.unpack_from("<Q", m, 0x30070)[0] == 0x0102030405060708


def test_commented_and_off(eng):
    text = """
// patch=1,EE,20030020,extended,DEADBEEF
patch=1,EE,20030024,extended,CAFEF00D // trailing comment
"""
    m, _s, _b, _o = run(eng, text)
    assert w32(m, 0x30020) == i32(0x30020) and w32(m, 0x30024) == 0xCAFEF00D
    m, _s, _b, out = run(eng, text, on="0")
    assert w32(m, 0x30024) == i32(0x30024) and "off" in out


def test_increment_decrement(eng):
    m, _s, _b, _o = run(eng, """
[i]
patch=1,EE,30000005,extended,00030100
patch=1,EE,30100003,extended,00030101
patch=1,EE,30200105,extended,00030110
patch=1,EE,30300002,extended,00030120
patch=1,EE,30400000,extended,00030130
patch=1,EE,00001000,extended,00000000
patch=1,EE,30500000,extended,00030140
patch=1,EE,00000010,extended,00000000
""", frames=3)
    assert w8(m, 0x30100) == (init(0x30100) + 15) & 0xFF
    assert w8(m, 0x30101) == (init(0x30101) - 9) & 0xFF
    assert w16(m, 0x30110) == (w16(bytes(init(a) for a in range(0x30110, 0x30112)), 0) + 3 * 0x105) & 0xFFFF
    assert w16(m, 0x30120) == (w16(bytes(init(a) for a in range(0x30120, 0x30122)), 0) - 6) & 0xFFFF
    assert w32(m, 0x30130) == (i32(0x30130) + 3 * 0x1000) & 0xFFFFFFFF
    assert w32(m, 0x30140) == (i32(0x30140) - 3 * 0x10) & 0xFFFFFFFF


def test_serial_copy_bitwise(eng):
    m, _s, _b, _o = run(eng, """
[serial]
patch=1,EE,40030200,extended,00040002
patch=1,EE,11111111,extended,00000010
[copy]
patch=1,EE,50030300,extended,00000006
patch=1,EE,00030400,extended,00000000
[bits]
patch=1,EE,70030500,extended,000000F0
patch=1,EE,70030502,extended,0010F000
patch=1,EE,70030504,extended,0020000F
patch=1,EE,70030506,extended,00300F0F
patch=1,EE,70030508,extended,004000FF
patch=1,EE,7003050A,extended,0050FFFF
""")
    for i in range(4):                                   # 4 words, every 2 words (8 bytes), value + 0x10 each
        assert w32(m, 0x30200 + 8 * i) == 0x11111111 + 0x10 * i
        assert w32(m, 0x30204 + 8 * i) == i32(0x30204 + 8 * i)
    assert m[0x30400:0x30406] == bytes(init(a) for a in range(0x30300, 0x30306))
    assert w8(m, 0x30500) == init(0x30500) | 0xF0
    assert w16(m, 0x30502) == (init(0x30502) | init(0x30503) << 8) | 0xF000
    assert w8(m, 0x30504) == init(0x30504) & 0x0F
    assert w16(m, 0x30506) == (init(0x30506) | init(0x30507) << 8) & 0x0F0F
    assert w8(m, 0x30508) == init(0x30508) ^ 0xFF
    assert w16(m, 0x3050A) == (init(0x3050A) | init(0x3050B) << 8) ^ 0xFFFF


def test_pointer(eng):
    # base word at 0x30600 -> 0x30700; 0x30700 + 8 -> word 0x30800; final write at 0x30800 + 0x10 (32-bit, two levels)
    m, _s, _b, _o = run(eng, """
[ptr1]
patch=1,EE,20030600,extended,00030700
patch=1,EE,60030600,extended,0000ABCD
patch=1,EE,00010000,extended,00000004
[ptr2]
patch=1,EE,20030608,extended,00030700
patch=1,EE,20030708,extended,00030800
patch=1,EE,60030608,extended,12345678
patch=1,EE,00020002,extended,00000008
patch=1,EE,00000010,extended,00000000
[null]
patch=1,EE,20030610,extended,00000000
patch=1,EE,60030610,extended,000000EE
patch=1,EE,00000001,extended,00000004
""")
    assert w16(m, 0x30704) == 0xABCD
    assert w32(m, 0x30810) == 0x12345678
    assert w8(m, 0x4) == init(0x4)                       # a null pointer: nothing written


def test_conditions(eng):
    m, _s, _b, _o = run(eng, """
[d-eq-true]
patch=1,EE,10030900,extended,00001234
patch=1,EE,D0030900,extended,00001234
patch=1,EE,20030910,extended,AAAAAAAA
[d-eq-false-skip2]
patch=1,EE,D0030900,extended,02001111
patch=1,EE,20030920,extended,BBBBBBBB
patch=1,EE,20030924,extended,BBBBBBBB
patch=1,EE,20030928,extended,CCCCCCCC
[d-ne]
patch=1,EE,D0030900,extended,00101234
patch=1,EE,20030930,extended,DDDDDDDD
[e-multi]
patch=1,EE,E0021234,extended,00030900
patch=1,EE,20030940,extended,EEEEEEEE
patch=1,EE,20030944,extended,EEEEEEEE
patch=1,EE,20030948,extended,EEEEEEEE
[e-false]
patch=1,EE,E0025555,extended,00030900
patch=1,EE,20030950,extended,FFFFFFFF
patch=1,EE,20030954,extended,FFFFFFFF
patch=1,EE,20030958,extended,99999999
[d-8bit-ge]
patch=1,EE,00030960,extended,00000080
patch=1,EE,D0030960,extended,00210070
patch=1,EE,20030964,extended,77777777
""")
    assert w32(m, 0x30910) == 0xAAAAAAAA
    assert w32(m, 0x30920) == i32(0x30920) and w32(m, 0x30924) == i32(0x30924) and w32(m, 0x30928) == 0xCCCCCCCC
    assert w32(m, 0x30930) == i32(0x30930)               # cond 1: skip when equal
    assert w32(m, 0x30940) == 0xEEEEEEEE and w32(m, 0x30944) == 0xEEEEEEEE and w32(m, 0x30948) == 0xEEEEEEEE
    assert w32(m, 0x30950) == i32(0x30950) and w32(m, 0x30954) == i32(0x30954) and w32(m, 0x30958) == 0x99999999
    assert w32(m, 0x30964) == i32(0x30964)               # 0x80 >= 0x70: skip


def test_group_resets_state(eng):
    m, _s, _b, _o = run(eng, """
[a]
patch=1,EE,40030A00,extended,00020001
[b]
patch=1,EE,20030A40,extended,12121212
""")
    assert w32(m, 0x30A40) == 0x12121212 and w32(m, 0x30A00) == i32(0x30A00)


def test_places(eng):
    m, _s, _b, _o = run(eng, """
patch=0,EE,30000001,extended,00030B00
patch=1,EE,30000001,extended,00030B01
patch=2,EE,30000001,extended,00030B02
""", frames=4)
    assert w8(m, 0x30B00) == (init(0x30B00) + 1) & 0xFF
    assert w8(m, 0x30B01) == (init(0x30B01) + 4) & 0xFF
    assert w8(m, 0x30B02) == (init(0x30B02) + 4) & 0xFF


def test_mirrors_and_scratchpad(eng):
    m, s, _b, _o = run(eng, """
patch=1,EE,00030C00,word,0A0B0C0D
patch=1,EE,20030C04,word,01020304
patch=1,EE,80030C08,word,05060708
patch=1,EE,70000010,word,99887766
patch=1,EE,01F00000,word,12345678
""")
    assert w32(m, 0x30C00) == 0x0A0B0C0D and w32(m, 0x30C04) == 0x01020304 and w32(m, 0x30C08) == 0x05060708
    assert w32(s, 0x10) == 0x99887766


def test_code_range_guard(eng):
    m, _s, bits, out = run(eng, """
[unknown]
patch=1,EE,20010100,extended,DEADBEEF
patch=1,EE,00010110,extended,00000001
""", prog=True)
    assert m[0x10000:0x20000] == bytes(init(a) for a in range(0x10000, 0x20000))
    assert bits == 0 and "not supported" in out and "refused" in out


def test_builtin_program_patches(eng):
    m, _s, bits, out = run(eng, """
[half of the first]
patch=1,EE,20010100,extended,24020001
[the second]
patch=1,EE,20010200,extended,3C01461C
""", prog=True)
    assert bits == 2 and m[0x10000:0x20000] == bytes(init(a) for a in range(0x10000, 0x20000))
    _m, _s, bits, out = run(eng, """
[the first]
patch=1,EE,20010100,extended,24020001
patch=1,EE,20010104,extended,00000000
""", prog=True)
    assert bits == 1 and '"two words" ON' in out
    _m, _s, bits, out = run(eng, """
[gated off]
patch=1,EE,D0030D00,extended,00005555
patch=1,EE,20010200,extended,3C01461C
""", prog=True)
    assert bits == 0
    _m, _s, bits, _o = run(eng, "patch=1,EE,20010200,extended,3C01461C\n", prog=True, on="0")
    assert bits == 0



def test_native_cheats(eng):
    # a group named like a native (case-insensitive) or writing its patch word turns it on; its lines are not applied
    m, _s, bits, out = run(eng, """
[by name]
patch=1,EE,00030001,extended,000000AB
[another name]
patch=1,EE,20010300,extended,00000000
[plain]
patch=1,EE,00030002,extended,000000CD
""", prog=True)
    assert "NATIVE 1 1" in out and bits == 0
    assert m[0x30001] == init(0x30001) and m[0x30002] == 0xCD
    assert "not built in" not in out and "refused" not in out
    _m, _s, _b, out = run(eng, "[plain]\npatch=1,EE,00030002,extended,000000CD\n", prog=True)
    assert "NATIVE 0 0" in out


# ------------------------------------------------------------------ translator side
def test_list_parser_skips_data_lines(tmp_path):
    from ps2rc.pipeline import cheats
    p = tmp_path / "l.pnach"
    p.write_text("""
[serial value is no code]
patch=1,EE,40553CF4,extended,00180001
patch=1,EE,20212020,extended,00020002
[prog]
patch=1,EE,2030C108,extended,2402270F
// patch=1,EE,2030C10C,extended,AE620024
[byte into code]
patch=1,EE,0030C110,extended,00000001
""")
    got = cheats.parse_list(str(p), 0x180000, 0x474a30)
    assert [c.name for c in got] == ["prog", "byte into code"]
    assert got[0].words == [(0x30C108, 0x2402270F, None)] and not got[0].notes
    assert got[1].notes and not got[1].words
