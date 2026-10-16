"""VU1 oracle: replay one captured VU1 micro-program call on PCSX2's VU1 and compare VU1 data memory afterwards.

A capture directory (made by a game pack on the user's machine, never committed) holds:
  micro.bin     16 KB VU1 micro memory           data_in.bin   16 KB VU1 data memory before the call
  regs.bin      R5900VU0 before the call (vf[32] 16 B each, acc 16 B, vi[32] u32)
  data_out.bin  16 KB VU1 data memory after the translated call     meta.txt   "entry N", "top N", "itop N"

The guest (R5900, built with the pspdev binutils in WSL): resets VIF1 and VU1, runs a small loader micro program on
VU1 that sets VF01-VF31, VI01-VI15, the clip and status flags from the captured registers, uploads the captured micro
and data memories, writes BASE/OFFSET/ITOP/MSCAL to the VIF1 FIFO, waits until VU1 and VIF1 are idle and copies VU1
data memory to EE RAM. Not modelled: ACC, I, Q, P and the MAC flag at entry (a difference there shows as a mismatch).

usage (WSL):     python3 tests/oracle_vu1/vu1_oracle.py build CAPTURE_DIR
       (Windows) python tests/oracle_vu1/vu1_oracle.py run CAPTURE_DIR      -> CAPTURE_DIR/pcsx2_out.bin + a diff
       (either)  python3 tests/oracle_vu1/vu1_oracle.py diff CAPTURE_DIR
"""
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests", "vu_micro"))
sys.path.insert(0, os.path.join(ROOT, "tests", "poc_vu0"))

DONE = 0x600DF00D


def meta(cap):
    m = {}
    for line in open(os.path.join(cap, "meta.txt")):
        k, v = line.split()
        m[k] = int(v)
    return m


def loader_and_regs(cap):
    from vu_testlib import lo, up, to_bytes
    regs = open(os.path.join(cap, "regs.bin"), "rb").read()
    vf = [regs[16 * k:16 * k + 16] for k in range(32)]
    vi = struct.unpack_from("<32I", regs, 32 * 16 + 16)
    img = bytearray(48 * 16)                       # quads 0..31: VF, 32..47: VI (x lane)
    for k in range(32):
        img[16 * k:16 * k + 16] = vf[k]
    for k in range(16):
        struct.pack_into("<I", img, 16 * (32 + k), vi[k] & 0xFFFF)
    prog = []
    for r in range(1, 32):
        prog.append((lo("LQ", dest=15, ft=r, is_=0, imm=r), up("NOP")))
    for r in range(1, 16):
        prog.append((lo("ILW", dest=8, it=r, is_=0, imm=32 + r), up("NOP")))
    clip = vi[18] & 0xFFFFFF
    status = vi[16] & 0xFC0                         # the sticky bits FSSET can write
    prog.append(((0x11 << 25) | clip, up("NOP")))   # FCSET
    prog.append(((0x15 << 25) | ((status >> 11) << 21) | (status & 0x7FF), up("NOP")))   # FSSET
    for _ in range(6):                              # let the loads retire
        prog.append((lo("NOP"), up("NOP")))
    prog.append((lo("NOP"), up("NOP", e=True)))
    prog.append((lo("NOP"), up("NOP")))
    return to_bytes(prog), bytes(img)


def copy_loop(src, dst, nbytes, lbl):
    return [
        "\tlui\t$8, %%hi(%s)" % src, "\taddiu\t$8, $8, %%lo(%s)" % src,
        "\tlui\t$9, 0x%04x" % (dst >> 16), "\tori\t$9, $9, 0x%04x" % (dst & 0xFFFF),
        "\tli\t$10, %d" % (nbytes // 16),
        "Lcp%s:\tlq\t$11, 0($8)" % lbl, "\tsq\t$11, 0($9)", "\taddiu\t$8, $8, 16", "\taddiu\t$9, $9, 16",
        "\taddiu\t$10, $10, -1", "\tbne\t$10, $0, Lcp%s" % lbl, "\tnop", "\tsync",
    ]


def build(cap):
    from vu0enc import asm
    m = meta(cap)
    loader, regimg = loader_and_regs(cap)
    out = os.path.join(cap, "oracle")
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "loader.bin"), "wb").write(loader + bytes(-len(loader) % 16))
    open(os.path.join(out, "regimg.bin"), "wb").write(regimg)
    w = lambda name, *ops: "\t.word\t0x%08x\t# %s" % (asm(name, *ops), name)
    vif = [0x03000000 | m["top"], 0x02000000, 0x04000000 | m["itop"], 0, 0x14000000 | (m["entry"] // 8), 0, 0, 0]
    s = ["\t.set noreorder", "\t.set noat", "\t.text", "\t.globl _start", "_start:",
         "\tlui\t$29, %hi(stack_top)", "\taddiu\t$29, $29, %lo(stack_top)",
         "\tlui\t$8, 0x1000", "\tori\t$8, $8, 0x3c10", "\tli\t$9, 1", "\tsw\t$9, 0($8)", "\tsync",   # VIF1 reset
         "\tli\t$9, 0x200", w("ctc2", 9, 28), "\tnop", "\tnop", "\tnop", "\tnop"]                 # VU1 reset
    s += copy_loop("loader", 0x11008000, len(loader) + (-len(loader) % 16), "1")
    s += copy_loop("regimg", 0x1100C000, len(regimg), "2")
    s += [w("ctc2", 0, 31), "\tnop", "\tnop", "\tnop", "\tnop",                                  # CMSAR1 = 0: VU1 runs
          "3:", w("cfc2", 8, 29), "\tandi\t$8, $8, 0x100", "\tbne\t$8, $0, 3b", "\tnop"]
    s += copy_loop("micro", 0x11008000, 16384, "4")
    s += copy_loop("datain", 0x1100C000, 16384, "5")
    s += ["\tlui\t$8, %hi(vifcodes)", "\taddiu\t$8, $8, %lo(vifcodes)", "\tlui\t$9, 0x1000", "\tori\t$9, $9, 0x5000",
          "\tlq\t$10, 0($8)", "\tsq\t$10, 0($9)", "\tlq\t$10, 16($8)", "\tsq\t$10, 0($9)", "\tsync",
          "\tli\t$11, 200000", "6:\taddiu\t$11, $11, -1", "\tbne\t$11, $0, 6b", "\tnop",
          "7:", w("cfc2", 8, 29), "\tandi\t$8, $8, 0x100", "\tbne\t$8, $0, 7b", "\tnop",
          "\tlui\t$9, 0x1000", "\tori\t$9, $9, 0x3c00", "8:\tlw\t$8, 0($9)", "\tandi\t$8, $8, 3", "\tbne\t$8, $0, 8b",
          "\tnop"]
    s += copy_loop_from_vu()
    s += ["\tlui\t$8, %hi(done_flag)", "\taddiu\t$8, $8, %lo(done_flag)", "\tlui\t$9, 0x600D", "\tori\t$9, $9, 0xF00D",
          "\tsw\t$9, 0($8)", "\tsync", "9:\tbeq\t$0, $0, 9b", "\tnop",
          "\t.data", "\t.align 6",
          "loader:\t.incbin \"loader.bin\"", "\t.align 4",
          "regimg:\t.incbin \"regimg.bin\"", "\t.align 4",
          "micro:\t.incbin \"%s\"" % os.path.join(cap, "micro.bin"), "\t.align 4",
          "datain:\t.incbin \"%s\"" % os.path.join(cap, "data_in.bin"), "\t.align 4",
          "vifcodes:\t.word " + ", ".join("0x%08x" % v for v in vif), "\t.align 4",
          "\t.globl outbuf", "outbuf:\t.space 16384", "\t.align 4",
          "\t.globl done_flag", "done_flag:\t.word 0", "\t.space 8192", "\t.align 4", "stack_top:\t.word 0"]
    open(os.path.join(out, "guest.S"), "w").write("\n".join(s) + "\n")
    ld = os.path.join(ROOT, "tests", "poc_vu0", "guest", "vu0.ld")
    pspbin = os.path.expanduser("~/pspdev/bin")
    env = dict(os.environ, PATH=pspbin + ":" + os.environ["PATH"])
    subprocess.check_call(["psp-as", "-march=r5900", "-EL", "-mabi=eabi", "-mgp64", "-o", "guest.o", "guest.S"],
                          cwd=out, env=env)
    subprocess.check_call(["psp-ld", "-nostdlib", "-T", ld, "-o", "guest.elf", "guest.o"], cwd=out, env=env)
    syms = subprocess.check_output(["psp-nm", "-n", "guest.elf"], cwd=out, env=env).decode()
    open(os.path.join(out, "guest.syms"), "w").write(syms)
    print("built", os.path.join(out, "guest.elf"))


def copy_loop_from_vu():
    return [
        "\tlui\t$8, 0x1100", "\tori\t$8, $8, 0xc000", "\tlui\t$9, %hi(outbuf)", "\taddiu\t$9, $9, %lo(outbuf)",
        "\tli\t$10, 1024", "10:\tlq\t$11, 0($8)", "\tsq\t$11, 0($9)", "\taddiu\t$8, $8, 16", "\taddiu\t$9, $9, 16",
        "\taddiu\t$10, $10, -1", "\tbne\t$10, $0, 10b", "\tnop", "\tsync"]


def run(cap):
    from ps2rc.oracle.pcsx2 import Pcsx2Runner
    out = os.path.join(cap, "oracle")
    syms = {}
    for line in open(os.path.join(out, "guest.syms")):
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    r = Pcsx2Runner().run_elf(os.path.join(out, "guest.elf"), syms["done_flag"], DONE, timeout_s=600,
                              reads={"out": (syms["outbuf"], 16384)}, log_path=os.path.join(out, "pcsx2.log"))
    open(os.path.join(cap, "pcsx2_out.bin"), "wb").write(r["blocks"]["out"])
    print("pcsx2", r["cpu_mode"], {k: round(v, 1) for k, v in r["timings"].items()}, "tlb_misses", r["tlb_misses"])
    diff(cap)


def diff(cap):
    a = open(os.path.join(cap, "data_out.bin"), "rb").read()
    b = open(os.path.join(cap, "pcsx2_out.bin"), "rb").read()
    i = open(os.path.join(cap, "data_in.bin"), "rb").read()
    bad = [q for q in range(1024) if a[16 * q:16 * q + 16] != b[16 * q:16 * q + 16]]
    print("%d of 1024 quadwords differ (translation vs PCSX2)" % len(bad))
    for q in bad[:40]:
        f = lambda d: " ".join("%08x" % x for x in struct.unpack_from("<4I", d, 16 * q))
        print("  %03x  in %s | ours %s | pcsx2 %s" % (q, f(i), f(a), f(b)))


if __name__ == "__main__":
    {"build": build, "run": run, "diff": diff}[sys.argv[1]](os.path.abspath(sys.argv[2]))
