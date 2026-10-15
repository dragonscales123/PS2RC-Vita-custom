"""Boot a disc image or ELF in the PS2RC PCSX2 oracle and log guest words at every value of a guest 64-bit frame
counter, up to a last value (one line per counter value seen; the reference side of a frame-by-frame comparison).
usage: python oracle_watch.py PS2RC_DIR IMAGE OUT.tsv COUNTER LAST ADDR[:WORDS] [ADDR[:WORDS] ...]   (hex addresses)"""
import os
import sys
import time

ps2rc, image, out = sys.argv[1], sys.argv[2], sys.argv[3]
counter, last = int(sys.argv[4], 16), int(sys.argv[5])
spans = []
for s in sys.argv[6:]:
    a, _, n = s.partition(":")
    spans.append((int(a, 16), int(n or "1")))
sys.path.insert(0, ps2rc)
from ps2rc.oracle.pcsx2 import Pcsx2Runner  # noqa: E402

runner = Pcsx2Runner()
seen = -1
with open(out, "w") as f, runner.session(image, ee_interpreter=False,
                                         log_path=os.path.splitext(out)[0] + ".pcsx2.log", timeout_s=120) as s:
    f.write("frame\t" + "\t".join("%08x" % a for a, _ in spans) + "\n")
    deadline = time.time() + 600
    while seen < last and time.time() < deadline:
        n = s.read64(counter)
        if n == seen:
            time.sleep(0.002)
            continue
        cols = []
        for a, k in spans:
            b = s.read_block(a, 4 * k)
            cols.append(" ".join("%08x" % int.from_bytes(b[4 * i:4 * i + 4], "little") for i in range(k)))
        f.write("%d\t%s\n" % (n, "\t".join(cols)))
        seen = n
print("last frame seen", seen)
