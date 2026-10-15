"""Boot the user's disc image in the PS2RC PCSX2 oracle and snapshot EE memory at given game frame counts.
usage: python oracle_snap.py PS2RC_DIR ISO OUT_DIR COUNTER_ADDR LO HI FRAME [FRAME ...]
The frame count is the 64-bit counter the game's vblank handler increments (COUNTER_ADDR)."""
import os
import sys
import time

ps2rc, iso, out = sys.argv[1], sys.argv[2], sys.argv[3]
counter, lo, hi = (int(x, 16) for x in sys.argv[4:7])
frames = [int(x) for x in sys.argv[7:]]
sys.path.insert(0, ps2rc)
from ps2rc.oracle.pcsx2 import Pcsx2Runner  # noqa: E402

os.makedirs(out, exist_ok=True)
runner = Pcsx2Runner()
t0 = time.time()
with runner.session(iso, ee_interpreter=False, log_path=os.path.join(out, "pcsx2.log"), timeout_s=120) as s:
    for f in frames:
        deadline = time.time() + 600
        while True:
            n = s.read64(counter)
            if n >= f:
                break
            if time.time() > deadline:
                print("frame %d not reached (counter %d) - stop" % (f, n), flush=True)
                sys.exit(2)
            time.sleep(0.05)
        data = s.read_block(lo, hi - lo)
        n2 = s.read64(counter)
        path = os.path.join(out, "pcsx2_f%05d.bin" % f)
        open(path, "wb").write(data)
        print("frame %d (counter %d..%d) at %.1f s -> %s" % (f, n, n2, time.time() - t0, path), flush=True)
print("done in %.1f s" % (time.time() - t0))
