"""Compare host and PCSX2 snapshots taken at the same game frames: words that change like state in the reference
(small values, several distinct ones over time) but stay constant on the host."""
import struct
import sys

d, lo = sys.argv[1], int(sys.argv[2], 16)
frames = [60, 300, 600, 1200, 2400]
P = [open("%s/pcsx2_f%05d.bin" % (d, f), "rb").read() for f in frames]
H = [open("%s/host_f%05d.bin" % (d, f), "rb").read() for f in frames]
n = len(P[0]) // 4
pw = [struct.unpack("<%dI" % n, b) for b in P]
hw = [struct.unpack("<%dI" % n, b) for b in H]

same0 = sum(1 for i in range(n) if pw[0][i] == hw[0][i])
print("words equal at frame 60: %d of %d (%.1f%%)" % (same0, n, 100.0 * same0 / n))
cands = []
for i in range(n):
    ps = [w[i] for w in pw]
    hs = [w[i] for w in hw]
    if len(set(hs)) == 1 and len(set(ps)) >= 3 and max(ps) < 0x100:
        cands.append((lo + 4 * i, ps, hs[0]))
print("state-like words that move in PCSX2 but not on the host: %d" % len(cands))
for a, ps, h in cands[:60]:
    print("  %08x  pcsx2 %s  host %d" % (a, " ".join("%d" % v for v in ps), h))
