#!/bin/bash
# Build the PoC-1 Vita VPK (VitaSDK, in WSL). Needs build/poc1/{rc/,vectors.bin} from gen_poc1.py + build_rc.py, and a
# reference: build/poc1/pcsx2_interp.bin if present (PCSX2 oracle), else build/poc1/host_results.bin (host harness).
# Output: build/poc1/vita/poc1.vpk
set -e
export VITASDK=${VITASDK:-$HOME/vitasdk}
export PATH=$VITASDK/bin:$PATH
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=$ROOT/build/poc1
B=$OUT/vita
REF=$OUT/pcsx2_interp.bin
[ -f "$REF" ] || REF=$OUT/host_results.bin
rm -rf "$B"
mkdir -p "$B"
CFLAGS="-O2 -std=gnu11 -mcpu=cortex-a9 -mfpu=neon -Wall -Wno-unused-label -Wno-misleading-indentation \
        -fno-fast-math -fno-math-errno -frounding-math -ffp-contract=off"
arm-vita-eabi-gcc $CFLAGS -I"$ROOT/runtime" -I"$OUT/rc" -c "$HERE/main.c" -o "$B/main.o"
arm-vita-eabi-gcc $CFLAGS -I"$ROOT/runtime" -I"$OUT/rc" -c "$OUT/rc/poc1_rc.c" -o "$B/poc1_rc.o"
arm-vita-eabi-gcc -Wl,-q "$B/main.o" "$B/poc1_rc.o" -o "$B/poc1.elf" \
    -lvita2d -lSceDisplay_stub -lSceGxm_stub -lSceSysmodule_stub -lSceCtrl_stub -lScePgf_stub -lScePvf_stub \
    -lSceCommonDialog_stub -lSceAppUtil_stub -lSceRtc_stub -lSceAppMgr_stub -lfreetype -lpng -ljpeg -lz -lm -lc
vita-elf-create "$B/poc1.elf" "$B/poc1.velf" >/dev/null
vita-make-fself -s "$B/poc1.velf" "$B/eboot.bin"
vita-mksfoex -s TITLE_ID=PSRC00002 "PS2RC PoC-1" "$B/param.sfo"
vita-pack-vpk -s "$B/param.sfo" -b "$B/eboot.bin" -a "$OUT/vectors.bin=vectors.bin" -a "$REF=expected.bin" "$B/poc1.vpk"
echo "reference: $(basename "$REF")"
ls -la "$B/poc1.vpk"
