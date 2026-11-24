#!/usr/bin/env bash
# tests/fz255/run.sh [nrand] [exhaustive 0/1]: host check of the RT_FZ255 operand clamps (hle/core/hle_fz255.c) in the
# harness's FPU mode (round toward zero, FTZ + DAZ) - 0 differences expected - and, as a control, in the default mode
# (round to nearest, no flushing), where the shortcut must show differences (the test sees denormals).
# FZ_CFLAGS (default -fsignaling-nans, as the RT_FZ255 build's Y_GEN_EE): without it GCC folds x * 1.0f to x, which
# lets a denormal operand through unflushed (the id.mul1 differences: the variant needs the flag).
set -eu
R=$(cd "$(dirname "$0")/../.." && pwd)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
gcc -O1 -std=gnu11 -frounding-math -ffp-contract=off -fno-fast-math -fno-strict-aliasing ${FZ_CFLAGS--fsignaling-nans} -w -I"$R/runtime" \
    -DFZ255_MAIN "$R/hle/core/hle_fz255.c" -o "$T/fz255" -lm
echo "== harness mode (RZ + FTZ + DAZ)"; "$T/fz255" 1 "${1:-4000000}" "${2:-0}"
echo "== control: default mode (expected: differences)"
if "$T/fz255" 0 100000 0 > "$T/control.log"; then tail -1 "$T/control.log"; echo "CONTROL PASSED: the test does not see the mode"; exit 1; fi
tail -1 "$T/control.log"; echo "control failed as expected"
