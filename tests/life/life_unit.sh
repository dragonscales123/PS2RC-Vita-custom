#!/bin/bash
# Builds and runs tests/life/life_unit.c (hle/core/hle_life.c on the host): life_unit.sh [work dir] [-v]
set -e
SRC=$(cd "$(dirname "$0")/../.." && pwd)
W=${1:-${TMPDIR:-/tmp}/life_unit}
mkdir -p "$W"
gcc -O1 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-format-truncation -fsanitize=address,undefined -I"$SRC/hle/core" \
    "$SRC/tests/life/life_unit.c" "$SRC/hle/core/hle_life.c" -o "$W/life_unit"
"$W/life_unit" "$W/root" ${2:-}
