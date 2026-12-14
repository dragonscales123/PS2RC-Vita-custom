#!/bin/bash
# build.sh - builds a translated PS2 program with the HLE runtime: the PSP EBOOT or the host (Linux x86-64) harness.
#
#   bash mk/build.sh [--pack NAME] [psp|host|vita] [JOBS] [clean]
#
# vita: the VPK (VitaSDK, hle/vita, mk/Makefile.vita; VITASDK = its root, default ~/vitasdk). It reads the game's
#   files from ux0:data/ps2rc/<pack>/ on the Vita (hle/vita/hle_vita.c); the VPK holds the program only.
#
# The game pack (games/<NAME>/pack.toml; --pack, else PACK=, else local.toml [defaults] pack) gives every input:
#   [build] translation   the translated C (ps2rc/pipeline/translate.py output, in the work dir)
#           hooks         the hook list (hooks.def): prepare_gen renames the hooked functions, bind.py maps the names
#           sources       the pack's C module dirs (each may have host/ and psp/ subdirs), audio_sources (AUDIO=1 only)
#           patch_dir, trapset, textpatch, callflush, zones, sites, natives, layout, defines, y_hdr, y_gen, psp_ldflags,
#           pkg_out (where EBOOT.PBP goes)
# Environment (overrides the pack):  TRANS, BDIR (build dir; default ~/ps2rc-build/<pack>_<target>), PKG_OUT,
#   ALIAS (call|inline), LAYOUT (a layout dir or "none"), Y_HDR / Y_GEN / Y_NATIVE / ZONES (empty = off),
#   Y_GEN_EE (vita: extra compiler flags of the EE program's units only, after Y_GEN; e.g. -Os, -marm; host: added to
#   the EE units' GEN_OPT the same way, e.g. -DRT_FZ255),
#   INLINE_LEAVES=N (lane C1: prepare_gen --inline-leaves N, static inline copies of the small leaf functions),
#   HLE_BUILD (build number in the log header and the menu title), SPLASH (1 / 0 / test; PSP), AUDIO (1: the pack's
#   sound-driver model and the SPU2 model are compiled in), PROFILE (a pack build profile, e.g. public) + GEN_DIR (its
#   generated modules) + PROFILE_KEEP (file names the profile excludes but a developer test build keeps, e.g. the
#   in-run A/B tester).
# Steps: 1. prepare_gen (hooks, loop safe points, trap set, text patches) + layout_apply (cold functions);
#   2. the HLE sources: hle/core + the platform (hle/host or hle/psp + psp_exc's user part) + the pack's modules, plus
#   the generated hle_bind.h (hook names) and hle_pack.h (the pack's values); 3. the runtime header for the target
#   (patch_rt_header: masked accessors, trapping accessors, the back-end's levers); 4. make (mk/Makefile.host or
#   mk/Makefile.psp). Toolchain: pspdev (psp-gcc) for the PSP, gcc for the host. "stubs out of order" from
#   psp-fixup-imports counts as a build error.
set -e
export PSPDEV=${PSPDEV:-$HOME/pspdev}
export VITASDK=${VITASDK:-$HOME/vitasdk}
export PATH=$PSPDEV/bin:$VITASDK/bin:$PATH
SRC=$(cd "$(dirname "$0")/.." && pwd)
J=6
TARGET=psp
CLEAN=0
while [ $# -gt 0 ]; do
  case "$1" in
    --pack) PACK=$2; shift ;;
    clean) CLEAN=1 ;;
    host|psp|vita) TARGET=$1 ;;
    [0-9]*) J=$1 ;;
  esac
  shift
done
eval "$(python3 "$SRC/ps2rc/pack.py" shell ${PACK:+"$PACK"} --posix)"
TRANS=${TRANS:-$PACK_TRANS}
PACK_PATCH_DIR=${PATCH_DIR:-$PACK_PATCH_DIR}      # PATCH_DIR=<dir>: another generated-units dir (a branch's re-made units)
ALIAS=${ALIAS:-${PACK_ALIAS:-call}}
LAYOUT=${LAYOUT:-$PACK_LAYOUT}
Y_HDR=${Y_HDR-$PACK_Y_HDR}
Y_GEN=${Y_GEN-$PACK_Y_GEN}
Y_NATIVE=${Y_NATIVE-$PACK_NATIVES}
B=${BDIR:-$HOME/ps2rc-build/${PACK_NAME}_$TARGET}
PKG_OUT=${PKG_OUT:-$PACK_PKG_OUT}
[ -n "$TRANS" ] && [ -f "$TRANS/stats.json" ] || { echo "no translation at '$TRANS' (pack $PACK_NAME [build] translation)"; exit 1; }
[ "$CLEAN" = 1 ] && rm -rf "$B"
mkdir -p "$B/gen" "$B/gen_prep" "$B/hle/rt" "$B/obj"
# The commits and the build id are taken NOW, and the pack is built from a snapshot of its working tree taken at the same
# moment ($B/pack_snap/<pack name>: rsync, mtimes kept, so builds stay incremental): a merge, checkout or edit in the pack
# while this build runs can neither mix sources nor mislabel the eboot (2026-12-14: a 07:15 build compiled one commit and
# was labelled with the next, merged at 08:05). The core's commit is checked again after its sources are copied.
# SNAPSHOT=0: build from the pack folder itself (the old behaviour).
rev() { local h; h=$(git -C "$1" rev-parse --short=7 HEAD 2>/dev/null) || { echo 0000000; return; }
        git -C "$1" diff --quiet HEAD 2>/dev/null && echo "$h" || echo "$h+"; }
CORE_REV=$(rev "$SRC")
PACK_REV=$(rev "$PACK_DIR")
if [ "${SNAPSHOT:-1}" != 0 ]; then
  SNAP="$B/pack_snap/$PACK_NAME"
  for try in 1 2 3; do
    mkdir -p "$SNAP"
    rsync -a --delete --exclude=.git --exclude=__pycache__ --exclude='*.bundle' "$PACK_DIR/" "$SNAP/"
    r2=$(rev "$PACK_DIR")
    [ "$r2" = "$PACK_REV" ] && break                  # (the pack moved during the copy: copy again)
    PACK_REV=$r2; [ "$try" = 3 ] && { echo "the pack keeps changing ($PACK_DIR): stop and build again"; exit 1; }
  done
  ORIG_PACK_DIR=$PACK_DIR
  eval "$(python3 "$SRC/ps2rc/pack.py" shell "$SNAP" --posix)"
  PACK=$SNAP; PACK_PATCH_DIR=${PATCH_DIR:-$PACK_PATCH_DIR}   # (later steps read the snapshot; PATCH_DIR still wins)
  [ "$PACK_NAME" = "$(basename "$SNAP")" ] || { echo "snapshot: pack name changed ($PACK_NAME)"; exit 1; }
  echo "pack snapshot: $ORIG_PACK_DIR at $PACK_REV -> $SNAP"
fi
BUILD_ID="${BUILD_ID:-$(date +%m%d-%H%M)_core-${CORE_REV}_pack-${PACK_REV}}"   # (vita: no spaces, a make variable)
# PROFILE=<name>: the pack's build profile [profile.<name>] as the converter applies it (e.g. "public": nothing
#   hand-translated from the game's code): hooks / zones without its exclude_hooks, its natives / defines, its source
#   exclusions and extra sources; its generated modules come from GEN_DIR (a converter work dir's modules/)
if [ -n "$PROFILE" ]; then
  eval "$(python3 "$SRC/ps2rc/pack.py" profile "${PACK:--}" "$PROFILE" "$B" ${GEN_DIR:+"$GEN_DIR"} --posix)"
  PACK_HOOKS=$PROF_HOOKS
  [ -n "$PROF_ZONES" ] && PACK_ZONES=$PROF_ZONES
  [ "$PROF_NATIVES_OFF" = 1 ] && Y_NATIVE=""
  PACK_DEFINES="$PACK_DEFINES $PROF_DEFINES"
  echo "profile: $PROFILE (excluded: $PROF_EXCLUDE)"
fi
start=$(date +%s)
MASKBASE=""
grep -q '"variant": "v5s4' "$TRANS/stats.json" && MASKBASE="--maskbase"       # back-end v5s4(y*): rmb_ accessors
[ "$LAYOUT" = none ] && LAYOUT=""
# 1. generated units: hooks, loop back-edge safe points, trap set (rtx_/rmx_/rmbx_ accessors), text patches, MFC0
#    result reloads, register flushes before calls that read a register as a hidden argument
CALLFLUSH=""; for cf in $PACK_CALLFLUSH; do CALLFLUSH="$CALLFLUSH --callflush $cf"; done   # pack [build] callflush
python3 "$SRC/ps2rc/pipeline/prepare_gen.py" "$TRANS" "$PACK_HOOKS" "$B/gen_prep" ${PACK_PATCH_DIR:+"$PACK_PATCH_DIR"} \
    ${PACK_TRAPSET:+--trapset "$PACK_TRAPSET"} ${PACK_TEXTPATCH:+--textpatch "$PACK_TEXTPATCH"} --fix-mfc0 \
    $CALLFLUSH ${INLINE_LEAVES:+--inline-leaves "$INLINE_LEAVES"} --zones "${ZONES:-$PACK_ZONES}" ${Y_NATIVE:+--native "$Y_NATIVE"} ${PACK_SITES:+--sites "$PACK_SITES"} \
    | tee "$B/prepare.log"
#    the code layout's cold list (compiler hints only; gen/ is rewritten only where the text changes)
python3 "$SRC/ps2rc/pipeline/layout_apply.py" "$B/gen_prep" "$B/gen" ${LAYOUT:+--cold "$LAYOUT/cold.txt"} \
    | tee -a "$B/prepare.log"
# 2. HLE runtime: the core, the platform layer, the pack's modules (a dir's host/ or psp/ subdir for this target only)
HLE_BUILD=${HLE_BUILD:-21}
HLE_DEFS="-DHLE_BUILD_NUM=$HLE_BUILD"
[ -n "$Y_NATIVE" ] && HLE_DEFS="$HLE_DEFS -DHLE_YNATIVE"          # the pack's native fast paths are compiled in
for d in $PACK_DEFINES; do HLE_DEFS="$HLE_DEFS -D$d"; done       # pack [build] defines
for d in ${HLE_XDEFS:-}; do HLE_DEFS="$HLE_DEFS -D$d"; done      # (env, measurement builds) extra HLE defines, e.g. HLE_VITA_HEAP_MB=104
# the credit splash before the boot (hle/psp/hle_splash.c, PSP only): SPLASH=1 compiles it in (-DHLE_SPLASH),
#   SPLASH=0 = no splash code; default 1 for the default build dir, 0 for every BDIR build; SPLASH=test = the
#   automatic-press check variant (emulator checks only, never a package)
if [ -z "${SPLASH+x}" ]; then if [ -z "$BDIR" ]; then SPLASH=1; else SPLASH=0; fi; fi
if [ "$TARGET" = psp ]; then
  case "$SPLASH" in
    1) HLE_DEFS="$HLE_DEFS -DHLE_SPLASH" ;;
    test) HLE_DEFS="$HLE_DEFS -DHLE_SPLASH -DHLE_SPLASH_AUTOPRESS"; echo "SPLASH=test: AUTO-PRESS TEST BUILD - never a package" ;;
  esac
  echo "splash: SPLASH=$SPLASH"
fi
copy_dir() {                                           # *.c *.h *.S of a dir and of its <target>/ subdir
  for f in "$1"/*.c "$1"/*.h "$1"/*.S "$1/$TARGET"/*.c "$1/$TARGET"/*.h "$1/$TARGET"/*.S; do
    [ -f "$f" ] && cp -pu "$f" "$B/hle/"
  done
  return 0
}
copy_dir "$SRC/hle/core"
for d in $PACK_SOURCES; do copy_dir "$d"; done
# pack [build] embed = ["SYM=file", ...]: each file linked in as `const unsigned char SYM[]` (its bytes + a NUL) and
# `const unsigned int SYM_size` (e.g. a list the pack reads at run time); hle/embed_SYM.c rewritten only when it changes
for e in ${PACK_EMBED:-}; do
  python3 "$SRC/mk/embed_c.py" "${e#*=}" "${e%%=*}" "$B/hle/embed_${e%%=*}.c" || exit 1
done
cp -pu "$SRC/runtime/r5900_rt.c" "$B/hle/"
cp -pu "$PACK_HOOKS" "$B/hle/hooks.def"                 # the pack's hook list (hle_traces.c includes it)
if [ "$TARGET" = psp ]; then
  copy_dir "$SRC/hle/psp"
  cp -pu "$SRC/psp_exc/exc_user.c" "$SRC/psp_exc/ps2rc_exc.h" "$B/hle/"   # the user side of the kernel PRX
  rm -f "$B/hle/rmb_check.c"
elif [ "$TARGET" = vita ]; then
  copy_dir "$SRC/hle/vita"
  cp -pu "$SRC/audio/audio_stretch.c" "$SRC/audio/audio_stretch.h" "$B/hle/"   # the sound output's ring + stretch
  cp -pu "$SRC/hle/host/hle_mcfs_host.c" "$B/hle/"         # the memory card as a directory tree (newlib files)
  rm -f "$B/hle/rmb_check.c"
else
  cp -pu "$SRC/hle/host/hle_host.c" "$SRC/hle/host/hle_mcfs_host.c" "$B/hle/"
  # a maskbase (v5s4) host build counts base+offset accesses that would leave the window (0 expected)
  if [ -n "$MASKBASE" ]; then cp -pu "$SRC/hle/host/rmb_check.c" "$B/hle/"; else rm -f "$B/hle/rmb_check.c"; fi
fi
[ "$(rev "$SRC")" = "$CORE_REV" ] || { echo "the core moved while its sources were copied ($CORE_REV -> $(rev "$SRC")): build again"; exit 1; }
# AUDIO=1: the pack's sound-driver model (audio_sources) with the SPU2 model (audio/) in lockstep with virtual time
AUDIO=${AUDIO:-0}
if [ "$AUDIO" = 1 ] && [ -n "$PACK_AUDIO_SOURCES" ]; then
  copy_dir "$SRC/audio"
  for d in $PACK_AUDIO_SOURCES; do copy_dir "$d"; done
  HLE_DEFS="$HLE_DEFS -DHLE_HAVE_AUDIO_MODEL"
fi
# the game's own IOP modules translated by ps2rc.iop (pack [build] iop_modules = ["FILE.IRX={work}/iop/<sym>.c"], the
# generator's --sym = the file's base name): the IOP runtime (ps2rc/iop/rt), the modules and their table, hosted in
# lockstep with virtual time by hle/core/hle_iop_rt.c
rm -f "$B/hle/iop_rt.c" "$B/hle/iop_rt_libs.c" "$B/hle/hle_iop_modules.c"
if [ -n "$PACK_IOP_MODULES" ]; then
  cp -pu "$SRC/ps2rc/iop/rt/iop_rt.c" "$SRC/ps2rc/iop/rt/iop_rt_libs.c" "$SRC/ps2rc/iop/rt/iop_rt.h" \
         "$SRC/ps2rc/iop/rt/iop_rt_int.h" "$B/hle/"
  {
    echo "/* hle_iop_modules.c - GENERATED by mk/build.sh from the pack's [build] iop_modules */"
    echo '#include "hle_iop_rt.h"'
    for m in $PACK_IOP_MODULES; do echo "extern const IopModule $(basename "${m#*=}" .c);"; done
    echo "const HleIopModuleEntry hle_iop_modules[] = {"
    for m in $PACK_IOP_MODULES; do echo "    { \"${m%%=*}\", &$(basename "${m#*=}" .c) },"; done
    echo "    { 0, 0 }"
    echo "};"
  } > "$B/hle/hle_iop_modules.c"
  for m in $PACK_IOP_MODULES; do
    [ -f "${m#*=}" ] || { echo "iop_modules: no ${m#*=} (generate it: python3 -m ps2rc.iop gen FILE.IRX -o ... --sym ...)"; exit 1; }
    cp -pu "${m#*=}" "$B/hle/"
  done
  HLE_DEFS="$HLE_DEFS -DHLE_HAVE_IOP_RT"
  echo "IOP modules: $PACK_IOP_MODULES"
fi
if [ -n "$PROFILE" ]; then                             # the profile's source set (see above)
  for f in $PROF_EXCLUDE; do                          # PROFILE_KEEP: developer test aids kept anyway (A/B sets)
    case " $PROFILE_KEEP " in *" $f "*) continue ;; esac
    rm -f "$B/hle/$f"
  done
  add_src() { if [ -d "$1" ]; then copy_dir "$1"; else cp -pu "$1" "$B/hle/"; fi; }
  add_inc() {                                          # include path only (#included by a glue unit)
    if [ -d "$1" ]; then
      for f in "$1"/*.c "$1"/*.h "$1/$TARGET"/*.c "$1/$TARGET"/*.h; do [ -f "$f" ] && cp -pu "$f" "$B/hle/rt/"; done
    else cp -pu "$1" "$B/hle/rt/"; fi
    return 0
  }
  for x in $PROF_EXTRA; do add_src "$x"; done
  for x in $PROF_INCLUDE; do add_inc "$x"; done
  if [ "$AUDIO" = 1 ]; then
    for x in $PROF_AUDIO_EXTRA; do add_src "$x"; done
    for x in $PROF_AUDIO_INCLUDE; do add_inc "$x"; done
  fi
  for g in $PROF_GEN; do                               # path:define:include_only:audio
    IFS=: read -r gpath gdef ginc gaud <<< "$g"
    [ "$gaud" = 1 ] && [ "$AUDIO" != 1 ] && continue
    if [ "$ginc" = 1 ]; then cp -pu "$gpath" "$B/hle/rt/"; else cp -pu "$gpath" "$B/hle/"; fi
    HLE_DEFS="$HLE_DEFS -D$gdef"
  done
fi
TRANS_NAME=$(python3 -c "
import json,sys; s=json.load(open('$TRANS/stats.json'))
print('%s,%s,exempt=%d' % (s.get('variant'), (s.get('function_set') or 'v1').split('/')[-1], len((s.get('exempt') or {}).get('main', []))))")
TRANS_NAME="$TRANS_NAME,alias=$ALIAS,layout=$([ -n "$LAYOUT" ] && basename "$LAYOUT" || echo none)"   # no spaces
[ -n "$Y_HDR" ] && TRANS_NAME="$TRANS_NAME,y=$(echo "$Y_HDR" | tr ',' '+')"                   # header levers
HLE_DEFS="$HLE_DEFS -DHLE_TRANSLATION=\\\"$TRANS_NAME\\\""
echo "translation: $TRANS ($TRANS_NAME)"
# the hook bindings (the HLE sources name their hooks; the pack's hooks.def gives the addresses) and the pack's values
python3 "$SRC/ps2rc/bind.py" "$PACK_HOOKS" "$B/hle/hle_bind.h" "$B/hle"
python3 "$SRC/ps2rc/pack.py" cheader ${PACK:+"$PACK"} "$B/hle/hle_pack.h"
# 3. runtime header: original + target delta (psp: masked accessors + rtx_/rmx_; host: the same with alias checks)
if [ "$TARGET" = host ]; then MODE=check; else MODE=psp; fi
YH="$Y_HDR"; [ "$TARGET" != psp ] && YH=$(echo "$Y_HDR" | tr ',' '\n' | grep -v '^ca2\?$' | paste -sd, -)
python3 "$SRC/ps2rc/pipeline/patch_rt_header.py" "$SRC/runtime/r5900_rt.h" "$B/hle/rt/r5900_rt.h" --mode $MODE \
    --alias "$ALIAS" $MASKBASE ${YH:+--y "$YH"}
cd "$B"
if [ "$TARGET" = vita ]; then
  echo "$Y_GEN" > flags.new                                # objects of other flags are rebuilt
  cmp -s flags.new flags.txt || rm -rf obj/gen obj/hle
  mv flags.new flags.txt
  echo "$Y_GEN_EE" > flags_ee.new                          # Y_GEN_EE: flags of the EE program's units only
  [ -f flags_ee.txt ] || echo "" > flags_ee.txt            # (main_* / ov*_*: not the VU1 units, which take ~30 min)
  cmp -s flags_ee.new flags_ee.txt || rm -f obj/gen/main_*.o obj/gen/ov[0-9]*_*.o
  mv flags_ee.new flags_ee.txt
  # PGO_X (env, default empty): extra flags of the HLE objects + the non-EE, non-VU1 generated units (Makefile.vita)
  echo "${PGO_X:-}" > pgoxflags.new
  [ -f pgoxflags.txt ] || echo "" > pgoxflags.txt
  if ! cmp -s pgoxflags.new pgoxflags.txt; then
    rm -f obj/hle/*.o                       # (objects only: a PGO use build keeps its .gcda files here)
    for f in gen/*.c; do case "$f" in gen/main_*|gen/ov[0-9]_*|*vu1*) ;; *) b=$(basename "$f" .c); rm -f obj/gen/$b.o ;; esac; done
  fi
  mv pgoxflags.new pgoxflags.txt
  # PGO_PROF (env, a directory with gen/*.gcda + hle/*.gcda, e.g. a pack's pgo/): the profile the use flags read, put
  # beside the objects; when it changes, the profiled objects are rebuilt (make has no .gcda dependency)
  if [ -n "${PGO_PROF:-}" ]; then
    pstamp=$(cat "$PGO_PROF"/gen/*.gcda "$PGO_PROF"/hle/*.gcda | md5sum | cut -c1-32)
    if [ "$(cat pgo_prof.txt 2>/dev/null)" != "$pstamp" ]; then
      mkdir -p obj/gen obj/hle
      rm -f obj/gen/main_*.o obj/gen/ov[0-9]*_*.o obj/hle/*.o obj/gen/*.gcda obj/hle/*.gcda
      for f in gen/*.c; do case "$f" in gen/main_*|gen/ov[0-9]_*|*vu1*) ;; *) rm -f "obj/gen/$(basename "$f" .c).o" ;; esac; done
      cp "$PGO_PROF"/gen/*.gcda obj/gen/ && cp "$PGO_PROF"/hle/*.gcda obj/hle/ || exit 1
      echo "$pstamp" > pgo_prof.txt
      echo "PGO: profile $PGO_PROF ($pstamp) installed"
    fi
  fi
  make -f "$SRC/mk/Makefile.vita" -j"$J" gen_objs GEN_EXTRA="$Y_GEN" GEN_EE_FLAGS="$Y_GEN_EE" PGO_X="${PGO_X:-}" > make_gen.log 2>&1       || { grep -E "error|Error" make_gen.log | head -20; exit 1; }
  echo "generated units compiled: $(grep -c 'arm-vita-eabi-gcc -c' make_gen.log) in $(( $(date +%s) - start )) s"
  rm -f ps2rc.elf eboot.bin ps2rc.vpk                   # a failed step must not leave the previous VPK behind
  # the build id (set at the start: start time + the core's and the pack's commits there, + = uncommitted changes), on
  # the screen, in run.log and in the app's name on the home screen. BUILD_ID from the environment (no spaces) replaces
  # it: a reproducible build (no time in the eboot)
  echo "build id: $BUILD_ID"
  rm -f obj/hle/hle_vita.o obj/hle/hle_bootpace.o obj/hle/hle_vita_pad.o   # the units that use the build id define (it changes every build)
  # IOP_OPT (env, default empty): extra compiler flags for the IOP units (the runtime and the translated modules), e.g.
  # IOP_OPT="-O3 -marm"; their objects are rebuilt when it changes
  IOP_OBJS=""
  if [ -n "$PACK_IOP_MODULES" ]; then
    IOP_OBJS="obj/hle/iop_rt.o obj/hle/iop_rt_libs.o"
    for m in $PACK_IOP_MODULES; do IOP_OBJS="$IOP_OBJS obj/hle/$(basename "${m#*=}" .c).o"; done
  fi
  echo "${IOP_OPT:-}" > iopflags.new
  cmp -s iopflags.new iopflags.txt || rm -f $IOP_OBJS
  mv iopflags.new iopflags.txt
  make -f "$SRC/mk/Makefile.vita" vpk HLE_DEFS="$HLE_DEFS -DHLE_BUILD_ID=\\\"$BUILD_ID\\\"" PACK_LDFLAGS="$PACK_VITA_LDFLAGS" \
       IOP_OBJS="$IOP_OBJS" IOP_OPT="${IOP_OPT:-}" PGO_X="${PGO_X:-}" \
       VITA_TITLE="${BUILD_ID%%_*} ${PACK_TITLE:-PS2RC}" > make.log 2>&1
  mk_status=$?
  grep -E "error|warning: implicit|undefined reference|vita-elf-create:|Aborted" make.log | head -40
  [ $mk_status -eq 0 ] || { echo "FAILED: make vpk (exit $mk_status), see $B/make.log"; exit 1; }
  test -f ps2rc.vpk
  arm-vita-eabi-size ps2rc.elf
  ls -la eboot.bin ps2rc.vpk
  echo "build wall time: $(( $(date +%s) - start )) s (VPK: $B/ps2rc.vpk)"
  exit 0
fi
if [ "$TARGET" = host ]; then
  GEN_OPT="-O1"
  [ -n "$MASKBASE" ] && GEN_OPT="$GEN_OPT -DRMB_CHECK"
  echo "$GEN_OPT${Y_GEN_EE:+|$Y_GEN_EE}" > flags.new       # objects of other flags are rebuilt
  cmp -s flags.new flags.txt || rm -rf obj/gen ps2rc_host
  mv flags.new flags.txt
  make -f "$SRC/mk/Makefile.host" -j"$J" ps2rc_host GEN_OPT="$GEN_OPT" GEN_EE_FLAGS="${Y_GEN_EE:-}" CFLAGS_HLE_EXTRA="$HLE_DEFS" PACK_LDFLAGS="$PACK_HOST_LDFLAGS" 2>&1 \
      | grep -v "^make" | tail -40
  test "${PIPESTATUS[0]}" = 0
  echo "build wall time: $(( $(date +%s) - start )) s"
  ls -la "$B/ps2rc_host" | awk '{print "binary:", $5, "bytes"}'
  exit 0
fi
# 4. PSP: all generated units in parallel, then HLE + link + EBOOT
#    a code layout (-ffunction-sections, order.ld: the main-loop functions first in .text) when the pack has one
GEN_EXTRA=""; HLE_EXTRA=""; LAYOUT_ORDER=""
rm -f order.ld
if [ -n "$LAYOUT" ] && [ -f "$LAYOUT/order.ld" ]; then
  cp "$LAYOUT/order.ld" order.ld
  # the native fast paths (HLE, -ffunction-sections) first in .text, next to the hot generated code
  [ -n "$Y_NATIVE" ] && sed -i 's/^\.text : {$/.text : {\n  *(.text.y_nat_*)/' order.ld
  GEN_EXTRA="-ffunction-sections"; HLE_EXTRA="-ffunction-sections"; LAYOUT_ORDER="order.ld"
fi
[ -n "$Y_GEN" ] && GEN_EXTRA="$GEN_EXTRA $Y_GEN"          # extra compiler flags for the generated units
echo "$GEN_EXTRA|$HLE_EXTRA" > flags.new                  # objects of other flags are rebuilt
cmp -s flags.new flags.txt || rm -rf obj/gen obj/hle
mv flags.new flags.txt
[ -f splash.txt ] || [ "$SPLASH" != 0 ] || echo "splash=0" > splash.txt   # dirs built before = no splash
echo "splash=$SPLASH" > splash.new                       # a SPLASH change rebuilds the HLE objects (not obj/gen)
cmp -s splash.new splash.txt || rm -rf obj/hle
mv splash.new splash.txt
make -f "$SRC/mk/Makefile.psp" -j"$J" gen_objs GEN_EXTRA="$GEN_EXTRA" HLE_EXTRA="$HLE_EXTRA" \
    LAYOUT_ORDER="$LAYOUT_ORDER" > make_gen.log 2>&1 || { grep -E "error|Error" make_gen.log | head -20; exit 1; }
echo "generated units compiled: $(grep -c 'psp-gcc -c' make_gen.log) in $(( $(date +%s) - start )) s"
rm -f PARAM.SFO                                        # build.mak never remakes it (a stale menu title otherwise)
rm -f ps2rc.elf                                         # relink: order.ld is not a make dependency
make -f "$SRC/mk/Makefile.psp" HLE_DEFS="$HLE_DEFS" HLE_BUILD="$HLE_BUILD" PSP_TITLE="$PACK_TITLE" PACK_LDFLAGS="$PACK_PSP_LDFLAGS" GEN_EXTRA="$GEN_EXTRA" \
    HLE_EXTRA="$HLE_EXTRA" LAYOUT_ORDER="$LAYOUT_ORDER" 2>&1 | tee make.log | grep -E "error|warning|stubs out of order" | head -40 || true
if grep -q "stubs out of order" make.log; then echo "BUILD ERROR: stubs out of order"; exit 1; fi
test -f EBOOT.PBP
psp-size -t obj/gen/*.o | tail -1 | awk '{print "generated code: text", $1, "data", $2, "bss", $3}'
psp-size -t obj/hle/*.o | tail -1 | awk '{print "HLE runtime: text", $1, "data", $2, "bss", $3}'
psp-size ps2rc.elf
ls -la EBOOT.PBP
mkdir -p "$PKG_OUT"
cp EBOOT.PBP "$PKG_OUT/EBOOT.PBP"
cp ps2rc.elf "$PKG_OUT/ps2rc.elf"                        # symbols: maps a crash EPC to its function
psp-size -A ps2rc.elf > "$PKG_OUT/ps2rc_size.txt"
echo "build wall time: $(( $(date +%s) - start )) s (EBOOT.PBP -> $PKG_OUT)"
