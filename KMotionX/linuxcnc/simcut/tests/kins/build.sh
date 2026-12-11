#!/bin/bash
# build.sh - LinuxCNC's kinematics modules with rotary joints, compiled UNCHANGED from LinuxCNC's
# sources into one shared object each, against the stand-in HAL of src/fakehal.c: nothing here
# can reach a running LinuxCNC, and nothing of LinuxCNC is installed or changed.
#
#   LINUXCNC_SRC   the src folder of a LinuxCNC source tree (default: ~/linuxcnc-master/src).
#                  xyzab_tdr_kins and the two trsrn modules are halcompile components: their C
#                  exists only in a tree that was built (src/objects/hal/components).
#
# Output: build/lib_<module>.so beside this file (not kept in the repository).  A module whose
# sources are not there or do not build is left out, and said so.  Exit 77: nothing to build
# with (no gcc, no sources); check_modules.py then skips.
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="${LINUXCNC_SRC:-$HOME/linuxcnc-master/src}"
K="$SRC/emc/kinematics"
C="$SRC/objects/hal/components"
OUT="$HERE/build"

if ! command -v gcc >/dev/null 2>&1; then echo "check-modules: no gcc here"; exit 77; fi
if [ ! -f "$K/trtfuncs.c" ]; then
    echo "check-modules: no LinuxCNC sources in $SRC (set LINUXCNC_SRC to the src folder of a LinuxCNC tree)"; exit 77
fi
mkdir -p "$OUT"
rm -f "$OUT"/lib_*.so

# the flags src/Makefile compiles a uspace realtime module with
CFLAGS="-O2 -fPIC -DRTAPI -DUSPACE -D_GNU_SOURCE -Drealtime -D__MODULE__ -fno-fast-math
 -fno-unsafe-math-optimizations -fno-builtin-sin -fno-builtin-cos -fno-builtin-sincos
 -fno-strict-aliasing -fwrapv -Wno-declaration-after-statement -std=gnu11 -w"

# the files src/Makefile links beside a module's own: those of them this tree has
have() { for f in "$@"; do [ -f "$f" ] && printf '%s\n' "$f"; done; }
mapfile -t SW     < <(have "$K/kins_util.c" "$K/switchkins.c" "$K/switchkins_main.c" "$K/switchkins_setup.c" "$K/userkfuncs.c")
mapfile -t SWCOMP < <(have "$K/kins_util.c" "$K/switchkins.c" "$K/switchkins_setup.c")
mapfile -t SINGLE < <(have "$K/kins_util.c" "$K/kins_single.c" "$K/kins_single_module.c")

built=0
build() {  # name, the module's own sources, then the shared ones
    local name=$1; shift
    local objs=() src o
    if [ ! -f "$1" ]; then echo "  left out: $name (no $1)"; return; fi
    mkdir -p "$OUT/$name"
    for src in "$@" "$HERE/src/fakehal.c" "$HERE/src/api.c"; do
        o="$OUT/$name/$(basename "${src%.c}").o"
        if ! gcc -c $CFLAGS -I"$SRC" -I"$SRC/../include" "$src" -o "$o" 2>"$OUT/$name.log"; then
            echo "  left out: $name ($(basename "$src") does not compile with this tree: $OUT/$name.log)"; return
        fi
        objs+=("$o")
    done
    # -Bsymbolic as the real link does; -z defs: a HAL function the stand-in does not supply
    # fails the build instead of being looked for in a real library at run time
    if ! gcc -shared -Wl,-Bsymbolic -Wl,-z,defs -o "$OUT/lib_$name.so" "${objs[@]}" -lm 2>"$OUT/$name.log"; then
        echo "  left out: $name (does not link with this tree: $OUT/$name.log)"; rm -f "$OUT/lib_$name.so"; return
    fi
    if ldd "$OUT/lib_$name.so" | grep -qi "linuxcnc\|hal"; then
        echo "  left out: $name (it links a LinuxCNC library)"; rm -f "$OUT/lib_$name.so"; return
    fi
    built=$((built + 1))
}

build xyzac-trt-kins  "$K/xyzac-trt-kins.c" "$K/trtfuncs.c" "${SW[@]}"
build xyzbc-trt-kins  "$K/xyzbc-trt-kins.c" "$K/trtfuncs.c" "${SW[@]}"
build 5axiskins       "$K/5axiskins.c" "${SW[@]}"
build maxkins         "$K/maxkins.c" "${SINGLE[@]}"
build rotatekins      "$K/rotatekins.c" "${SINGLE[@]}"
build xyzab_tdr_kins  "$C/xyzab_tdr_kins.c" "${SWCOMP[@]}"
build xyzacb_trsrn    "$C/xyzacb_trsrn.c" "${SWCOMP[@]}"
build xyzbca_trsrn    "$C/xyzbca_trsrn.c" "${SWCOMP[@]}"
echo "check-modules: $built modules built from $SRC"
[ "$built" -gt 0 ] || exit 77
