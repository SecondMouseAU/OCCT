#!/bin/bash
# ci-probe/run.sh PHASE BUILD OUT
#   PHASE orig : build the probe against BUILD and run the experiments on the code as it is
#   PHASE fix  : run the experiments again (the workflow applied fix.patch and rebuilt TKFillet in between)
# Results go to OUT/results-PHASE.txt and, in a workflow, to the job summary.
# Never start a probe through /usr/bin/timeout: it is a protected binary, dyld strips DYLD_INSERT_LIBRARIES from its
# environment, and the probe then runs on Apple's libm whatever LIBM_MODE says.
set -u -o pipefail
PHASE=${1:?phase}; BUILD=${2:?build dir}; OUT=${3:?out dir}
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd); BUILD=$(cd "$BUILD" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
CXX=${CXX:-c++}; CC=${CC:-cc}; OS=$(uname -s)
RES="$OUT/results-$PHASE.txt"; : > "$RES"
say() { echo "$@" | tee -a "$RES"; }
PROBE="$OUT/probe"

LIBFILE=$(find "$BUILD" \( -name libTKernel.so -o -name libTKernel.dylib \) | head -1)
[ -n "$LIBFILE" ] || { say "no libTKernel in $BUILD"; exit 1; }
LIBDIR=$(dirname "$LIBFILE")
HDR=$(find "$BUILD" -name BRepFilletAPI_MakeFillet.hxx | head -1)
[ -n "$HDR" ] || { say "no OCCT headers in $BUILD"; exit 1; }
INC=$(dirname "$HDR")

# ---------------------------------------------------------------------------------------------------------------------
experiments() {  # label
  local L=$1
  say; say "## [$L] shift 28 alone (valid=1 is a pass)"
  "$PROBE" idx 28 | tee -a "$RES"
  say "## [$L] the 64 shifts of #1824's test in one process; the invalid ones"
  "$PROBE" | awk '{ if ($4!="valid=1") printf "%s ", $1 } END { print "(of " NR ")" }' | tee -a "$RES"
  say "## [$L] every one of the 64 shifts moved by the same k ulps, k = -12..12: offsets with an invalid shift"
  python3 -I "$HERE/ulpsweep.py" "$PROBE" -12 12 "$OUT/ulpsweep-$L.txt" > "$OUT/ulpsweep-$L.log" 2>&1
  awk -F'\t' '{ n++; if ($2>0) { f++; s = s " k=" $1 "[" $3 "]" } } END { print "  " f+0 " of " n " offsets leave an invalid shift:" s }' "$OUT/ulpsweep-$L.txt" | tee -a "$RES"
}

shim_run() { env DYLD_INSERT_LIBRARIES="$SH" LIBM_MODE="$1" LIBM_FUNCS="$2" "${@:3}"; }

shim_build() {
  local BP; BP=$(brew --prefix)
  "$CC" -O2 -dynamiclib -o "$OUT/libmshim.dylib" "$HERE/libmshim.c" -I"$BP/include" -L"$BP/lib" -lmpfr -lgmp -Wl,-rpath,"$BP/lib" >> "$RES" 2>&1 \
    || { say "shim build failed"; return 1; }
  SH="$OUT/libmshim.dylib"
  local n; n=$(env DYLD_INSERT_LIBRARIES="$SH" LIBM_MODE=check "$PROBE" idx 28 2>&1 >/dev/null | grep -c '^LIBMSHIM')
  say "shim loaded check: $n report lines (must be above 0)"
  [ "$n" -gt 0 ]
}

shim_64() {
  say "## the 64 shifts under the libm shim; the invalid ones"
  for m in pass cr; do
    printf "  libm %-5s: " "$m" | tee -a "$RES"
    shim_run "$m" all "$PROBE" | awk '{ if ($4!="valid=1") printf "%s ", $1 } END { print "(of " NR ")" }' | tee -a "$RES"
  done
}

shim_orig() {
  shim_build || return
  local ALL=sin,cos,tan,asin,acos,atan,atan2,sinh,cosh,tanh,asinh,acosh,atanh,exp,exp2,exp10,log,log10,pow,hypot
  local INV; INV=$("$PROBE" | awk '{ if ($4!="valid=1") print $1 }' | sed 's/shift=//' | python3 -I -c "
import sys
for l in sys.stdin:
    x = float(l) / 5e-5
    if abs(x - round(x)) < 1e-3:
        print(round(x))
")
  say; say "## the invalid shifts of the 64 that are multiples of 5e-5 (aStep): ${INV:-none}"
  local IDX
  for IDX in ${INV:-}; do
    say; say "## aStep $IDX: Apple libm against correct rounding on every call (calls, differing, by 1 ulp, by more)"
    env DYLD_INSERT_LIBRARIES="$SH" LIBM_MODE=check LIBM_DUMP="$OUT/calls-$IDX.bin" "$PROBE" idx "$IDX" 2>&1 >/dev/null | grep '^LIBMSHIM' | tee -a "$RES"
    python3 -I "$HERE/dumpinfo.py" "$OUT/calls-$IDX.bin" "$OUT/sincos-diff-$IDX.txt" | tee -a "$RES"
    rm -f "$OUT/calls-$IDX.bin"
    say "## aStep $IDX with libm results replaced by correctly rounded ones (valid=1 passes)"
    local spec
    for spec in "pass:" "cr:all" "cr:sincos_stret" "cr:$ALL" "cr:exp" "cr:asin" "cr:acos" "cr:sin" "cr:cos" "cr:hypot" "cr:pow"; do
      printf "  %-6s %-62s: " "${spec%%:*}" "${spec#*:}" | tee -a "$RES"
      shim_run "${spec%%:*}" "${spec#*:}" "$PROBE" idx "$IDX" | awk '{print $4}' | tee -a "$RES"
    done
    if [ -s "$OUT/sincos-diff-$IDX.txt" ]; then
      say "## aStep $IDX: delta-debugging the differing sincos results down to a minimal set that makes it pass"
      python3 -I "$HERE/ddmin.py" "$PROBE" "$SH" "$OUT/sincos-diff-$IDX.txt" "$IDX" "$OUT/ddmin-$IDX.txt" 2>&1 | tail -8 | tee -a "$RES"
      head -n "${SINGLES_MAX:-100000}" "$OUT/sincos-diff-$IDX.txt" > "$OUT/singles-$IDX.list"
      say "## aStep $IDX: correcting each differing sincos result alone"
      python3 -I "$HERE/singles.py" "$PROBE" "$SH" "$OUT/singles-$IDX.list" "$IDX" "$OUT/singles-$IDX.txt" 3 2>&1 | tee -a "$RES"
    fi
  done
  say; shim_64
}

# ---------------------------------------------------------------------------------------------------------------------
if [ "$PHASE" = orig ]; then
  say "# platform"
  say "$(uname -a)"; say "machine: $(uname -m)"
  if [ "$OS" = Darwin ]; then say "$(sw_vers | tr '\n' ' ')"; say "cpu: $(sysctl -n machdep.cpu.brand_string 2>/dev/null || true)"; else say "$(ldd --version | head -1)"; say "cpu: $(grep -m1 'model name' /proc/cpuinfo 2>/dev/null || true)"; fi
  say "c++: $($CXX --version | head -1)"
  LIBS=$(ls "$LIBDIR"/libTK*.so "$LIBDIR"/libTK*.dylib 2>/dev/null | sed -E 's#.*/lib(TK[A-Za-z0-9]+)\.(so|dylib)$#-l\1#' | grep -E '^-lTK[A-Za-z0-9]+$' | sort -u | tr '\n' ' ')
  "$CXX" -std=c++17 -Wno-deprecated-declarations -O1 -I"$INC" "$HERE/shift1824.cxx" -L"$LIBDIR" -Wl,-rpath,"$LIBDIR" $LIBS -o "$PROBE" \
    || { say "probe build failed"; exit 1; }
  say "probe built against $LIBDIR"
  say; say "## cos(2.418807905980401), the call that decides shift 28 on macOS arm64"
  "$CC" -O0 -fno-builtin -o "$OUT/keycall" "$HERE/keycall.c" -lm && "$OUT/keycall" | tee -a "$RES"
fi
[ -x "$PROBE" ] || { say "no probe in $OUT: run the orig phase first"; exit 1; }

experiments "$PHASE"

if [ "$OS" = Darwin ]; then
  if [ "$PHASE" = orig ]; then
    shim_orig
  elif [ -f "$OUT/libmshim.dylib" ]; then
    SH="$OUT/libmshim.dylib"; say; shim_64
  fi
elif [ "$PHASE" = orig ]; then
  say; say "## glibc: does the shift 28 run call cos with the argument that fails on macOS, and what if Apple's value is forced for it"
  "$CC" -O1 -shared -fPIC -o "$OUT/applekey.so" "$HERE/applekey.c" -ldl >> "$RES" 2>&1 \
    && for o in 0 1; do env LD_PRELOAD="$OUT/applekey.so" APPLE_OVERRIDE=$o "$PROBE" idx 28 2>&1 | tee -a "$RES"; done
fi

if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then { echo "### $PHASE"; echo '```'; cat "$RES"; echo '```'; } >> "$GITHUB_STEP_SUMMARY"; fi
exit 0
