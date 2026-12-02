#!/bin/bash
# ci-probe/rules.sh BUILD OUT LABEL
#   Runs the rule experiments of the collapse decision on the libraries in BUILD, for the variant LABEL:
#     the 25 doubles around 0.0014, the scan of i = 2500..4000 (+0.0010 .. +0.0040), and nine geometries x 400 shifts.
#   The geometry probe is built once (the first call) and reused: the workflow rebuilds TKFillet between variants.
#   Output: OUT/results-LABEL.txt, ulp25-LABEL.txt, scan-LABEL.txt, geo-LABEL.json
#   QUICK=1 shortens the runs (a dry run of the plumbing).
# On Windows (Git Bash, MSVC, cl on the PATH) the probe is built with cl and every path is passed in the C:/ form.
set -u -o pipefail
BUILD=${1:?build dir}; OUT=${2:?out dir}; L=${3:?label}
case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) WIN=1 ;; *) WIN=0 ;; esac
PY=$(command -v python3 || command -v python)
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd); BUILD=$(cd "$BUILD" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
if [ "$WIN" = 1 ]; then OUT=$(cygpath -m "$OUT"); BUILD=$(cygpath -m "$BUILD"); HERE=$(cygpath -m "$HERE"); fi
CXX=${CXX:-c++}; OS=$(uname -s)
RES="$OUT/results-$L.txt"; : > "$RES"
say() { echo "$@" | tee -a "$RES"; }
PROBE="$OUT/probe"; [ "$WIN" = 1 ] && PROBE="$OUT/probe.exe"

if [ "$WIN" = 1 ]; then
  LIBFILE=$(find "$BUILD" -name TKernel.lib | head -1)
  DLLFILE=$(find "$BUILD" -name TKernel.dll | head -1)
  [ -n "$DLLFILE" ] || { say "no TKernel.dll in $BUILD"; exit 1; }
  export PATH="$(cygpath -u "$(dirname "$DLLFILE")"):$PATH"
else
  LIBFILE=$(find "$BUILD" \( -name libTKernel.so -o -name libTKernel.dylib \) | head -1)
fi
[ -n "$LIBFILE" ] || { say "no TKernel library in $BUILD"; exit 1; }
LIBDIR=$(dirname "$LIBFILE")
HDR=$(find "$BUILD" -name BRepFilletAPI_MakeFillet.hxx | head -1)
[ -n "$HDR" ] || { say "no OCCT headers in $BUILD"; exit 1; }
INC=$(dirname "$HDR")

say "# variant $L"
say "$(uname -a)"; say "machine: $(uname -m)"
if [ ! -x "$PROBE" ]; then
  if [ "$WIN" = 1 ]; then
    say "cl: $(cl 2>&1 | head -1)"
    LIBS=$(cd "$LIBDIR" && ls TK*.lib | tr '\n' ' ')
    MSYS2_ARG_CONV_EXCL='*' cl -nologo -EHsc -MD -O1 -std:c++17 -D_USE_MATH_DEFINES -D_CRT_SECURE_NO_WARNINGS -I"$INC" "$HERE/shift1824geo.cxx" -Fe:"$PROBE" -Fo:"$OUT/" -link -LIBPATH:"$LIBDIR" $LIBS >> "$RES" 2>&1 \
      || { say "probe build failed"; tail -30 "$RES"; exit 1; }
  else
    if [ "$OS" = Darwin ]; then say "$(sw_vers | tr '\n' ' ')"; say "cpu: $(sysctl -n machdep.cpu.brand_string 2>/dev/null || true)"; else say "$(ldd --version | head -1)"; say "cpu: $(grep -m1 'model name' /proc/cpuinfo 2>/dev/null || true)"; fi
    say "c++: $($CXX --version | head -1)"
    LIBS=$(ls "$LIBDIR"/libTK*.so "$LIBDIR"/libTK*.dylib 2>/dev/null | sed -E 's#.*/lib(TK[A-Za-z0-9]+)\.(so|dylib)$#-l\1#' | grep -E '^-lTK[A-Za-z0-9]+$' | sort -u | tr '\n' ' ')
    "$CXX" -std=c++17 -Wno-deprecated-declarations -O1 -I"$INC" "$HERE/shift1824geo.cxx" -L"$LIBDIR" -Wl,-rpath,"$LIBDIR" $LIBS -o "$PROBE" \
      || { say "probe build failed"; exit 1; }
  fi
  say "probe built against $LIBDIR"
fi
[ -x "$PROBE" ] || { say "no probe in $OUT"; exit 1; }

# the probe runs against whatever TKFillet is in LIBDIR now: say which one
say "TKFillet: $(ls -l "$LIBDIR"/*TKFillet* 2>/dev/null | head -1 | awk '{print $5, $6, $7, $8, $9}')"

if [ -n "${QUICK:-}" ]; then
  say "## quick: the failing shift of the nine-geometry run, and shift 28 of the test geometry"
  G_R=500 G_VY=25 G_VZ=200 G_FR=75 "$PROBE" vals 0.005775000000000001 | tee -a "$RES"
  "$PROBE" idx 28 | tee -a "$RES"
  exit 0
fi

say "## the 25 doubles around 0.0014 (k = -12..12 last-bit steps)"
"$PY" -I "$HERE/ulp25.py" "$PROBE" "$HERE/ulp25.txt" "$OUT/ulp25-$L.txt" | tee -a "$RES"
say "## the scan: i = 2500..4000 of 4000 (+0.0010 .. +0.0040)"
"$PY" -I "$HERE/scan2.py" "$PROBE" 2500 4000 "$OUT/scan-$L.txt" | tee -a "$RES"
say "## nine geometries x 400 shifts"
"$PY" -I "$HERE/geo.py" "$PROBE" "$OUT/geo-$L.json" | tee -a "$RES"

if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then { echo "### $L"; echo '```'; cat "$RES"; echo '```'; } >> "$GITHUB_STEP_SUMMARY"; fi
exit 0
