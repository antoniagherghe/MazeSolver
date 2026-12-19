#!/usr/bin/env bash
# PC simulation of the line follower and unit test of the course logic. Needs gcc.
# Run from anywhere: tools/sim/run.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$HERE/../.."; OUT="${TMPDIR:-/tmp}/lf_sim"
mkdir -p "$OUT"
sed "s/^#define DEBUG_PRINT .*/#define DEBUG_PRINT 1/" "$ROOT/include/Config.h" > "$OUT/Config.h"
# -I"$HERE" first: its board_io.h / fsl_debug_console.h stubs replace the real ones
gcc -O1 -w -DLF_HOST_SIM -I"$OUT" -I"$HERE" -I"$ROOT/include" -o "$OUT/sim" \
    "$HERE/sim_stubs.c" "$HERE/cstub.c" "$ROOT/source/line_follow.c" "$ROOT/source/course.c" -lm
for s in 1 2 3 4 5 6 7 8 9 10 11 12 13 14; do
  echo "## $s: $("$OUT/sim" $s | grep -E 'JUNCTION|LEFT \(|RIGHT|STRAIGHT|FINISH|DEADEND|done|STOP|LOST|scan|FAIL' | tr '\n' ' ')"
done
gcc -O1 -w -I"$HERE" -I"$ROOT/include" -o "$OUT/test_course" "$HERE/test_course.c" "$ROOT/source/course.c"
"$OUT/test_course"
