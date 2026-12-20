#!/usr/bin/env bash
# PC simulation of the line follower and unit test of the course logic. Needs gcc.
# Run from anywhere: tools/sim/run.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$HERE/../.."; OUT="${TMPDIR:-/tmp}/lf_sim"
mkdir -p "$OUT"
sed "s/^#define DEBUG_PRINT .*/#define DEBUG_PRINT 1/" "$ROOT/include/Config.h" > "$OUT/Config.h"
# -I"$HERE" first: its board_io.h / fsl_debug_console.h stubs replace the real ones
gcc -O1 -w -DLF_HOST_SIM -I"$OUT" -I"$HERE" -I"$ROOT/include" -o "$OUT/sim" \
    "$HERE/sim_stubs.c" "$HERE/cstub.c" "$ROOT/source/line_follow.c" "$ROOT/source/course.c" \
    "$ROOT/source/route.c" -lm
PAT='ignored|JUNCTION|LEFT \(|RIGHT|STRAIGHT|FINISH|DEADEND|done|STOP|LOST|scan|FAIL|recorded|SAVED|SPEED|drift'
for s in $(seq 1 18); do
  echo "## $s: $("$OUT/sim" $s | grep -E "$PAT" | tr '\n' ' ')"
done
# speedster: SPD = the stored route (type+turn : exits @ explorer ms to reach it)
spd() { echo "## $1 speedster [$2]: $(SPD="$2" "$OUT/sim" $1 | grep -E "$PAT" | tr '\n' ' ')"; }
spd 19 "JL:LR@100 F"
spd 20 "JR:LR@100 F"
spd 21 "CL:L@1500 F"
spd 22 "CL:L@1500 F"
spd 23 "JS:LS@100 F"
spd 24 "JS:LS@1500 CL:L@1500 F"
# the same route runs, faster: SW3 held 1 s = aggressive, 2 s = aggressiver
for h in 1000 2000; do
  for s in 19 21 24; do
    case $s in 19) r="JL:LR@100 F";; 21) r="CL:L@1500 F";; 24) r="JS:LS@1500 CL:L@1500 F";; esac
    echo "## $s hold $h [$r]: $(HOLD=$h SPD="$r" "$OUT/sim" $s | grep -E "$PAT|GO" | tr '\n' ' ')"
  done
done
gcc -O1 -w -I"$HERE" -I"$ROOT/include" -o "$OUT/test_course" "$HERE/test_course.c" "$ROOT/source/course.c"
"$OUT/test_course"
gcc -O1 -Wall -Wextra -I"$HERE" -I"$ROOT/include" -o "$OUT/test_route" "$HERE/test_route.c" "$ROOT/source/route.c" "$ROOT/source/course.c"
"$OUT/test_route"
