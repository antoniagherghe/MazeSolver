#!/usr/bin/env bash
# PC tests of the maze mode. Needs only gcc. Run from anywhere: tools/sim/run.sh
#  1. unit test of the dead-end removal (Path_Reduce)
#  2. full simulation of try 1 + try 2 on 3 drawn mazes, without and with sensor noise
# VERBOSE=1 shows every decision the car makes.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$HERE/../.."; OUT="${TMPDIR:-/tmp}/maze_sim"
mkdir -p "$OUT"
sed "s/^#define DEBUG_PRINT .*/#define DEBUG_PRINT 1/" "$ROOT/include/Config.h" > "$OUT/Config.h"
printf '#include <stdio.h>\n#define PRINTF printf\n' > "$OUT/fsl_debug_console.h"

gcc -O1 -Wall -Wno-misleading-indentation -I"$OUT" -I"$ROOT/include" -o "$OUT/test_path" \
    "$HERE/test_path.c" "$ROOT/source/path.c"
"$OUT/test_path"

gcc -O1 -Wall -Wno-misleading-indentation -DLF_HOST_SIM -I"$OUT" -I"$ROOT/include" -o "$OUT/sim" \
    "$HERE/maze_sim.c" "$ROOT/source/maze_lhr.c" "$ROOT/source/path.c" -lm
rc=0
# args: noise, speed model (0 proportional, 1 faster, 2 slower at high speed), grid scale
run_case() {
  local m=$1 noise=$2 model=$3 scale=$4 imb=${5:-1.0} hide=${6:-}
  log="$("$OUT/sim" $m $noise $model $scale $imb $hide || true)"
  [[ "${VERBOSE:-0}" == 1 ]] && echo "$log"
  want="$(echo "$log" | sed -n 's/.*expected shortest path \(.*\)/\1/p')"
  got="$(echo "$log" | sed -n 's/^#PATH OPT [0-9]* \([^ ]*\).*/\1/p' | tail -1 | tr -d 'lrF\r')"
  fb="$(echo "$log" | grep -c 'left-hand rule\]' || true)"
  em="$(echo "$log" | grep -c 'EMERGENCY' || true)"
  t1="$(echo "$log" | sed -n 's/SIM: try 1 .*, \([0-9.]*\) s, max off-line \([0-9]*\).*/\1s (off \2mm)/p')"
  t2="$(echo "$log" | sed -n 's/SIM: try 2 .*, \([0-9.]*\) s, max off-line \([0-9]*\).*/\1s (off \2mm)/p')"
  off2="$(echo "$log" | sed -n 's/SIM: try 2 .*max off-line \([0-9]*\).*/\1/p')"
  if echo "$log" | grep -q "SIM DONE" && [[ "$got" == "$want" && "$fb" == 0 && "${off2:-999}" -lt 60 ]]; then res=OK; else res=FAIL; rc=1; fi
  printf "maze %d x%s noise %d model %d %s%s: opt %-4s try 1 %-17s try 2 %-17s emergencies %s  %s\n" \
    $m $scale $noise $model "$([[ $imb != 1.0 ]] && echo "left wheel x$imb ")" "$hide" "$got" "$t1" "$t2" "$em" "$res"
  [[ $res == FAIL && "${VERBOSE:-0}" != 1 ]] && echo "$log" | tail -12 || true
}
for scale in 1 2; do for model in 0 1 2; do for noise in 0 1; do for m in 1 2 3 4; do
  run_case $m $noise $model $scale
done; done; done; done
echo "motor imbalance (left wheel 12 % slower) and a junction missed at speed in try 2:"
for m in 1 2 3 4; do run_case $m 1 0 2 0.88; done
for model in 0 1; do run_case 4 1 $model 2 1.0 hide; run_case 4 1 $model 2 0.88 hide; done

# safety net: no braking margin at all and a car 3x faster than expected
# when sprinting: every overshoot must brake, back up and still take the right turn
OUT2="$OUT/emerg"; mkdir -p "$OUT2"
sed -e "s/^#define LF_APPROACH_UNITS .*/#define LF_APPROACH_UNITS 0/" -e "s/^#define LF_APPROACH_REL .*/#define LF_APPROACH_REL 0.0f/" \
    "$OUT/Config.h" > "$OUT2/Config.h"
cp "$OUT/fsl_debug_console.h" "$OUT2/"
gcc -O1 -Wall -Wno-misleading-indentation -DLF_HOST_SIM -I"$OUT2" -I"$ROOT/include" -o "$OUT/sim" \
    "$HERE/maze_sim.c" "$ROOT/source/maze_lhr.c" "$ROOT/source/path.c" -lm
echo "safety-net stress test (no sprint margin):"
for model in 0 3; do for m in 1 2 3; do run_case $m 1 $model 2; done; done
exit $rc
