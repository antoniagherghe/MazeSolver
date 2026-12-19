#!/usr/bin/env bash
# Command-line build on Linux with the MCUXpresso IDE toolchain, same flags as the IDE's
# Debug build. Output: build/nxpcup-linefollower.axf (+ .bin, .map).
# Linker scripts: build/ld/*.ld (copied once from an IDE Debug build, managed-linker-script
# output; regenerate them from the IDE if the memory layout ever changes).
# Usage: tools/build_linux.sh [clean]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/build"
IDE="${MCUX_IDE_DIR:-/usr/local/mcuxpressoide/ide}"
BIN="$(dirname "$(find "$IDE/plugins" -path '*tools.linux*/tools/bin/arm-none-eabi-gcc' | head -n1)")"
CC="$BIN/arm-none-eabi-gcc"
[[ -x "$CC" ]] || { echo "arm-none-eabi-gcc not found under $IDE" >&2; exit 1; }
[[ "${1:-}" == clean ]] && { rm -rf "$OUT/obj" "$OUT"/*.axf "$OUT"/*.bin "$OUT"/*.map; exit 0; }

DIRS="board component/uart device drivers source startup utilities/debug_console_lite utilities utilities/str"
INC=""
for d in drivers CMSIS CMSIS/m-profile device device/periph utilities utilities/str \
         utilities/debug_console_lite component/uart CMSIS_driver/Include board source include; do
  INC="$INC -I$ROOT/$d"
done
DEFS="-D__REDLIB__ -DCPU_MCXN947VDF -DCPU_MCXN947VDF_cm33 -DCPU_MCXN947VDF_cm33_core0 -DMCUXPRESSO_SDK \
 -DSDK_DEBUGCONSOLE=0 -DMCUX_META_BUILD -DMCXN947_cm33_core0_SERIES -DCR_INTEGER_PRINTF \
 -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG"
CPU="-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb"
CFLAGS="-std=gnu99 $DEFS $INC -O0 -fno-common -g3 -gdwarf-4 -ffunction-sections -fdata-sections \
 -fno-builtin -imacros $ROOT/source/mcux_config.h -fmerge-constants $CPU -specs=redlib.specs -Wall"

mkdir -p "$OUT/obj"
OBJS=""
WARN="$OUT/warnings.txt"; : > "$WARN"
for d in $DIRS; do
  for f in "$ROOT/$d"/*.c; do
    o="$OUT/obj/$(echo "$d" | tr / _)_$(basename "${f%.c}").o"
    if [[ ! -f "$o" || "$f" -nt "$o" || "$ROOT/include/Config.h" -nt "$o" ]]; then
      "$CC" $CFLAGS -c "$f" -o "$o" 2>>"$WARN"
    fi
    OBJS="$OBJS $o"
  done
done
(cd "$OUT/ld" && "$CC" -nostdlib -Xlinker -no-warn-rwx-segments -Xlinker -Map="$OUT/nxpcup-linefollower.map" \
  -Xlinker --gc-sections -Xlinker -print-memory-usage -Xlinker --sort-section=alignment $CPU \
  -T nxpcup-linefollower_Debug.ld -o "$OUT/nxpcup-linefollower.axf" $OBJS)
"$BIN/arm-none-eabi-objcopy" -O binary "$OUT/nxpcup-linefollower.axf" "$OUT/nxpcup-linefollower.bin"
"$BIN/arm-none-eabi-size" "$OUT/nxpcup-linefollower.axf"
grep -E "source/|include/" "$WARN" | grep -i warning || echo "no warnings in source/ include/"
