# AGENTS.md: working on this repo

Read this first, then `context.md` (current state, hardware facts, test history) and
`README.md` (modes, pins, files). `CLAUDE.md` has the short project rules.

## What this is
Firmware for an NXP Cup line follower (FRDM-MCXN947, Cortex-M33, MCUXpresso SDK) that learns
a course of straights and 90-degree turns on try 1 and replays the shortest route on try 2.
Everything is in `APP_MODE_MAZE` (`source/maze_lhr.c`); all tunables are in
`include/Config.h`.

## Golden rules
- **Do not flash until the owner says "flash".** Prepare, compile-check, simulate, commit; then
  wait. The owner tests on a real mat and reports back.
- **Slow and steady first.** Speed does not matter yet; stability does. Change one thing at a
  time and say what to watch for on the next run.
- **Leave the vendor code alone**: `drivers/`, `device/`, `CMSIS/`, `startup/`, `utilities/`,
  `component/`, and the Config-Tools-generated `board/pin_mux.*`, `board/peripherals.*`,
  `board/clock_config.*` (change pins with MCUXpresso Config Tools). Exception: the ROM flash
  API files `drivers/fsl_flash*.{c,h}`, `drivers/fsl_flexspi_nor_flash.h`, `drivers/fsl_efuse.h`
  were copied unchanged from the SDK.
- Commit messages: `type: description` (feat, fix, tune, docs, chore). Keep `README.md` and
  `context.md` up to date when behaviour, pins or workflow change.
- `DEBUG_PRINT` stays 0 for runs without the cable (semihosting halts the car otherwise).

## IMPORTANT: two copies of the project
The MCUXpresso IDE builds the **nested copy** `nxpcup-linefollower/nxpcup-linefollower/`
(git-ignored, older import), not the repo root. After changing files at the root, copy them
into the nested copy before building in the IDE:
```
cp source/<file>.c nxpcup-linefollower/source/
cp include/<file>.h nxpcup-linefollower/include/
```
New files also need `File > Refresh` on the project in the IDE. (The proper fix is to
re-import the root folder as the IDE project; not done yet.)

## Build, check, flash, read
- Linux (this PC): `tools/build_linux.sh` builds `build/nxpcup-linefollower.axf` with the IDE
  toolchain and the IDE's flags (linker scripts in `build/ld/`). Flash without the IDE:
  `/usr/local/LinkServer/LinkServer flash MCXN947:FRDM-MCXN947 load build/nxpcup-linefollower.axf`
  (only the program sectors are rewritten; the path sector at 0x1FC000 is kept).
- Compile check without the IDE: `./build.sh` on the Mac (IDE toolchain), or any
  `arm-none-eabi-gcc` / `clang --target=thumbv8m.main-none-eabi` with the project headers.
- PC simulation and unit tests: `tools/sim/run.sh` (needs only gcc; `VERBOSE=1` for every
  decision). Unit test of the dead-end removal + a geometric simulation (`tools/sim/maze_sim.c`:
  car kinematics, sensor bar with the blind gap) of try 1 + try 2 on drawn mazes, with and
  without dropouts. Add a maze to `maze()` for every bug found on the mat. Build define
  `LF_HOST_SIM` skips hardware register access.
- Flash: in the IDE, Project > Build Project, then Run > Debug Last Launched (MCU-LINK
  CMSIS-DAP; answer "Yes" to the MCXN947 vs MCXN947VDFT mismatch), Resume, then Terminate.
  The owner then unplugs USB-C and presses SW1. Flashing keeps the stored course (flash
  hashing, only program sectors are rewritten).
- Read the path: start a debug session and Resume; the car prints `#PATH RAW ...` and
  `#PATH OPT ...` in the Console. (The old course tools are in `archive/tools/` and read the
  old format only.)

## Code map (main parts)
- `source/maze_lhr.c` (`APP_MODE_MAZE`): state machine IDLE/ARMING/FOLLOW/JUNCTION/TURN/DONE.
  SW2 = try 1 (left-hand rule, records L/S/R/B + corners l/r), SW3 = try 2 (shortest path,
  falls back to the left-hand rule). Every turn = stop, spin in place until the line is under
  sensors 4-5, settle. A lost line near the middle spins left; the spin time tells drift /
  corner / dead end.
- `source/path.c` (pure, host-testable): path letters, `Path_Reduce` (x B y -> one turn), CRC.
  `source/path_flash.c`: one record in the 2nd-to-last flash sector.
- `source/board_io.c`: sensors (`Sensors_ReadLine` applies polarity, ignore mask, order),
  `Motors_Set` (min duty, weak-direction gain, channel mapping), buttons, LED, `Millis()`.
- `source/calib.c`, `source/sensor_adc.c` (`APP_MODE_CALIB`): black/white sensor calibration.
- `archive/`: old line follower + course memory, maze mapper, hw/spin tests, old tools. Not
  compiled.

## Things that bit us
- Sensors S14/S15 are ignored; the PID aims at position 1000, not 0. Junction edges: left = any
  of sensors 0-1, right = sensor 7 only (a wide line drifting from 4-5 touches 6).
- Each motor is weaker in one direction (fast decay). Spin left = both weak. Compensated by
  `MOTOR_WEAK_GAIN`; check with the spin test (tests 1-2 must drive straight).
- Right after a turn the bar crosses the line at an angle and can see all black: junction
  detection is blanked for `LF_TURN_BLANK_MS`.
- A 2 ms all-white reading is normal noise: losses are debounced (`LF_LOST_CONFIRM_MS`).
- The owner cannot be reached through the IDE console while the car runs untethered: rely on
  the stored course and their description.

## Git
Remote `origin` = https://github.com/antoniagherghe/MazeSolver (private). Agents in the cloud
cannot push (no credentials, no network from the Mac shell): commit locally and ask the owner
to run `git push origin main`.
