# AGENTS.md: working on this repo

Read this first, then `context.md` (current state, hardware facts, test history) and
`README.md` (modes, pins, files). `CLAUDE.md` has the short project rules.

## What this is
Firmware for an NXP Cup line follower (FRDM-MCXN947, Cortex-M33, MCUXpresso SDK) that learns
a course of straights and 90-degree turns with the explorer (SW2) and drives the shortest
route fast with the speedster (SW3).
Everything is in `APP_MODE_LINEFOLLOW` (`source/line_follow.c`); all tunables are in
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
- Compile check without the IDE: `./build.sh` on the Mac (IDE toolchain), or any
  `arm-none-eabi-gcc` / `clang --target=thumbv8m.main-none-eabi` with the project headers.
- PC simulation and unit tests: `tools/sim/run.sh` (needs only gcc). 13 scripted scenarios
  (corners, junctions, crossroads, dead end (left spin, classified by spin time), missed corners, skewed junction, finish, noise, false junctions after a
  turn) plus dead-end removal tests. Add a scenario to `tools/sim/sim_stubs.c` for every bug
  found on the mat. Build define `LF_HOST_SIM` skips hardware register access.
- Flash: in the IDE, Project > Build Project, then Run > Debug Last Launched (MCU-LINK
  CMSIS-DAP; answer "Yes" to the MCXN947 vs MCXN947VDFT mismatch), Resume, then Terminate.
  The owner then unplugs USB-C and presses SW1. Flashing keeps the stored course (flash
  hashing, only program sectors are rewritten).
- Show the course: `python3 tools/course_show.py` (reads the car, saves new runs in
  `tools/runs/`, opens the map; `--watch` = on every plug-in, `tools/course_autoshow.sh
  install` runs that from login). Commit `tools/runs/` after mat sessions.
- Read the course: `python3 tools/course_read.py -o course.txt` (LinkServer flash dump over
  USB, no debug session; plan + the last 7 runs with spin times). Or: start a debug session
  and Resume; the car prints `#COURSE BEGIN` ...
  `#COURSE END` in the Console. Save it to a text file and run
  `python3 tools/course_map.py console.txt -o map.html`.

## Code map (main parts)
- `source/line_follow.c`: state machine IDLE/ARMING/RUN/JUNCTION/TURN/DONE. RUN = PID +
  junction detection; JUNCTION = creep and note exits, decide (left priority, or the route
  for the speedster, `source/route.c`); TURN = speedster on route: arc without stopping; else stop, spin in place toward the side until the line is under sensors 4-5, settle (every turn: junction, corner, U-turn,
  lost line). A lost line near the middle spins left and the spin time tells drift /
  corner / dead end (`classify_lost`).
- `source/course.c` (pure, host-testable): event recording, `Course_Simplify` (dead-end
  removal), CRC, dump. `source/course_flash.c`: plan + the last 7 raw runs in flash
  (`tools/course_read.py` reads them over USB).
- `source/board_io.c`: sensors (`Sensors_ReadLine` applies polarity, ignore mask, order),
  `Motors_Set` (min duty, weak-direction gain, channel mapping), buttons, LED, `Millis()`.
- `source/spin_test.c`, `source/calib.c`, `source/sensor_adc.c`, `source/hw_test.c`: test modes.
- `source/maze_run.c`, `source/maze_solver.c`: older maze approach (APP_MODE_MAZE), unused.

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
