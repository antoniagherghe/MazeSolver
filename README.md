# MazeSolver

Our team's repo for the robotics hackathon (Dec '26). The firmware runs on an
**NXP FRDM-MCXN947** board, the NXP Cup shield, 8 IR line sensors and two DC motors.

The starting point is NXP's line-follower template
([NXP-Linefollower](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)).
We build our own line-following and maze-solving logic on top of it.

> **Status:** the firmware has two modes: black/white **sensor calibration** and the
> **maze solver** (try 1 explores with the left-hand rule and records every turn, try 2
> drives the shortest path). The maze mode passes the PC simulation; not yet tested on the
> mat. Older modes are kept, not compiled, in `archive/`. Full details: [`context.md`](context.md).

---

## Hardware

| Part | Details |
|---|---|
| MCU board | FRDM-MCXN947 (Arm Cortex-M33, 150 MHz, 2 MB flash, 512 KB RAM) |
| Shield | NXPCUP-Shield-FRDM-MCXN947 |
| Line sensors | 8 IR reflective sensors, digitised by LM339 comparators (digital 0/1). Thresholds set by pots **RV1 / RV2**. The pin config has two groups, **S00–S07** and **S10–S17**. Which group is the bar is still to be confirmed. Best height above the track: 3–5 mm |
| Motor drivers | 2 × DRV8833 H-bridge |
| Motors | 2 × 25GA-370 geared DC motors, rear-wheel drive, ball caster at the front |
| Power | 2S LiPo (7.4 V) → MP1584EN buck converter → 5 V |
| Debug / flash | On-board MCU-LINK (CMSIS-DAP) on USB-C connector **J17** |

### Pin map (from `board/pin_mux.h` and `source/main.c`)

| Signal | Pin |
|---|---|
| S10 / S11 / S12 / S13 | P3_21 / P3_19 / P3_17 / P3_18 |
| S14 / S15 / S16 / S17 | P1_21 / P3_20 / P4_13 / P3_16 |
| S00 / S01 / S02 / S03 | P0_31 / P1_2 / P2_7 / P0_30 |
| S04 / S05 / S06 / S07 | P1_23 / P0_29 / P4_2 / P4_3 |
| Motor 1 (right wheel) direction | P0_24 |
| Motor 2 (left wheel) direction | P0_27. Also drives the green LED |
| Buttons | SW2 = P0_23 (start), SW3 = P0_6 (maze try 2; also the ISP button) |
| Status LED | red LED, P0_10 |
| Motor PWM | CTIMER0 match 1 and 2, about 1 kHz (period on match 0) |

> ✅ **Confirmed by the motor test:** motor 2 (P0_26 / P0_27) is the **left** wheel and
> spins backwards on positive speed, and motor 1 is the right wheel. This is handled in
> `Config.h` (`MOTOR_LEFT_CHANNEL 2`, `MOTOR_LEFT_INVERT 1`), so use `Motors_Set(left, right)`.
>
> ⚠️ **Still to confirm:** which sensor group is the bar, polarity (line = 1 or 0) and order.
> The calibration mode prints the right `Config.h` values.

---

## Getting started

### 1. Install the tools (once per laptop)

1. Create an NXP account: <https://www.nxp.com/mynxp/home>.
2. Install **MCUXpresso IDE**. We use v25.06: <https://www.nxp.com/mcuxpresso/ide>.
   Allow the extra drivers it asks to install.
3. In the IDE's Welcome page, click **Download and Install SDKs**, search for
   **mcxn947** and install the FRDM-MCXN947 SDK.
4. Optional: install **MCUXpresso Config Tools**. You only need it to change pins or
   peripherals.

### 2. Get the code

```bash
git clone https://github.com/antoniagherghe/MazeSolver.git
```

### 3. Import into MCUXpresso IDE

1. **File → Import → General → Existing Projects into Workspace → Next**.
2. Choose **Select root directory** and pick the cloned `MazeSolver` folder.
3. Untick **Copy projects into workspace**, so the IDE edits the git checkout
   directly. Then click **Finish**.

The project shows up as `nxpcup-linefollower`.

### 4. Build, flash and run

1. Plug the board into USB-C **J17**.
2. Select the project and click **Build** (hammer icon).
3. Click **Debug**, choose the **MCU-LINK CMSIS-DAP** probe, then click **Run**.

> 🔋 Turn on battery power before you test the motors. USB alone powers the MCU, not
> the motors.

### 5. Choose what to flash

Set `APP_MODE` in `include/Config.h`, then build and debug:

| `APP_MODE` | What it does |
|---|---|
| `APP_MODE_CALIB` | Black/white line sensor calibration. Live view of both sensor groups for tuning RV1/RV2. SW2 = one-sweep auto-detect that prints the `SENSOR_*` lines for `Config.h`. SW3 = ADC view of the sensor pins |
| `APP_MODE_MAZE` (default) | **SW2 = try 1, explore**: slow line following, left-hand rule at every junction (Left > Straight > Right > Back), every turn is recorded (`L S R` at junctions, `B` at dead ends, `l r` at plain corners). At the finish box the dead ends are removed (`LBL=S`, `LBS=R`, `SBL=R`, ...) and the shortest path is saved to flash (LED slow blink = saved, very fast blink = save failed). **SW3 = try 2, shortest path, fast**: each junction takes the next letter of the saved path. Try 1 also measured every straight, so try 2 sprints (`LF_FAST_SPEED`), drives straight through the junctions the route says S without slowing, brakes only a short distance before the next turn, and turns with faster spins and shorter stops; if an unexpected junction shows up while still fast it brakes hard and backs up to it. If the path does not fit it carries on slowly with the left-hand rule. Either button stops a run (nothing saved). 3 LED blinks at power-up = a path is stored. With a debugger attached the stored path is printed at start-up (`#PATH RAW ...` / `#PATH OPT ...`) |

### 6. Watch the output

`PRINTF` goes through **semihosting** (`SDK_DEBUGCONSOLE=0`), not the serial port.
Output appears in the IDE's **Console** view while a Debug session is running. Printing
is slow, so set `DEBUG_PRINT 0` in `Config.h` for real runs.

---

## Building from the terminal (optional)

`build.sh` compiles the project with the toolchain bundled with the IDE (GCC 14.2.1
and make). Build once in the IDE first, because that build generates the makefiles in
`Debug/`.

```bash
./build.sh          # build
./build.sh clean    # clean
```

On Linux, `tools/build_linux.sh` builds `build/nxpcup-linefollower.axf` with the IDE's
toolchain and flags, and LinkServer flashes it without opening the IDE:

```bash
tools/build_linux.sh
/usr/local/LinkServer/LinkServer flash MCXN947:FRDM-MCXN947 load build/nxpcup-linefollower.axf
```

If the IDE is installed somewhere else, set `MCUX_IDE_DIR`, for example:

```bash
MCUX_IDE_DIR=/Applications/MCUXpressoIDE_<version>/ide ./build.sh
```

---

## Project layout

```
source/main.c        Init, then runs the mode chosen by APP_MODE
source/board_io.c    Millis(), red LED, SW2/SW3, sensor reading (polarity/order/ignore from Config.h), Motors_Set(left, right)
source/calib.c       Black/white sensor calibration mode
source/sensor_adc.c  Register-level LPADC readout of the sensor pins (ADC view of the calibration)
source/maze_lhr.c    Maze mode: line following, junctions, spins, try 1 (left-hand rule) / try 2 (shortest path)
source/path.c        Path memory (host-testable): turn letters, dead-end removal, CRC
source/path_flash.c  Stores the path in flash (ROM flash API, drivers/fsl_flash.*)
source/hbridge.c     Motor driver (HbridgeInit / HbridgeSpeed / HbridgeBrake)
include/Config.h     All tuning constants and the APP_MODE switch
tools/sim/run.sh     PC tests: dead-end removal + full try 1 / try 2 simulation (3 mazes, 3 motor models, safety-net stress test)
tools/build_linux.sh Command-line build on Linux with the IDE toolchain (build/nxpcup-linefollower.axf)
archive/             Old modes and tools (line follower with course memory, maze mapper, tests), not compiled
context.md           Full project context, test results and next steps
board/               Pin mux, clocks, peripherals. Generated by Config Tools, don't hand-edit
nxpcup-linefollower.mex   Config Tools project: open it to change pins and peripherals
drivers/ device/ CMSIS/ startup/ utilities/ component/   NXP SDK code, don't modify
build.sh             Command-line build
CLAUDE.md            Project notes for the Claude Code assistant
```

### Motor API

```c
Motors_Set(left, right);                   // -100..100, mapping/inversion from Config.h
HbridgeSpeed(&g_hbridge, speed1, speed2);  // raw channels, -100..100 (negative = reverse)
HbridgeBrake(&g_hbridge);                  // hard brake. Don't hold it: high current
```

Motors usually stall below a speed of about 20. Start testing between 30 and 60.

---

## Working together

- Work on a branch, open a pull request into `main`, and have your teammate review it.
- Commit messages use the form `type: description`, for example
  `feat: add PID steering` or `fix: invert sensor polarity`.
  Types: `feat`, `fix`, `refactor`, `docs`, `test`, `chore`.
- `Debug/` holds build output and is git-ignored. Don't commit binaries.
- To change pins, edit `nxpcup-linefollower.mex` in Config Tools and regenerate. Don't
  edit the `board/` files by hand.

## Roadmap

- [x] Confirm which motor is left or right
- [x] Sensor group, polarity and order confirmed (S17 = left, S14/S15 ignored)
- [x] Slow, steady line following and spin-in-place turns (tested on the mat)
- [x] Maze mode: left-hand-rule exploration + shortest-path replay (PC simulation passes)
- [ ] Test try 1 / try 2 on the mat
- [ ] Then: raise the speed in try 2

## Credits and licences

- Line-follower template and hardware docs: NXP
  ([NXP-Linefollower](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)).
  The software is MIT-licensed, the hardware is CERN-OHL-S-2.0 and the docs are
  CC BY-SA 4.0.
- `drivers/`, `device/`, `CMSIS/`, `startup/`, `utilities/` and `component/` come from
  the NXP MCUXpresso SDK and Arm CMSIS, under their own licences (see the file headers).
