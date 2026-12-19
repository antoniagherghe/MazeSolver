# MazeSolver

Our team's repo for the robotics hackathon (Dec '26). The firmware runs on an
**NXP FRDM-MCXN947** board, the NXP Cup shield, 8 IR line sensors and two DC motors.

The starting point is NXP's line-follower template
([NXP-Linefollower](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)).
We build our own line-following and maze-solving logic on top of it.

> **Status (19 Dec):** firmware has four modes (hardware test, sensor calibration,
> PD line follower, maze solver). Motor wiring is confirmed. Sensor thresholds
> (RV1/RV2) are being tuned, and line following and the maze are not tested on the track yet.
> Full details: [`context.md`](context.md).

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
| `APP_MODE_HWTEST` | Red LED blinks, prints both sensor groups, SW2 runs a 7-step motor test (lift the wheels!) |
| `APP_MODE_CALIB` | Live view of both sensor groups for tuning RV1/RV2. SW2 = one-sweep auto-detect that prints the `SENSOR_*` lines for `Config.h`. SW3 = ADC view: the 10 sensor pins that have an ADC channel as 0..4095 (SW2 there = min/max). These pins are LM339 outputs, so expect ~0 or ~4095; the real sensor voltage is only on the LM339 inputs (multimeter) |
| `APP_MODE_LINEFOLLOW` | PID line follower for 90-degree tracks, left-hand rule at junctions (left, else straight, else right, else U-turn). SW2 starts and stops it. Calibrate `LF_INCH_MS` first: the car stops briefly before every turn, and its **wheels** should then be on the cross line |
| `APP_MODE_MAZE` | SW2 = try 1 (learn the maze, store the shortest path), SW3 = try 2 (fast replay) |

### 6. Watch the output

`PRINTF` goes through **semihosting** (`SDK_DEBUGCONSOLE=0`), not the serial port.
Output appears in the IDE's **Console** view while a Debug session is running. Printing
is slow, so set `DEBUG_PRINT 0` in `Config.h` for real runs.

### 7. Read the run log (no cable needed during the run)

In `LINEFOLLOW` mode the car records every run: sensor readings, line position and motor
commands every 10 ms (`LOG_SAMPLE_MS`), plus every decision (junction, branches seen,
turn and why, line lost, line in the dead-sensor gap). When the run ends (finish, **SW2**,
or a turn that finds no line) it writes the last ~2.5 minutes to flash. The LED stays on
while it writes, then gives **3 quick blinks = saved** (one long blink = failed). Pulling
the battery mid-run saves nothing, so stop with SW2.

The log is in flash bank 1 (`0x1E0000`, 128 KB): it survives power-off and reflashing the
program, and the next finished run replaces it. To read it, plug in USB (J17) and run:

```bash
python3 tools/runlog.py            # decisions, plus 300 ms of samples before each loss/turn
python3 tools/runlog.py --all      # every sample
python3 tools/runlog.py --csv run.csv --save run.bin
```

It needs LinkServer (`/Applications/LinkServer_25.6.131`). Press **SW1 (RESET)** after
reading or flashing from the terminal, since LinkServer leaves the core halted.

### 8. Measure the sensor order (SW3 sweep)

`SENSOR_MAP` in `Config.h` says which pin sits at each position of the bar, left to right.
To measure it: in `LINEFOLLOW` mode, with the car still on white, press **SW3** (LED blinks
slowly). Slide a line (a strip of paper with a marker line, or black tape) under the bar
from the car's **left** to its **right**, slowly and straight, 4-5 times, lifting it between
sweeps. Press **SW3** again: 3 quick blinks = saved. Then `python3 tools/runlog.py` shows
which pins are stuck or dead, the order, and the `SENSOR_MAP` line to paste.

---

## Building from the terminal (optional)

`build.sh` compiles the project with the toolchain bundled with the IDE (GCC 14.2.1
and make). Build once in the IDE first, because that build generates the makefiles in
`Debug/`.

```bash
./build.sh          # build
./build.sh clean    # clean
```

If the IDE is installed somewhere else, set `MCUX_IDE_DIR`, for example:

```bash
MCUX_IDE_DIR=/Applications/MCUXpressoIDE_<version>/ide ./build.sh
```

---

## Project layout

```
source/main.c        Init, then runs the mode chosen by APP_MODE
source/board_io.c    Millis(), red LED, SW2/SW3, sensor reading, Motors_Set(left, right)
source/hw_test.c     Hardware test mode
source/calib.c       Sensor calibration mode
source/sensor_adc.c  Register-level LPADC readout of the sensor pins (ADC view)
source/line_follow.c Line follower: PID, 90-degree junctions, spin-in-place turns, finish
source/run_log.c     Run recorder (RAM buffer); source/log_store.c writes it to flash
source/maze_run.c    Maze runner: junction detection, turns, try 1 / try 2
source/maze_solver.c Maze logic (no hardware): mapping with loops, Dijkstra plan
source/hbridge.c     Motor driver (HbridgeInit / HbridgeSpeed / HbridgeBrake)
include/Config.h     All tuning constants and the APP_MODE switch
tools/maze_sim.c     Host simulator for maze_solver.c (random mazes with loops)
tools/lf_sim.c       Host simulator for line_follow.c on 90-degree tracks (build line at the top of the file)
tools/runlog.py      Reads the run log from the board over USB and prints it
context.md           Full project context, test results and next steps
board/               Pin mux, clocks, peripherals. Generated by Config Tools, don't hand-edit
nxpcup-linefollower.mex   Config Tools project: open it to change pins and peripherals
drivers/ device/ CMSIS/ startup/ utilities/ component/   NXP SDK code, don't modify
                     (drivers/fsl_flash* is the SDK's ROM flash API, added for the run log)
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
- [ ] Tune RV1/RV2 and confirm sensor group, polarity and order (calibration mode)
- [x] PD line follower written. Not yet tested on the track
- [ ] Tune line following speed / KP / KD
- [x] Junction detection and maze solver written (try 1 learns, try 2 replays fast; handles loops)
- [ ] Calibrate maze timing on the official maze sample
- [ ] Handle curves and angled lines in try 1 mapping

## Credits and licences

- Line-follower template and hardware docs: NXP
  ([NXP-Linefollower](https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/)).
  The software is MIT-licensed, the hardware is CERN-OHL-S-2.0 and the docs are
  CC BY-SA 4.0.
- `drivers/`, `device/`, `CMSIS/`, `startup/`, `utilities/` and `component/` come from
  the NXP MCUXpresso SDK and Arm CMSIS, under their own licences (see the file headers).
