# Context handoff: NXP Cup line follower / maze robot (FRDM-MCXN947)

Last updated: 2026-12-19, 15:20 (Europe/Bucharest)

## 1. The project
- Two-wheel differential-drive car (2 rear DC motors + ball caster) for an NXP Cup-style
  contest with a **line-follow** task and a **line maze** task.
- Based on the repo `cristiannxp/NXP-Linefollower` (GitFront):
  https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/
  (docs: `tutorial.md`, `docs/programming.md`, `docs/car-assembly.md`, `docs/shield-components.md`).
- User: software engineer, Mac (Apple Silicon), MCUXpresso IDE installed, SDK for MCXN947 installed.

## 2. Hardware
- **Board:** FRDM-MCXN947 (Cortex-M33, MCXN947VDFT). Debug/power via USB-C on **J17 (MCU-LINK)**,
  probe = MCU-LINK CMSIS-DAP (LinkServer).
- **Buttons on the FRDM board:** SW1 = RESET, **SW2 = WAKEUP (P0_23)** = main start button,
  **SW3 = ISP (P0_6)** = second button (don't hold it at power-up).
- **LEDs:** red P0_10 (only free LED, used as status). Green P0_27 is **also motor 2 direction**.
  Blue P1_2 is also sensor input S01.
- **Shield:** NXPCUP-Shield-FRDM-MCXN947 (Rev B parts list): powered only from **7.4 V 2S LiPo (XT60, J10)**
  via switch **S1** and MP1584EN 5 V regulator (U1). J14/J15 = "power selection" headers (jumper on J15).
  On USB alone the motors and the sensor bar have no power.
- **Motor drivers:** 2x DRV8833. PWM from CTIMER0 (1 kHz), sign-magnitude:
  - Channel 1: PWM CTIMER0 MAT1 = P0_25, DIR = P0_24
  - Channel 2: PWM CTIMER0 MAT2 = P0_26, DIR = P0_27
- **Line sensors:** 8 IR reflective sensors -> LM339 comparators -> digital GPIO. Thresholds set by
  potentiometers **RV1 / RV2** on the shield. Recommended height 3-5 mm.
  The pin config defines **two groups of 8 inputs**:
  - S00..S07 = P0_31, P1_2, P2_7, P0_30, P1_23, P0_29, P4_2, P4_3
  - S10..S17 = P3_21, P3_19, P3_17, P3_18, P1_21, P3_20, P4_13, P3_16
  All 16 are configured as GPIO inputs with input buffer enabled (verified in `board/pin_mux.c`).
  Which group the real bar is wired to is **not confirmed yet**.

## 3. Repository and workspace
- GitHub repo: https://github.com/antoniagherghe/MazeSolver (private, shared with a teammate).
  **The MCUXpresso project is at the repo root** (`source/`, `include/`, `board/`, ...), plus
  `README.md`, `CLAUDE.md`, `build.sh`, `context.md`, `tools/maze_sim.c`.
- This user's local clone / workspace: `/Users/ghergheluca/Downloads/nxpcup-linefollower/`.
  It still contains an older nested copy `nxpcup-linefollower/` (git-ignored) that the IDE
  had imported. Re-import the **root** folder as the project so the IDE builds the repo code.
- IDE quirks found and handled:
  - The `.launch` file had a Windows path `Debug\nxpcup-linefollower.axf` -> fixed to `Debug/...`.
  - "Target mismatch MCXN947 vs MCXN947VDFT" dialog -> answer **Yes** (same chip).
  - Probe firmware update offered -> skipped so far.
  - `PRINTF` goes through **semihosting** (`SDK_DEBUGCONSOLE=0`): output appears only in
    the IDE Console during a Debug session, and it is slow.
  - Flashing = Build, then Debug (Quickstart "Debug" or Run > Debug Last Launched), then Resume (F8).
  - The user's git config had a typo `pull.rebase = falase` (fix: `git config --global pull.rebase false`).

## 4. Firmware written (repo root)
Mode is chosen by `#define APP_MODE` in `include/Config.h`:
| Mode | Value | What it does |
|---|---|---|
| `APP_MODE_HWTEST` | 1 | Red LED blink, prints both sensor rows, SW2 = 7-step motor test |
| `APP_MODE_LINEFOLLOW` | 2 | PD line follower, SW2 start/stop |
| `APP_MODE_MAZE` | 3 | SW2 = try 1 (learn), SW3 = try 2 (fast replay) |
| `APP_MODE_CALIB` | 4 | Guided sensor calibration (white / black / slide), then raw live view of both rows |

Files:
- `source/main.c`: init, `HbridgeSpeed(0,0)` immediately (old code ran motors at boot), then calls the chosen mode.
- `source/board_io.c` / `include/board_io.h`: 1 kHz SysTick `Millis()`, red LED, SW2/SW3 (debounced),
  `Sensors_ReadRow(row)` raw bits, `Sensors_ReadLine()` (applies SENSOR_* config: row, polarity, order),
  `Motors_Set(left,right)` (applies channel mapping + inversion), `PrintBits()`.
- `source/hbridge.c` / `include/hbridge.h`: original driver, small cleanup.
- `source/hw_test.c`, `source/line_follow.c`, `source/calib.c`, `source/maze_run.c`: the modes.
- `source/maze_solver.c` / `include/maze_solver.h`: pure maze logic (no hardware), unit-tested on host.
- `include/Config.h`: every tunable value.

### Current key Config.h values
```
APP_MODE              APP_MODE_CALIB
DEBUG_PRINT           1
SENSOR_ROW            1     // NOT yet confirmed
SENSOR_LINE_IS_HIGH   1     // NOT yet confirmed
SENSOR_REVERSE_ORDER  0     // NOT yet confirmed
MOTOR_LEFT_CHANNEL    2     // CONFIRMED by motor test
MOTOR_LEFT_INVERT     1     // CONFIRMED
MOTOR_RIGHT_INVERT    0     // CONFIRMED
LF_BASE_SPEED 25, LF_KP 8, LF_KD 40, LF_LOOP_MS 2
MZ_EXPLORE_SPEED 30, MZ_FAST_SPEED 70, MZ_APPROACH_SPEED 35, MZ_SPRINT_FRAC 0.6
MZ_INCH_MS 180, MZ_GOAL_MS 120, MZ_SEG_CORR_MS (derived)   // all [CALIBRATE]
MZ_EXPLORE_AFTER_GOAL 0, MZ_TURN_COST_MS 350, MZ_SEG_NOISE 0.06
```

## 5. Maze design (implemented)
- Rules known so far: **2 tries, best time counts**; start by button; **power stays on between tries**.
  It is NOT known whether try 1 may continue after touching the finish.
- Maze: black lines on white; finish = **big black rectangle** that lines enter perpendicularly;
  has 90-degree junctions, **crossings (+)**, and also **some curves / angled lines**; may contain loops.
- No encoders, no gyro, no extra hardware possible. Distance = segment time at constant explore speed.
- **Try 1:** constant speed. At each junction: creep forward `MZ_INCH_MS` to put the axle on the junction,
  record exits (L/S/R), detect finish (all 8 black for `MZ_GOAL_MS`). Tracks heading via turns and builds
  a graph with (x,y) position estimates. A junction counts as already visited if exits match and the position
  is within a tolerance that combines per-node uncertainty, capped at 0.45 x the shortest segment seen.
  Explores unexplored exits left-first, otherwise routes (Dijkstra) to the nearest unexplored junction.
  If the map breaks ('X'), falls back to the left-hand rule.
  After the goal, Dijkstra over (node, heading) with turn cost -> plan of legs {segMs, action, exits}.
- Plan is stored in `.noinit.$RAM3` with magic + CRC32 (survives reset, not power-off; that's OK per rules).
- Optional `MZ_EXPLORE_AFTER_GOAL 1`: back out of the finish and explore only "promising" frontiers
  (g + Manhattan bound < best), then return. Use only if rules allow.
- **Try 2:** per leg, sprint at `MZ_FAST_SPEED` for `segMs * SPRINT_FRAC * explore/fast`, then approach speed
  until the junction; drive straight through 'S' junctions without stopping; turns by spinning until the
  middle sensors find the line (counting lines for U-turns).
- **Simulator results** (7x7 grids, ~50 cm squares +/-10%, 3% timing noise): no-loop mazes 499/499 optimal;
  with loops 99%+ reach the goal; plan vs optimum: 20-37% longer by default, within 0.2% with
  `MZ_EXPLORE_AFTER_GOAL 1`. Above ~5% noise on big loops, loop recognition degrades.
- **Known gap:** curves and angled lines between junctions break heading tracking. Plan discussed:
  estimate heading change along a segment from the integrated steering command (constant speed),
  round to 45/90 degrees. **Not implemented yet.**

## 6. Test results so far
- Build: OK, 0 errors / 0 warnings. Flashing over MCU-LINK works.
- Hardware test: red LED works; motor test done. Wheels were swapped and the left one inverted ->
  fixed with `MOTOR_LEFT_CHANNEL 2`, `MOTOR_LEFT_INVERT 1`. User confirmed all 7 motor steps are now correct.
- **Sensor calibration (in progress):**
  - First guided run: **0/8 sensors changed in either row** between white and black
    (S0x stuck at `11011111`, S1x stuck at `00000000`).
  - User could not see the IR LEDs glowing through a phone camera (camera IR sensitivity not yet verified
    with a TV remote).
  - Later, turning RV1/RV2 in the live view **did change the rows** (S0x went 0 -> `11011111`,
    S1x `00000000` -> `11111111`). So comparators and pots respond; thresholds still need setting so that
    black and white give different values.
  - **S02 (3rd digit of S0x) has always read 0**: possible bad sensor/solder, to check.
  - Code checks done: pin mux, input buffers, clocks, read logic all verified OK.
- Current state on the board: `APP_MODE_CALIB` flashed. It starts the guided test directly
  (SW2 for each step) and ends in the raw live view of both rows. The user is about to tune RV1/RV2.

## 7. Pot tuning method given to the user
Per pot, in the live view, car at 3-5 mm: all sensors over white -> turn until the row flips (point W);
all sensors over black -> keep turning the same direction until it flips back (point B); set halfway
between W and B (count turns on multi-turn trimmers). Verify by sliding tape across: each digit flips cleanly.
If there's no point B -> bar too high / IR LEDs unpowered.

## 8. Next steps
1. Finish pot tuning. Run the guided calibration, then set `SENSOR_ROW`, `SENSOR_LINE_IS_HIGH`,
   `SENSOR_REVERSE_ORDER` from its printout.
2. Line-follow test (`APP_MODE_LINEFOLLOW`) on a tape loop at 25%, then tune KP/KD and speed.
   Set `DEBUG_PRINT 0` for runs without the debugger.
3. Maze calibration on the official maze sample: `MZ_INCH_MS`, `MZ_GOAL_MS`, `MZ_SEG_CORR_MS`.
4. Implement curve/angle heading estimation for try 1 mapping.
5. Tune try 2 speed (`MZ_FAST_SPEED`, `MZ_SPRINT_FRAC`).
6. Nice-to-have: UART console instead of semihosting (FC4 on P1_8/P1_9 must be muxed), 20 kHz PWM,
   sensor self-check at startup.

## 8b. Update 19 Dec 17:30
- Sensor bar has 16 parts in two rows; the user now thinks it is **8 IR LEDs + 8 IR receivers**
  (= 8 sensors, matches upstream "8x Line Sensors"). So only ONE group (S0x or S1x) is the bar,
  IR LEDs did NOT glow on a phone camera that sees a TV remote -> most likely battery/S1 was off during
  earlier tests (sensors are powered only from the battery). Sensor connector (J1 vs J7/J8) still unknown.
- Added `source/sensor_adc.c` + ADC view in CALIB mode (SW3). ADC channels: S00 ADC0_B23, S01 ADC0_A18,
  S03 ADC0_B22, S04 ADC1_A23, S05 ADC0_B21, S06 ADC0_A4, S07 ADC0_B4, S14 ADC1_A21, S16 ADC0_B5.
  S02, S10-S13, S15, S17 have no ADC. 12-bit, VDDA reference, no ADC self-calibration.
  The pins are comparator outputs, so this only shows ~0/~4095. Real sensor voltages = LM339 inputs
  (pins 4/5, 6/7, 8/9, 10/11 of U4-U7), measured with a multimeter; pot threshold = midpoint between
  the worst white and worst black reading of its row.
- Compile-checked with clang (thumbv8m, project headers); not yet run on hardware.

## 8c. Shield schematic (Rev B, upstream schematics/NXPCup_FRDM-MCXN947_Shield_RevB.pdf), verified visually
- J7 (2x5): pin1 GND, pin10 5V_Board, pins 2..9 = I00,I01,I02,I03,I04,I05,I06,I07 (pin2=I00, pin3=I01 ...).
- J8 (2x5): same layout with I10..I17.
- Each Ixx = one analog sensor signal from the bar. The bar's IR emitters are fed from 5V_Board
  (battery -> MP1584), so no battery = no IR.
- Comparators: Ixx -> LM339 "+" input, threshold -> "-" input, open-collector output with 10k
  pull-up to +3V3 -> Sxx. Output HIGH when sensor voltage > threshold.
  U4/U5: I00..I07 -> S00..S07, threshold Comp_Ref2 = **RV2**.
  U6/U7: I10..I17 -> S10..S17, threshold Comp_Ref = **RV1**.
  RV1/RV2 are 10k pots between 5V_Board and GND (threshold 0..5 V).
- Upstream code reads S10..S17 (raw_S10()..raw_S17(), left to right), so the bar belongs on **J8**,
  tuned with **RV1**. Our SENSOR_ROW 1 matches.
- Multimeter points for J8 sensors: U6 pins 5,7,11,9 = I10..I13, U7 pins 5,7,11,9 = I14..I17;
  threshold = U6/U7 pin 4 (or RV1 wiper).

## 9. Open questions for the user
- Line width, typical junction spacing, finish rectangle size (unanswered).
- Can try 1 continue after touching the finish? (decides `MZ_EXPLORE_AFTER_GOAL`)
- Exact shape of the curves (rounded corners vs long bends) and whether angled lines are 45 degrees.
- Which sensor group (S0x or S1x) is the real bar.
