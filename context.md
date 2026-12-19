# Context handoff: NXP Cup line follower (FRDM-MCXN947)

Last updated: 2026-12-19, 21:20 (Europe/Bucharest). See also `AGENTS.md` (how to work on
this repo) and `README.md` (modes, pins, files).

## 1. Goal
Two-wheel differential-drive car (2 rear DC motors, omnidirectional front caster; the
centre of gravity is NOT between the driven wheels). Race course: black line on white,
**only straights and 90-degree turns**, junctions (T, crossroads), dead ends, finish = big
black rectangle. **Two tries, best time counts.** Plan: try 1 explores with left priority
and learns the course; try 2 replays the shortest route. Speed does not matter yet: the
owner wants slow, steady and controlled first.

## 2. Hardware facts (verified)
- Board FRDM-MCXN947 + NXPCUP shield Rev B (schematic in the upstream repo:
  https://gitfront.io/r/cristiannxp/xHvo63TFm7h4/NXP-Linefollower/ , `schematics/`).
- Power: 2S LiPo -> MP1584 -> 5V_Board. Sensors (IR LEDs) and motors only work with the
  battery in and S1 on. USB-C on J17 (MCU-LINK) powers only the MCU.
- **Line sensor bar** = 8 sensors (8 IR LEDs + 8 receivers), ribbon on **J8** -> I10..I17 ->
  LM339 comparators (U6/U7, sensor on "+", threshold RV1 on "-", open collector, 10k pull-up
  to 3V3) -> GPIO **S10..S17**. Threshold pot = **RV1**. (J7 -> S00..S07 / RV2 is unused.)
- Polarity: pin 1 = black. **S17 is the car's LEFT-most sensor** (`SENSOR_REVERSE_ORDER 1`).
- **S14 and S15 are unreliable** (read black on white at every RV1 setting where the others
  work) -> ignored (`SENSOR_IGNORE_RAW 0x30`). In line order (0 = left) the blind spot is
  positions 2-3, just left of centre. The PID therefore holds the line at **position 1000**
  (between working sensors 4 and 5, `LF_TARGET_POS`). The line is wider than the sensor
  pitch, so a centred line covers 4 and 5.
- The sensor signal is digital only (comparator outputs); real analog values only with a
  multimeter on the LM339 inputs. `source/sensor_adc.c` (CALIB mode, SW3) reads the pins with
  the ADC but that only shows ~0 / ~3300 mV.
- **Motors**: DRV8833, 1 DIR + 1 PWM pin per motor. One direction is fast decay (weak), the
  other slow decay (strong): left wheel weak backward, right wheel weak forward. Spin test
  confirmed it. `Motors_Set` multiplies the weak direction by `MOTOR_WEAK_GAIN` (1.5; 1.4
  still drifted ~15 deg in 2 s) and maps every non-zero command to >= `MOTOR_MIN_DUTY` (15).
  `MOTOR_LEFT_CHANNEL 2`, `MOTOR_LEFT_INVERT 1`, `MOTOR_RIGHT_INVERT 0` (confirmed).
- Buttons: SW1 reset, SW2 (P0_23), SW3 (P0_6, also ISP: do not hold at power-up). Red LED
  P0_10 is the only free LED.

## 3. Firmware state (`APP_MODE_LINEFOLLOW`, `include/Config.h`)
- PID on the line position (P 11, I 2 with clamp, D 50 averaged over 20 ms), aim 1000.
- Very slow, steady settings: straights 18 %, creep across junctions 16 % for 180 ms, 90-degree
  turns as an arc (inner wheel 0, outer 26 %) handed to the PID when the new line reaches the
  2nd sensor on that side; U-turn = stop, slow spin right (13 %), stop with the line under
  the middle, settle.
- Junctions (left priority): branch = any of sensors 0-1 (left) or sensor 7 (right) while the
  centre sees the line, the smoothed line position was centred, confirmed 16 ms, and not
  within `LF_TURN_BLANK_MS` (500 ms) after a turn. Creep, note exits, then L > S > R > U-turn.
- Line missing: ignored for 80 ms (noise). Lost at the edge -> spin toward it. Lost near the
  middle -> **scan** (stop, look left 0.35 s, right 0.7 s, back) -> line found: continue;
  nothing: dead end -> U-turn.
- Finish: all sensors black for 80 ms -> stop.
- **Course memory**: SW2 = try 1 (learn), SW3 = try 2 (replay). Try 1 records every junction
  (exits seen, turn taken), corner, dead end and the driving time between them; at the finish
  it removes dead ends (x+180+y rule, `Course_Simplify`) and saves the **raw recording and the
  plan to flash** (2nd-to-last 8 KB sector, ROM flash API `drivers/fsl_flash.*` from the SDK).
  Also saved when try 1 is stopped by a button or gives up (raw only, EV_STOP at the end).
  Try 2 makes the same moves but takes the plan's choice at each junction; sprinting
  (`LF_FAST_SPEED`) and driving straight through known junctions
  (`LF_REPLAY_STRAIGHT_THROUGH`) exist but are OFF for now.
- At start-up, with a debugger connected, the car prints the stored course
  (`#COURSE BEGIN ... #COURSE END`). `tools/course_map.py` turns that text into an HTML map.
- `DEBUG_PRINT 0`: semihosting prints stop the car when the debugger is unplugged. Turn on only
  for tethered tests.
- Other modes: `APP_MODE_CALIB` (sensor live view, sweep, ADC view), `APP_MODE_SPINTEST`
  (wheel balance and spin tests), `APP_MODE_HWTEST`, `APP_MODE_MAZE` (old, superseded by the
  course memory in line follow mode).

## 4. Test history (mat)
- Line following and 90-degree turns worked at speed 30; dead-end spins pivoted on one wheel
  until the weak-direction compensation and the stop-then-slow-spin U-turn.
- Spin test (gain 1.4): spin right controlled, spin left weaker; straight runs drifted ~15 deg.
- 2026-12-19 21:15, try 1 (slow build, `tools/course_try1_2026-12-19.txt`): reached the finish
  and the recording survived re-flashing, but it went off course: false junctions 36 ms and
  96 ms after real left turns (bar crossing the line at an angle sees all black) added extra
  left turns. Fixed in 8cea844 (`LF_TURN_BLANK_MS`, all-black needs a centred line) -
  **NOT yet tested on the mat, NOT yet flashed.**

## 5. Next steps
1. Flash 8cea844+, run try 1 again, read the recording, draw the map, compare with the mat.
2. If try 1 is clean: try 2 (SW3). Then tune `LF_INCH_MS` (arc starts too early / late),
   `LF_SCAN_SIDE_MS`, spin speed (13 may stall).
3. Later: raise speeds, enable `LF_FAST_SPEED` sprint and `LF_REPLAY_STRAIGHT_THROUGH`.
4. Maybe: a run recorder (sensor bits + decisions in RAM, saved to flash) for detailed
   post-run analysis.

## 6. Open questions
- Exact course rules (can try 1 continue after the finish?).
- Why S14/S15 misbehave (height, missing IR shield, part) - owner said work around them.
