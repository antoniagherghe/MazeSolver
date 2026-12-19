# Context handoff: NXP Cup line follower (FRDM-MCXN947)

Last updated: 2026-12-20 (Europe/Bucharest). See also `AGENTS.md` (how to work on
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

## 3. Firmware state (`APP_MODE_MAZE`, `source/maze_lhr.c`, `include/Config.h`)
**2026-12-20 restructure (owner's request):** only the black/white sensor calibration
(`APP_MODE_CALIB`: `calib.c`, `sensor_adc.c`, the `SENSOR_*` settings and
`Sensors_ReadLine`) and a new maze mode are compiled. Everything else (line_follow.c with
the course memory, maze_run/maze_solver, hw_test, spin_test, the course tools and old sim)
moved to `archive/` unchanged; the old Config.h is `archive/include/Config.h`.

Maze mode (written from README (2).md, sections 8 and 11, reusing the mat-proven driving):
- **SW2 = try 1, explore.** Slow PID following (same gains/speeds as before: 18 %, aim pos
  1000, creep 16 % for 180 ms). Junction = branch on sensors 0-1 / 7 with the centre on the
  line, or all black, while centred, confirmed 16 ms, not within 250 ms after a turn. Creep,
  note exits, then the **left-hand rule** L > S > R > B. Every turn is a spin in place until
  the line is under sensors 4-5 (kick, left gain 1.3, slow approach, settle).
  Recorded in `path_rec_t.raw`: `L S R` = choice at a junction (2+ exits), `B` = dead end,
  `l r` = plain corner (info only). Line lost near the middle -> spin left, the spin time vs
  the learned 90-degree time says drift (nothing) / corner (`l`) / dead end (`B`). A junction
  turn whose spin finds a line at once is rewritten as `S` (straight hidden in the blind gap).
- **Finish** (all black 80 ms while driving): raw -> `Path_Optimise` (junction letters + B,
  x B y -> one turn, L=270 S=0 R=90 B=180) -> `opt`, saved to flash (2nd-to-last sector, one
  record, CRC). Only a finished try 1 is saved: a stopped / failed run never overwrites a
  good path. Old course data in that sector is ignored (different magic).
- **SW3 = try 2.** Same driving; at every junction (2+ exits) it takes the next `opt` letter
  (`S` is trusted even if the straight hides in the blind gap). Plain corners are just
  turned. If a letter does not fit, the path runs out, or an unexpected dead end shows up,
  it switches to the left-hand rule for the rest of the run. No stored path: SW3 = try 1.
- **Try 2 is fast (2026-12-20, v2 "as fast as possible"):** try 1 stores the distance of
  every event (no encoders: 1 unit = 1 ms at the try-1 speed, `rawDist` / `optDist`, record
  version 2). Try 2:
  - sprints at `LF_FAST_SPEED` 40 % (ramp 0.12 %/loop) and brakes (80 ms pulse) only
    `LF_APPROACH_UNITS` 250 + 15 % of the stretch before the next TURN;
  - drives **straight through** the junctions the route says S (junction pattern for 2
    loops after half of its distance = that junction; re-syncs the distance estimate,
    ignores patterns for 150 units after it), so straights merge into one sprint;
  - approaches turn junctions at 22 % and creeps at 22 % (time scaled to the same distance);
  - spins at 16 % (slow 12 %), stands still 120 ms before / 80 ms after a spin;
  - only accepts the finish when the route says F is next (it once braked onto a crossing
    line and stood on all black for 80 ms in the sim);
  - speed model above 18 %: units/ms = 1 + k (cmd-18)/18, k starts at 1.1, corrected at
    every junction / S pass. Safety net: an unexpected junction pattern / lost line for 6 ms
    while fast -> hard brake, back up at 14 % until the bar is behind it, then on slowly.
  A path saved before the distance change (version 1) is not valid: run try 1 again.
- **Mat 2026-12-20, fast try 2: went straight at a left turn (junction with L + S), and a
  cracking noise in the turns.** Fixes (record version 3, run try 1 again):
  - a route letter is trusted at a junction even if that branch was not seen this time
    (before: "route does not fit" -> left-hand rule -> straight on, the likely cause);
  - an S junction only counts if it has a branch on a side try 1 saw one (exits are now
    stored per junction) and is not far beyond where it should be; otherwise it is
    skipped as missed, so the next junction is not taken for it;
  - until the speed model k is calibrated (first junction of the first try 2) the sprint is
    30 %; k is saved to flash after try 2 so later runs start calibrated;
  - if the finish is next, a junction decision drives on into the box; the finish check
    ignores single-sample glitches (a blip had sent the sim car off on the left-hand rule);
  - **motor smoothing**: a wheel speeds up / restarts after reversing at most
    `LF_SLEW_PCT_PER_MS` (1.5 %/ms), slowing is immediate (no more instant reversals of a
    rolling wheel = the likely crack); try-2 stop before a spin 120 -> 180 ms;
  - **wheel trim**: the steering a centred straight needs (motor imbalance) is learned into
    a fixed offset per speed (18 % / 40 %), applied from the first moment after every turn,
    saved with the path and refined in each run;
  - a line that ends near the middle: back up (<= 250 ms at 14 %) until the line tip is
    under the bar before the spin (the sim car sometimes arrived crooked and its spin could
    not reach the line).
- Short line dropouts (< 80 ms) now drive straight on (before: repeated the last command,
  which at the rounded tip of a dead-end line can be a hard turn: the sim car veered off
  before its spin and could not find the line).
- Either button while running = stop, nothing saved. 300 s run timeout (loops).
- With a debugger attached the stored path prints at start-up (`#PATH RAW` / `#PATH OPT`).
- PC check: `tools/sim/run.sh` = unit test of the reduction + a geometric simulation (car
  kinematics, 8-sensor bar with the blind 2-3 gap, mat-like spin times) of try 1 + try 2 on
  3 mazes x 2 sizes x 3 motor speed models (with wheel inertia), with and without sensor
  dropouts, plus a safety-net stress test (no sprint margin, car 3x faster than expected:
  every overshoot brakes, backs up and still takes the right turn). All pass; try 2 is 3-6x
  faster than try 1 in the sim (v1 was 2-4x). Also: maze 4 (S junction then a same-shape
  turn junction, the first one invisible in try 2), a 12 % slower left wheel. 62 runs.

## 4. Test history (mat)
- Line following and 90-degree turns worked at speed 30; dead-end spins pivoted on one wheel
  until the weak-direction compensation and the stop-then-slow-spin U-turn.
- Spin test (gain 1.4): spin right controlled, spin left weaker; straight runs drifted ~15 deg.
- 2026-12-19 21:15, try 1 (slow build, `tools/course_try1_2026-12-19.txt`): reached the finish
  and the recording survived re-flashing, but it went off course: false junctions 36 ms and
  96 ms after real left turns (bar crossing the line at an angle sees all black) added extra
  left turns. Fixed in 8cea844 (`LF_TURN_BLANK_MS`, all-black needs a centred line) -
  **NOT yet tested on the mat, NOT yet flashed.**
- 2026-12-19 ~22:15, feat/spin-turns + kick: spin left still slower than right; at dead ends
  it looked left, then turned all the way right (the old scan + U-turn right); missed a left
  (probably a corner hidden by the 500 ms after-turn blank, then the short scan look-left
  never reached it). The flash held only the last run, 2 events: J L (LS) after 652 ms, then a
  "finish" 2.5 s later, most likely the car being lifted (`tools/course_try1_2026-12-19b.txt`).
  Fixed in feat/spin-turns: left-only lost-line spin, 250 ms blank, branch memory, left spin
  gain, finish only while driving, 7-run history.
- 2026-12-19, try 1 with 16d8a39: **worked really well** (owner), reached the finish.
  `tools/course_try1_2026-12-19c.txt` (+ raw sector `.bin`): 25 events, 4 dead ends (left
  spin 1018-1060 ms each), plan 17 events. Spin times: left 90 deg 464-560 ms, right 90 deg
  296-374 ms (left still ~1.45x slower). One junction left turn took only 80 ms (E 8, right
  after a dead end): the spin caught the straight line, so the car really went straight.
  That made the try-2 plan say S at a junction with exits L-R (no straight). Fixed: a junction
  turn whose spin is < 0.35 x t90 is recorded as S (`note_real_turn`); the plan on the board
  was rewritten the same way (junction 6 -> R) with LinkServer at 0x1FC000.
  `LF_SPIN_90_MS` 1000 -> 500 (measured). `tools/course_show.py` shows the map on plug-in.

## 5. Next steps
1. Flash, run try 1 again (SW2), then try 2 (SW3).
2. Watch: wobble on straights at 40 % (-> `LF_FAST_SPEED` 35 or raise `LF_KD`), frequent
   emergency stops (hard brake + backing up before a junction -> raise `LF_APPROACH_UNITS`),
   missed S junction (car brakes/backs up at an S junction -> lower `LF_PASS_MIN_FRAC`),
   spins overshooting the new line (-> `LF_R2_SPIN_SPEED` 14), turns starting crooked
   (-> `LF_R2_SPIN_STOP_MS` 200). With `DEBUG_PRINT 1` and the cable the Console shows PASS,
   sprint end, EMERGENCY and k.

## 6. Open questions
- Exact course rules (can try 1 continue after the finish?).
- Why S14/S15 misbehave (height, missing IR shield, part) - owner said work around them.
