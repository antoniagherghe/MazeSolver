# Context handoff: NXP Cup line follower (FRDM-MCXN947)

Last updated: 2026-12-19, 22:30 (Europe/Bucharest). See also `AGENTS.md` (how to work on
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
- Very slow, steady settings: straights 18 % (soft start from 14 % after every stop), creep
  across junctions 16 % for 180 ms, steered by the PID on sensors 4-5 only. While a branch
  shows next to the line the PID also steers on the centre sensors only.
- **Turns have no fixed angle** (owner's request, feat/spin-turns): every turn (junction left/
  right, corner, dead end, line lost at the edge) = stop, spin in place toward that side
  (12 %, left x `LF_SPIN_LEFT_GAIN` 1.3 because spin left ran slower on the mat; every spin
  starts with a 30 % / 80 ms kick) until the line is under sensors 4-5, stop, settle, follow
  it forward. The spin must first leave the line it stands on (centre white for
  `LF_TURN_LEAVE_MS`, 40 ms) and slows to `LF_SPIN_SLOW_SPEED` (11 %) once the new line shows
  on the leading side of the bar. U-turns spin LEFT (`LF_UTURN_DIR -1`, owner: "only rotate
  to the left 180"). The old arc turn is gone.
- Junctions (left priority): branch = any of sensors 0-1 (left) or sensor 7 (right) while the
  centre sees the line, the smoothed line position was centred, confirmed 16 ms, and not
  within `LF_TURN_BLANK_MS` (250 ms, was 500) after a turn. Branches seen during the 16 ms
  confirmation count too (a skewed junction can show its left branch only then). Creep, note
  exits, then L > S > R > U-turn.
- Line missing: ignored for 80 ms (noise). Lost at the edge -> spin toward it. Lost near the
  middle (line ended under the bar) -> **spin LEFT until a line is found** (no more look
  left / right scan; right only if a right branch and no left one showed in the last
  400 ms). The spin time, in units of the learned 90-degree left time (`LF_SPIN_90_MS` 1000
  until the first junction left turn), says what it was: < 0.35 drift (nothing recorded),
  < 1.5 corner, else dead end. A left branch seen just before = corner.
- Finish: all sensors black for 80 ms, only while following / creeping (a lifted car reads
  all black too: not during spins).
- **Course memory**: SW2 = the **explorer** (learn), SW3 = the **speedster** (drive the route).
  The explorer records every junction
  (exits seen, turn taken), corner, dead end and the driving time between them; at the finish
  it removes dead ends (x+180+y rule, `Course_Simplify`) and saves the **raw recording and the
  plan to flash** (2nd-to-last 8 KB sector, ROM flash API `drivers/fsl_flash.*` from the SDK).
  Format v2: slot 0 = plan, slots 1-7 = the **last 7 runs** (run number `seq`), each event
  with the spin time of its turn (`spinMs`), and the header's `info` = which run it was
  (bit 15 = speedster) and its total time in 10 ms. Every run is saved (speedster runs too);
  only an explorer run that reaches the finish replaces the route. A run stopped by a button
  or giving up is saved with EV_STOP at the end.
  **Read it over USB, no debug session:** `python3 tools/course_read.py -o file.txt` (LinkServer
  flash dump), then `tools/course_map.py`. Press SW2 to stop a run before lifting the car.
  **Speedster** (`source/route.c`, pure): while what it finds matches the route it is "on
  route": measures distance (speed above `LF_SPEED_DEADBAND` x time; the explorer's
  distance = its segment time x (`LF_EXPLORER_SPEED` - deadband)), sprints at
  `LF_FAST_SPEED` 40 % until `LF_SPRINT_FRAC` 0.7 of it (braking included), then 18 % to the
  event (also to the finish). A junction or a lost line only counts as the next route event
  after `LF_ROUTE_EVENT_FRAC` 0.5 of that distance (earlier = ignored / explorer rules), and
  a junction where no branch was seen is ignored (straight on). Route turns are a quick
  spin in place (`LF_QUICK_STOP_MS` 120 brake, `LF_QUICK_SPIN_SPEED` 14,
  `LF_QUICK_SETTLE_MS` 80; the explorer stops 500 and settles 400); known straight junctions are driven
  straight through (`LF_SPEEDSTER_STRAIGHT_THROUGH`); a line ending under the bar when a
  route corner is due (after half its expected time) arcs into it. The first mismatch (route
  turn not among the exits, a dead end, a lost-line corner on the wrong side) = off route
  for the rest of the run: explorer rules (left priority, 18 %, spins). The explorer's
  behaviour is unchanged (simulator scenarios 1-18 identical to before).
- 2026-12-19 23:00, mat (`tools/runs/2026-12-19_230247.*`): explorer run 2 finished (57.0 s,
  new route, same 17 steps). Speedster runs 3 and 4 with **arc turns** missed the first
  corner (C R): the arc took ~0.9 s (spin: 0.37 s) and the line was lost at the edge right
  after. Arc around the inner wheel leaves the bar half a car width off the new line ->
  replaced by the quick spin in place. Both runs end with a 'finish' = car lifted.
- 2026-12-19 ~23:30, mat (run not read yet, the car was not plugged in): speedster with
  quick spins took every turn without losing the line, but at route step 7 (J S, left
  branch + straight: raw 9/11) it turned LEFT into the dead end, and it is too slow.
  Likely: something earlier counted as step 7 (a false junction straight after the step-6
  turn matched "J S" because S always fit), so step 8's left was taken at step 7. Fixed by
  the distance gate and the branch check above (sim scenario 24). Confirm with the run.
  The map drew a junction visited twice (into a dead end and back) at two places: now
  the return retraces the way in, and the labels are the speedster's route steps.
- 2026-12-19 23:32 (`tools/runs/2026-12-19_233232.*`; the sector had been overwritten by
  someone else's firmware, so a new explorer run first): explorer run 1 finished (57.3 s),
  but on the way back from the step-6 dead end it drove through the T junction without
  seeing it (way back 978 ms vs 530 in; normally SHORTER). Course_Simplify merged the T with
  the next junction (left branch + straight), which dropped "step 7 straight" from the
  route; the speedster (run 2) took the route's next step there, a left, into the dead end
  (the bug seen on the mat), then went off route and finished on explorer rules (43.7 s).
  Fix: `repair_missed_returns` in course.c puts the missed junction back (turn S) when the
  junction after a dead end shows an exit the first one cannot have on the way back AND
  the way back took > way in + 200 ms. The route on the board was rebuilt this way (17
  steps, same as the earlier good route) and written at 0x1FC000. While still on route, the
  speedster was only ~10 % faster per straight: it now ramps 0.2 %/loop also after turns
  (`LF_SPRINT_ACCEL`), quick spin 16 %.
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
1. Flash feat/spin-turns, run try 1, read the recording, draw the map, compare with the mat.
   Mat 2026-12-19: spin left stalled and pivoted around the left wheel (weak backward) with
   the old half-speed start -> every spin now starts with a kick (`LF_SPIN_KICK_SPEED` 30 %
   for `LF_SPIN_KICK_MS` 80 ms), NOT yet tested on the mat.
   After the next run: `python3 tools/course_read.py`. Compare the spin times (last column)
   of left and right junction turns -> tune `LF_SPIN_LEFT_GAIN`; set `LF_SPIN_90_MS` to the
   real left 90-degree time; check dead ends are 'D' and corners 'C'.
   Turn short of / past 90 degrees -> tune `LF_INCH_MS` (see Config.h).
2. Speedster (SW3) with distance sprint, route gate, repaired route: flashed 2026-12-19
   23:45, NOT yet tested on the mat.
   Watch: the spin overshooting the line (`LF_QUICK_SPIN_SPEED`, `LF_QUICK_SETTLE_MS`), the
   car rolling past a corner before it spins (`LF_QUICK_STOP_MS`), overshoot at 30 %
   (`LF_KD`, `LF_SPRINT_FRAC`), off route (the map's run table, then the raw run).
3. Later: raise `LF_FAST_SPEED` once it finishes reliably.
4. Maybe: a run recorder (sensor bits + decisions in RAM, saved to flash) for detailed
   post-run analysis (the old branch fix/junction-turns has one, `run_log.c` + `runlog.py`).

## 6. Open questions
- Exact course rules (can try 1 continue after the finish?).
- Why S14/S15 misbehave (height, missing IR shield, part) - owner said work around them.
