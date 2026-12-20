#ifndef CONFIG_H
#define CONFIG_H

/* ==========================================================
   APP MODE - pick what gets flashed
   ========================================================== */
#define APP_MODE_HWTEST       1   /* sensors + LED + button + motor check */
#define APP_MODE_LINEFOLLOW   2   /* PD line follower */
#define APP_MODE_MAZE         3   /* SW2 = try 1 (learn), SW3 = try 2 (fast) */
#define APP_MODE_CALIB        4   /* guided sensor calibration, black line on white */
#define APP_MODE_SPINTEST     5   /* spin / U-turn tests, SW2 = next test, SW3 = repeat */

#define APP_MODE              APP_MODE_LINEFOLLOW

/* Debug prints go through semihosting (IDE Console, only while
   debugging). They are slow, keep them rare. 0 = off. */
#define DEBUG_PRINT           0

/* ==========================================================
   SENSORS (fill these in after the HW test)
   ========================================================== */
/* Which connector/row the line sensor bar is on:
   0 = S00..S07, 1 = S10..S17 */
#define SENSOR_ROW            1

/* 1 if the GPIO reads 1 when the sensor sees the LINE,
   0 if it reads 0 on the line. */
#define SENSOR_LINE_IS_HIGH   1

/* Sensor index 0 should be the LEFT-most sensor (looking in the
   driving direction). If index 0 is on the right, set this to 1. */
#define SENSOR_REVERSE_ORDER  1   /* CONFIRMED: S17 is the car's left-most sensor */

/* Sensors to ignore (bit i = raw sensor S<row>i, before SENSOR_REVERSE_ORDER).
   They always read "no line". S14 and S15 read black on white at every RV1
   setting where the others work, so they are ignored: 0x30. */
#define SENSOR_IGNORE_RAW     0x30U

/* ==========================================================
   MOTORS (fill these in after the HW test)
   ========================================================== */
/* Which H-bridge channel drives the LEFT wheel: 1 or 2
   (channel 1 = PWM P0_25 / DIR P0_24, channel 2 = PWM P0_26 / DIR P0_27) */
#define MOTOR_LEFT_CHANNEL    2

/* Set to 1 if that wheel spins backwards on a positive speed. */
#define MOTOR_LEFT_INVERT     1
#define MOTOR_RIGHT_INVERT    0

/* Motors do not turn below a certain PWM on the floor. Every non-zero command
   is mapped to MOTOR_MIN_DUTY..100 so small corrections still move the wheel. */
#define MOTOR_MIN_DUTY        15

/* Each motor is weaker in one direction (fast decay: left wheel backward, right wheel
   forward). That direction gets this much more PWM. Spin test: tests 1-2 must drive
   straight; if the car curves right when driving forward, raise it; curves left, lower it.
   [CALIBRATE] 1.4 drifted ~15 deg in 2 s (weak wheel still slower) -> 1.5. */
#define MOTOR_WEAK_GAIN       1.5f

/* Every motor duty is multiplied by this, after the other corrections. All modes were tuned on
   a part-charged 2S pack; a full pack (8.4 V) is ~15 % faster, so 0.85 brings it back. Raise
   it toward 1.0 as the pack runs down if the car gets sluggish or stalls.        [CALIBRATE] */
#define MOTOR_DUTY_SCALE      0.85f
/* A wheel starting from standstill (after a stop or brake) gets at least this duty, unscaled,
   for MOTOR_KICK_MS, to break static friction. Stalls at start -> raise either. [CALIBRATE] */
#define MOTOR_KICK_DUTY       35
#define MOTOR_KICK_MS         60

/* ==========================================================
   HW TEST
   ========================================================== */
#define HWTEST_MOTOR_SPEED    30   /* % duty during the motor test */
#define HWTEST_STEP_MS        1500

/* ==========================================================
   LINE FOLLOWER (start conservative, tune later)
   ========================================================== */
#define LF_LOOP_MS            2     /* control period, 500 Hz */
/* Where the PID holds the line (pos units, -3500 left .. +3500 right, 1000 per sensor).
   Sensors 2-3 are ignored, so the bar centre (0) is next to a blind spot. 1000 = between
   the working sensors 4 and 5: a centred wide line covers both and reads exactly 1000. */
#define LF_TARGET_POS         1000
#define LF_BASE_SPEED         18    /* % on straights: slow and steady for now */
#define LF_MAX_SPEED          35    /* % clamp per wheel: no hard steering jerks */
#define LF_KP                 11.0f  /* % per 1000 units of position error */
#define LF_KI                 2.0f  /* % per 1000 units of (error x seconds) */
#define LF_I_LIMIT            3000.0f /* clamp of the integral (error x seconds), anti-windup */
#define LF_KD                 50.0f /* % per 1000 units of error change per loop (averaged) */
#define LF_D_WINDOW           10    /* D is measured over this many loops (20 ms): smooth steps */
/* Curves: slow down when the line is off-centre. At the edge (|pos| = 3500) the
   base speed drops by LF_CURVE_SLOW, never below LF_MIN_SPEED. */
#define LF_CURVE_SLOW         4     /* % */
#define LF_MIN_SPEED          14    /* % */
/* Junctions (left priority): branch seen for LF_JUNC_CONFIRM loops -> keep driving
   straight LF_INCH_MS (noting the branches), then turn.                            [CALIBRATE] */
#define LF_JUNC_CONFIRM       8     /* loops (2 ms each): 16 ms, filters noise (was 5) */
/* A junction only counts if the line was centred just before (smoothed distance from
   LF_TARGET_POS below this), so a wobble is not taken for a junction. */
#define LF_JUNC_MAX_OFF       1300
/* After a turn the bar crosses the line at an angle and can see black everywhere for a
   moment. No junction checks for this long after a turn (try 1 on the mat saw 3 false
   junctions 36-96 ms after real turns). */
#define LF_TURN_BLANK_MS      250   /* was 500 (old arc turns); a spin ends centred and still,
                                       and 500 ms hid a left that came soon after a turn */
#define LF_INCH_SPEED         16    /* % creeping across a junction (steered by the PID on sensors 4-5) */
/* How long to drive on after the junction is seen before stopping to spin. The spin is in
   place, so the wheel axle should end up on the crossing line.
   The spin stops short of 90 degrees and the car drives onto the new line at an angle
   (the axle was still before the junction) -> raise.
   The spin goes past 90 degrees (the axle was already past the junction) -> lower. [CALIBRATE] */
#define LF_INCH_MS            180   /* longer, because the creep is slower */
/* Every turn (left/right at a junction or corner, U-turn, line lost at the edge) is the same
   move, with no fixed angle: stop, spin in place toward that side until the line is under
   the middle of the bar (sensors 4-5), stop, then follow it forward with the PID.
   Spin left drives both wheels in their weak direction: MOTOR_WEAK_GAIN compensates. */
#define LF_SPIN_BRAKE_MS      80    /* brake this long, then coast ... */
#define LF_SPIN_STOP_MS       500   /* ... until the car has fully stopped (was 300) */
#define LF_SPIN_SPEED         12    /* % per wheel (one forward, one back); slow = stable (was 13) [CALIBRATE] */
/* Spin left drives both wheels in their weak direction and turned slower than spin right on
   the mat: every left spin command (kick, spin, slow) is multiplied by this. Compare the
   spin times in the course readout (tools/course_read.py, last column): a left and a right
   90-degree turn should take about as long. Left slower -> raise; left faster -> lower. [CALIBRATE] */
#define LF_SPIN_LEFT_GAIN     1.3f
/* Once the new line shows on the leading side of the bar (sensors 0-1 turning left, 6-7
   turning right) the spin slows to this, so it stops with the line in the middle.
   Stalls before the line is centred -> raise; overshoots past sensors 4-5 -> lower.  [CALIBRATE] */
#define LF_SPIN_SLOW_SPEED    11    /* % */
/* The spin first has to leave the line it stands on (a crossroads: the straight line is
   under the bar). The centre must see white this long before a line counts as the new one,
   so a 2 ms noise blip does not end the turn on the old line. */
#define LF_TURN_LEAVE_MS      40
#define LF_UTURN_DIR          (-1)  /* U-turn direction: -1 = left (owner: dead ends turn left only), 1 = right */
/* Start nudge: every spin (turns, U-turns, lost line)
   starts with both wheels at LF_SPIN_KICK_SPEED for LF_SPIN_KICK_MS to break static
   friction, then drops to the spin speed. Replaces the old half-speed start ramp, which made
   the left wheel stall (spin left pivoted around it).
   Still pivots around one wheel -> raise the speed or the time; jerks/overshoots -> lower. [CALIBRATE] */
#define LF_SPIN_KICK_SPEED    30    /* % */
#define LF_SPIN_KICK_MS       80
#define LF_SPIN_SETTLE_MS     400   /* stand still on the line before following again (was 200) */
#define LF_TURN_MIN_MS        80    /* turn at least this long before looking for the new line */
#define LF_TURN_TIMEOUT_MS    7000  /* stop if no line found (a slow U-turn fits) */
/* Line lost while running: lost at the edge (|pos| >= LF_CORNER_POS) = abrupt curve,
   spin toward it; lost near the centre = dead end, U-turn. */
#define LF_CORNER_POS         2500
/* Ignored sensors leave a gap; the line may hide in it for at most this long. */
#define LF_GAP_MS             150
/* The line must be missing this long before the car reacts (dead end / lost line).
   Shorter dropouts (sensor noise, tape seams, a wobble) are ignored. */
#define LF_LOST_CONFIRM_MS    80
/* Line lost near the middle (the line ended under the bar): spin left until a line is found.
   The spin time says what it was, in units of the time a 90-degree left spin takes
   (learned from the junction left turns, LF_SPIN_90_MS until the first one):
   below LF_LOST_DRIFT_FRAC = the line had only drifted (nothing recorded),
   below LF_LOST_CORNER_FRAC = a corner (the bar finds it before 90 degrees),
   above = a dead end (the line it came on, at 180 degrees).                              */
#define LF_SPIN_90_MS         500   /* measured on the mat 2026-12-19: left 90 deg 464-560 ms (was a 1000 guess) */
#define LF_SPIN_90_MIN_MS     200   /* junction spin times outside this range are not learned */
#define LF_SPIN_90_MAX_MS     4000
#define LF_LOST_DRIFT_FRAC    0.35f /* also: a junction turn this short really went straight */
#define LF_LOST_CORNER_FRAC   1.5f
/* A branch pattern (outer sensor + centre) seen this long before the line ended = a corner
   on that side, whatever the spin time. A right one (and no left) makes the spin go right. */
#define LF_EDGE_MEMORY_MS     400

/* Finish: the end of the track is a big black rectangle. All sensors black for
   this long = finish, the car stops. A crossing line passes much faster. [CALIBRATE] */
#define LF_FINISH_MS          80

/* ==========================================================
   COURSE MEMORY: SW2 = the EXPLORER (slow, left priority, records the course and saves the
   shortest route to flash), SW3 = the SPEEDSTER (drives that route fast, see route.h).
   ========================================================== */
#define LF_FAST_SPEED         40    /* % speedster sprint on known straights (was 30)   [CALIBRATE] */
/* The speedster measures distance as speed % x ms. The explorer's segment time x
   LF_EXPLORER_SPEED is its distance to the next event (18 % minus the soft start). */
#define LF_EXPLORER_SPEED     17.0f
/* The car barely moves below this %, so real speed ~ (% - LF_SPEED_DEADBAND): 40 % is more
   than 40/18 x faster than 18 %. Counting it errs towards slowing down early (safe).
   Slows far too early -> lower; still fast when it reaches events -> raise.   [CALIBRATE] */
#define LF_SPEED_DEADBAND     8.0f
/* sprint until, braking included, LF_SPRINT_FRAC of the distance to the next event is
   driven; the rest is at LF_BASE_SPEED, so events are met at explorer speed.
   Reaches an event still fast -> lower; slow too early -> raise.                  [CALIBRATE] */
#define LF_SPRINT_FRAC        0.7f
/* Soft start: after every stop the base speed ramps from LF_MIN_SPEED to LF_BASE_SPEED
   (14 -> 18 in ~0.27 s). */
#define LF_ACCEL              0.03f /* % per loop (2 ms) */
/* speedster ramp (also its start after a turn, from LF_MIN_SPEED): 14 -> 40 in ~0.26 s.
   Wheels spin / car jerks -> lower.                                             [CALIBRATE] */
#define LF_SPRINT_ACCEL       0.2f
#define LF_DECEL              0.25f /* % per loop: 40 -> 18 in ~0.18 s */
#define LF_STRAIGHT_BLANK_MS  200   /* after driving straight through a known junction, ignore it */
/* 1: the speedster drives straight through junctions the route says to pass, without the
   creep (only when every branch it sees is one the explorer saw there). */
#define LF_SPEEDSTER_STRAIGHT_THROUGH 1
/* Speedster turns on the route: the explorer's spin in place, without its long stop
   (LF_SPIN_STOP_MS 500) and settle (LF_SPIN_SETTLE_MS 400). An arc around one wheel was
   tried on the mat (2026-12-19): it left the bar half a car width off the new line and the
   car lost it. Overshoots the line -> lower the spin speed or raise the settle; rolls past
   the corner before turning -> raise the stop.                                    [CALIBRATE] */
#define LF_QUICK_STOP_MS      120   /* brake before the spin (kills the forward roll) */
#define LF_QUICK_SPIN_SPEED   16    /* % (explorer 12; left x LF_SPIN_LEFT_GAIN). 14 took every
                                       turn cleanly on the mat; overshoots -> back to 14 */
#define LF_QUICK_SETTLE_MS    80    /* brake on the new line, then follow */

/* AGGRESSIVE (hold SW3 1 s) and AGGRESSIVER (hold SW3 2 s): the speedster's route following
   with more speed. Same spin-in-place turns (with the slow-down when the line comes in), but
   faster, and a faster approach. PWM off = COAST on this H-bridge, so a sprint ends with a
   brake pulse (BRAKE_MS_PER_PCT x % over the approach speed, max LF_BRAKE_MAX_MS) instead of
   coasting into the turn. Overshoots turns -> lower FAST / raise BRAKE / lower SPRINT_FRAC.
   Line lost on straights at speed -> LF_KD.                                      [CALIBRATE] */
#define LF_HOLD_AGGRESSIVE_MS     1000
#define LF_HOLD_AGGRESSIVER_MS    2000
#define LF_HOLD_RELEASE_MS        30    /* released this long = let go (debounce) */
#define LF_BRAKE_MIN_OVER         8.0f  /* brake pulse only from this % over the approach speed */
#define LF_BRAKE_MAX_MS           150
#define LF_AGR_FAST_SPEED         55.0f
#define LF_AGR_BASE_SPEED         22.0f
#define LF_AGR_SPRINT_FRAC        0.65f
#define LF_AGR_BRAKE_MS_PER_PCT   2.0f  /* 55 -> 22: 66 ms */
#define LF_AGR_QUICK_STOP_MS      100
#define LF_AGR_QUICK_SETTLE_MS    60
#define LF_AGR_QUICK_SPIN_SPEED   20
#define LF_AGX_FAST_SPEED         70.0f
#define LF_AGX_BASE_SPEED         25.0f
#define LF_AGX_SPRINT_FRAC        0.6f
#define LF_AGX_BRAKE_MS_PER_PCT   2.5f  /* 70 -> 25: 112 ms */
#define LF_AGX_QUICK_STOP_MS      90
#define LF_AGX_QUICK_SETTLE_MS    50
#define LF_AGX_QUICK_SPIN_SPEED   22
/* A junction, or the line ending under the bar, only counts as the next route event after
   this part of the explorer's distance to it. Earlier = a wobble or the bar crossing a line
   at an angle: a junction is ignored (keep following), a lost line uses explorer rules.
   (On the mat a junction counted too early made the car take the NEXT route turn.) */
#define LF_ROUTE_EVENT_FRAC   0.5f
/* all black this soon after GO, before any junction or corner, is not saved as a finish
   (sensors dark or car lifted): protects the route */
#define LF_FINISH_MIN_RUN_MS  1500
#define LF_START_DELAY_MS     1000  /* after pressing SW2 */
#define LF_TELEMETRY_MS       200   /* print period when DEBUG_PRINT */

/* ==========================================================
   MAZE (line maze, may contain loops, finish = big black rectangle)
   Sensor bits: 0 = left-most ... 7 = right-most (after SENSOR_* settings)
   ========================================================== */
/* --- try 1 (learning): slow and CONSTANT, segment time = distance --- */
#define MZ_EXPLORE_SPEED      30    /* % */
#define MZ_EXPLORE_KP         8.0f
#define MZ_EXPLORE_KD         40.0f
#define MZ_INCH_SPEED         22    /* % while checking a junction */
#define MZ_INCH_MS            180   /* sensor bar -> axle over the junction, at INCH speed  [CALIBRATE] */
#define MZ_GOAL_MS            120   /* all 8 sensors black this long while inching = finish [CALIBRATE] */
#define MZ_DEADEND_MS         60    /* no line this long = dead end */
#define MZ_TURN_SPEED         30    /* % spin speed */
#define MZ_TURN_MIN_MS        120   /* ignore the line at the start of a spin (leave current line) */
#define MZ_TURN_TIMEOUT_MS    2500  /* give up a spin after this */
#define MZ_GOAL_BACKOUT_MS    350   /* reverse out of the finish before turning (after-goal exploring) */
/* Correction added to every measured segment time so positions add up:
   + time the bar is ahead of the axle, - acceleration loss.            [CALIBRATE] */
#define MZ_SEG_CORR_MS        ((MZ_INCH_MS * MZ_INCH_SPEED) / MZ_EXPLORE_SPEED - 60)
/* 1: after touching the finish in try 1, back out and check only the branches
   that could give a shorter route, then return to the finish.
   Use ONLY if the rules let try 1 continue after touching the finish. */
#define MZ_EXPLORE_AFTER_GOAL 0
#define MZ_SEG_NOISE          0.06f /* expected timing error per segment (for loop matching) */

/* --- try 2 (fast replay) --- */
#define MZ_FAST_SPEED         70    /* % on long straights */
#define MZ_FAST_KP            6.0f
#define MZ_FAST_KD            60.0f
#define MZ_APPROACH_SPEED     35    /* % near a junction */
#define MZ_SPRINT_FRAC        0.60f /* sprint this fraction of the predicted segment time */
#define MZ_STRAIGHT_BLANK_MS  80    /* after driving straight through a junction, ignore sides */
#define MZ_TURN_COST_MS       350   /* planning penalty per 90 deg turn (explore-time ms) */

/* --- safety --- */
#define MZ_RUN_TIMEOUT_MS     180000
#define MZ_MAX_SEGMENT_MS     15000 /* no junction for this long = something is wrong, stop */

#endif
