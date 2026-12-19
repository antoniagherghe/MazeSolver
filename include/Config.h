#ifndef CONFIG_H
#define CONFIG_H

/* ==========================================================
   APP MODE - pick what gets flashed
   ========================================================== */
#define APP_MODE_CALIB        1   /* black/white line sensor calibration (live view, sweep, ADC) */
#define APP_MODE_MAZE         2   /* SW2 = try 1 explore (left-hand rule), SW3 = try 2 shortest path */

#define APP_MODE              APP_MODE_MAZE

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

/* ==========================================================
   LINE FOLLOWING + TURNS (used by both tries; values proven on the mat)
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
/* Line ended near the middle: before the spin, back up (at LF_BACKUP_SPEED) about as far as
   the car drove during LF_LOST_CONFIRM_MS, or until the line is under the bar again, so the
   spin in place reaches the line even when the car arrived a little crooked. */
#define LF_LOST_BACK_MAX_MS   250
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
   MAZE (source/maze_lhr.c)
   ========================================================== */
/* Soft start: after every stop the base speed ramps from LF_MIN_SPEED to LF_BASE_SPEED. */
#define LF_ACCEL              0.03f /* % per loop (2 ms) */
#define LF_START_DELAY_MS     1000  /* after pressing SW2 / SW3 */
/* Safety: a run longer than this stops by itself (a maze with a loop could circle forever). */
#define MZ_RUN_TIMEOUT_MS     300000U

/* ==========================================================
   TRY 2 SPEED (SW3). Try 1 measures every straight (distance = time at LF_BASE_SPEED,
   1 unit = 1 ms at that speed, ~0.4 mm). Try 2:
   - sprints at LF_FAST_SPEED and brakes only LF_APPROACH_* before the next TURN,
   - drives straight through the junctions the route says S without slowing (recognised
     by order and distance; each one re-syncs the distance estimate),
   - approaches / creeps over turn junctions a bit faster and turns with shorter stops.
   Safety net: a junction pattern (or a lost line) while still fast that is not the
   expected S junction = brake hard, back up slowly to it, handle it slowly.
   ========================================================== */
/* Sprint speed. Wobbles / leaves the line on straights -> lower (or raise LF_KD). [CALIBRATE] */
#define LF_FAST_SPEED         40    /* % (try 1 drives at LF_BASE_SPEED = 18) */
#define LF_FAST_SPEED_FIRST   30    /* % until the speed model is calibrated (first junction of
                                       the first try 2; later runs load it from flash) */
#define LF_FAST_MAX_SPEED     60    /* % wheel clamp while sprinting (room for steering) */
#define LF_SPRINT_ACCEL       0.12f /* % per loop: 18 -> 40 in 0.37 s (wheel slip -> lower) */
/* End of a sprint: brake when the estimated distance left to the next turn is
   LF_APPROACH_UNITS + LF_APPROACH_REL x (length of that stretch). Many emergency stops ->
   raise; never any -> lower.                                                     [CALIBRATE] */
#define LF_APPROACH_UNITS     250   /* ~10 cm at try-1 speed: braking + junction detection */
#define LF_APPROACH_REL       0.15f /* + this part of the stretch (distance model error) */
#define LF_SPRINT_MIN_UNITS   200   /* sprint only if at least this much is left before braking */
#define LF_SPRINT_MAX_ERR     1200  /* only start sprinting with the line this close to the aim */
#define LF_SPRINT_BRAKE_MS    80    /* end of a sprint: brake pulse, then on at the approach speed */
#define LF_SLOW_SETTLE_MS     150   /* after that the car counts as slow again */
#define LF_R2_APPROACH_SPEED  22    /* % before turn junctions (try 1: 18) */
#define LF_R2_INCH_SPEED      22    /* % creep in try 2; the creep time is scaled to the same distance */
/* Straight-through junctions (route says S): no stop, no creep. A junction only counts as
   that S junction if it has a branch on a side where try 1 saw one; an S junction not seen
   by LF_MISS_FRAC x its distance + LF_MISS_UNITS was missed (skipped, so the car does not
   go straight at the next turn).                                                   */
#define LF_MISS_FRAC          1.3f
#define LF_MISS_UNITS         200
#define LF_PASS_MIN_FRAC      0.5f  /* a junction pattern counts as the S junction after this part of its distance */
#define LF_PASS_BLANK_UNITS   150   /* then ignore junction patterns for this distance (~6 cm) */
/* Distance model above LF_BASE_SPEED: units/ms = 1 + K * (speed - BASE) / BASE (K = 1:
   speed proportional to the command). Corrected at every junction of try 2.       */
#define LF_FAST_K_INIT        1.1f
#define LF_FAST_K_MIN         0.5f
#define LF_FAST_K_MAX         3.0f
/* Safety net while fast */
#define LF_EMERG_CONFIRM      3     /* loops (6 ms) of an unexpected junction / lost pattern */
#define LF_EMERG_BRAKE_MS     200   /* hard brake */
#define LF_BACKUP_SPEED       14    /* % backing up to the junction */
#define LF_BACKUP_MAX_MS      900   /* give up backing up after this (then drive on slowly) */
/* Turns in try 2: faster spin, short standstill before / after (try 1: 12 %, 500 / 400 ms).
   Overshoots the new line -> lower the speeds; starts crooked -> raise the stop.  [CALIBRATE] */
#define LF_R2_SPIN_SPEED      16    /* % */
#define LF_R2_SPIN_SLOW_SPEED 12    /* % once the new line shows on the leading side */
#define LF_R2_SPIN_STOP_MS    180   /* was 120: wheels still rolling when the spin reversed them */
#define LF_R2_SPIN_SETTLE_MS  80


/* ==========================================================
   MOTOR SMOOTHING AND WHEEL TRIM (both tries)
   ========================================================== */
/* A wheel speeds up (or starts after reversing) at most this fast; slowing down is
   immediate. Removes the gear crack of instant reversals. Turns feel sluggish -> raise. */
#define LF_SLEW_PCT_PER_MS    1.5f  /* 0 -> 30 % in 20 ms */
/* The two motors are not equally fast: the steering a centred straight still needs is
   learned as a fixed trim (saved with the path, refined in every run). */
#define LF_TRIM_RATE          0.0015f /* per loop: ~1.3 s time constant */
#define LF_TRIM_MAX           8.0f    /* % */
#define LF_TRIM_MAX_ERR       600     /* learn only with the line this close to the aim */

#endif
