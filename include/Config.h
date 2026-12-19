#ifndef CONFIG_H
#define CONFIG_H

/* ==========================================================
   APP MODE - pick what gets flashed
   ========================================================== */
#define APP_MODE_HWTEST       1   /* sensors + LED + button + motor check */
#define APP_MODE_LINEFOLLOW   2   /* PD line follower */
#define APP_MODE_MAZE         3   /* SW2 = try 1 (learn), SW3 = try 2 (fast) */
#define APP_MODE_CALIB        4   /* guided sensor calibration, black line on white */

#define APP_MODE              APP_MODE_LINEFOLLOW

/* Debug prints go through semihosting (IDE Console, only while
   debugging). They are slow, keep them rare. 0 = off. */
#ifndef DEBUG_PRINT
#define DEBUG_PRINT           0
#endif

/* ==========================================================
   SENSORS (fill these in after the HW test)
   ========================================================== */
/* Which connector/row the line sensor bar is on:
   0 = S00..S07, 1 = S10..S17 */
#define SENSOR_ROW            1

/* 1 if the GPIO reads 1 when the sensor sees the LINE,
   0 if it reads 0 on the line. */
#define SENSOR_LINE_IS_HIGH   1

/* Physical order of the bar: entry k = the sensor at position k, counted from the car's
   LEFT (looking in the driving direction), as its pin number i of S<row>i.
   -1 = a position whose sensor is not used (broken): it always reads "no line".
   Measure it with the SW3 sensor sweep in LINEFOLLOW mode + tools/runlog.py, which
   prints the line to paste here.
   S17 is left-most (CONFIRMED). S14 and S15 read black on white at every RV1 setting,
   so they are not used; where they sit, and the order of the rest, is NOT confirmed. */
#define SENSOR_MAP            { 7, 6, -1, -1, 3, 2, 1, 0 }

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

/* ==========================================================
   HW TEST
   ========================================================== */
#define HWTEST_MOTOR_SPEED    30   /* % duty during the motor test */
#define HWTEST_STEP_MS        1500

/* ==========================================================
   LINE FOLLOWER (start conservative, tune later)
   ========================================================== */
#define LF_LOOP_MS            2     /* control period, 500 Hz */
#define LF_BASE_SPEED         30    /* % on straights (25 did not move the car on the floor) */
#define LF_MAX_SPEED          70    /* % clamp per wheel */
#define LF_KP                 11.0f  /* % per 1000 units of position error */
#define LF_KI                 2.0f  /* % per 1000 units of (error x seconds) */
#define LF_I_LIMIT            3000.0f /* clamp of the integral (error x seconds), anti-windup */
#define LF_KD                 50.0f /* % per 1000 units of error change per loop (averaged) */
#define LF_D_WINDOW           10    /* D is measured over this many loops (20 ms): smooth steps */
/* Where the PID keeps the line. 0 = bar centre (between sensors 3 and 4).
   S14/S15 are dead, so positions 2-3 (just LEFT of centre) are blind. A line moving
   left (car drifting right) vanishes there.
   750 = the edge between "sensor 4 only" (+500) and "sensors 4+5" (+1000): the error is
   never zero on either side, and the line stays about 1 cm away from the blind spot.
   (500 left a 1 cm dead zone toward the blind side: the car drifted right.)          */
#define LF_TARGET_POS         750
/* Slow down when the line is off target. At |error| = 3500 the base speed drops by
   LF_CURVE_SLOW, never below LF_MIN_SPEED. */
#define LF_CURVE_SLOW         14    /* % */
#define LF_MIN_SPEED          20    /* % */
/* Junctions (left priority): branch seen for LF_JUNC_CONFIRM loops -> creep straight
   LF_INCH_MS (noting the branches), stop, then spin in place.                       */
#define LF_JUNC_CONFIRM       5     /* loops (2 ms each) */
/* A junction only counts if the line was on target just before (smoothed |error| below
   this), so a wobble is not taken for a junction. */
#define LF_JUNC_MAX_OFF       1300
/* No junctions this long after a turn or a straight crossing. */
#define LF_JUNC_BLANK_MS      150
#define LF_INCH_SPEED         30    /* % straight across the junction */
/* Creep after the junction is seen so the WHEELS stop on the cross line (the car
   stops there for LF_SPIN_STOP_MS before turning, so this is easy to see).
   Wheels stop before the cross line -> raise. Wheels stop past it -> lower.      [CALIBRATE] */
#define LF_INCH_MS            150
/* Keep creeping (up to this) while the bar is still on the cross line. */
#define LF_INCH_MAX_MS        350
/* Line seen in the middle sensors this many loops in a row after the cross line
   = the line goes on straight. */
#define LF_STRAIGHT_CONFIRM   5
/* A side branch counts only if seen this many loops in a row (filters sensor flicker). */
#define LF_BRANCH_CONFIRM     3
/* Turns (left, right, U-turn, lost line): spin in place.
   Stop first (no momentum), spin until the new line reaches the outer sensors on the
   turn side, then slower until it reaches the target sensor, brake, settle, go on. */
#define LF_SPIN_BRAKE_MS      80    /* brake this long, then coast ... */
#define LF_SPIN_STOP_MS       300   /* ... until the car has fully stopped */
#define LF_SPIN_SPEED         30    /* % per wheel (one forward, one back) */
#define LF_SPIN_SLOW          24    /* % per wheel once the new line is under the bar */
#define LF_SPIN_RAMP_MS       200   /* start at half speed, reach LF_SPIN_SPEED after this */
#define LF_SPIN_SETTLE_MS     200   /* stand still on the line before following again */
#define LF_TURN_MIN_MS        80    /* spin at least this long before looking for the new line */
#define LF_TURN_TIMEOUT_MS    4000  /* stop if no line found (from the start of the turn) */
/* Line lost while running:
   - a branch was seen in the last LF_EDGE_MEMORY_MS = missed corner, turn there
   - else lost at the edge (|pos| >= LF_CORNER_POS) = turn toward it
   - else dead end = U-turn to the left. */
#define LF_EDGE_MEMORY_MS     150
#define LF_CORNER_POS         2500
/* Ignored sensors leave a gap. A line that vanishes from a sensor next to the gap
   (1 or 4) is taken to be inside it, for at most this long. */
#define LF_GAP_MS             150
/* No line at all (and not in the gap) this long before it counts as lost: rides over
   uneven ink and flicker. */
#define LF_LOST_MS            30

/* Finish: the end of the track is a big black rectangle. All sensors black for
   this long = finish, the car stops. A crossing line passes much faster.
   If the car stops on a + crossing -> raise. If it drives out of the rectangle -> lower. [CALIBRATE] */
#define LF_FINISH_MS          80
#define LF_START_DELAY_MS     1000  /* after pressing SW2 */
#define LF_TELEMETRY_MS       200   /* print period when DEBUG_PRINT */
/* Run recorder (see include/run_log.h): one sample of sensors, position and motors
   this often, plus every decision. 10 ms = the last ~2.5 minutes of a run are kept. */
#define LOG_SAMPLE_MS         10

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
