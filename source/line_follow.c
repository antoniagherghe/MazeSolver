/* Line follower for a track of straight lines and 90-degree junctions (left-hand rule),
 * 8 digital sensors, some of them not used (-1 in SENSOR_MAP).
 *
 *  - SW2 starts (LED blinks fast during the start delay) and stops.
 *  - Line position: average of active sensors, -3500 (left) .. +3500 (right).
 *    The PID keeps it at LF_TARGET_POS. With S14/S15 ignored there is a blind gap at
 *    positions 2-3, just left of the centre, so the target sits on sensor 4: the line
 *    stays visible on a straight instead of flickering in and out of the gap.
 *  - Junction: a branch (BOTH sensors of one edge: a crooked line alone never covers both)
 *    while the line was centred, or all sensors black, for LF_JUNC_CONFIRM loops.
 *    While deciding, the PID only looks at the middle sensors, so it does not swerve
 *    toward the branch.
 *  - The car then creeps straight LF_INCH_MS so the wheels end up on the junction,
 *    noting the branches (each must show LF_BRANCH_CONFIRM loops in a row). It keeps creeping until the bar is off the cross line. A line
 *    seen in the middle after the cross line (for LF_STRAIGHT_CONFIRM loops) = straight.
 *    Decision: LEFT if seen, else STRAIGHT, else RIGHT, else U-turn.
 *  - Turns (left, right, U-turn, lost line) spin in place:
 *      stop -> spin until the new line reaches the outer sensors on the turn side
 *      -> spin slower until it reaches the target sensor -> brake, settle, follow.
 *    The new line always enters from the turn side, so the old line (moving out on the
 *    other side) is never taken for the new one.
 *  - After a turn or a straight crossing, junctions are ignored for LF_JUNC_BLANK_MS.
 *  - No line (and not in the gap) for LF_LOST_MS before it counts as lost.
 *  - Line lost while running: a branch seen (line centred) in the last LF_EDGE_MEMORY_MS =
 *    missed corner, spin toward it (left first). Else lost at the edge = spin toward it.
 *    Else dead end = U-turn to the left.
 *  - Finish: all sensors black for LF_FINISH_MS (in any moving state) -> stop, LED on.
 *  - Every run is recorded (run_log.c) and saved to flash when it ends: read it with
 *    tools/runlog.py.
 *  - While idle (DEBUG_PRINT) the sensors and position are printed when they change.
 */
#include "line_follow.h"
#include "board_io.h"
#include "Config.h"
#include "run_log.h"
#include "fsl_debug_console.h"

typedef enum { ST_IDLE, ST_ARMING, ST_RUN, ST_JUNCTION, ST_SPIN, ST_DONE, ST_SWEEP } lf_state_t;
typedef enum { SPIN_STOP, SPIN_SEEK, SPIN_ALIGN, SPIN_SETTLE } spin_phase_t;

#define LEFT_EDGE   0x03U   /* positions 0-1 (line order, 0 = left) */
#define RIGHT_EDGE  0xC0U   /* positions 6-7 */
#define CENTER_ALL  0x3CU   /* positions 2-5 */
#define MIDDLE_WIDE 0x7EU   /* positions 1-6: "the line goes on straight" */

/* sensor masks, already limited to the sensors that are used */
typedef struct {
    uint8_t valid, count;
    uint8_t left, right, centre, wide;
    uint8_t target;             /* the sensor the PID keeps the line on: a turn stops there */
    bool hasGap;
    uint8_t gapEdge;            /* the used sensors right next to the gap */
    int32_t gapCenter;          /* position reported while the line hides in the gap */
} lf_masks_t;

typedef struct {
    lf_state_t st;
    uint32_t tState;            /* start of the current state / spin phase */
    uint32_t tSpin;             /* start of the current spin, for its timeout */
    uint32_t tSeen;             /* last time the line was seen while running */
    uint32_t tLeftEdge, tRightEdge;  /* last time a branch was seen on that side while running */
    uint32_t tBlankEnd;         /* junctions are ignored until this time */
    uint32_t tAllBlack;
    bool allBlack;
    int32_t lastPos;
    uint8_t lastBits;           /* last non-empty reading while running */
    float posAvg;               /* smoothed line position (~20 ms), for junction checks */
    float integ;
    bool fresh;                 /* first sample after (re)acquiring: no D kick */
    int32_t errHist[LF_D_WINDOW];   /* D over LF_D_WINDOW loops: smoother with digital sensors */
    uint8_t errIdx;
    uint8_t juncCount;          /* consecutive samples that look like a junction */
    uint8_t clearCount;         /* creeping: consecutive samples with both edges white */
    uint8_t straightCount;      /* creeping: consecutive samples with the line straight ahead */
    uint8_t leftCount, rightCount;  /* creeping: consecutive samples with a branch on that side */
    bool seenLeft, seenRight, seenStraight;
    int8_t turnDir;             /* -1 left, +1 right */
    spin_phase_t phase;
    bool entryClear;            /* spin: the turn-side sensors have been white since it began */
    bool inGap;                 /* running: the line is hidden in the gap (for the log) */
    int16_t l, r;
} lf_t;

static int16_t clamp16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

static int32_t abs32(int32_t v) { return (v < 0) ? -v : v; }

static bool time_before(uint32_t now, uint32_t t) { return (int32_t)(now - t) < 0; }

/* returns number of active sensors; *pos = -3500..3500 */
static uint8_t line_position(uint8_t bits, int32_t *pos)
{
    int32_t sum = 0;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 8U; i++) {
        if (bits & (1U << i)) {
            sum += (int32_t)i * 1000 - 3500;
            n++;
        }
    }
    if (n) *pos = sum / n;
    return n;
}

/* the ignored sensors in the middle of the bar (the gap): the sensors on both sides of it,
   and where a line hidden in it is assumed to be (its centre: steering firmly back toward
   it worked better in the simulator than assuming it just slipped in). */
static bool gap_info(lf_masks_t *m)
{
    int32_t lo = 99, hi = -1;
    for (int32_t i = 0; i < 8; i++) {
        if ((m->valid & (1U << i)) == 0U) {
            if (i < lo) lo = i;
            if (i > hi) hi = i;
        }
    }
    if (hi < 0 || lo == 0 || hi == 7) return false;    /* no gap, or the gap is at an edge */
    m->gapEdge   = (uint8_t)(((1U << (lo - 1)) | (1U << (hi + 1))) & m->valid);
    m->gapCenter = (lo + hi) * 500 - 3500;
    return true;
}

static lf_masks_t make_masks(void)
{
    lf_masks_t m;
    m.valid  = Sensors_ValidMask();
    m.count  = 0;
    for (uint8_t i = 0; i < 8U; i++) if (m.valid & (1U << i)) m.count++;
    m.left   = (uint8_t)(LEFT_EDGE & m.valid);
    m.right  = (uint8_t)(RIGHT_EDGE & m.valid);
    m.centre = (uint8_t)(CENTER_ALL & m.valid);
    m.wide   = (uint8_t)(MIDDLE_WIDE & m.valid);
    m.target = (uint8_t)((1U << ((LF_TARGET_POS + 4000) / 1000)) & m.valid);
    if (m.target == 0U) m.target = m.centre;
    m.gapEdge = 0; m.gapCenter = 0;
    m.hasGap = gap_info(&m);
    return m;
}

static void drive(lf_t *lf, int16_t l, int16_t r)
{
    lf->l = l; lf->r = r;
    Motors_Set(l, r);
}

static void stop_motors(void)
{
    Motors_Brake(); DelayMs(150); Motors_Stop();
}

static bool is_running(lf_state_t st) { return st == ST_RUN || st == ST_JUNCTION || st == ST_SPIN; }

/* write the run log to flash. LED: on while writing, then 3 quick blinks = saved,
   on for 2 s = failed */
static void save_log(void)
{
    uint32_t bytes = 0;
    const uint8_t *data = RunLog_Finish(Millis(), &bytes);
    LedRed_Set(true);
    bool ok = LogStore_Save(data, bytes);
    LedRed_Set(false);
    DelayMs(200);
    for (uint8_t i = 0; i < (ok ? 3U : 1U); i++) {
        LedRed_Set(true);  DelayMs(ok ? 120U : 2000U);
        LedRed_Set(false); DelayMs(120U);
    }
#if DEBUG_PRINT
    PRINTF("log %s (%u bytes)\r\n", ok ? "saved" : "NOT saved", (unsigned)bytes);
#endif
}

/* stop the car; if a run was going on, log why and save the log */
static void halt(lf_t *lf, lf_state_t st, log_type_t ev, const char *why)
{
    bool wasRunning = is_running(lf->st);
    lf->st = st;
    stop_motors();
#if DEBUG_PRINT
    PRINTF("%s\r\n", why);
#else
    (void)why;
#endif
    if (wasRunning) {
        RunLog_Add(Millis(), ev, 0U, 0, 0, 0);
        save_log();
    }
}

/* ---------------------------------------------------------------- entering states */

/* bits = current reading. With no line in view the line is assumed hidden in the gap
   (it was under the bar a moment ago: at the start, or at the end of a turn). */
static void start_run(lf_t *lf, const lf_masks_t *m, uint32_t now, uint8_t bits, uint8_t n, int32_t pos)
{
    lf->lastBits = n ? bits : m->gapEdge;
    lf->st = ST_RUN;
    lf->tSeen = now;
    lf->tBlankEnd = now + LF_JUNC_BLANK_MS;
    lf->tLeftEdge = lf->tRightEdge = now - (LF_EDGE_MEMORY_MS + 1U);
    lf->integ = 0.0f;
    lf->fresh = true;
    lf->juncCount = 0;
    lf->lastPos = n ? pos : m->gapCenter;
    lf->posAvg = (float)lf->lastPos;
}

static const char *const WHY_NAME[] = { "", "LEFT", "RIGHT", "UTURN", "MISSED LEFT", "MISSED RIGHT",
                                         "EDGE LEFT", "EDGE RIGHT", "DEADEND" };

static void start_spin(lf_t *lf, uint32_t now, int8_t dir, uint8_t why)
{
    RunLog_Add(now, LOG_SPIN, 0U, why, dir, 0);
    lf->st = ST_SPIN;
    lf->phase = SPIN_STOP;
    lf->entryClear = false;
    lf->tState = lf->tSpin = now;
    lf->turnDir = dir;
    lf->integ = 0.0f;
#if DEBUG_PRINT
    PRINTF("  -> %s\r\n", WHY_NAME[why]);
#else
    (void)WHY_NAME;
#endif
}

static void start_junction(lf_t *lf, uint32_t now, uint8_t bits)
{
    lf->st = ST_JUNCTION;
    lf->tState = now;
    lf->seenLeft = lf->seenRight = lf->seenStraight = false;
    lf->clearCount = lf->straightCount = 0;
    lf->leftCount = lf->rightCount = 0;
    lf->juncCount = 0;
    RunLog_Add(now, LOG_JUNCTION, bits, 0, 0, 0);
#if DEBUG_PRINT
    PRINTF("JUNCTION S="); PrintBits(bits); PRINTF("\r\n");
#else
    (void)bits;
#endif
}

/* ---------------------------------------------------------------- ST_RUN */

static bool is_centred(const lf_t *lf)
{
    float off = lf->posAvg - (float)LF_TARGET_POS;
    if (off < 0.0f) off = -off;
    return off <= (float)LF_JUNC_MAX_OFF;
}

/* a branch on one side: BOTH sensors of that edge. The line itself (held between
   sensors 4 and 5) never covers both; a crooked line or a flicker can put it on one. */
static bool branch_on(uint8_t bits, uint8_t edge)
{
    return edge != 0U && (bits & edge) == edge;
}

static bool junction_seen(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, uint32_t now)
{
    if (time_before(now, lf->tBlankEnd)) { lf->juncCount = 0; return false; }
    bool branch = branch_on(bits, m->left) || branch_on(bits, m->right);
    if ((branch && is_centred(lf)) || n == m->count) lf->juncCount++;
    else lf->juncCount = 0;
    return lf->juncCount >= LF_JUNC_CONFIRM;
}

static void pid_drive(lf_t *lf, int32_t pos)
{
    int32_t err = pos - LF_TARGET_POS;
    if (lf->fresh) {
        lf->fresh = false;
        for (uint8_t i = 0; i < LF_D_WINDOW; i++) lf->errHist[i] = err;
    }
    int32_t oldErr = lf->errHist[lf->errIdx];          /* error LF_D_WINDOW loops ago */
    lf->errHist[lf->errIdx] = err;
    lf->errIdx = (uint8_t)((lf->errIdx + 1U) % LF_D_WINDOW);

    lf->integ += (float)err * ((float)LF_LOOP_MS / 1000.0f);
    if (lf->integ >  LF_I_LIMIT) lf->integ =  LF_I_LIMIT;
    if (lf->integ < -LF_I_LIMIT) lf->integ = -LF_I_LIMIT;

    float corr = LF_KP * (float)err / 1000.0f
               + LF_KI * lf->integ / 1000.0f
               + LF_KD * (float)(err - oldErr) / (1000.0f * (float)LF_D_WINDOW);

    int32_t base = LF_BASE_SPEED - (LF_CURVE_SLOW * abs32(err)) / 3500;
    if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;

    /* line to the right (err > 0) -> speed up left wheel */
    drive(lf, clamp16((int32_t)((float)base + corr), -LF_MAX_SPEED, LF_MAX_SPEED),
              clamp16((int32_t)((float)base - corr), -LF_MAX_SPEED, LF_MAX_SPEED));
}

/* line lost while running: pick the direction to search */
static void line_lost(lf_t *lf, uint32_t now)
{
    bool leftRecent  = (uint32_t)(now - lf->tLeftEdge)  <= LF_EDGE_MEMORY_MS;
    bool rightRecent = (uint32_t)(now - lf->tRightEdge) <= LF_EDGE_MEMORY_MS;
    RunLog_Add(now, LOG_LOST, lf->lastBits, lf->lastPos, leftRecent, rightRecent);
#if DEBUG_PRINT
    PRINTF("LOST lastPos=%d L=%d R=%d\r\n", (int)lf->lastPos, leftRecent, rightRecent);
#endif
    if (leftRecent)                         start_spin(lf, now, -1, LOG_WHY_MISSED_LEFT);
    else if (rightRecent)                   start_spin(lf, now,  1, LOG_WHY_MISSED_RIGHT);
    else if (lf->lastPos <= -LF_CORNER_POS) start_spin(lf, now, -1, LOG_WHY_EDGE_LEFT);
    else if (lf->lastPos >=  LF_CORNER_POS) start_spin(lf, now,  1, LOG_WHY_EDGE_RIGHT);
    else                                    start_spin(lf, now, -1, LOG_WHY_DEADEND);
}

static void step_run(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, int32_t pos, uint32_t now)
{
    uint8_t edges = (uint8_t)(bits & (m->left | m->right));
    /* remember branches (not the line itself drifting to an edge) for a missed corner */
    if (is_centred(lf)) {
        if (branch_on(bits, m->left))  lf->tLeftEdge = now;
        if (branch_on(bits, m->right)) lf->tRightEdge = now;
    }

    /* line inside the gap of ignored sensors: it vanished from a sensor next to the gap,
       not from the outermost ones (then it left the bar) */
    bool inGap = false;
    bool fromGapEdge = (lf->lastBits & m->gapEdge) != 0U && (lf->lastBits & 0x81U) == 0U;
    if (n == 0U && m->hasGap && fromGapEdge && (uint32_t)(now - lf->tSeen) < LF_GAP_MS) {
        pos = m->gapCenter; inGap = true;
    }
    if (inGap && !lf->inGap) RunLog_Add(now, LOG_GAP, lf->lastBits, lf->lastPos, 0, 0);
    lf->inGap = inGap;

    if (n == 0U && !inGap) {
        /* a short blank (uneven ink, a flicker) is not a lost line: keep going as we were */
        if ((uint32_t)(now - lf->tSeen) < LF_LOST_MS) return;
        line_lost(lf, now);
        return;
    }
    if (n == m->count)     { drive(lf, LF_BASE_SPEED, LF_BASE_SPEED); return; }  /* all black: straight on */

    if (!inGap) { lf->tSeen = now; lf->lastBits = bits; }
    if (edges != 0U && is_centred(lf)) {
        /* a branch passing under the bar: steer only by the middle sensors */
        int32_t mid = 0;
        pos = line_position((uint8_t)(bits & ~edges), &mid) ? mid : lf->lastPos;
    } else {
        if (edges == 0U) lf->posAvg += ((float)pos - lf->posAvg) * 0.1f;
    }
    if (!inGap) lf->lastPos = pos;
    pid_drive(lf, pos);
}

/* ---------------------------------------------------------------- ST_JUNCTION */

static void decide_junction(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, int32_t pos, uint32_t now)
{
    int32_t seen = (lf->seenLeft ? 1 : 0) | (lf->seenStraight ? 2 : 0) | (lf->seenRight ? 4 : 0);
    int32_t choice = lf->seenLeft ? LOG_CHOICE_LEFT : lf->seenStraight ? LOG_CHOICE_STRAIGHT
                   : lf->seenRight ? LOG_CHOICE_RIGHT : LOG_CHOICE_UTURN;
    RunLog_Add(now, LOG_DECIDE, bits, seen, choice, 0);
#if DEBUG_PRINT
    PRINTF("  L=%d S=%d R=%d", lf->seenLeft, lf->seenStraight, lf->seenRight);
#endif
    if (choice == LOG_CHOICE_LEFT)          start_spin(lf, now, -1, LOG_WHY_LEFT);
    else if (choice == LOG_CHOICE_STRAIGHT) {
        start_run(lf, m, now, bits, n, pos);
#if DEBUG_PRINT
        PRINTF("  -> STRAIGHT\r\n");
#endif
    }
    else if (choice == LOG_CHOICE_RIGHT)    start_spin(lf, now,  1, LOG_WHY_RIGHT);
    else                                    start_spin(lf, now, -1, LOG_WHY_UTURN);
}

/* creep across the junction without veering: keep the wheel balance the PID learned
   (its I term, e.g. one weaker motor) and steer on the line itself while no branch is
   under the bar */
static void creep_drive(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, int32_t pos)
{
    float corr = LF_KI * lf->integ / 1000.0f;
    if (n > 0U && (bits & (m->left | m->right)) == 0U)
        corr += LF_KP * (float)(pos - LF_TARGET_POS) / 1000.0f;
    drive(lf, clamp16((int32_t)((float)LF_INCH_SPEED + corr), -LF_MAX_SPEED, LF_MAX_SPEED),
              clamp16((int32_t)((float)LF_INCH_SPEED - corr), -LF_MAX_SPEED, LF_MAX_SPEED));
}

/* creep so the wheels end up over the junction, note the branches */
static void step_junction(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, int32_t pos, uint32_t now)
{
    creep_drive(lf, m, bits, n, pos);
    /* a branch counts after LF_BRANCH_CONFIRM loops in a row: one flicker is not a branch */
    lf->leftCount  = (bits & m->left)  ? (uint8_t)(lf->leftCount + 1U)  : 0U;
    lf->rightCount = (bits & m->right) ? (uint8_t)(lf->rightCount + 1U) : 0U;
    if (lf->leftCount  >= LF_BRANCH_CONFIRM) lf->seenLeft = true;
    if (lf->rightCount >= LF_BRANCH_CONFIRM) lf->seenRight = true;

    bool edgesClear = (bits & (m->left | m->right)) == 0U;
    if (edgesClear) { if (lf->clearCount < 255U) lf->clearCount++; }
    else lf->clearCount = 0;

    /* the line goes on straight: seen in the middle, off the cross line, a few loops in a row */
    if (edgesClear && (bits & m->wide) != 0U) {
        if (++lf->straightCount >= LF_STRAIGHT_CONFIRM) lf->seenStraight = true;
    } else {
        lf->straightCount = 0;
    }

    uint32_t t = now - lf->tState;
    bool offCrossLine = lf->clearCount >= LF_STRAIGHT_CONFIRM;
    if (t < LF_INCH_MS || (!offCrossLine && t < LF_INCH_MAX_MS)) return;
    decide_junction(lf, m, bits, n, pos, now);
}

/* ---------------------------------------------------------------- ST_SPIN */

static void spin_drive(lf_t *lf, int32_t sp)
{
    if (lf->turnDir < 0) drive(lf, (int16_t)-sp, (int16_t)sp);
    else                 drive(lf, (int16_t)sp,  (int16_t)-sp);
}

static void stand_still(lf_t *lf, uint32_t tp)
{
    if (tp < LF_SPIN_BRAKE_MS) Motors_Brake(); else Motors_Stop();
    lf->l = lf->r = 0;
}

/* turn in place:
   STOP:   stop completely (no momentum, so it does not pivot on one wheel)
   SEEK:   spin, ramping up to LF_SPIN_SPEED, until the new line reaches the outer
           sensors on the turn side (the old line leaves on the other side)
   ALIGN:  spin slower until the line reaches the target sensor, then brake
   SETTLE: stand still briefly, then follow the line again */
static void step_spin(lf_t *lf, const lf_masks_t *m, uint8_t bits, uint8_t n, int32_t pos, uint32_t now)
{
    uint32_t tp = now - lf->tState;
    if ((uint32_t)(now - lf->tSpin) > LF_TURN_TIMEOUT_MS) { halt(lf, ST_IDLE, LOG_TIMEOUT, "STOP (turn found no line)"); return; }

    switch (lf->phase) {
    case SPIN_STOP:
        stand_still(lf, tp);
        if (tp >= LF_SPIN_STOP_MS) { lf->phase = SPIN_SEEK; lf->tState = now; }
        break;
    case SPIN_SEEK: {
        int32_t sp = LF_SPIN_SPEED;
        if (tp < LF_SPIN_RAMP_MS)
            sp = LF_SPIN_SPEED / 2 + ((LF_SPIN_SPEED - LF_SPIN_SPEED / 2) * (int32_t)tp) / LF_SPIN_RAMP_MS;
        spin_drive(lf, sp);
        /* the new line must ARRIVE on the turn-side sensors: whatever was under them when
           the spin began (e.g. the straight line after the car veered) must leave first */
        uint8_t entry = (lf->turnDir < 0) ? m->left : m->right;
        if ((bits & entry) == 0U) lf->entryClear = true;
        if (tp >= LF_TURN_MIN_MS && lf->entryClear && (bits & entry) != 0U) {
            lf->phase = SPIN_ALIGN; lf->tState = now;
            RunLog_Add(now, LOG_ARMED, bits, 0, 0, 0);
        }
        break;
    }
    case SPIN_ALIGN:
        /* stop when the line reaches the target sensor, not just any middle sensor: a line
           still crossing the bar at an angle covers several sensors at once */
        spin_drive(lf, LF_SPIN_SLOW);
        if ((bits & m->target) != 0U) {
            lf->phase = SPIN_SETTLE; lf->tState = now;
            Motors_Brake(); lf->l = lf->r = 0;
            RunLog_Add(now, LOG_SPIN_DONE, bits, 0, 0, 0);
#if DEBUG_PRINT
            PRINTF("  spin done S="); PrintBits(bits); PRINTF("\r\n");
#endif
        }
        break;
    default: /* SPIN_SETTLE */
        stand_still(lf, tp);
        if (tp >= LF_SPIN_SETTLE_MS) start_run(lf, m, now, bits, n, pos);
        break;
    }
}

/* ---------------------------------------------------------------- main loop */

static void update_led(const lf_t *lf, uint32_t now, uint32_t *tLed)
{
    /* off idle, fast blink arming, on running/done, slow blink turning */
    uint32_t period = (lf->st == ST_ARMING) ? 80U : (lf->st == ST_SPIN) ? 300U
                    : (lf->st == ST_SWEEP) ? 600U : 0U;
    if (period) {
        if ((uint32_t)(now - *tLed) >= period) { *tLed = now; LedRed_Toggle(); }
    } else {
        LedRed_Set(lf->st == ST_RUN || lf->st == ST_JUNCTION || lf->st == ST_DONE);
    }
}

/* all black long enough = finish rectangle, in any moving state */
static bool finish_reached(lf_t *lf, uint8_t n, uint8_t count, uint32_t now)
{
    if (n != count) { lf->allBlack = false; return false; }
    if (!lf->allBlack) { lf->allBlack = true; lf->tAllBlack = now; }
    return (uint32_t)(now - lf->tAllBlack) >= LF_FINISH_MS;
}

static void idle_print(uint32_t now)
{
#if DEBUG_PRINT
    static uint8_t idleLast = 0xA5U;
    static uint32_t tIdle = 0;
    if ((uint32_t)(now - tIdle) < 300U) return;
    tIdle = now;
    uint8_t b = Sensors_ReadLine();
    if (b == idleLast) return;
    int32_t p = 0;
    idleLast = b;
    PRINTF("idle S="); PrintBits(b);
    if (line_position(b, &p)) PRINTF(" pos=%5d %s\r\n", (int)p, p < 0 ? "LEFT" : p > 0 ? "RIGHT" : "CENTRE");
    else PRINTF(" no line\r\n");
#else
    (void)now;
#endif
}

/* ---------------------------------------------------------------- sensor sweep
   SW3 while idle: record the raw sensor pins (every change) while a line is slid under
   the bar from the car's LEFT to its RIGHT, several times. SW3 (or SW2) again: save.
   tools/runlog.py works out the physical order and prints SENSOR_MAP. Motors stay off. */

static void start_sweep(lf_t *lf, uint32_t now)
{
    lf->st = ST_SWEEP;
    lf->lastBits = Sensors_ReadRaw();
    lf->tState = now;
    RunLog_Start(now, 0xFFU);
    RunLog_Add(now, LOG_RAW, lf->lastBits, 0, 0, 0);
#if DEBUG_PRINT
    PRINTF("SWEEP: slide a line under the bar from LEFT to RIGHT a few times, then SW3\r\n");
#endif
}

static void step_sweep(lf_t *lf, uint32_t now)
{
    uint8_t raw = Sensors_ReadRaw();
    /* on change, and once a second so the 16-bit time stamps can be unwrapped */
    if (raw != lf->lastBits || (uint32_t)(now - lf->tState) >= 1000U) {
        RunLog_Add(now, LOG_RAW, raw, 0, 0, 0);
        lf->lastBits = raw;
        lf->tState = now;
    }
}

static void end_sweep(lf_t *lf)
{
    lf->st = ST_IDLE;
    RunLog_Add(Millis(), LOG_STOP, Sensors_ReadRaw(), 0, 0, 0);
    save_log();
}

static void handle_button(lf_t *lf, uint32_t now)
{
    bool sw2 = Sw2_WasPressed(), sw3 = Sw3_WasPressed();
    if (lf->st == ST_SWEEP) { if (sw2 || sw3) end_sweep(lf); return; }
    if (sw3 && (lf->st == ST_IDLE || lf->st == ST_DONE)) { start_sweep(lf, now); return; }
    if (!sw2) return;
    if (lf->st == ST_IDLE || lf->st == ST_DONE) { lf->st = ST_ARMING; lf->tState = now; }
    else halt(lf, ST_IDLE, LOG_STOP, "STOP (button)");
}

void LineFollow_Run(void)
{
    static lf_t lf;                 /* zero-initialised */
    const lf_masks_t m = make_masks();
    uint32_t tLoop = 0, tPrint = 0, tLed = 0;
    lf.st = ST_IDLE;

    Motors_Stop();
#if DEBUG_PRINT
    PRINTF("\r\n=== LINE FOLLOW (left priority, 90-degree turns) ===\r\nPress SW2 to start / stop.\r\n");
    PRINTF("Sensors used: "); PrintBits(m.valid);
    PRINTF("  (gap %s, centre %d)\r\n", m.hasGap ? "yes" : "no", (int)m.gapCenter);
    PRINTF("Check: tape under the car's LEFT side must give a NEGATIVE pos.\r\n");
#else
    (void)tPrint;
#endif

    while (1) {
        uint32_t now = Millis();
        handle_button(&lf, now);
        update_led(&lf, now, &tLed);

        if (lf.st == ST_ARMING && (uint32_t)(now - lf.tState) >= LF_START_DELAY_MS) {
            start_run(&lf, &m, now, 0U, 0U, 0);
            lf.allBlack = false;
            lf.inGap = false;
            RunLog_Start(now, m.valid);
            RunLog_Add(now, LOG_GO, Sensors_ReadLine(), LF_TARGET_POS, 0, 0);
#if DEBUG_PRINT
            PRINTF("GO\r\n");
#endif
        }

        if ((uint32_t)(now - tLoop) < LF_LOOP_MS) continue;
        tLoop = now;

        if (lf.st == ST_SWEEP) { step_sweep(&lf, now); continue; }
        if (lf.st == ST_IDLE || lf.st == ST_ARMING || lf.st == ST_DONE) {
            if (lf.st == ST_IDLE) idle_print(now);
            continue;
        }

        /* no filtering: during a spin the line is under a sensor for only 1-2 readings */
        uint8_t bits = Sensors_ReadLine();
        int32_t pos = 0;
        uint8_t n = line_position(bits, &pos);

        if (finish_reached(&lf, n, m.count, now)) { halt(&lf, ST_DONE, LOG_FINISH, "FINISH"); continue; }

        if (lf.st == ST_RUN && junction_seen(&lf, &m, bits, n, now)) start_junction(&lf, now, bits);

        if (lf.st == ST_JUNCTION)  step_junction(&lf, &m, bits, n, pos, now);
        else if (lf.st == ST_SPIN) step_spin(&lf, &m, bits, n, pos, now);
        else                       step_run(&lf, &m, bits, n, pos, now);
        if (is_running(lf.st)) RunLog_Sample(now, bits, n > 0U, pos, lf.l, lf.r);

#if DEBUG_PRINT
        if (lf.st == ST_RUN && (uint32_t)(now - tPrint) >= LF_TELEMETRY_MS) {
            tPrint = now;
            PRINTF("S="); PrintBits(bits);
            PRINTF(" pos=%5d L=%4d R=%4d\r\n", (int)pos, lf.l, lf.r);
        }
#endif
    }
}
