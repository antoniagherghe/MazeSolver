/* PID line follower with left-priority junctions, for 8 digital sensors. Two runs:
 *
 *  - EXPLORER (SW2): slow and steady, left priority, learns the course (every junction,
 *    corner, dead end and the driving time between them) and stores it, plus the shortest
 *    route (dead ends removed), in flash.
 *  - SPEEDSTER (SW3 short press), AGGRESSIVE (hold SW3 1 s) and AGGRESSIVER (hold SW3 2 s): drive
 *    that route with the speeds of their profile (s_prof): sprint the straights by distance and slow
 *    to the profile's approach speed before each known event, take the route's turn at each junction as a
 *    quick spin in place (short brake, no long stop or settle), drives straight through known straight junctions. If what
 *    it finds does not match the route it continues with the explorer's rules (route.c).
 *  - Either button stops a run. LED blinks fast during the start delay.
 *  - Line position: average of active sensors, -3500 (left) .. +3500 (right).
 *    The PID holds the line at LF_TARGET_POS: under the working sensors 4-5, not next to
 *    the ignored sensors 2-3, so a centred (wide) line always gives a clean reading.
 *  - PID steering: P + I (clamped, reset when the line is lost) + D. Slower in curves.
 *    When a branch shows on an outer sensor next to the line, the PID steers on the centre
 *    sensors only, so a junction does not yank the car sideways.
 *    After every stop the speed ramps up from LF_MIN_SPEED (soft start).
 *  - Junction: a branch on sensors 0-1 (left) or 7 (right) while the centre still sees the
 *    line and the line was centred just before (not in a sharp curve), or all sensors
 *    black. The car creeps forward LF_INCH_MS, still steered by the PID on the centre
 *    sensors, so the wheels end up over the junction, remembering the branches it saw,
 *    then takes: LEFT if there was one, else STRAIGHT if the line goes on, else RIGHT,
 *    else U-turn.
 *  - Every turn (junction, corner, U-turn, line lost at the edge) is the same move, with no
 *    fixed angle: stop, spin in place toward the chosen side until the line is under the
 *    middle of the bar, stop, then follow it forward with the PID. The spin first has to
 *    leave the line it is on (centre white for LF_TURN_LEAVE_MS) and slows down once the
 *    new line shows on the leading side of the bar.
 *  - Finish: all sensors black for LF_FINISH_MS while driving forward (following or
 *    creeping) -> stop, LED on. Not while spinning: a car lifted off the mat also reads
 *    all black.
 *  - Line lost while running: lost at the edge = abrupt curve, spin toward it.
 *    Lost near the centre (the line ended under the bar): spin LEFT until a line is found
 *    (right only if a right branch, and no left one, was seen just before). How long that
 *    took tells what it was: short = the line had only drifted, about 90 degrees = a
 *    corner the junction check missed, about 180 degrees = a dead end. The 90-degree time
 *    is learned from the junction left turns (LF_SPIN_90_MS until then).
 *  - Ignored sensors (SENSOR_IGNORE_RAW) leave a gap: if the line vanishes right after it was
 *    seen next to the gap it is assumed to be inside it, but only for LF_GAP_MS.
 *  - While idle (DEBUG_PRINT) the sensors and position are printed when they change.
 */
#include "line_follow.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"
#include "course.h"
#include "route.h"

typedef enum { ST_IDLE, ST_ARMING, ST_RUN, ST_JUNCTION, ST_TURN, ST_DONE } lf_state_t;

#define LEFT_EDGE   0x03U   /* positions 0-1 (line order, 0 = left) */
#define RIGHT_EDGE  0xC0U   /* positions 6-7 */
#define CENTER_ALL  0x3CU   /* positions 2-5 */

static int16_t clamp16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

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

/* centre of the ignored sensors and how far a sensor next to it can be (both in pos units) */
static bool gap_info(int32_t *center, int32_t *reach)
{
    uint8_t valid = Sensors_ValidMask();
    int32_t sum = 0, lo = 99, hi = -1;
    uint8_t n = 0;
    for (int32_t i = 0; i < 8; i++) {
        if ((valid & (1U << i)) == 0U) {
            sum += i * 1000 - 3500; n++;
            if (i < lo) lo = i;
            if (i > hi) hi = i;
        }
    }
    if (n == 0U || lo == 0 || hi == 7) return false;   /* no gap, or the gap is at an edge */
    *center = sum / n;
    *reach  = (hi - lo + 2) * 500 + 100;               /* half the gap plus one neighbour */
    return true;
}

static void stop_motors(void)
{
    Motors_Brake(); DelayMs(150); Motors_Stop();
}

/* brake for LF_SPIN_BRAKE_MS, then coast: a full, gentle stop */
static void brake_then_coast(uint32_t tp)
{
    if (tp < LF_SPIN_BRAKE_MS) Motors_Brake(); else Motors_Stop();
}

/* ---- PID on the line position error ---- */
typedef struct {
    float integ;
    int32_t hist[LF_D_WINDOW];      /* past errors: D over LF_D_WINDOW loops, smoother with digital sensors */
    uint8_t idx;
    bool fresh;                     /* first sample after (re)acquiring: no D kick */
} lf_pid_t;

static void pid_reset(lf_pid_t *p)
{
    p->integ = 0.0f;
    p->fresh = true;
}

/* steering correction in %: > 0 = line to the right, speed up the left wheel */
static float pid_step(lf_pid_t *p, int32_t err)
{
    if (p->fresh) {
        p->fresh = false;
        for (uint8_t i = 0; i < LF_D_WINDOW; i++) p->hist[i] = err;
    }
    int32_t oldErr = p->hist[p->idx];             /* error LF_D_WINDOW loops ago */
    p->hist[p->idx] = err;
    p->idx = (uint8_t)((p->idx + 1U) % LF_D_WINDOW);

    p->integ += (float)err * ((float)LF_LOOP_MS / 1000.0f);
    if (p->integ >  LF_I_LIMIT) p->integ =  LF_I_LIMIT;
    if (p->integ < -LF_I_LIMIT) p->integ = -LF_I_LIMIT;

    return LF_KP * (float)err / 1000.0f
         + LF_KI * p->integ / 1000.0f
         + LF_KD * (float)(err - oldErr) / (1000.0f * (float)LF_D_WINDOW);
}

/* spin in place: dir -1 = left, +1 = right. For the first LF_SPIN_KICK_MS after starting
   (or reversing) both wheels get a short LF_SPIN_KICK_SPEED nudge to break static friction,
   then drop to sp. Without it the weak wheel (left wheel backward) stays put and the car
   pivots around it. */
static void spin_motors(int32_t dir, int32_t sp, uint32_t tSinceStart)
{
    if (tSinceStart < LF_SPIN_KICK_MS) sp = LF_SPIN_KICK_SPEED;
    /* spin left runs both wheels in their weak direction: same turning speed as right */
    if (dir < 0) sp = (int32_t)((float)sp * LF_SPIN_LEFT_GAIN + 0.5f);
    if (dir < 0) Motors_Set((int16_t)-sp, (int16_t)sp);
    else         Motors_Set((int16_t)sp, (int16_t)-sp);
}

/* sensor groups (line order), only the working sensors */
typedef struct {
    uint8_t leftEdge, rightEdge, centre;  /* 0-1, 6-7, 2-5 */
} lf_masks_t;

/* ---- turn: spin in place toward a side until the line is under the middle ---- */
typedef enum { SPIN_BUSY, SPIN_DONE, SPIN_TIMEOUT } spin_result_t;
/* why the car spins: decides what is recorded when the line is found */
typedef enum { SPIN_FOR_JUNCTION, SPIN_FOR_CURVE, SPIN_FOR_LOST } spin_reason_t;

typedef struct {
    int32_t dir;                    /* -1 left, +1 right */
    uint8_t phase;                  /* 0 stop, 1 spin, 2 settle */
    uint32_t tPhase;
    bool armed;                     /* left the line it started on: the next line counts */
    bool approach;                  /* new line seen on the leading side: slow down */
    uint32_t tClear;                /* centre white since (0 = sees the line) */
    uint32_t spinMs;                /* time spinning until the line was found */
    spin_reason_t reason;
    bool quick;                     /* route runs: short stop and settle, faster spin */
    uint32_t quickStopMs, quickSettleMs;
    int32_t quickSpin;
} lf_spin_t;

static void spin_start(lf_spin_t *s, int32_t dir, uint32_t now, spin_reason_t reason)
{
    s->reason = reason;
    s->spinMs = 0U;
    s->dir = (dir < 0) ? -1 : 1;
    s->phase = 0U;
    s->tPhase = now;
    s->armed = false;
    s->approach = false;
    s->tClear = 0U;
    s->quick = false;
}

/* speedster turn: the same spin in place (the pivot must be the middle of the axle, so the
   bar ends up on the new line; an arc around one wheel leaves it half a car width off), but
   only a short brake before and a short settle after, and a faster spin */
static void quick_spin_start(lf_spin_t *s, int32_t dir, uint32_t now, spin_reason_t reason,
                             uint32_t stopMs, int32_t spinSpeed, uint32_t settleMs)
{
    spin_start(s, dir, now, reason);
    s->quick = true;
    s->quickStopMs = stopMs;
    s->quickSpin = spinSpeed;
    s->quickSettleMs = settleMs;
}

/* the centre has seen white for LF_TURN_LEAVE_MS: the car left the line it was on, so the
   next line counts (a 2 ms noise blip does not) */
static void arm_step(lf_spin_t *s, bool centreSees, uint32_t now)
{
    if (s->armed) return;
    if (centreSees) { s->tClear = 0U; return; }
    if (s->tClear == 0U) s->tClear = now ? now : 1U;
    if ((uint32_t)(now - s->tClear) >= LF_TURN_LEAVE_MS) s->armed = true;
}

/* leading = sensors on the turn side (the new line comes in there first),
   centre = sensors that end the turn */
static spin_result_t spin_step(lf_spin_t *s, uint8_t bits, uint32_t now, const lf_masks_t *m)
{
    const uint8_t centre = m->centre;
    uint32_t tp = now - s->tPhase;
    if (s->phase == 0U) {                         /* stop: no forward momentum */
        if (s->quick) { if (tp < s->quickStopMs) Motors_Brake(); }
        else brake_then_coast(tp);
        if (tp >= (s->quick ? s->quickStopMs : LF_SPIN_STOP_MS)) { s->phase = 1U; s->tPhase = now; }
        return SPIN_BUSY;
    }
    if (s->phase == 2U) {                         /* stand still on the new line */
        if (s->quick) { if (tp < s->quickSettleMs) Motors_Brake(); }
        else brake_then_coast(tp);
        return (tp >= (s->quick ? s->quickSettleMs : LF_SPIN_SETTLE_MS)) ? SPIN_DONE : SPIN_BUSY;
    }

    bool centreSees = (bits & centre) != 0U;
    arm_step(s, centreSees, now);
    uint8_t leading = (s->dir < 0) ? m->leftEdge : m->rightEdge;
    if (s->armed && (bits & leading) != 0U) s->approach = true;

    spin_motors(s->dir, s->approach ? LF_SPIN_SLOW_SPEED : s->quick ? s->quickSpin : LF_SPIN_SPEED, tp);

    if (tp > LF_TURN_TIMEOUT_MS) return SPIN_TIMEOUT;
    if (s->armed && tp >= LF_TURN_MIN_MS && centreSees) {
        Motors_Brake();
        s->spinMs = tp;
        s->phase = 2U; s->tPhase = now;
    }
    return SPIN_BUSY;
}

/* ---- course memory (the explorer learns, the speedster drives the route) ---- */
/* LFM_SPEEDSTER = every run that drives the stored route; how fast is its profile */
typedef enum { LFM_EXPLORER, LFM_SPEEDSTER } lf_mode_t;

/* speeds of the route runs (Config.h LF_SPD_* / LF_AGR_* / LF_AGX_*) */
typedef struct {
    const char *name;
    float fast;             /* % sprint */
    float base;             /* % approach: every known event is met at this speed */
    float sprintFrac;       /* sprint until this part of the distance to the event */
    float brakeMsPerPct;    /* end of a sprint: brake pulse, ms per % over base (0 = coast) */
    uint32_t quickStopMs, quickSettleMs;
    int32_t quickSpin;      /* % spin in place */
} lf_prof_t;

static const lf_prof_t s_profiles[3] = {
    { "speedster",   LF_FAST_SPEED, LF_BASE_SPEED, LF_SPRINT_FRAC, 0.0f,
      LF_QUICK_STOP_MS, LF_QUICK_SETTLE_MS, LF_QUICK_SPIN_SPEED },
    { "aggressive",  LF_AGR_FAST_SPEED, LF_AGR_BASE_SPEED, LF_AGR_SPRINT_FRAC, LF_AGR_BRAKE_MS_PER_PCT,
      LF_AGR_QUICK_STOP_MS, LF_AGR_QUICK_SETTLE_MS, LF_AGR_QUICK_SPIN_SPEED },
    { "aggressiver", LF_AGX_FAST_SPEED, LF_AGX_BASE_SPEED, LF_AGX_SPRINT_FRAC, LF_AGX_BRAKE_MS_PER_PCT,
      LF_AGX_QUICK_STOP_MS, LF_AGX_QUICK_SETTLE_MS, LF_AGX_QUICK_SPIN_SPEED },
};
static const lf_prof_t *s_prof = &s_profiles[0];
static uint8_t s_level;         /* 0 speedster, 1 aggressive, 2 aggressiver */
static crs_plan_t s_rec;        /* what this run recorded (both runs record) */
static crs_plan_t s_plan;       /* route for the speedster (from flash or the last explorer run) */
static bool s_planValid;
static crs_plan_t s_raw;        /* the last recording as stored (for the map) */
static bool s_rawValid;

/* a debugger is connected (semihosting output can be read) */
static bool debugger_attached(void)
{
#ifdef LF_HOST_SIM
    return false;                                               /* PC simulation */
#else
    return ((*(volatile uint32_t *)0xE000EDF0UL) & 1U) != 0U;   /* DHCSR.C_DEBUGEN */
#endif
}

/* store this run's recording as the newest of the last 7 runs, with which run it was and
   how long it took. An explorer run that reached the finish also replaces the route. */
static bool save_run(lf_mode_t mode, uint32_t runMs, bool finished)
{
    uint32_t t = runMs / 10U;
    if (t > CRS_INFO_TIME_MASK) t = CRS_INFO_TIME_MASK;
    if (mode == LFM_SPEEDSTER) {
        if (t > CRS_INFO_ROUTE_TIME_MASK) t = CRS_INFO_ROUTE_TIME_MASK;
        t |= CRS_INFO_SPEEDSTER | ((uint32_t)s_level << CRS_INFO_LEVEL_SHIFT);
    }
    s_rec.info = (uint16_t)t;
    s_raw = s_rec;
    Course_Seal(&s_raw);
    s_rawValid = true;
    if (mode == LFM_EXPLORER && finished) {
        s_plan = s_rec;
        (void)Course_Simplify(&s_plan);
        s_plan.info = 0U;
        Course_Seal(&s_plan);
        s_planValid = true;                       /* usable now even if flash fails */
        return Course_Save(&s_raw, &s_plan);
    }
    return Course_Save(&s_raw, NULL);             /* NULL: keep the stored route */
}

/* the run ended before the finish (button, no line): keep what was recorded */
static void save_partial(lf_mode_t mode, uint32_t runMs, uint32_t segMs)
{
    (void)Course_Add(&s_rec, EV_STOP, 0U, 'S', segMs);
    (void)save_run(mode, runMs, false);
}

static uint8_t popcount3(uint8_t m) { return (uint8_t)(((m >> 0) & 1U) + ((m >> 1) & 1U) + ((m >> 2) & 1U)); }

/* ---- what a lost-line spin found, from how long it took ---- */
typedef enum { LOST_DRIFT, LOST_CORNER, LOST_DEAD } lost_kind_t;

static uint32_t s_t90 = LF_SPIN_90_MS;   /* learned: time to find a line 90 deg to the left */

/* a junction left turn took spinMs: a turn of at most ~90 degrees (the axle is on the
   junction). Smooth it into the estimate, within sane limits. */
static void learn_t90(uint32_t spinMs)
{
    if (spinMs < LF_SPIN_90_MIN_MS || spinMs > LF_SPIN_90_MAX_MS) return;
    s_t90 = (s_t90 + spinMs) / 2U;
}

/* spin after the line ended under the bar. The bar finds a corner line at < 90 degrees
   (the axle is behind the corner) and the line it came on at 180 degrees (a dead end).
   branchSeen: a branch on the spin side showed just before the line ended = corner. */
static lost_kind_t classify_lost(uint32_t spinMs, bool branchSeen)
{
    if (branchSeen) return LOST_CORNER;
    if ((float)spinMs < LF_LOST_DRIFT_FRAC * (float)s_t90) return LOST_DRIFT;
    if ((float)spinMs < LF_LOST_CORNER_FRAC * (float)s_t90) return LOST_CORNER;
    return LOST_DEAD;
}

/* the last recorded event gets the spin time of its turn */
static void note_spin(crs_plan_t *p, uint32_t spinMs)
{
    if (p->count == 0U) return;
    p->ev[p->count - 1U].spinMs = (uint16_t)((spinMs > 65535U) ? 65535U : spinMs);
}

/* A junction/corner turn whose spin found a line almost at once did not turn: the line
   straight ahead was hidden in the blind gap (sensors 2-3) and the spin caught it. Record
   what the car really did (straight on), or the try-2 route is wrong at that junction
   (mat, course 2026-12-19c, event 8: "left" in 80 ms). */
static void note_real_turn(crs_plan_t *p, uint32_t spinMs)
{
    if (p->count == 0U) return;
    crs_event_t *e = &p->ev[p->count - 1U];
    if ((e->type != EV_JUNC && e->type != EV_CORNER) || (e->turn != 'L' && e->turn != 'R')) return;
    if ((float)spinMs >= LF_LOST_DRIFT_FRAC * (float)s_t90) return;
    e->turn = 'S';
    e->exits |= EX_S;
#if DEBUG_PRINT
    PRINTF("  spin %u ms: recorded as STRAIGHT\r\n", (unsigned)spinMs);
#endif
}

#if DEBUG_PRINT
static void print_plan(const crs_plan_t *p)
{
    PRINTF("Plan: %u events (recorded %u, dead ends left %u)\r\n", p->count, p->rawCount, p->deadLeft);
    for (uint16_t i = 0; i < p->count; i++) {
        const crs_event_t *e = &p->ev[i];
        PRINTF("  %2u %s %c exits=%c%c%c after %u ms\r\n", i,
               e->type == EV_JUNC ? "JUNC  " : e->type == EV_CORNER ? "CORNER" : e->type == EV_DEAD ? "DEAD  " : "FINISH",
               e->turn, (e->exits & EX_L) ? 'L' : '-', (e->exits & EX_S) ? 'S' : '-', (e->exits & EX_R) ? 'R' : '-',
               e->segMs);
    }
}
#endif

/* SW3 was just pressed: how long is it held? LED blinks once at LF_HOLD_AGGRESSIVE_MS and twice
   at LF_HOLD_AGGRESSIVER_MS so the driver knows when to let go. 0 = speedster (short press),
   1 = aggressive, 2 = aggressiver. Blocks until released (the car is standing still). */
static void led_blinks(int n)
{
    for (int i = 0; i < n; i++) { LedRed_Set(true); DelayMs(120); LedRed_Set(false); DelayMs(120); }
}

static uint8_t sw3_hold_level(void)
{
    uint32_t t0 = Millis(), tUp = 0;
    uint8_t level = 0;
    while (1) {
        uint32_t now = Millis(), held = now - t0;
        if (level < 1U && held >= LF_HOLD_AGGRESSIVE_MS)  { level = 1U; led_blinks(1); }
        if (level < 2U && held >= LF_HOLD_AGGRESSIVER_MS) { level = 2U; led_blinks(2); }
        if (Sw3_IsPressed()) {
            tUp = 0U;
        } else {
            if (tUp == 0U) tUp = now ? now : 1U;
            else if ((uint32_t)(now - tUp) >= LF_HOLD_RELEASE_MS) return level;
        }
        if (held > 10000U) return level;                  /* stuck button */
    }
}

void LineFollow_Run(void)
{
    lf_state_t st = ST_IDLE;
    uint32_t tLoop = 0, tState = 0, tSeen = 0, tPrint = 0, tLed = 0;
    int32_t err = 0, lastPos = 0;
    int16_t l = 0, r = 0;
    lf_pid_t pid = { 0 };
    pid_reset(&pid);
    float posAvg = (float)LF_TARGET_POS;  /* smoothed line position (~20 ms), for junction checks */

    uint8_t validMask = Sensors_ValidMask();
    uint8_t validCount = 0;
    for (uint8_t i = 0; i < 8U; i++) if (validMask & (1U << i)) validCount++;
    const uint8_t leftEdge   = (uint8_t)(LEFT_EDGE & validMask);
    const uint8_t rightEdge  = (uint8_t)(RIGHT_EDGE & validMask);
    const uint8_t rightOuter = (uint8_t)((0x80U & validMask) ? 0x80U : (0x40U & validMask));
    uint32_t tLost = 0;             /* line missing since (0 = line seen) */
    const uint8_t centerAll  = (uint8_t)(CENTER_ALL & validMask);
    const lf_masks_t masks = { leftEdge, rightEdge, centerAll };
    int32_t gapCenter = 0, gapReach = 0;
    bool hasGap = gap_info(&gapCenter, &gapReach);

    /* junction / turn bookkeeping */
    uint8_t juncCount = 0;          /* consecutive samples that look like a junction */
    bool seenLeft = false, seenRight = false;
    bool candLeft = false, candRight = false;   /* branches seen while the junction is confirmed */
    uint32_t tLeftSeen = 0, tRightSeen = 0;     /* last time a branch showed on that side */
    uint32_t tLostAt = 0;           /* when the line was lost (lost-line spin) */
    bool lostBranch = false;        /* a branch on the spin side showed just before the loss */
    bool allBlack = false;
    uint32_t tAllBlack = 0;
    lf_spin_t spin = { 0 };
    const char *why = "";

    /* course memory */
    lf_mode_t mode = LFM_EXPLORER;
    route_t route;                  /* speedster: where it is on the route */
    Route_Start(&route, 0, LF_EXPLORER_SPEED - LF_SPEED_DEADBAND);
    uint32_t tRun = 0;              /* when the run started (GO) */
    uint32_t tSeg = 0;              /* start of the current segment (left the last event) */
    uint32_t blankUntil = 0;        /* speedster: ignore junctions until then (straight through) */
    uint32_t turnBlankUntil = 0;    /* no junction checks until then (just finished a turn) */
    uint32_t brakeUntil = 0;        /* route runs: brake pulse at the end of a sprint until then */
    bool sprintOver = false;        /* this segment's sprint has ended: no second one */
    uint16_t sprintIdx = 0xFFFFU;   /* route event the sprint flag belongs to */
    float baseCmd = (float)LF_MIN_SPEED;  /* smoothed base speed: soft start, speedster sprint */
    bool saveOk = false;
    char choice = 'S';

    Course_Load(&s_raw, &s_rawValid, &s_plan, &s_planValid);
    if (debugger_attached()) Course_Dump(&s_raw, s_rawValid, &s_plan, s_planValid);

    uint8_t idleLast = 0xA5U;
    uint32_t tIdle = 0;
    (void)idleLast; (void)tIdle; (void)why; (void)choice;   /* only used with DEBUG_PRINT */

    Motors_Stop();
#if DEBUG_PRINT
    PRINTF("\r\n=== LINE FOLLOW (left priority) ===\r\nSW2 = explorer (learns the course), SW3 = speedster (hold 1 s = aggressive, 2 s = aggressiver), either one stops.\r\n");
    PRINTF("Stored plan in flash: %s\r\n", s_planValid ? "yes" : "no");
    if (s_planValid) print_plan(&s_plan);
    PRINTF("Sensors used: "); PrintBits(validMask);
    PRINTF("  (gap %s, centre %d)\r\n", hasGap ? "yes" : "no", (int)gapCenter);
    PRINTF("Check: tape under the car's LEFT side must give a NEGATIVE pos.\r\n");
#endif

    if (s_planValid) {
        for (int i = 0; i < 3; i++) { LedRed_Set(true); DelayMs(150); LedRed_Set(false); DelayMs(150); }
    }

    while (1) {
        uint32_t now = Millis();
        bool b2 = Sw2_WasPressed();
        bool b3 = Sw3_WasPressed();

        if (b2 || b3) {
            if (st == ST_IDLE || st == ST_DONE) {
                if (b2) {                       /* explorer: learn */
                    mode = LFM_EXPLORER;
                    Course_Reset(&s_rec);
                    st = ST_ARMING; tState = now;
                } else if (s_planValid) {       /* route run: how long SW3 is held picks the speed */
                    s_level = sw3_hold_level();
                    s_prof = &s_profiles[s_level];
                    now = Millis();
                    mode = LFM_SPEEDSTER;
                    Course_Reset(&s_rec);
                    Route_Start(&route, &s_plan, LF_EXPLORER_SPEED - LF_SPEED_DEADBAND);
                    st = ST_ARMING; tState = now;
                } else {                        /* no plan: rapid blink, stay idle */
                    for (int i = 0; i < 10; i++) { LedRed_Toggle(); DelayMs(50); }
                    LedRed_Set(false);
#if DEBUG_PRINT
                    PRINTF("No course stored: run the explorer (SW2) first\r\n");
#endif
                }
            } else {
                bool wasRunning = (st != ST_ARMING);
                st = ST_IDLE; stop_motors();
                if (wasRunning) save_partial(mode, now - tRun, now - tSeg);
#if DEBUG_PRINT
                PRINTF("STOP (button)\r\n");
#endif
            }
        }

        /* LED: off idle, fast blink arming, on running, slow blink turning;
           after a run: slow blink = run saved, fast blink = saving failed */
        uint32_t ledPeriod = (st == ST_ARMING) ? 80U : (st == ST_TURN) ? 300U : 0U;
        if (st == ST_DONE) ledPeriod = saveOk ? 500U : 100U;
        if (ledPeriod) {
            if ((uint32_t)(now - tLed) >= ledPeriod) { tLed = now; LedRed_Toggle(); }
        } else {
            LedRed_Set(st == ST_RUN || st == ST_JUNCTION || st == ST_DONE);
        }

        if (st == ST_ARMING && (uint32_t)(now - tState) >= LF_START_DELAY_MS) {
            st = ST_RUN; tSeen = now; lastPos = 0; pid_reset(&pid);
            juncCount = 0; allBlack = false; posAvg = (float)LF_TARGET_POS;
            tLeftSeen = 0U; tRightSeen = 0U;
            tSeg = now; tRun = now; blankUntil = 0; baseCmd = (float)LF_MIN_SPEED;
#if DEBUG_PRINT
            PRINTF("GO (%s)\r\n", mode == LFM_EXPLORER ? "explorer" : s_prof->name);
#endif
        }

        if ((uint32_t)(now - tLoop) < LF_LOOP_MS) continue;
        tLoop = now;

        if (st == ST_IDLE || st == ST_ARMING || st == ST_DONE) {
#if DEBUG_PRINT
            if (st == ST_IDLE && (uint32_t)(now - tIdle) >= 300U) {
                uint8_t b = Sensors_ReadLine();
                if (b != idleLast) {
                    int32_t p = 0;
                    idleLast = b;
                    PRINTF("idle S="); PrintBits(b);
                    if (line_position(b, &p)) PRINTF(" pos=%5d %s\r\n", (int)p, p < 0 ? "LEFT" : p > 0 ? "RIGHT" : "CENTRE");
                    else PRINTF(" no line\r\n");
                }
                tIdle = now;
            }
#endif
            continue;
        }

        uint8_t bits = Sensors_ReadLine();
        int32_t pos = 0;
        uint8_t n = line_position(bits, &pos);
        /* speedster: distance driven since the last event (the last loop's wheel command) */
        if (st == ST_RUN && mode == LFM_SPEEDSTER)
            Route_Drive(&route, 0.5f * (float)(l + r) - LF_SPEED_DEADBAND, LF_LOOP_MS);

        /* finish rectangle: all black long enough while driving forward. Not while spinning:
           a car lifted off the mat also reads all black, and must not save a false course */
        if (n == validCount && (st == ST_RUN || st == ST_JUNCTION)) {
            if (!allBlack) { allBlack = true; tAllBlack = now; }
            if ((uint32_t)(now - tAllBlack) >= LF_FINISH_MS && s_rec.count == 0U &&
                (uint32_t)(tAllBlack - tRun) < LF_FINISH_MIN_RUN_MS) {
                /* all black right after GO: no real course is that short. Sensors dark (shield
                   without battery power, IR LEDs off) or a car lifted off the mat: stop and
                   save nothing, so the stored route survives */
                st = ST_DONE; stop_motors();
#if DEBUG_PRINT
                PRINTF("ALL BLACK at start: sensors dark? nothing saved\r\n");
#endif
                continue;
            }
            if ((uint32_t)(now - tAllBlack) >= LF_FINISH_MS) {
                st = ST_DONE; stop_motors();
                (void)Course_Add(&s_rec, EV_FINISH, 0U, 'S', (uint32_t)(tAllBlack - tSeg));
                saveOk = save_run(mode, tAllBlack - tRun, true);
#if DEBUG_PRINT
                PRINTF("FINISH (%s, %u ms, %s)\r\n", mode == LFM_EXPLORER ? "explorer" : s_prof->name,
                       (unsigned)(tAllBlack - tRun), route.onRoute ? "on route" : "off route");
                PRINTF("Run %s to flash\r\n", saveOk ? "saved" : "NOT saved");
                if (mode == LFM_EXPLORER) print_plan(&s_plan);
#endif
                continue;
            }
        } else {
            allBlack = false;
        }

        if (st == ST_RUN) {
            /* ---- junction detection ---- */
            /* left: any of sensors 0-1 (a line held at 4-5 cannot drift there, the gap is in
               between); right: the outermost sensor 7, which a wide line drifting from 4-5
               onto 6 does not reach but a real branch always covers */
            bool jl = (leftEdge  != 0U) && ((bits & leftEdge) != 0U)  && ((bits & centerAll) != 0U);
            bool jr = (rightOuter != 0U) && ((bits & rightOuter) != 0U) && ((bits & centerAll) != 0U);
            float offC = posAvg - (float)LF_TARGET_POS;
            if (offC < 0.0f) offC = -offC;
            bool centred = offC <= (float)LF_JUNC_MAX_OFF;
            if ((int32_t)(now - blankUntil) < 0) { jl = false; jr = false; }
            /* right after a turn the bar crosses the line at an angle and can see black on
               many sensors: no junction checks until LF_TURN_BLANK_MS after a turn, and an
               all-black reading only counts when the line was centred before it */
            bool afterTurn = (int32_t)(now - turnBlankUntil) < 0;
            /* a branch pattern (outer sensor + centre), for the lost-line spin */
            if ((bits & leftEdge) != 0U && (bits & centerAll) != 0U)   tLeftSeen = now ? now : 1U;
            if ((bits & rightOuter) != 0U && (bits & centerAll) != 0U) tRightSeen = now ? now : 1U;
            bool allB = (n == validCount && (int32_t)(now - blankUntil) >= 0);
            if (!afterTurn && centred && (jl || jr || allB)) {
                /* remember every branch seen while confirming: a skewed junction can show
                   its left branch first and have it gone before the creep starts */
                if (juncCount == 0U) { candLeft = false; candRight = false; }
                if (jl || allB) candLeft = true;
                if (jr || allB) candRight = true;
                juncCount++;
            } else {
                juncCount = 0;
            }
            /* speedster on route: a junction before it has driven LF_ROUTE_EVENT_FRAC of the
               explorer's distance to the next event is not that event (a wobble, the bar
               crossing a line at an angle): ignore it and keep following the line */
            if (juncCount >= LF_JUNC_CONFIRM && mode == LFM_SPEEDSTER && route.onRoute &&
                Route_Progress(&route) < LF_ROUTE_EVENT_FRAC) {
                juncCount = 0;
                blankUntil = now + LF_STRAIGHT_BLANK_MS;
#if DEBUG_PRINT
                PRINTF("JUNCTION ignored (too early for the route)\r\n");
#endif
            }
            if (LF_SPEEDSTER_STRAIGHT_THROUGH && juncCount >= LF_JUNC_CONFIRM && mode == LFM_SPEEDSTER) {
                /* speedster: a junction the route says to drive straight through: no creep */
                uint8_t seen = (uint8_t)((candLeft ? EX_L : 0U) | (candRight ? EX_R : 0U));
                if (Route_StraightThrough(&route, seen)) {
                    (void)Course_Add(&s_rec, EV_JUNC, (uint8_t)(seen | EX_S), 'S', (uint32_t)(now - tSeg));
                    juncCount = 0;
                    blankUntil = now + LF_STRAIGHT_BLANK_MS;
                    tSeg = now;
#if DEBUG_PRINT
                    PRINTF("JUNCTION (route: straight through)\r\n");
#endif
                }
            }
            if (juncCount >= LF_JUNC_CONFIRM) {
                st = ST_JUNCTION; tState = now;
                seenLeft = candLeft; seenRight = candRight;
                juncCount = 0;
#if DEBUG_PRINT
                PRINTF("JUNCTION S="); PrintBits(bits); PRINTF("\r\n");
#endif
                /* fall through into ST_JUNCTION below on this sample */
            }
        }

        if (st == ST_JUNCTION) {
            /* creep forward so the wheels end up over the junction, note the branches.
               Steered by the PID on the centre sensors only (the branches would pull it). */
            if (bits & leftEdge)  seenLeft = true;
            if (bits & rightOuter) seenRight = true;
            {
                int32_t cpos = 0;
                float corr = 0.0f;
                if (line_position((uint8_t)(bits & centerAll), &cpos) != 0U)
                    corr = pid_step(&pid, cpos - LF_TARGET_POS);
                l = clamp16((int32_t)((float)LF_INCH_SPEED + corr), -LF_MAX_SPEED, LF_MAX_SPEED);
                r = clamp16((int32_t)((float)LF_INCH_SPEED - corr), -LF_MAX_SPEED, LF_MAX_SPEED);
                Motors_Set(l, r);
            }
            if ((uint32_t)(now - tState) >= LF_INCH_MS) {
                bool straight = (bits & centerAll) != 0U;
                uint8_t opt = (uint8_t)((seenLeft ? EX_L : 0U) | (straight ? EX_S : 0U) | (seenRight ? EX_R : 0U));
                uint8_t cnt = popcount3(opt);
                /* left priority (explorer, and the speedster once off route) */
                choice = seenLeft ? 'L' : straight ? 'S' : seenRight ? 'R' : 'B';
                route_match_t rm = (mode == LFM_SPEEDSTER && route.onRoute) ? Route_Junction(&route, opt, &choice) : ROUTE_OFF;
                bool onRoute = (rm == ROUTE_MATCH);
                if (rm == ROUTE_IGNORE) choice = 'S';    /* only the straight: not a junction */
                (void)Course_Add(&s_rec, (cnt >= 2U) ? EV_JUNC : (cnt == 1U) ? EV_CORNER : EV_DEAD,
                                 opt, choice, (uint32_t)(tState - tSeg));
                int32_t turnDir = (choice == 'L') ? -1 : (choice == 'R') ? 1 : (choice == 'S') ? 0 : LF_UTURN_DIR;
                why = (choice == 'L') ? "LEFT" : (choice == 'R') ? "RIGHT" : (choice == 'S') ? "STRAIGHT" : "UTURN";
#if DEBUG_PRINT
                PRINTF("  -> %s (L=%d R=%d straight=%d)%s\r\n", why, seenLeft, seenRight, straight,
                       onRoute ? " [route]" : "");
#endif
                if (turnDir == 0) {
                    st = ST_RUN; tSeen = now; pid_reset(&pid); posAvg = (float)LF_TARGET_POS;
                    tSeg = now;
                } else if (onRoute) {
                    st = ST_TURN; quick_spin_start(&spin, turnDir, now, SPIN_FOR_JUNCTION, s_prof->quickStopMs,
                                                   s_prof->quickSpin, s_prof->quickSettleMs);
                } else {
                    st = ST_TURN; spin_start(&spin, turnDir, now, SPIN_FOR_JUNCTION);
                }
            }
            continue;
        }

        if (st == ST_TURN) {
            /* every turn: stop, spin in place toward the side until the line is under the
               middle of the bar, stop, then follow it forward */
            l = r = 0;
            spin_result_t res = spin_step(&spin, bits, now, &masks);
            if (res == SPIN_TIMEOUT) {
                st = ST_IDLE; stop_motors();
                saveOk = false;
                save_partial(mode, now - tRun, now - tSeg);
#if DEBUG_PRINT
                PRINTF("STOP (spin found no line)\r\n");
#endif
                continue;
            }
            if (res == SPIN_DONE) {
                bool newSeg = true;
                if (spin.reason == SPIN_FOR_LOST) {
                    /* how far it had to spin tells what it was */
                    lost_kind_t k = classify_lost(spin.spinMs, lostBranch);
                    why = (k == LOST_DRIFT) ? "drift" : (k == LOST_CORNER) ? "CORNER" : "DEADEND";
                    if (k == LOST_DRIFT) {
                        newSeg = false;                 /* same segment, nothing to record */
                    } else {
                        char t = (k == LOST_DEAD) ? 'B' : (spin.dir < 0) ? 'L' : 'R';
                        (void)Course_Add(&s_rec, (k == LOST_DEAD) ? EV_DEAD : EV_CORNER, 0U, t,
                                         (uint32_t)(tLostAt - tSeg));
                        note_spin(&s_rec, spin.spinMs);
                        if (mode == LFM_SPEEDSTER) {
                            if (k == LOST_DEAD) Route_Off(&route);   /* the route has no dead end */
                            else Route_Corner(&route, t, true);
                        }
                    }
                } else {
                    note_spin(&s_rec, spin.spinMs);
                    if (!spin.quick) {
                        if (spin.reason == SPIN_FOR_JUNCTION) note_real_turn(&s_rec, spin.spinMs);
                        if (spin.reason == SPIN_FOR_JUNCTION && choice == 'L') learn_t90(spin.spinMs);
                    }
                }
                st = ST_RUN; tSeen = now; pid_reset(&pid); juncCount = 0;
                if (newSeg) tSeg = now;
                baseCmd = (float)LF_MIN_SPEED;
                turnBlankUntil = now + LF_TURN_BLANK_MS;
                if (n > 0U) { lastPos = pos; posAvg = (float)pos; } else { lastPos = LF_TARGET_POS; posAvg = (float)LF_TARGET_POS; }
#if DEBUG_PRINT
                PRINTF("  turn done S="); PrintBits(bits);
                PRINTF(" spin %u ms%s%s (t90 %u)\r\n", (unsigned)spin.spinMs,
                       spin.reason == SPIN_FOR_LOST ? " -> " : "", spin.reason == SPIN_FOR_LOST ? why : "",
                       (unsigned)s_t90);
#endif
            }
            continue;
        }

        /* ---- ST_RUN: PID ---- */
        /* line inside the gap of ignored sensors: it was just next to it */
        bool inGap = false;
        if (n == 0U && hasGap && (uint32_t)(now - tSeen) < LF_GAP_MS) {
            int32_t d = lastPos - gapCenter;
            if (d < 0) d = -d;
            if (d <= gapReach) { pos = gapCenter; inGap = true; }
        }

        if (n > 0U || inGap) tLost = 0U;

        if ((n > 0U && n < validCount) || inGap) {
            /* a branch next to the line (outer sensor + centre): smoothed position, PID and
               the remembered position use the centre sensors only, so the branch does not
               pull the car sideways. (The average of branch + line lands in the blind gap:
               if the line then ended, the car would think it hid there and swerve left.) */
            bool branch = !inGap && ((bits & (leftEdge | rightOuter)) != 0U) && ((bits & centerAll) != 0U);
            {
                bool edgeAndCentre = ((bits & (leftEdge | rightEdge)) != 0U) && ((bits & centerAll) != 0U);
                if (!edgeAndCentre) posAvg += ((float)pos - posAvg) * 0.1f;
            }
            int32_t steerPos = pos;
            if (branch) (void)line_position((uint8_t)(bits & centerAll), &steerPos);
            if (!inGap) { tSeen = now; lastPos = steerPos; }
            err = steerPos - LF_TARGET_POS;      /* aim at the working sensor pair, not the gap */
            float corr = pid_step(&pid, err);

            /* speedster on route: sprint the first part of each known segment, then back to
               explorer speed before the next event; ramped so the car does not jerk.
               The explorer drove the segment in expectMs at LF_BASE_SPEED: at the sprint
               speed the same distance takes about BASE / FAST as long. */
            /* route runs on route: their profile's approach speed; else the explorer's */
            bool onR = (mode == LFM_SPEEDSTER) && route.onRoute;
            float baseSpd = onR ? s_prof->base : (float)LF_BASE_SPEED;
            float baseTarget = baseSpd;
            float expDist = Route_ExpectedDist(&route);
            if (route.idx != sprintIdx) { sprintIdx = route.idx; sprintOver = false; }
            if (onR && expDist > 0.0f && !sprintOver) {
                /* sprint while, after slowing down from the current speed, it would still be
                   short of sprintFrac of the explorer's distance to the next event */
                float over = baseCmd - baseSpd;
                float brakeDist = 0.0f;
                if (over > 0.0f) {
                    brakeDist = (s_prof->brakeMsPerPct > 0.0f)
                        ? over * s_prof->brakeMsPerPct * 0.5f * (baseCmd - LF_SPEED_DEADBAND)   /* brake pulse */
                        : (over / LF_DECEL) * (float)LF_LOOP_MS * 0.5f * (baseCmd + baseSpd);
                }
                if (route.segDist + brakeDist < s_prof->sprintFrac * expDist) baseTarget = s_prof->fast;
                else if (baseCmd > baseSpd) sprintOver = true;    /* slowing down: stay slow */
            }
            if (baseCmd < baseTarget) {
                /* the explorer starts softly after every stop; route runs ramp fast */
                baseCmd += (mode == LFM_SPEEDSTER || baseCmd >= baseSpd) ? LF_SPRINT_ACCEL : LF_ACCEL;
                if (baseCmd > baseTarget) baseCmd = baseTarget;
            }
            if (baseCmd > baseTarget) {
                float over = baseCmd - baseTarget;
                if (onR && s_prof->brakeMsPerPct > 0.0f && over >= LF_BRAKE_MIN_OVER) {
                    /* coasting (PWM off = coast on this H-bridge) would carry the car into the
                       turn: brake actively, then go on at the approach speed */
                    brakeUntil = now + (uint32_t)(over * s_prof->brakeMsPerPct);
                    if ((uint32_t)(brakeUntil - now) > LF_BRAKE_MAX_MS) brakeUntil = now + LF_BRAKE_MAX_MS;
                    baseCmd = baseTarget;
                } else {
                    baseCmd -= LF_DECEL; if (baseCmd < baseTarget) baseCmd = baseTarget;
                }
            }

            int32_t aerr = (err < 0) ? -err : err;
            int32_t base = (int32_t)baseCmd - (LF_CURVE_SLOW * aerr) / 3500;
            if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;

            /* line to the right (err > 0) -> speed up left wheel. A sprint keeps the same
               steering room above its base speed as the explorer has (explorer unchanged) */
            int32_t maxW = LF_MAX_SPEED;
            if (baseCmd > (float)LF_BASE_SPEED) maxW += (int32_t)(baseCmd - (float)LF_BASE_SPEED);
            if ((int32_t)(now - brakeUntil) < 0) {
                Motors_Brake(); l = r = 0;          /* end of a sprint: brake pulse */
                continue;
            }
            l = clamp16((int32_t)((float)base + corr), -maxW, maxW);
            r = clamp16((int32_t)((float)base - corr), -maxW, maxW);
            Motors_Set(l, r);
        } else if (n == validCount) {
            /* all black but not yet a junction/finish: keep going straight, slowly */
            l = r = (int16_t)baseCmd;
            Motors_Set(l, r);
        } else if (tLost == 0U || (uint32_t)(now - tLost) < LF_LOST_CONFIRM_MS) {
            /* line missing for a moment (noise, a seam, a wobble): keep driving as before
               until it is gone for LF_LOST_CONFIRM_MS */
            if (tLost == 0U) tLost = now ? now : 1U;
            Motors_Set(l, r);
        } else {
            uint32_t lostSince = tLost;
            tLost = 0U;
            pid_reset(&pid);
            if (lastPos >= LF_CORNER_POS || lastPos <= -LF_CORNER_POS) {
                /* lost at the edge = abrupt curve: spin toward it until it is centred */
                int32_t dir = (lastPos < 0) ? -1 : 1;
                why = "CURVE";
                st = ST_TURN;
                if (mode == LFM_SPEEDSTER && route.onRoute)
                    quick_spin_start(&spin, dir, now, SPIN_FOR_CURVE, s_prof->quickStopMs, s_prof->quickSpin,
                                     s_prof->quickSettleMs);
                else spin_start(&spin, dir, now, SPIN_FOR_CURVE);
                (void)Course_Add(&s_rec, EV_CORNER, 0U, (dir < 0) ? 'L' : 'R', (uint32_t)(now - tSeg));
                if (mode == LFM_SPEEDSTER) Route_Corner(&route, (dir < 0) ? 'L' : 'R', false);
            } else {
                /* the line ended under the bar: a dead end, or a corner the junction check
                   missed. Spin LEFT until a line is found (only one way, no looking back and
                   forth); right only if a right branch, and no left one, showed just before */
                bool leftRecent  = tLeftSeen  != 0U && (uint32_t)(now - tLeftSeen)  < LF_EDGE_MEMORY_MS;
                bool rightRecent = tRightSeen != 0U && (uint32_t)(now - tRightSeen) < LF_EDGE_MEMORY_MS;
                int32_t dir = (rightRecent && !leftRecent) ? 1 : -1;
                lostBranch = (dir < 0) ? leftRecent : rightRecent;
                tLostAt = lostSince;
                /* speedster on route with a corner due (not a wobble early in the segment):
                   quick spin toward the route's corner */
                char rc = (mode == LFM_SPEEDSTER) ? Route_NextCorner(&route) : 0;
                if (rc != 0 && Route_Progress(&route) >= LF_ROUTE_EVENT_FRAC) {
                    (void)Course_Add(&s_rec, EV_CORNER, 0U, rc, (uint32_t)(lostSince - tSeg));
                    Route_Corner(&route, rc, true);
                    why = (rc == 'L') ? "ROUTE CORNER LEFT" : "ROUTE CORNER RIGHT";
                    st = ST_TURN; quick_spin_start(&spin, (rc == 'L') ? -1 : 1, now, SPIN_FOR_CURVE,
                                                   s_prof->quickStopMs, s_prof->quickSpin, s_prof->quickSettleMs);
                } else {
                    why = (dir < 0) ? "SPIN LEFT" : "SPIN RIGHT";
                    st = ST_TURN; spin_start(&spin, dir, now, SPIN_FOR_LOST);
                }
            }
#if DEBUG_PRINT
            PRINTF("LOST lastPos=%d -> %s\r\n", (int)lastPos, why);
#endif
            continue;
        }

#if DEBUG_PRINT
        if ((uint32_t)(now - tPrint) >= LF_TELEMETRY_MS) {
            tPrint = now;
            PRINTF("S="); PrintBits(bits);
            PRINTF(" pos=%5d L=%4d R=%4d %s\r\n", (int)pos, l, r, inGap ? "GAP" : "");
        }
#else
        (void)tPrint;
#endif
    }
}
