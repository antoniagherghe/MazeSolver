/* Maze solver: left-hand rule exploration (try 1) + fast shortest-path run (try 2).
 *
 *  SW2 = TRY 1, EXPLORE. Slow line following. At every junction the car creeps forward
 *        until the wheels are over it, notes the exits, and takes the left-hand rule:
 *        LEFT if there is one, else STRAIGHT, else RIGHT, else BACK (U-turn).
 *        Every event is written down with the distance driven since the previous one
 *        (no encoders: time at the constant try-1 speed): L S R at junctions, B at dead
 *        ends, l r at plain corners, F at the finish. At the finish the dead ends are
 *        removed (LBL=S, LBR=B, SBL=R, ... see path.h) and the route is saved to flash.
 *  SW3 = TRY 2, SHORTEST PATH, FAST. At every junction the car takes the next letter of
 *        the route. On each straight it knows the length: it sprints (LF_FAST_SPEED) the
 *        first part, brakes back to the try-1 speed well before the end, and handles the
 *        junction / corner / finish exactly like try 1. Safety net: a junction pattern (or
 *        a lost line) while still fast = brake hard, back up slowly to it, handle it slowly.
 *        The speed model is corrected at every junction (where the car thought it was vs
 *        where the junction really was). Shorter standstills in the turns.
 *        If the route does not fit, it carries on with the left-hand rule, slowly.
 *        With no stored route, SW3 runs try 1.
 *  Either button while running = stop (nothing is saved).
 *
 * LED: off = idle (3 blinks at power-up = a path is stored), fast blink = starting,
 *      on = running, slow blink = turning, after try 1: slow blink = path saved,
 *      very fast blink = save failed; after try 2: steady on.
 *
 * Sensors (the calibrated part, board_io.c + Config.h SENSOR_*): bit 0 = left-most,
 * sensors 2-3 are ignored (blind gap), the line is held under sensors 4-5 (pos 1000).
 * Left branch = any of sensors 0-1, right branch = sensor 7 (a wide line drifting
 * from 4-5 touches 6, a real branch always covers 7).
 *
 * Every turn is the same move: stop, spin in place toward the side until the line is
 * under sensors 4-5, stop, follow it forward. A line that ends under the bar (lost near
 * the middle) makes the car spin LEFT until it finds a line; the spin time tells what it
 * was: short = the line had only drifted, ~90 degrees = a corner the junction check
 * missed, ~180 degrees = a dead end (B).
 */
#include "maze_lhr.h"
#include "board_io.h"
#include "Config.h"
#include "path.h"
#include "fsl_debug_console.h"

typedef enum { ST_IDLE, ST_ARMING, ST_FOLLOW, ST_JUNCTION, ST_TURN, ST_EMERG, ST_DONE } st_t;
typedef enum { RUN_EXPLORE, RUN_REPLAY } run_t;

#define LEFT_EDGE   0x03U   /* positions 0-1 (line order, 0 = left) */
#define RIGHT_EDGE  0xC0U   /* positions 6-7 */
#define CENTER_ALL  0x3CU   /* positions 2-5 */

static int16_t clamp16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

/* ---------------- motor output: soft, no jolts ----------------
   A wheel that reverses direction drops to 0 at once and then, like any wheel speeding
   up, rises at most LF_SLEW_PCT_PER_MS. Slowing down is immediate. This removes the gear
   "crack" of instant reversals (spin start right after driving forward, the spin kick). */
static float s_outL, s_outR;
static uint32_t s_tOut;

static float slew(float cur, float want, float maxStep)
{
    if ((cur > 0.0f && want < 0.0f) || (cur < 0.0f && want > 0.0f)) cur = 0.0f;   /* reversal: via 0 */
    float a = (want < 0.0f) ? -want : want, c = (cur < 0.0f) ? -cur : cur;
    if (a <= c) return want;                                  /* slowing down: at once */
    float step = (a - c > maxStep) ? maxStep : (a - c);
    return (want < 0.0f) ? -(c + step) : (c + step);
}

static void drive(int16_t l, int16_t r)
{
    uint32_t now = Millis();
    uint32_t dt = now - s_tOut;
    if (dt > 20U) dt = 20U;
    if (dt == 0U) dt = 1U;
    s_tOut = now;
    float maxStep = LF_SLEW_PCT_PER_MS * (float)dt;
    s_outL = slew(s_outL, (float)l, maxStep);
    s_outR = slew(s_outR, (float)r, maxStep);
    Motors_Set((int16_t)s_outL, (int16_t)s_outR);
}
static void brake(void) { s_outL = s_outR = 0.0f; s_tOut = Millis(); Motors_Brake(); }
static void coast(void) { s_outL = s_outR = 0.0f; s_tOut = Millis(); Motors_Stop(); }

/* ---------------- wheel trim (the two motors are not equally fast) ----------------
   The steering the PID needs on a straight, centred line is the motor imbalance. It is
   learned slowly into a fixed offset (one at the try-1 speed, one at the sprint speed,
   interpolated in between) and added from the first moment after every turn, instead of
   the PID finding it again each time. Saved with the path. > 0 = more left wheel. */
static float s_trim[2];

static float trim_weight(float base)
{
    float w = (base - (float)LF_BASE_SPEED) / (float)(LF_FAST_SPEED - LF_BASE_SPEED);
    return (w < 0.0f) ? 0.0f : (w > 1.0f) ? 1.0f : w;
}
static float trim_for(float base) { float w = trim_weight(base); return (1.0f - w) * s_trim[0] + w * s_trim[1]; }
static void trim_learn(float base, float corr)
{
    float w = trim_weight(base);
    int b = (w > 0.5f) ? 1 : 0;
    s_trim[b] += LF_TRIM_RATE * corr;
    if (s_trim[b] >  LF_TRIM_MAX) s_trim[b] =  LF_TRIM_MAX;
    if (s_trim[b] < -LF_TRIM_MAX) s_trim[b] = -LF_TRIM_MAX;
}

/* returns the number of active sensors; *pos = -3500 (left) .. 3500 (right) */
static uint8_t line_position(uint8_t bits, int32_t *pos)
{
    int32_t sum = 0;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 8U; i++) {
        if (bits & (1U << i)) { sum += (int32_t)i * 1000 - 3500; n++; }
    }
    if (n) *pos = sum / n;
    return n;
}

/* centre of the ignored sensors and how far a sensor next to it can be (pos units) */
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
    if (n == 0U || lo == 0 || hi == 7) return false;
    *center = sum / n;
    *reach  = (hi - lo + 2) * 500 + 100;
    return true;
}

static void stop_motors(void) { brake(); DelayMs(150); coast(); }

/* ---------------- PID ---------------- */
typedef struct {
    float integ;
    int32_t hist[LF_D_WINDOW];
    uint8_t idx;
    bool fresh;
} pid_t_;

static void pid_reset(pid_t_ *p) { p->integ = 0.0f; p->fresh = true; }

/* steering in %: > 0 = line to the right, speed up the left wheel */
static float pid_step(pid_t_ *p, int32_t err)
{
    if (p->fresh) {
        p->fresh = false;
        for (uint8_t i = 0; i < LF_D_WINDOW; i++) p->hist[i] = err;
    }
    int32_t oldErr = p->hist[p->idx];
    p->hist[p->idx] = err;
    p->idx = (uint8_t)((p->idx + 1U) % LF_D_WINDOW);
    p->integ += (float)err * ((float)LF_LOOP_MS / 1000.0f);
    if (p->integ >  LF_I_LIMIT) p->integ =  LF_I_LIMIT;
    if (p->integ < -LF_I_LIMIT) p->integ = -LF_I_LIMIT;
    return LF_KP * (float)err / 1000.0f
         + LF_KI * p->integ / 1000.0f
         + LF_KD * (float)(err - oldErr) / (1000.0f * (float)LF_D_WINDOW);
}

/* ---------------- spin in place until the line is centred ---------------- */
typedef enum { SPIN_BUSY, SPIN_DONE, SPIN_TIMEOUT } spin_res_t;
typedef enum { WHY_JUNCTION, WHY_CURVE, WHY_LOST } spin_why_t;

typedef struct {
    int32_t dir;            /* -1 left, +1 right */
    uint8_t phase;          /* 0 stop, 3 back up (lost line), 4 stop again, 1 spin, 2 settle */
    uint32_t backMs;        /* lost line: back up at most this long first (0 = no) */
    uint32_t tPhase;
    bool armed;             /* left the line it started on */
    bool approach;          /* new line on the leading side: slow down */
    uint32_t tClear;
    uint32_t spinMs;        /* how long the spin took */
    spin_why_t why;
    uint32_t stopMs, settleMs;      /* standstill before / after the spin */
    int32_t spinSp, slowSp;         /* spin speed, and once the new line shows */
} spin_t;

static void spin_motors(int32_t dir, int32_t sp, uint32_t tSinceStart)
{
    if (tSinceStart < LF_SPIN_KICK_MS) sp = LF_SPIN_KICK_SPEED;
    if (dir < 0) sp = (int32_t)((float)sp * LF_SPIN_LEFT_GAIN + 0.5f);
    if (dir < 0) drive((int16_t)-sp, (int16_t)sp);
    else         drive((int16_t)sp, (int16_t)-sp);
}

static void spin_start(spin_t *s, int32_t dir, uint32_t now, spin_why_t why, bool quick)
{
    s->stopMs   = quick ? LF_R2_SPIN_STOP_MS   : LF_SPIN_STOP_MS;
    s->settleMs = quick ? LF_R2_SPIN_SETTLE_MS : LF_SPIN_SETTLE_MS;
    s->spinSp   = quick ? LF_R2_SPIN_SPEED      : LF_SPIN_SPEED;
    s->backMs   = 0U;
    s->slowSp   = quick ? LF_R2_SPIN_SLOW_SPEED : LF_SPIN_SLOW_SPEED;
    s->why = why;
    s->dir = (dir < 0) ? -1 : 1;
    s->phase = 0U;
    s->tPhase = now;
    s->armed = false;
    s->approach = false;
    s->tClear = 0U;
    s->spinMs = 0U;
}

static spin_res_t spin_step(spin_t *s, uint8_t bits, uint32_t now, uint8_t leftEdge,
                            uint8_t rightEdge, uint8_t centre)
{
    uint32_t tp = now - s->tPhase;
    if (s->phase == 0U) {                         /* full stop first */
        if (tp < LF_SPIN_BRAKE_MS) brake(); else coast();
        if (tp >= s->stopMs) { s->phase = (s->backMs > 0U) ? 3U : 1U; s->tPhase = now; }
        return SPIN_BUSY;
    }
    if (s->phase == 3U) {
        /* the line ended under the bar and the car drove on while confirming that: back up
           until the line tip is under the bar again, so the spin in place can reach the line
           even if the car arrived a little crooked */
        drive(-LF_BACKUP_SPEED, -LF_BACKUP_SPEED);
        if ((bits & centre) != 0U || tp >= s->backMs) { brake(); s->phase = 4U; s->tPhase = now; }
        return SPIN_BUSY;
    }
    if (s->phase == 4U) {
        if (tp < LF_SPIN_BRAKE_MS) brake(); else coast();
        if (tp >= LF_SPIN_BRAKE_MS + 40U) { s->phase = 1U; s->tPhase = now; }
        return SPIN_BUSY;
    }
    if (s->phase == 2U) {                         /* stand still on the new line */
        if (tp < LF_SPIN_BRAKE_MS) brake(); else coast();
        return (tp >= s->settleMs) ? SPIN_DONE : SPIN_BUSY;
    }
    bool centreSees = (bits & centre) != 0U;
    if (!s->armed) {                              /* must leave the old line first */
        if (centreSees) s->tClear = 0U;
        else {
            if (s->tClear == 0U) s->tClear = now ? now : 1U;
            if ((uint32_t)(now - s->tClear) >= LF_TURN_LEAVE_MS) s->armed = true;
        }
    }
    uint8_t leading = (s->dir < 0) ? leftEdge : rightEdge;
    if (s->armed && (bits & leading) != 0U) s->approach = true;
    spin_motors(s->dir, s->approach ? s->slowSp : s->spinSp, tp);
    if (tp > LF_TURN_TIMEOUT_MS) return SPIN_TIMEOUT;
    if (s->armed && tp >= LF_TURN_MIN_MS && centreSees) {
        brake();
        s->spinMs = tp;
        s->phase = 2U; s->tPhase = now;
    }
    return SPIN_BUSY;
}

/* ---------------- memory ---------------- */
static path_rec_t s_path;        /* stored route (try 2 uses opt[] / optDist[]) */
static bool s_pathOk;
static path_rec_t s_rec;         /* try 1 recording */

static uint32_t s_t90 = LF_SPIN_90_MS;   /* learned time of a 90-degree LEFT spin */

static void learn_t90(uint32_t ms)
{
    if (ms >= LF_SPIN_90_MIN_MS && ms <= LF_SPIN_90_MAX_MS) s_t90 = (s_t90 + ms) / 2U;
}

static bool debugger_attached(void)
{
#ifdef LF_HOST_SIM
    return true;
#else
    return ((*(volatile uint32_t *)0xE000EDF0UL) & 1U) != 0U;   /* DHCSR.C_DEBUGEN */
#endif
}

static bool has_exit(char c, bool l, bool s, bool r)
{
    return (c == 'L' && l) || (c == 'S' && s) || (c == 'R' && r);
}

/* ---------------- distance (no encoders) ----------------
   1 unit = 1 ms of driving at LF_BASE_SPEED. At or below that speed the car is assumed to
   move in proportion to the command (same model in both tries, so it cancels out). Above it
   (try-2 sprint) the extra part is counted separately and scaled by s_k, which is learned. */
typedef struct { float b, x; } dist_t;   /* b = units at <= base speed, x = extra (above) */
static float s_k = LF_FAST_K_INIT;
static bool s_kLearned;                  /* k measured (this run, or a saved earlier try 2) */

static void dist_add(dist_t *d, float cmd, uint32_t ms)
{
    if (cmd <= 0.0f) return;
    if (cmd <= (float)LF_BASE_SPEED) {
        d->b += cmd / (float)LF_BASE_SPEED * (float)ms;
    } else {
        d->b += (float)ms;
        d->x += (cmd - (float)LF_BASE_SPEED) / (float)LF_BASE_SPEED * (float)ms;
    }
}
static float dist_units(const dist_t *d) { return d->b + s_k * d->x; }

/* try 2 reached an event of the route that was measured in try 1 (target units): correct
   the model with where the car thought it was (only if a good part of it was fast) */
static void learn_k(const dist_t *d, float target)
{
    if (target <= 0.0f || d->x < 0.15f * target) return;
    float k = (target - d->b) / d->x;
    if (k < LF_FAST_K_MIN) k = LF_FAST_K_MIN;
    if (k > LF_FAST_K_MAX) k = LF_FAST_K_MAX;
    s_k = 0.5f * (s_k + k);
}

/* is the junction just seen (branches on the left / right, est units since the last event)
   the S junction at route index i? Same side as a branch try 1 saw there, and not far
   beyond where it should be. */
static bool s_like(const path_rec_t *p, uint16_t i, bool left, bool right, float est)
{
    uint8_t ex = p->optEx[i];
    bool side = (left && (ex & PATH_EX_L) != 0U) || (right && (ex & PATH_EX_R) != 0U);
    bool tooFar = est > LF_MISS_FRAC * (float)p->optDist[i] + (float)LF_MISS_UNITS;
    return side && !tooFar;
}

void MazeLhr_Run(void)
{
    st_t st = ST_IDLE;
    run_t run = RUN_EXPLORE;
    bool fallback = false;          /* try 2 lost track of the route: left-hand rule, slow */
    uint16_t planIdx = 0;
    bool saveOk = false;

    uint32_t tLoop = 0, tState = 0, tSeen = 0, tLed = 0, tRunStart = 0;
    int32_t lastPos = 0;
    int16_t l = 0, r = 0;
    pid_t_ pid = { 0 };
    pid_reset(&pid);
    float posAvg = (float)LF_TARGET_POS;
    float baseCmd = (float)LF_MIN_SPEED;
    float lastBase = 0.0f;          /* forward command of the last loop (for the distance) */

    const uint8_t validMask = Sensors_ValidMask();
    uint8_t validCount = 0;
    for (uint8_t i = 0; i < 8U; i++) if (validMask & (1U << i)) validCount++;
    const uint8_t leftEdge   = (uint8_t)(LEFT_EDGE & validMask);
    const uint8_t rightEdge  = (uint8_t)(RIGHT_EDGE & validMask);
    const uint8_t rightOuter = (uint8_t)((0x80U & validMask) ? 0x80U : (0x40U & validMask));
    const uint8_t centerAll  = (uint8_t)(CENTER_ALL & validMask);
    int32_t gapCenter = 0, gapReach = 0;
    const bool hasGap = gap_info(&gapCenter, &gapReach);

    uint8_t juncCount = 0;
    bool seenLeft = false, seenRight = false, candLeft = false, candRight = false;
    uint32_t tLeftSeen = 0, tRightSeen = 0, tLost = 0, tAllBlack = 0, turnBlankUntil = 0;
    bool allBlack = false, lostBranch = false;
    char choice = 'S';
    spin_t spin = { 0 };

    /* event bookkeeping */
    dist_t seg = { 0, 0 };          /* driven since the last event */
    dist_t evSnap = { 0, 0 };       /* at the moment the pending event was first seen */
    dist_t lostSnap = { 0, 0 }, blackSnap = { 0, 0 };
    char pendCorner = 0;            /* a turn that is a corner if the spin is not short */
    bool pendChoice = false;        /* the running turn is a junction choice (S fix) */

    /* try-2 speed */
    bool sprinting = false, sprintDone = false, emergSeg = false;
    uint32_t brakeUntil = 0, slowAt = 0;
    uint8_t emergCount = 0;
    uint8_t emPhase = 0;
    uint32_t emT = 0;
    uint8_t emPat = 0;
    uint8_t passCount = 0;          /* samples of the expected S junction */
    dist_t passSnap = { 0, 0 };
    bool passBlank = false;         /* just passed an S junction: ignore its patterns */
    bool passL = false, passR = false;
    float lostSpeed = 0.0f;         /* speed when the line went missing */
    uint8_t blackGap = 0;           /* samples since the last all-black one */
    float passBlankEnd = 0.0f;

    s_pathOk = Path_Load(&s_path);
    if (s_pathOk) {
        s_trim[0] = (float)s_path.trimBase / 100.0f; s_trim[1] = (float)s_path.trimFast / 100.0f;
        if (s_path.reserved >= (uint16_t)(LF_FAST_K_MIN * 100.0f) && s_path.reserved <= (uint16_t)(LF_FAST_K_MAX * 100.0f)) {
            s_k = (float)s_path.reserved / 100.0f; s_kLearned = true;   /* from an earlier try 2 */
        }
    }
    if (debugger_attached()) {
        PRINTF("\r\n=== MAZE: SW2 = try 1 (explore, left-hand rule), SW3 = try 2 (shortest path, fast) ===\r\n");
        if (s_pathOk) Path_Print(&s_path); else PRINTF("#PATH none\r\n");
    }
    coast();
    if (s_pathOk) {
        for (int i = 0; i < 3; i++) { LedRed_Set(true); DelayMs(150); LedRed_Set(false); DelayMs(150); }
    }

    while (1) {
        uint32_t now = Millis();
        bool b2 = Sw2_WasPressed();
        bool b3 = Sw3_WasPressed();

        /* ---- buttons ---- */
        if (b2 || b3) {
            if (st == ST_IDLE || st == ST_DONE) {
                run = (b3 && s_pathOk) ? RUN_REPLAY : RUN_EXPLORE;
                Path_Reset(&s_rec);
                planIdx = 0; fallback = false;
                st = ST_ARMING; tState = now;
#if DEBUG_PRINT
                PRINTF("%s\r\n", run == RUN_REPLAY ? "TRY 2: shortest path, fast" : "TRY 1: explore");
#endif
            } else {
                st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
                PRINTF("STOP (button), nothing saved\r\n");
#endif
            }
        }

        /* ---- LED ---- */
        uint32_t ledPeriod = (st == ST_ARMING) ? 80U : (st == ST_TURN || st == ST_EMERG) ? 300U : 0U;
        if (st == ST_DONE && run == RUN_EXPLORE) ledPeriod = saveOk ? 500U : 60U;
        if (ledPeriod) {
            if ((uint32_t)(now - tLed) >= ledPeriod) { tLed = now; LedRed_Toggle(); }
        } else {
            LedRed_Set(st == ST_FOLLOW || st == ST_JUNCTION || st == ST_DONE);
        }

        if (st == ST_ARMING && (uint32_t)(now - tState) >= LF_START_DELAY_MS) {
            st = ST_FOLLOW; tSeen = now; lastPos = LF_TARGET_POS; pid_reset(&pid);
            juncCount = 0; allBlack = false; posAvg = (float)LF_TARGET_POS;
            tLeftSeen = 0U; tRightSeen = 0U; tLost = 0U; turnBlankUntil = 0U;
            baseCmd = (float)LF_MIN_SPEED; tRunStart = now; lastBase = 0.0f;
            seg.b = seg.x = 0.0f;
            sprinting = false; sprintDone = false; emergSeg = false;
            brakeUntil = slowAt = now; emergCount = 0;
            passCount = 0; passBlank = false;
        }

        if ((uint32_t)(now - tLoop) < LF_LOOP_MS) continue;
        tLoop = now;
        if (st == ST_IDLE || st == ST_ARMING || st == ST_DONE) continue;

        if ((uint32_t)(now - tRunStart) > MZ_RUN_TIMEOUT_MS) {
            st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
            PRINTF("STOP (run timeout), nothing saved\r\n");
#endif
            continue;
        }

        uint8_t bits = Sensors_ReadLine();
        int32_t pos = 0;
        uint8_t n = line_position(bits, &pos);
        const bool replayPlan = (run == RUN_REPLAY && !fallback);

        /* distance driven in the last loop (forward driving only) */
        if (st == ST_FOLLOW || st == ST_JUNCTION) dist_add(&seg, lastBase, LF_LOOP_MS);
        lastBase = 0.0f;

        /* ---- finish: all black long enough while driving forward ---- */
        /* try 2 knows the route: all black only counts as the finish when that is next
           (a car that braked onto a crossing line also sees all black for a while) */
        bool finishNext = true;
        if (replayPlan) {
            uint16_t q = planIdx;
            while (q < s_path.optLen && Path_IsCorner(s_path.opt[q])) q++;
            finishNext = (q >= s_path.optLen) || s_path.opt[q] == 'F';
        }
        /* all black, ignoring single-sample glitches (a 2 ms blip must not restart the count) */
        if (n == validCount) blackGap = 0U; else if (blackGap < 255U) blackGap++;
        if ((n == validCount || (allBlack && blackGap <= 2U)) && (st == ST_FOLLOW || st == ST_JUNCTION) && finishNext) {
            if (!allBlack) { allBlack = true; tAllBlack = now; blackSnap = seg; }
            if ((uint32_t)(now - tAllBlack) >= LF_FINISH_MS) {
                dist_t at = (st == ST_JUNCTION) ? evSnap : blackSnap;
                st = ST_DONE; stop_motors();
                if (run == RUN_EXPLORE) {
                    (void)Path_Add(&s_rec, 'F', (uint32_t)at.b, 0U);
                    Path_Optimise(&s_rec);
                    s_rec.trimBase = (int16_t)(s_trim[0] * 100.0f);
                    s_rec.trimFast = (int16_t)(s_trim[1] * 100.0f);
                    s_rec.reserved = 0U;              /* speed model: learned in try 2 */
                    s_kLearned = false; s_k = LF_FAST_K_INIT;
                    Path_Seal(&s_rec);
                    s_path = s_rec;
                    s_pathOk = true;                  /* usable now even if flash fails */
                    saveOk = Path_Save(&s_path);
                } else {
                    /* keep the wheel trims learned in this run (the route stays the same) */
                    s_path.trimBase = (int16_t)(s_trim[0] * 100.0f);
                    s_path.trimFast = (int16_t)(s_trim[1] * 100.0f);
                    if (s_kLearned) s_path.reserved = (uint16_t)(s_k * 100.0f);   /* speed model */
                    Path_Seal(&s_path);
                    (void)Path_Save(&s_path);
                }
#if DEBUG_PRINT
                PRINTF("FINISH (%s)\r\n", run == RUN_EXPLORE ? (saveOk ? "path saved" : "path NOT saved") :
                       fallback ? "try 2, ended on the left-hand rule" : "try 2, route followed");
                if (run == RUN_EXPLORE) Path_Print(&s_path);
                PRINTF("wheel trim: %d/100 %% at %d %%, %d/100 %% at %d %%\r\n", (int)(s_trim[0] * 100.0f), LF_BASE_SPEED,
                       (int)(s_trim[1] * 100.0f), LF_FAST_SPEED);
#endif
                continue;
            }
        } else {
            allBlack = false;
        }

        /* ================= EMERGENCY: too fast at a junction ================= */
        if (st == ST_EMERG) {
            uint32_t tp = now - emT;
            bool pat = (n == validCount) ||
                       (((bits & (leftEdge | rightOuter)) != 0U) && ((bits & centerAll) != 0U));
            if (emPhase == 0U) {                      /* hard brake, then let it stand */
                if (tp < LF_EMERG_BRAKE_MS) brake(); else coast();
                /* (all black here may be the finish box or a crossing line it stopped on: the
                   normal finish check decides once it drives forward again) */
                if (tp >= LF_EMERG_BRAKE_MS + 100U) { emPhase = pat ? 2U : 1U; emT = now; emPat = 0; }
            } else if (emPhase == 1U) {               /* back up until the junction shows */
                drive(-LF_BACKUP_SPEED, -LF_BACKUP_SPEED);
                emPat = pat ? (uint8_t)(emPat + 1U) : 0U;
                if (emPat >= 2U || tp > LF_BACKUP_MAX_MS) { emPhase = 2U; emT = now; emPat = 0; }
            } else if (emPhase == 2U) {               /* ... and until the bar is behind it */
                drive(-LF_BACKUP_SPEED, -LF_BACKUP_SPEED);
                emPat = (!pat) ? (uint8_t)(emPat + 1U) : 0U;
                if (emPat >= 3U || tp > 400U) { emPhase = 3U; emT = now; }
            } else {                                  /* stop, then on slowly */
                if (tp < LF_SPIN_BRAKE_MS) brake(); else coast();
                if (tp >= LF_R2_SPIN_STOP_MS) {
                    st = ST_FOLLOW; tSeen = now; pid_reset(&pid); juncCount = 0; tLost = 0U;
                    baseCmd = (float)LF_MIN_SPEED; posAvg = (float)LF_TARGET_POS;
                    lastPos = (n > 0U) ? pos : LF_TARGET_POS;
                    turnBlankUntil = now;             /* junction checks on at once */
                    sprinting = false; sprintDone = true; slowAt = now;
                }
            }
            continue;
        }

        /* ================= FOLLOW: junction detection ================= */
        bool inGap = false;
        if (st == ST_FOLLOW && n == 0U && hasGap && (uint32_t)(now - tSeen) < LF_GAP_MS) {
            int32_t d = lastPos - gapCenter;
            if (d < 0) d = -d;
            if (d <= gapReach) { pos = gapCenter; inGap = true; }
        }
        const float approachSpd = replayPlan ? (float)LF_R2_APPROACH_SPEED : (float)LF_BASE_SPEED;
        const bool fast = (baseCmd > approachSpd + 1.0f) || (int32_t)(now - slowAt) < 0;

        if (st == ST_FOLLOW) {
            bool jl = (leftEdge != 0U) && ((bits & leftEdge) != 0U) && ((bits & centerAll) != 0U);
            bool jr = (rightOuter != 0U) && ((bits & rightOuter) != 0U) && ((bits & centerAll) != 0U);
            bool allB = (n == validCount);
            bool pattern = jl || jr || allB;
            bool afterTurn = (int32_t)(now - turnBlankUntil) < 0;

            /* try 2: just crossed an S junction -> its branches / crossing line still show */
            if (passBlank && dist_units(&seg) < passBlankEnd) pattern = false;
            else passBlank = false;

            const float creepOff = (float)LF_INCH_MS * (float)LF_INCH_SPEED / (float)LF_BASE_SPEED;
            /* try 2: an S junction of the route that should have come long ago was missed
               (driven over at speed without noticing it): skip it, keep counting from it */
            if (replayPlan && !pattern && planIdx < s_path.optLen && s_path.opt[planIdx] == 'S' &&
                dist_units(&seg) > LF_MISS_FRAC * (float)s_path.optDist[planIdx] + (float)LF_MISS_UNITS) {
                seg.b -= (float)s_path.optDist[planIdx] + creepOff;
                planIdx++; emergSeg = true;
#if DEBUG_PRINT
                PRINTF("route S junction missed (never seen): skipped\r\n");
#endif
            }

            /* try 2: the route says S here -> drive straight through, no stop, no creep.
               Only if it looks like that junction: a branch on a side where try 1 saw one */
            bool passed = false;
            if (replayPlan && pattern && !afterTurn && planIdx < s_path.optLen && s_path.opt[planIdx] == 'S' &&
                dist_units(&seg) >= LF_PASS_MIN_FRAC * (float)s_path.optDist[planIdx]) {
                if (passCount == 0U) { passSnap = seg; passL = false; passR = false; }
                passL = passL || jl || allB;
                passR = passR || jr || allB;
                passed = true;
                if (++passCount >= 2U) {
                    if (s_like(&s_path, planIdx, passL, passR, dist_units(&passSnap))) {
                        if (!emergSeg) { learn_k(&passSnap, (float)s_path.optDist[planIdx]); s_kLearned = true; }
                        planIdx++;
                        /* try 1 started the next straight after its creep: start behind by that much */
                        seg.b = -creepOff; seg.x = 0.0f;
                        passBlank = true; passBlankEnd = seg.b + (float)LF_PASS_BLANK_UNITS;
                        emergSeg = false; sprintDone = false;
                        passCount = 0; juncCount = 0; emergCount = 0;
#if DEBUG_PRINT
                        PRINTF("PASS straight through (k %d/100)\r\n", (int)(s_k * 100.0f));
#endif
                    } else {
                        /* not the S junction (wrong side / too far): it was missed earlier, this
                           is the next event of the route -> handle it like any junction */
                        seg.b -= (float)s_path.optDist[planIdx] + creepOff;
                        planIdx++; emergSeg = true; passCount = 0;
                        passed = false;
#if DEBUG_PRINT
                        PRINTF("route S junction missed (this one does not match): skipped\r\n");
#endif
                    }
                }
            } else {
                passCount = 0;
            }

            if (passed) {
                /* keep following (during the pass blank a lost line is still caught below) */
            } else if (fast) {
                /* safety net: something unexpected shows up while still fast -> brake, back up */
                if (pattern || (n == 0U && !inGap)) emergCount++; else emergCount = 0;
                if (emergCount >= LF_EMERG_CONFIRM) {
                    emergCount = 0;
                    st = ST_EMERG; emPhase = 0; emT = now;
                    emergSeg = true; sprinting = false; baseCmd = (float)LF_MIN_SPEED;
                    s_k *= 1.25f; if (s_k > LF_FAST_K_MAX) s_k = LF_FAST_K_MAX;   /* it was further than thought */
                    brake();
#if DEBUG_PRINT
                    PRINTF("EMERGENCY stop (S="); PrintBits(bits); PRINTF("), backing up, k -> %d/100\r\n", (int)(s_k * 100.0f));
#endif
                    continue;
                }
            } else {
                emergCount = 0;
                float offC = posAvg - (float)LF_TARGET_POS;
                if (offC < 0.0f) offC = -offC;
                bool centred = offC <= (float)LF_JUNC_MAX_OFF;
                if (jl) tLeftSeen = now ? now : 1U;
                if (jr) tRightSeen = now ? now : 1U;
                if (!afterTurn && centred && pattern) {
                    if (juncCount == 0U) { candLeft = false; candRight = false; evSnap = seg; }
                    if (jl || allB) candLeft = true;
                    if (jr || allB) candRight = true;
                    juncCount++;
                } else {
                    juncCount = 0;
                }
                if (juncCount >= LF_JUNC_CONFIRM) {
                    st = ST_JUNCTION; tState = now;
                    seenLeft = candLeft; seenRight = candRight;
                    juncCount = 0;
                    /* fall through into ST_JUNCTION on this sample */
                }
            }
        }

        /* ================= JUNCTION: creep over it, note the exits, decide ================= */
        if (st == ST_JUNCTION) {
            if (bits & leftEdge)   seenLeft = true;
            if (bits & rightOuter) seenRight = true;
            int32_t cpos = 0;
            float corr = 0.0f;
            if (line_position((uint8_t)(bits & centerAll), &cpos) != 0U) corr = pid_step(&pid, cpos - LF_TARGET_POS);
            /* try 2 creeps faster, for a time scaled to the same distance */
            const int32_t inchSp = (run == RUN_REPLAY) ? LF_R2_INCH_SPEED : LF_INCH_SPEED;
            const uint32_t inchMs = (uint32_t)((LF_INCH_MS * LF_INCH_SPEED) / inchSp);
            float ffi = trim_for((float)inchSp);
            l = clamp16((int32_t)((float)inchSp + ffi + corr + 0.5f), -LF_MAX_SPEED, LF_MAX_SPEED);
            r = clamp16((int32_t)((float)inchSp - ffi - corr + 0.5f), -LF_MAX_SPEED, LF_MAX_SPEED);
            drive(l, r);
            lastBase = (float)inchSp;

            if ((uint32_t)(now - tState) >= inchMs) {
                bool straight = (bits & centerAll) != 0U;
                uint8_t cnt = (uint8_t)(seenLeft + straight + seenRight);
                char lhr = seenLeft ? 'L' : straight ? 'S' : seenRight ? 'R' : 'B';
                const uint8_t exMask = (uint8_t)((seenLeft ? PATH_EX_L : 0U) | (straight ? PATH_EX_S : 0U) |
                                                 (seenRight ? PATH_EX_R : 0U));
                choice = lhr;
                pendChoice = false;
                pendCorner = 0;
                bool event = true;
                if (cnt >= 2U) {
                    pendChoice = true;
                    if (replayPlan) {
                        /* corners the car did not notice this time: skip them. An S junction of
                           the route that does not look like this one (no branch on the same
                           side, or it should have come much earlier) was missed at speed: skip
                           it too, or the car would go straight at the next turn */
                        while (planIdx < s_path.optLen) {
                            char c = s_path.opt[planIdx];
                            if (Path_IsCorner(c)) { planIdx++; continue; }
                            if (c != 'S' || s_like(&s_path, planIdx, seenLeft, seenRight, dist_units(&evSnap))) break;
#if DEBUG_PRINT
                            PRINTF("  route S junction %u missed earlier: skipped\r\n", (unsigned)planIdx);
#endif
                            planIdx++; emergSeg = true;
                        }
                        char want = (planIdx < s_path.optLen) ? s_path.opt[planIdx] : 0;
                        if (want == 'L' || want == 'S' || want == 'R') {
                            /* take the route's turn even if that branch was not seen this time
                               (arriving faster / a little crooked it can be missed; the spin
                               finds it). Falling back to the left-hand rule here used to send
                               the car straight on at a left turn. */
                            if (!has_exit(want, seenLeft, straight, seenRight)) {
#if DEBUG_PRINT
                                PRINTF("  route says %c, branch not seen: trusting the route\r\n", want);
#endif
                            }
                            choice = want;
                            if (!emergSeg) { learn_k(&evSnap, (float)s_path.optDist[planIdx]); s_kLearned = true; }
                            planIdx++;
                        } else if (want == 'F') {
                            choice = 'S';             /* the finish box is next: drive on into it */
                        } else {
                            fallback = true;          /* route used up / makes no sense: left-hand rule */
                        }
                    }
                    if (run == RUN_EXPLORE) (void)Path_Add(&s_rec, choice, (uint32_t)evSnap.b, exMask);
                } else if (cnt == 1U) {
                    if (choice == 'S') event = false;  /* only the straight: false alarm */
                    else pendCorner = (choice == 'L') ? 'l' : 'r';   /* decided after the spin */
                } else {
                    choice = 'B';                     /* dead end found while creeping */
                    if (run == RUN_EXPLORE) (void)Path_Add(&s_rec, 'B', (uint32_t)evSnap.b, 0U);
                    else if (replayPlan) fallback = true;
                }
#if DEBUG_PRINT
                PRINTF("JUNCTION L=%d S=%d R=%d -> %c%s (at %d units, k %d/100)\r\n", seenLeft, straight, seenRight, choice,
                       run == RUN_REPLAY ? (fallback ? " [left-hand rule]" : " [route]") : "",
                       (int)dist_units(&evSnap), (int)(s_k * 100.0f));
#endif
                if (choice == 'S') {
                    st = ST_FOLLOW; tSeen = now; pid_reset(&pid); posAvg = (float)LF_TARGET_POS;
                    turnBlankUntil = now + LF_TURN_BLANK_MS;
                    if (event) { seg.b = seg.x = 0.0f; sprintDone = false; emergSeg = false; }
                } else {
                    int32_t dir = (choice == 'L') ? -1 : (choice == 'R') ? 1 : LF_UTURN_DIR;
                    st = ST_TURN; spin_start(&spin, dir, now, WHY_JUNCTION, run == RUN_REPLAY);
                }
            }
            continue;
        }

        /* ================= TURN: spin until the line is under sensors 4-5 ================= */
        if (st == ST_TURN) {
            l = r = 0;
            spin_res_t res = spin_step(&spin, bits, now, leftEdge, rightEdge, centerAll);
            if (res == SPIN_TIMEOUT) {
                st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
                PRINTF("STOP (spin found no line), nothing saved\r\n");
#endif
                continue;
            }
            if (res == SPIN_DONE) {
                bool shortSpin = (float)spin.spinMs < LF_LOST_DRIFT_FRAC * (float)s_t90;
                bool newSeg = true;
                char corner = 0;                      /* a corner event to note */
                if (spin.why == WHY_LOST) {
                    /* the line ended under the bar: how far the spin went says what it was */
                    bool drift  = !lostBranch && shortSpin;
                    bool isCorner = lostBranch || (float)spin.spinMs < LF_LOST_CORNER_FRAC * (float)s_t90;
                    if (drift) {
                        newSeg = false;               /* the line was just next to the bar */
                    } else if (isCorner) {
                        corner = (spin.dir < 0) ? 'l' : 'r';
                    } else {                                     /* dead end */
                        if (run == RUN_EXPLORE) (void)Path_Add(&s_rec, 'B', (uint32_t)lostSnap.b, 0U);
                        else if (replayPlan) fallback = true;
                    }
#if DEBUG_PRINT
                    PRINTF("LOST LINE: spin %u ms (t90 %u) -> %s\r\n", (unsigned)spin.spinMs, (unsigned)s_t90,
                           drift ? "drift" : isCorner ? "corner" : "DEAD END (B)");
#endif
                    evSnap = lostSnap;
                } else if (pendCorner) {
                    /* corner at a creep, or a curve lost at the edge: a short spin = no turn */
                    if (shortSpin) newSeg = false; else corner = pendCorner;
                } else if (pendChoice) {
                    /* a junction turn that found a line at once did not really turn: the
                       straight line was hidden in the blind gap. Record what the car did. */
                    if (shortSpin && (choice == 'L' || choice == 'R')) {
                        if (run == RUN_EXPLORE && s_rec.rawLen > 0U) s_rec.raw[s_rec.rawLen - 1U] = 'S';
#if DEBUG_PRINT
                        PRINTF("  spin %u ms: really went STRAIGHT\r\n", (unsigned)spin.spinMs);
#endif
                    } else if (choice == 'L') {
                        learn_t90(spin.spinMs);
                    }
                }
                if (corner) {
                    if (run == RUN_EXPLORE) (void)Path_Add(&s_rec, corner, (uint32_t)evSnap.b, 0U);
                    else if (replayPlan && planIdx < s_path.optLen && Path_IsCorner(s_path.opt[planIdx])) {
                        if (!emergSeg) { learn_k(&evSnap, (float)s_path.optDist[planIdx]); s_kLearned = true; }
                        planIdx++;
                    }
                }
                pendCorner = 0; pendChoice = false;
                st = ST_FOLLOW; tSeen = now; pid_reset(&pid); juncCount = 0; tLost = 0U;
                baseCmd = (float)LF_MIN_SPEED;
                turnBlankUntil = now + LF_TURN_BLANK_MS;
                if (newSeg) { seg.b = seg.x = 0.0f; sprintDone = false; emergSeg = false; }
                sprinting = false;
                if (n > 0U) { lastPos = pos; posAvg = (float)pos; }
                else { lastPos = LF_TARGET_POS; posAvg = (float)LF_TARGET_POS; }
            }
            continue;
        }

        /* ================= FOLLOW: PID + speed ================= */
        if (n > 0U || inGap) tLost = 0U;

        if (((n > 0U && n < validCount) || inGap) && (int32_t)(now - brakeUntil) >= 0) {
            /* a branch next to the line: steer on the centre sensors only */
            bool branch = !inGap && ((bits & (leftEdge | rightOuter)) != 0U) && ((bits & centerAll) != 0U);
            bool edgeAndCentre = ((bits & (leftEdge | rightEdge)) != 0U) && ((bits & centerAll) != 0U);
            if (!edgeAndCentre) posAvg += ((float)pos - posAvg) * 0.1f;
            int32_t steerPos = pos;
            if (branch) (void)line_position((uint8_t)(bits & centerAll), &steerPos);
            if (!inGap) { tSeen = now; lastPos = steerPos; }
            int32_t err = steerPos - LF_TARGET_POS;
            int32_t aerr = (err < 0) ? -err : err;
            float corr = pid_step(&pid, err);

            /* try 2: sprint until a braking distance before the next TURN (the S junctions on
               the way are driven straight through, see above) */
            float target = (run == RUN_REPLAY) ? approachSpd : (float)LF_BASE_SPEED;
            if (replayPlan && !emergSeg && !sprintDone && planIdx < s_path.optLen) {
                const float creepOff = (float)LF_INCH_MS * (float)LF_INCH_SPEED / (float)LF_BASE_SPEED;
                float stretch = (float)s_path.optDist[planIdx];
                for (uint16_t m = planIdx; m + 1U < s_path.optLen && s_path.opt[m] == 'S'; m++)
                    stretch += (float)s_path.optDist[m + 1U] + creepOff;
                float remaining = stretch - dist_units(&seg);
                float margin = (float)LF_APPROACH_UNITS + LF_APPROACH_REL * stretch;
                if (remaining > margin + (sprinting ? 0.0f : (float)LF_SPRINT_MIN_UNITS)) {
                    if (sprinting || (aerr < LF_SPRINT_MAX_ERR && !branch)) {
                        sprinting = true;
                        /* gentler until the speed model is calibrated (smaller distance error) */
                        if (aerr < 2 * LF_SPRINT_MAX_ERR) target = s_kLearned ? (float)LF_FAST_SPEED : (float)LF_FAST_SPEED_FIRST;
                    }
                } else if (sprinting) {
                    sprinting = false; sprintDone = true;
                    if (baseCmd > approachSpd + 3.0f) brakeUntil = now + LF_SPRINT_BRAKE_MS;
                    slowAt = brakeUntil + LF_SLOW_SETTLE_MS;
                    lastBase = baseCmd;               /* still rolling during the brake pulse */
                    baseCmd = approachSpd;
                    brake();
#if DEBUG_PRINT
                    PRINTF("sprint end, %d units left of %d\r\n", (int)remaining, (int)stretch);
#endif
                    continue;
                }
            }
            if (baseCmd < target) {
                baseCmd += (run == RUN_REPLAY) ? LF_SPRINT_ACCEL : LF_ACCEL;
                if (baseCmd > target) baseCmd = target;
            } else if (baseCmd > target) {
                baseCmd = target;
            }
            int32_t base = (int32_t)baseCmd - (LF_CURVE_SLOW * aerr) / 3500;
            if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;
            int16_t maxW = (baseCmd > (float)LF_BASE_SPEED) ? LF_FAST_MAX_SPEED : LF_MAX_SPEED;
            /* wheel trim: the steering a straight needs anyway (motors not equally fast) */
            float ff = trim_for((float)base);
            if (!branch && !inGap && aerr < LF_TRIM_MAX_ERR && (int32_t)(now - turnBlankUntil) >= 0)
                trim_learn((float)base, corr);
            l = clamp16((int32_t)((float)base + ff + corr + 0.5f), -maxW, maxW);
            r = clamp16((int32_t)((float)base - ff - corr + 0.5f), -maxW, maxW);
            drive(l, r);
            lastBase = (float)base;
        } else if ((int32_t)(now - brakeUntil) < 0) {
            brake();                           /* end-of-sprint brake pulse */
            lastBase = approachSpd;
        } else if (n == validCount) {
            l = r = (int16_t)baseCmd;                 /* all black, not yet a junction: straight on */
            drive(l, r);
            lastBase = baseCmd;
        } else if (tLost == 0U || (uint32_t)(now - tLost) < LF_LOST_CONFIRM_MS) {
            /* short dropout: keep going STRAIGHT (repeating the last command can be a hard
               turn: the rounded tip of a line that ends gives a lopsided last reading) */
            if (tLost == 0U) {
                tLost = now ? now : 1U; lostSnap = seg; lostSpeed = (float)(l + r) * 0.5f;
                int16_t m = (int16_t)((l + r) / 2);
                if (m < LF_MIN_SPEED) m = LF_MIN_SPEED;
                l = r = m;
            }
            drive(l, r);
            lastBase = (float)l;
        } else {
            tLost = 0U;
            pid_reset(&pid);
            sprinting = false;
            if (lastPos >= LF_CORNER_POS || lastPos <= -LF_CORNER_POS) {
                /* lost at the edge = abrupt curve: spin toward it (a corner if not short) */
                int32_t dir = (lastPos < 0) ? -1 : 1;
                pendCorner = (dir < 0) ? 'l' : 'r'; pendChoice = false;
                evSnap = lostSnap;
                st = ST_TURN; spin_start(&spin, dir, now, WHY_CURVE, run == RUN_REPLAY);
#if DEBUG_PRINT
                PRINTF("LOST at the edge (pos %d): curve %s\r\n", (int)lastPos, dir < 0 ? "left" : "right");
#endif
            } else {
                /* the line ended under the bar: spin LEFT until a line is found (right only if
                   a right branch, and no left one, showed just before) */
                bool leftRecent  = tLeftSeen  != 0U && (uint32_t)(now - tLeftSeen)  < LF_EDGE_MEMORY_MS;
                bool rightRecent = tRightSeen != 0U && (uint32_t)(now - tRightSeen) < LF_EDGE_MEMORY_MS;
                int32_t dir = (rightRecent && !leftRecent) ? 1 : -1;
                lostBranch = (dir < 0) ? leftRecent : rightRecent;
                pendCorner = 0; pendChoice = false;
                st = ST_TURN; spin_start(&spin, dir, now, WHY_LOST, run == RUN_REPLAY);
                /* back up about as far as it drove while confirming the loss */
                spin.backMs = (uint32_t)((float)LF_LOST_CONFIRM_MS * lostSpeed / (float)LF_BACKUP_SPEED);
                if (spin.backMs > LF_LOST_BACK_MAX_MS) spin.backMs = LF_LOST_BACK_MAX_MS;
            }
            continue;
        }
    }
}
