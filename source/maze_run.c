/* Maze runner (hardware side)
 *
 *  SW2 : try 1, learn the maze at constant speed, store the shortest path
 *  SW3 : try 2, replay the stored path fast
 *  Press any button while running = emergency stop.
 *
 *  LED idle: ON = a learned path is stored, slow blink = nothing stored.
 *        LED is off while a try is running.
 *
 *  The learned path lives in RAM that is NOT cleared at reset, so it survives
 *  the reset button. It does NOT survive switching the power off (flash = next step).
 */
#include "maze_run.h"
#include "maze_solver.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

/* survives reset (not power-off); validated by magic + CRC */
__attribute__((section(".noinit.$RAM3"))) static mz_plan_t g_plan;

#define SIDE_L   0x01U      /* left-most sensor  */
#define SIDE_R   0x80U      /* right-most sensor */
#define CENTER   0x3CU      /* sensors 2..5 */
#define MID      0x18U      /* sensors 3..4 */

typedef enum { EV_JUNCTION, EV_DEADEND, EV_GOAL, EV_ABORT } ev_t;

static uint32_t s_runStart;
static bool     s_abort;

/* ---------------- low level ---------------- */

static bool abort_check(void)
{
    if (Sw2_WasPressed() || Sw3_WasPressed()) s_abort = true;
    if ((uint32_t)(Millis() - s_runStart) > MZ_RUN_TIMEOUT_MS) s_abort = true;
    if (s_abort) { Motors_Brake(); }
    return s_abort;
}

static int32_t line_pos(uint8_t bits, int32_t last)
{
    int32_t sum = 0; uint8_t n = 0;
    for (uint8_t i = 0; i < 8U; i++) if (bits & (1U << i)) { sum += (int32_t)i * 1000 - 3500; n++; }
    return n ? sum / n : last;
}

typedef struct { int32_t prevErr; } pd_t;

static void pd_drive(pd_t *pd, uint8_t bits, int16_t base, float kp, float kd)
{
    int32_t err = line_pos(bits, pd->prevErr);
    float c = kp * (float)err / 1000.0f + kd * (float)(err - pd->prevErr) / 1000.0f;
    pd->prevErr = err;
    int32_t l = base + (int32_t)c, r = base - (int32_t)c;
    if (l > 100) { l = 100; }
    if (l < -100) { l = -100; }
    if (r > 100) { r = 100; }
    if (r < -100) { r = -100; }
    Motors_Set((int16_t)l, (int16_t)r);
}

static bool is_junction(uint8_t b) { return (b & MID) && (b & (SIDE_L | SIDE_R)); }

/* Follow the line until a junction / dead end.
 * speedFn: returns the base speed for the elapsed time in this segment.
 * blankMs: ignore junctions for this long at the start.
 * *tEvent: time (since segment start) at which the event happened. */
typedef int16_t (*speed_fn_t)(uint32_t elapsed);

static ev_t follow_segment(speed_fn_t speedFn, float kp, float kd, uint32_t blankMs, uint32_t *tEvent)
{
    pd_t pd = { 0 };
    uint32_t t0 = Millis(), tLoop = 0, tLost = 0;
    uint8_t hits = 0;
    while (1) {
        if (abort_check()) return EV_ABORT;
        uint32_t now = Millis();
        if (now == tLoop) continue;            /* 1 kHz */
        tLoop = now;
        uint32_t el = now - t0;
        if (el > MZ_MAX_SEGMENT_MS) { Motors_Brake(); return EV_ABORT; }

        uint8_t b = Sensors_ReadLine();
        if (b == 0U) {
            if (tLost == 0U) tLost = now;
            if (now - tLost >= MZ_DEADEND_MS) { *tEvent = tLost - t0; return EV_DEADEND; }
            pd_drive(&pd, b, speedFn(el), kp, kd);   /* keep last steering */
            continue;
        }
        tLost = 0;
        if (el >= blankMs && is_junction(b)) {
            if (++hits >= 2U) { *tEvent = el; return EV_JUNCTION; }
        } else {
            hits = 0;
        }
        pd_drive(&pd, b & (is_junction(b) ? CENTER : 0xFFU), speedFn(el), kp, kd);
    }
}

/* Drive forward over the junction (axle onto it) and see what is there. */
static ev_t inspect_junction(uint8_t *relExits)
{
    uint8_t seen = 0;
    uint32_t t0 = Millis(), tBlack = 0, tLoop = 0;
    pd_t pd = { 0 };
    while ((uint32_t)(Millis() - t0) < MZ_INCH_MS) {
        if (abort_check()) return EV_ABORT;
        uint32_t now = Millis();
        if (now == tLoop) continue;
        tLoop = now;
        uint8_t b = Sensors_ReadLine();
        seen |= b;
        if (b == Sensors_ValidMask()) {
            if (tBlack == 0U) tBlack = now;
            if (now - tBlack >= MZ_GOAL_MS) { Motors_Brake(); return EV_GOAL; }
        } else {
            tBlack = 0;
        }
        pd_drive(&pd, b & CENTER, MZ_INCH_SPEED, MZ_EXPLORE_KP, 0);
    }
    Motors_Brake();
    DelayMs(40);
    uint8_t b = Sensors_ReadLine();
    *relExits = 0;
    if (seen & SIDE_L) *relExits |= MZ_EXIT_L;
    if (seen & SIDE_R) *relExits |= MZ_EXIT_R;
    if (b & CENTER)    *relExits |= MZ_EXIT_S;
    return EV_JUNCTION;
}

/* Spin until the line under the middle sensors has been found 'count' times. */
static bool spin(bool left, uint8_t count)
{
    int16_t s = MZ_TURN_SPEED;
    Motors_Set(left ? (int16_t)-s : s, left ? s : (int16_t)-s);
    uint32_t t0 = Millis();
    DelayMs(MZ_TURN_MIN_MS);
    bool onLine = (Sensors_ReadLine() & MID) != 0U;
    while (count) {
        if (abort_check()) return false;
        if ((uint32_t)(Millis() - t0) > MZ_TURN_TIMEOUT_MS) { Motors_Brake(); s_abort = true; return false; }
        bool now = (Sensors_ReadLine() & MID) != 0U;
        if (now && !onLine) count--;       /* rising edge: found a line */
        onLine = now;
    }
    Motors_Brake();
    DelayMs(30);
    return true;
}

static bool do_turn(char act, uint8_t relExits)
{
    switch (act) {
        case 'S': return true;
        case 'L': return spin(true, 1);
        case 'R': return spin(false, 1);
        case 'B': return spin(true, (relExits & MZ_EXIT_L) ? 2U : 1U);  /* passes the left branch first */
        default:  return false;
    }
}

/* ---------------- try 1 ---------------- */

static int16_t speed_explore(uint32_t el) { (void)el; return MZ_EXPLORE_SPEED; }

static char fallback_choice(uint8_t e)   /* plain left-hand rule */
{
    if (e & MZ_EXIT_L) return 'L';
    if (e & MZ_EXIT_S) return 'S';
    if (e & MZ_EXIT_R) return 'R';
    return 'B';
}

static void try1_learn(void)
{
    PRINTF("\r\n=== TRY 1: LEARN ===\r\n");
    Solver_Start();
    g_plan.magic = 0;                  /* invalidate old plan */
    bool fallback = false;
    s_abort = false;
    s_runStart = Millis();

    while (1) {
        uint32_t tEv = 0;
        ev_t ev = follow_segment(speed_explore, MZ_EXPLORE_KP, MZ_EXPLORE_KD, 0, &tEv);
        if (ev == EV_ABORT) break;

        uint8_t rel = 0;
        bool goal = false;
        if (ev == EV_JUNCTION) {
            ev_t j = inspect_junction(&rel);
            if (j == EV_ABORT) break;
            goal = (j == EV_GOAL);
        } else {                        /* dead end */
            Motors_Brake();
        }

        int32_t seg = (int32_t)tEv + MZ_SEG_CORR_MS;
        if (seg < 1) seg = 1;
        char act = fallback ? (goal ? 'G' : fallback_choice(rel))
                            : Solver_OnJunction((uint32_t)seg, rel, goal);
        PRINTF("seg=%5d ex=%c%c%c%s -> %c  nodes=%d\r\n", (int)seg,
               (rel & MZ_EXIT_L) ? 'L' : '-', (rel & MZ_EXIT_S) ? 'S' : '-',
               (rel & MZ_EXIT_R) ? 'R' : '-', goal ? " GOAL" : "", act, Solver_NodeCount());

        if (act == 'G') break;
        if (act == 'X') {               /* map got confused: keep going on left-hand rule */
            PRINTF("map lost -> left-hand fallback\r\n");
            fallback = true;
            act = fallback_choice(rel);
        }
        if (goal && act == 'B') {       /* back out of the finish rectangle */
            Motors_Set(-MZ_INCH_SPEED, -MZ_INCH_SPEED);
            DelayMs(MZ_GOAL_BACKOUT_MS);
            Motors_Brake();
            rel = 0;
        }
        if (!do_turn(act, rel)) break;
    }
    Motors_Brake(); DelayMs(200); Motors_Stop();

    if (!s_abort && !fallback && Solver_Plan(&g_plan)) {
        Plan_Seal(&g_plan);
        PRINTF("PLAN (%d legs, ~%d ms at explore speed): ", g_plan.n, g_plan.totalMs);
        for (int i = 0; i < g_plan.n; i++) PRINTF("%c", g_plan.leg[i].act);
        PRINTF("\r\n");
    } else {
        PRINTF("no plan stored (%s)\r\n", s_abort ? "aborted" : "goal not mapped");
    }
}

/* ---------------- try 2 ---------------- */

static uint32_t s_sprintMs;
static int16_t speed_fast(uint32_t el) { return (el < s_sprintMs) ? MZ_FAST_SPEED : MZ_APPROACH_SPEED; }

static void try2_fast(void)
{
    if (!Plan_IsValid(&g_plan)) { PRINTF("No valid plan: run try 1 first\r\n"); return; }
    PRINTF("\r\n=== TRY 2: FAST (%d legs) ===\r\n", g_plan.n);
    s_abort = false;
    s_runStart = Millis();
    uint32_t blank = 0;

    for (int i = 0; i < g_plan.n; i++) {
        const mz_leg_t *L = &g_plan.leg[i];
        /* explore-time -> fast-time, then only sprint part of it */
        s_sprintMs = (uint32_t)((float)L->segMs * MZ_SPRINT_FRAC * (float)MZ_EXPLORE_SPEED / (float)MZ_FAST_SPEED);
        uint32_t tEv = 0;

        if (L->act == 'G') {
            /* last leg: run in, finish = sustained all-black */
            ev_t ev = follow_segment(speed_fast, MZ_FAST_KP, MZ_FAST_KD, blank, &tEv);
            if (ev == EV_JUNCTION) {
                uint8_t rel;
                if (inspect_junction(&rel) == EV_GOAL) PRINTF("FINISH  %d ms\r\n", (int)(Millis() - s_runStart));
                else PRINTF("expected finish, found junction\r\n");
            } else {
                PRINTF("expected finish, got %s\r\n", ev == EV_DEADEND ? "dead end" : "abort");
            }
            break;
        }

        ev_t ev = follow_segment(speed_fast, MZ_FAST_KP, MZ_FAST_KD, blank, &tEv);
        if (ev != EV_JUNCTION) { PRINTF("leg %d: lost (ev=%d)\r\n", i, ev); break; }

        if (L->act == 'S') {
            blank = MZ_STRAIGHT_BLANK_MS;      /* keep rolling through the crossing */
            continue;
        }
        blank = 0;
        /* axle onto the junction, then turn */
        uint32_t inch = (uint32_t)MZ_INCH_MS * MZ_INCH_SPEED / MZ_APPROACH_SPEED;
        Motors_Set(MZ_APPROACH_SPEED, MZ_APPROACH_SPEED);
        DelayMs(inch);
        if (!do_turn(L->act, L->exits)) { PRINTF("leg %d: turn failed\r\n", i); break; }
    }
    Motors_Brake(); DelayMs(200); Motors_Stop();
}

/* ---------------- main loop ---------------- */

void MazeRun(void)
{
    Motors_Stop();
    PRINTF("\r\n=== MAZE ===\r\nSW2 = try 1 (learn), SW3 = try 2 (fast)\r\n");
    PRINTF("Stored plan: %s\r\n", Plan_IsValid(&g_plan) ? "YES" : "no");
    uint32_t tLed = 0;
    while (1) {
        bool have = Plan_IsValid(&g_plan);
        if (have) LedRed_Set(true);
        else if ((uint32_t)(Millis() - tLed) >= 500U) { tLed = Millis(); LedRed_Toggle(); }

        if (Sw2_WasPressed()) {
            LedRed_Set(false); DelayMs(1000);      /* hands off */
            while (Sw2_IsPressed()) { }
            (void)Sw2_WasPressed();
            try1_learn();
        }
        if (Sw3_WasPressed()) {
            LedRed_Set(false); DelayMs(1000);
            while (Sw3_IsPressed()) { }
            (void)Sw3_WasPressed();
            try2_fast();
        }
    }
}
