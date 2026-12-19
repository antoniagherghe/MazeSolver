/* PC simulation of source/maze_lhr.c on a drawn maze (geometry + differential-drive car).
 * Build and run from the repo root: tools/sim/run.sh
 *
 * The car: wheel speed = SIM_K mm/s per % command, wheelbase SIM_B, sensor bar SIM_D ahead
 * of the axle, 8 sensors SIM_P apart (bit 0 = left), sensors 2-3 blind (like the real bar),
 * line SIM_W wide. A maze = line segments + a black finish box.
 * Script: press SW2 (try 1), wait for the finish, put the car back at the start, press SW3
 * (try 2), wait for the finish. Checks the optimised path and that try 2 obeyed it.
 * Wheels have inertia (drive / brake / coast time constants) and one of 3 speed models:
 *   0: speed proportional to the command, 1: faster than proportional (cmd^1.5),
 *   2: slower than proportional (all give ~0.4 m/s at 18 %).
 * Usage: maze_sim <maze 1..4> [noise] [model] [scale] [left wheel factor] [hide]
 *   scale: grid unit x (longer straights); left wheel factor: motor imbalance (0.88 = 12 %
 *   slower); hide: maze 4 only, the first junction is invisible in try 2 (missed at speed)
 */
#include "board_io.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static double U = 250.0;   /* grid unit, mm */
#define SIM_K  22.0       /* mm/s per % (18 % = 0.4 m/s) */
#define SIM_B  220.0      /* effective wheelbase (wheel scrub): left 90 deg ~500 ms as on the mat */
#define SIM_D  60.0       /* axle -> sensor bar, mm (= the 180 ms creep at 16 %) */
#define SIM_P  11.0       /* sensor pitch, mm */
#define SIM_W  19.0       /* line width, mm */

typedef struct { double x0, y0, x1, y1; } seg_t;
static seg_t segs[64]; static int nseg;
static double fx0, fy0, fx1, fy1;    /* finish box */
static const char *expectOpt;
static int hideCand = -1, hideOn, phase;  /* segment hidden in try 2 (missed junction test) */
static double imbL = 1.0;                 /* left wheel speed factor (motor imbalance) */

static void S(double x0, double y0, double x1, double y1) { segs[nseg++] = (seg_t){ x0*U, y0*U, x1*U, y1*U }; }
static void F(double cx, double cy) { fx0 = (cx-0.4)*U; fx1 = (cx+0.4)*U; fy0 = (cy-0.4)*U; fy1 = (cy+0.4)*U; }

static void maze(int m)
{
    if (m == 1) {           /* L dead end, then T with a left dead end: raw LBLLBSl -> SR */
        S(0,-0.6, 0,4); S(0,2,-1,2); S(0,2,1,2); S(1,2,1,1); S(0,4,-1,4); S(0,4,2,4); S(2,4,2,4.7); F(2,5.0);
        expectOpt = "SR";
    } else if (m == 2) {    /* dead end behind a corner, then lefts: raw LrBlSLLr -> RLL */
        S(0,-0.6, 0,1); S(0,1,-1,1); S(-1,1,-1,2); S(0,1,2,1); S(2,1,2,3); S(2,1,3,1);
        S(2,3,2,4); S(2,3,1,3); S(1,3,1,3.7); F(1,4.0);
        expectOpt = "RLL";
    } else if (m == 4) {    /* the mat bug: S junction (L+S), then a turn junction of the same shape (L+S)
                               -> route S L. Arg "hide": in try 2 the first junction's branch is
                               invisible (missed at speed) and the car must still turn L at the second */
        S(0,-0.6, 0,3); hideCand = nseg; S(0,1,-1,1); S(0,2,-1,2); S(-1,2,-1,2.7); F(-1,3.0);
        expectOpt = "SL";
    } else {                /* crossroads with nested dead ends: raw LlBrLLBLBLl -> SR */
        S(0,-0.6, 0,3); S(0,1,1,1); S(0,1,-1,1); S(-1,1,-1,0); S(0,2,-1,2); S(0,2,1,2); S(1,2,1,2.7); F(1,3.0);
        expectOpt = "SR";
    }
}

/* ---- car ---- */
static double cx, cy, th;            /* axle centre, heading (rad, 0 = +x) */
static int16_t cmdL, cmdR;
static int braking, model;
static double vL, vR;                /* wheel speeds, mm/s */
static double maxDev;                /* largest distance of the axle from any line */
static uint32_t tUs;                 /* sim time in 0.25 ms steps */
static int noise;
static double dist;                  /* distance driven this try */

static int on_black(double px, double py)
{
    if (px >= fx0 && px <= fx1 && py >= fy0 && py <= fy1) return 1;
    for (int i = 0; i < nseg; i++) {
        if (hideOn && phase >= 2 && i == hideCand) continue;
        seg_t *s = &segs[i];
        double dx = s->x1 - s->x0, dy = s->y1 - s->y0, L2 = dx*dx + dy*dy;
        double t = L2 > 0 ? ((px - s->x0)*dx + (py - s->y0)*dy) / L2 : 0;
        if (t < 0) t = 0; if (t > 1) t = 1;
        double ex = s->x0 + t*dx - px, ey = s->y0 + t*dy - py;
        if (ex*ex + ey*ey <= (SIM_W/2)*(SIM_W/2)) return 1;
    }
    return 0;
}

static double wheel_target(int16_t c)
{
    double a = c < 0 ? -c : c, v;
    if (a == 0) return 0;
    if (model == 0) v = SIM_K * a;                              /* proportional */
    else if (model == 1) v = 396.0 * pow(a / 18.0, 1.5);       /* faster at high speed */
    else if (model == 3)   /* driving forward above 18 %: 3x faster than expected (tests the safety net) */
        v = (a <= 18 || cmdL <= 0 || cmdR <= 0) ? 22.0 * a : 396.0 * (1 + 3.0 * (a - 18) / 18.0);
    else {                                                     /* slower at high speed */
        double eff = 15 + a * 0.85;
        v = eff > 10 ? (eff - 10) * 396.0 / (15 + 18 * 0.85 - 10) : 0;
    }
    return c < 0 ? -v : v;
}

static double seg_dist(double px, double py)
{
    double best = 1e9;
    for (int i = 0; i < nseg; i++) {
        seg_t *s = &segs[i];
        double dx = s->x1 - s->x0, dy = s->y1 - s->y0, L2 = dx*dx + dy*dy;
        double t = L2 > 0 ? ((px - s->x0)*dx + (py - s->y0)*dy) / L2 : 0;
        if (t < 0) t = 0; if (t > 1) t = 1;
        double ex = s->x0 + t*dx - px, ey = s->y0 + t*dy - py, d = sqrt(ex*ex + ey*ey);
        if (d < best) best = d;
    }
    return best;
}

static void step_1ms(void)
{
    double dt = 0.001, tl = wheel_target(cmdL) * imbL, tr = wheel_target(cmdR);
    double tau = braking ? 0.03 : (tl == 0 && tr == 0) ? 0.15 : 0.06;   /* brake / coast / drive */
    vL += (tl - vL) * dt / tau; vR += (tr - vR) * dt / tau;
    double vl = vL, vr = vR;
    double v = (vl + vr) / 2, w = (vr - vl) / SIM_B;
    cx += v * cos(th) * dt; cy += v * sin(th) * dt; th += w * dt;
    dist += fabs(v) * dt;
    if (!(cx >= fx0 && cx <= fx1 && cy >= fy0 && cy <= fy1)) { double d = seg_dist(cx, cy); if (d > maxDev) maxDev = d; }
}

/* ---- script ---- */
/* phase: 0 before try 1, 1 try 1, 2 before try 2, 3 try 2 */
static uint32_t tStill, tPress;
static int pressSw2, pressSw3;

static void start_pose(void) { cx = 0; cy = -0.5*U; th = M_PI/2; dist = 0; maxDev = 0; vL = vR = 0; }
static int in_finish(void) { return cx >= fx0-60 && cx <= fx1+60 && cy >= fy0-60 && cy <= fy1+60; }

static void script(uint32_t ms)
{
    if (ms > 600000) { printf("SIM FAIL: time out (phase %d)\n", phase); exit(1); }
    if (cmdL == 0 && cmdR == 0 && fabs(vL) < 1 && fabs(vR) < 1) { if (!tStill) tStill = ms; } else tStill = 0;
    uint32_t still = tStill ? ms - tStill : 0;
    if (phase == 0 && ms > 200) { pressSw2 = 1; phase = 1; }
    else if (phase == 1 || phase == 3) {
        if (still > 3000) {
            if (!in_finish()) { printf("SIM FAIL: stopped outside the finish at (%.0f,%.0f), try %d\n", cx, cy, phase == 1 ? 1 : 2); exit(1); }
            printf("SIM: try %d reached the finish, %.0f mm driven, %.1f s, max off-line %.0f mm\n",
                   phase == 1 ? 1 : 2, dist, (ms - tPress - 3000) / 1000.0, maxDev);
            if (phase == 1) { start_pose(); phase = 2; tStill = 0; }
            else { printf("SIM DONE\n"); exit(0); }
        }
    } else if (phase == 2 && ms > tStill + 500) { pressSw3 = 1; phase = 3; tPress = ms; }
}

uint32_t Millis(void)
{
    tUs++;
    if ((tUs & 3U) == 0U) { step_1ms(); script(tUs / 4); }
    return tUs / 4;
}
void DelayMs(uint32_t ms) { while (ms--) { tUs += 4; step_1ms(); script(tUs / 4); } }

uint8_t Sensors_ValidMask(void) { return 0xF3; }
uint8_t Sensors_ReadLine(void)
{
    double bx = cx + SIM_D*cos(th), by = cy + SIM_D*sin(th);
    double lx = -sin(th), ly = cos(th);           /* to the car's left */
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) {
        double off = (3.5 - i) * SIM_P;
        if (on_black(bx + off*lx, by + off*ly)) b |= (uint8_t)(1U << i);
    }
    if (noise && (rand() % 400) == 0) b = 0;      /* random 1-sample white-out */
    return b & 0xF3;
}
uint8_t Sensors_ReadRow(uint8_t row) { (void)row; return 0; }
void LedRed_Set(bool x) { (void)x; }
void LedRed_Toggle(void) {}
bool Sw2_IsPressed(void) { return false; }
bool Sw3_IsPressed(void) { return false; }
bool Sw2_WasPressed(void) { if (pressSw2) { pressSw2 = 0; tPress = tUs/4; return true; } return false; }
bool Sw3_WasPressed(void) { if (pressSw3) { pressSw3 = 0; return true; } return false; }
void Motors_Set(int16_t l, int16_t r) { cmdL = l; cmdR = r; braking = 0; }
void Motors_Stop(void) { cmdL = cmdR = 0; braking = 0; }
void Motors_Brake(void) { cmdL = cmdR = 0; braking = 1; }
void PrintBits(uint8_t v) { for (int i = 0; i < 8; i++) putchar((v >> i) & 1 ? '1' : '0'); }
void BoardIO_Init(void) {}

/* flash stub: keeps the record in RAM */
#include "path.h"
static path_rec_t g_flash; static int g_have;
bool Path_Save(const path_rec_t *p) { g_flash = *p; g_have = 1; return true; }
bool Path_Load(path_rec_t *p) { if (!g_have) return false; *p = g_flash; return Path_IsValid(p); }

const char *sim_expected(void) { return expectOpt; }

void MazeLhr_Run(void);
int main(int argc, char **argv)
{
    int m = argc > 1 ? atoi(argv[1]) : 1;
    noise = argc > 2 ? atoi(argv[2]) : 0;
    model = argc > 3 ? atoi(argv[3]) : 0;
    if (argc > 4) U *= atof(argv[4]);
    if (argc > 5) imbL = atof(argv[5]);
    hideOn = argc > 6 && strcmp(argv[6], "hide") == 0;
    srand(1);
    maze(m);
    printf("SIM maze %d, expected shortest path %s\n", m, expectOpt);
    start_pose();
    MazeLhr_Run();
    return 0;
}
