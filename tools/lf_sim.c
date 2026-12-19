/* Host simulator for source/line_follow.c on tracks with 90-degree junctions.
 * It fakes board_io (time, sensors, motors) with a simple differential-drive model,
 * runs LineFollow_Run() unchanged and checks the car stops in the finish rectangle.
 * Geometry and motor speed are guesses and are randomised per run, so this checks the
 * logic (decisions, turns, recovery), not the tuning.
 *
 * Build (from the repo root):
 *   cc -O2 -DDEBUG_PRINT=1 -Iinclude -Itools/sim tools/lf_sim.c source/line_follow.c \
 *      source/run_log.c tools/sim/log_store_sim.c -lm -o lf_sim
 *   SIMLOG=run.bin ./lf_sim -t ...   also writes the run log, read it with tools/runlog.py --file run.bin
 * Run:  ./lf_sim              all tracks, 200 random cars each, creep within +-30 %
 *       ./lf_sim 0.5          same with the creep within +-50 % (badly calibrated)
 *       ./lf_sim 0.3 0.1      creep +-30 %, wheels up to 10 % mismatched (car pulls to one side)
 *       ./lf_sim 0.3 0.1 1    same on hand-drawn lines (even width, wobbly, slightly tilted)
 *       ./lf_sim -t <track> <seed> [bias] [hand]   one run with the trace
 */
#include "board_io.h"
#include "Config.h"
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- track: axis-aligned tape segments + finish rectangle (mm) ---------------- */
typedef struct { double x1, y1, x2, y2; } seg_t;
typedef struct { const char *name; int nseg; seg_t seg[16]; double fx1, fy1, fx2, fy2; } track_t;

#define LINE_W 19.0

/* hand-drawn lines (./lf_sim ... 1): even width, but not straight: each line wobbles
   sideways and is slightly tilted, so corners are not exactly 90 degrees */
static int hand;
static struct { double w, wobAmp, wobLen, tilt; } ink;
static const track_t TRACKS[] = {
    /* left and right L-corners */
    { "corners", 5, { {0,0,0,600}, {0,600,500,600}, {500,600,500,1100}, {500,1100,0,1100}, {0,1100,0,1500} },
      -100, 1500, 100, 1700 },
    /* + crossing: left wins; then right corner */
    { "crossing", 5, { {0,0,0,800}, {-400,500,400,500}, {-400,500,-400,1000}, {-400,1000,-400,1100}, {0,500,0,800} },
      -500, 1100, -300, 1300 },
    /* T with right branch + straight (straight wins), then T with a dead-end left branch */
    { "t-deadend", 4, { {0,0,0,1300}, {0,400,300,400}, {-300,900,0,900}, {0,1300,0,1300} },
      -100, 1300, 100, 1500 },
    /* T from below with both branches: left wins, then a left corner */
    { "t-both", 4, { {0,0,0,500}, {-400,500,400,500}, {-400,500,-400,900}, {-400,900,-400,900} },
      -500, 900, -300, 1100 },
    /* zig-zag of short segments */
    { "zigzag", 7, { {0,0,0,300}, {0,300,250,300}, {250,300,250,550}, {250,550,0,550}, {0,550,0,800},
      {0,800,250,800}, {250,800,250,1000} }, 150, 1000, 350, 1200 },
};
#define NTRACKS ((int)(sizeof TRACKS / sizeof TRACKS[0]))

static const track_t *trk;
/* one segment: along = coordinate along it, across = distance from its axis */
static int on_segment(int i, double x, double y)
{
    const seg_t *s = &trk->seg[i];
    int vertical = s->x1 == s->x2;
    double along = vertical ? y : x, across = vertical ? x - s->x1 : y - s->y1;
    double lo = vertical ? fmin(s->y1, s->y2) : fmin(s->x1, s->x2);
    double hi = vertical ? fmax(s->y1, s->y2) : fmax(s->x1, s->x2);
    double h = (hand ? ink.w : LINE_W) / 2.0;
    if (hand) {
        double ph = i * 1.7, mid = (lo + hi) / 2;
        across -= ink.wobAmp * sin(2 * M_PI * along / ink.wobLen + ph)  /* wobbly line */
                + ink.tilt * ((i % 2) ? 1 : -1) * (along - mid);         /* slightly tilted */
    }
    return along >= lo - h && along <= hi + h && fabs(across) <= h;
}
static int on_line(double x, double y)
{
    for (int i = 0; i < trk->nseg; i++) if (on_segment(i, x, y)) return 1;
    return x >= trk->fx1 && x <= trk->fx2 && y >= trk->fy1 && y <= trk->fy2;
}
static double dist_to_track(double x, double y)
{
    double best = 1e9;
    for (int i = 0; i < trk->nseg; i++) {
        const seg_t *s = &trk->seg[i];
        double cx = fmin(fmax(x, fmin(s->x1, s->x2)), fmax(s->x1, s->x2));
        double cy = fmin(fmax(y, fmin(s->y1, s->y2)), fmax(s->y1, s->y2));
        best = fmin(best, hypot(x - cx, y - cy));
    }
    return best;
}

/* ---------------- car ---------------- */
static struct {
    double x, y, th, vl, vr;        /* mm, rad, mm/s */
    double cl, cr; int mode;        /* command (mm/s), 0 drive 1 coast 2 brake */
    double pitch, barAhead, track, mmPerPct, flicker;
    double bias;                    /* +: left wheel stronger than the right one (drifts right) */
    double t;                       /* s */
    double tStill;
} car;
static int verbose;
static double calErr = 0.3;      /* creep calibration error, fraction of the bar distance */
static double motorBias = 0.0;   /* max wheel mismatch, fraction */
static int lostCount;            /* line lost while running, all runs */
static jmp_buf done;
static int result;                  /* 1 = finished, 0 = fail */
static const char *failWhy;

static uint64_t rng;
static double rnd(void)
{
    rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;   /* xorshift64 */
    return (double)(rng >> 11) / 9007199254740992.0;
}

static void physics(double dt)
{
    double tau = car.mode == 2 ? 0.03 : car.mode == 1 ? 0.15 : 0.06;
    double tl = car.mode ? 0 : car.cl, tr = car.mode ? 0 : car.cr;
    car.vl += (tl - car.vl) * dt / tau;
    car.vr += (tr - car.vr) * dt / tau;
    double v = (car.vl + car.vr) / 2, w = (car.vr - car.vl) / car.track;
    car.x += v * cos(car.th) * dt;
    car.y += v * sin(car.th) * dt;
    car.th += w * dt;
    car.t += dt;

    /* finished = the sensor bar (which sees the rectangle) stopped on it */
    double bx = car.x + cos(car.th) * car.barAhead, by = car.y + sin(car.th) * car.barAhead;
    int inFinish = bx >= trk->fx1 && bx <= trk->fx2 && by >= trk->fy1 && by <= trk->fy2;
    if (fabs(car.vl) + fabs(car.vr) < 2 && car.mode) car.tStill += dt; else car.tStill = 0;
    if (inFinish && car.tStill > 0.5) { result = 1; longjmp(done, 1); }
    if (car.tStill > 1.5 && car.t > 2) { failWhy = "stopped off the finish"; longjmp(done, 1); }
    if (dist_to_track(car.x, car.y) > 200 && !inFinish) { failWhy = "left the track"; longjmp(done, 1); }
    if (car.t > 90) { failWhy = "timeout"; longjmp(done, 1); }
}

/* ---------------- board_io fake ---------------- */
static double simUs;
uint32_t Millis(void)
{
    physics(0.0005);
    simUs += 500;
    return (uint32_t)(simUs / 1000);
}
void DelayMs(uint32_t ms) { uint32_t s = Millis(); while ((uint32_t)(Millis() - s) < ms) { } }
void BoardIO_Init(void) {}
void LedRed_Set(bool on) { (void)on; }
void LedRed_Toggle(void) {}
static int pressed;
bool Sw2_WasPressed(void) { if (pressed) return false; pressed = 1; return true; }
bool Sw2_IsPressed(void) { return false; }
bool Sw3_IsPressed(void) { return false; }
bool Sw3_WasPressed(void) { return false; }
uint8_t Sensors_ReadRow(uint8_t row) { (void)row; return 0; }

static uint8_t reverse8(uint8_t b)
{
    b = (uint8_t)((b & 0xF0U) >> 4 | (b & 0x0FU) << 4);
    b = (uint8_t)((b & 0xCCU) >> 2 | (b & 0x33U) << 2);
    b = (uint8_t)((b & 0xAAU) >> 1 | (b & 0x55U) << 1);
    return b;
}
uint8_t Sensors_ValidMask(void)
{
    uint8_t m = (uint8_t)~(SENSOR_IGNORE_RAW);
#if SENSOR_REVERSE_ORDER
    m = reverse8(m);
#endif
    return m;
}
uint8_t Sensors_ReadLine(void)
{
    double fx = cos(car.th), fy = sin(car.th), rx = sin(car.th), ry = -cos(car.th);
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) {
        double lat = (i - 3.5) * car.pitch;
        double px = car.x + fx * car.barAhead + rx * lat, py = car.y + fy * car.barAhead + ry * lat;
        int b = on_line(px, py);
        if (rnd() < car.flicker) b = !b;
        if (b) v |= (uint8_t)(1U << i);
    }
    v &= Sensors_ValidMask();
    if (getenv("SIMDUMP") && car.t >= atof(getenv("SIMDUMP")) && car.t <= atof(getenv("SIMDUMP")) + 1.0) {
        static uint8_t last = 0xFF;
        if (v != last) { printf("   %6.3f th=%4.0f bits=", car.t, car.th * 180 / M_PI);
            for (int i = 0; i < 8; i++) putchar((v >> i) & 1 ? '1' : '0'); printf(" vl=%4.0f vr=%4.0f\n", car.vl, car.vr); }
        last = v;
    }
    return v;
}
void Motors_Set(int16_t l, int16_t r) { car.cl = l * car.mmPerPct * (1 + car.bias); car.cr = r * car.mmPerPct * (1 - car.bias); car.mode = (l || r) ? 0 : 1; }
void Motors_Stop(void) { car.cl = car.cr = 0; car.mode = 1; }
void Motors_Brake(void) { car.cl = car.cr = 0; car.mode = 2; }
void PrintBits(uint8_t v) { if (verbose) for (int i = 0; i < 8; i++) putchar((v >> i) & 1 ? '1' : '0'); }

static int lineStart = 1;
int sim_printf(const char *fmt, ...)
{
    if (strncmp(fmt, "LOST", 4) == 0) lostCount++;
    if (!verbose) return 0;
    if (lineStart) printf("[%6.3fs x=%5.0f y=%5.0f th=%4.0f] ", car.t, car.x, car.y, car.th * 180 / M_PI);
    va_list ap; va_start(ap, fmt); int n = vprintf(fmt, ap); va_end(ap);
    lineStart = strchr(fmt, '\n') != NULL;
    return n;
}

void LineFollow_Run(void);

static int run(int t, unsigned seed)
{
    rng = 0x9E3779B97F4A7C15ULL * (seed + 1U); rnd(); rnd();
    trk = &TRACKS[t];
    memset(&car, 0, sizeof car);
    car.pitch    = 8 + rnd() * 4;          /* sensor spacing mm */
    car.barAhead = 70 + rnd() * 80;        /* sensor bar ahead of the axle */
    car.track    = 120 + rnd() * 40;       /* wheel spacing */
    /* speed such that the creep (LF_INCH_MS plus the roll while braking) puts the wheels
       within +-calErr of the junction, like a car calibrated by eye */
    double creepS = LF_INCH_MS / 1000.0 + 0.06 + 0.03;   /* creep + motor lag + braking */
    car.mmPerPct = car.barAhead * (1.0 + (rnd() - 0.5) * 2 * calErr) / (LF_INCH_SPEED * creepS);
    car.flicker  = 0.002;
    ink.w = 12 + rnd() * 13;               /* 12..25 mm, the same along the whole track */
    ink.wobAmp = rnd() * 8;                /* up to +-8 mm sideways */
    ink.wobLen = 150 + rnd() * 250;        /* over 15..40 cm */
    ink.tilt = (rnd() - 0.5) * 0.10;       /* up to ~3 degrees off */
    car.bias     = (rnd() - 0.5) * 2 * motorBias;
    car.x = (rnd() - 0.5) * 6; car.y = 0;
    car.th = M_PI / 2 + (rnd() - 0.5) * 0.08;
    car.mode = 1;
    simUs = 0; pressed = 0; result = 0; failWhy = "?"; lineStart = 1;
    if (setjmp(done) == 0) LineFollow_Run();
    if (verbose || !result)
        printf("%-10s seed %4u pitch %.1f bar %.0f track %.0f speed %.1f: %s%s (t=%.1fs at %.0f,%.0f)\n",
               trk->name, seed, car.pitch, car.barAhead, car.track, car.mmPerPct,
               result ? "FINISH" : "FAIL ", result ? "" : failWhy, car.t, car.x, car.y);
    return result;
}

int main(int argc, char **argv)
{
    if (argc >= 4 && strcmp(argv[1], "-t") == 0) {      /* -t track seed [bias] [hand] */
        verbose = 1;
        if (argc >= 5) motorBias = atof(argv[4]);
        if (argc >= 6) hand = atoi(argv[5]);
        return run(atoi(argv[2]), (unsigned)atoi(argv[3])) ? 0 : 1;
    }
    if (argc >= 2) calErr = atof(argv[1]);
    if (argc >= 3) motorBias = atof(argv[2]);
    if (argc >= 4) hand = atoi(argv[3]);
    int total = 0, ok = 0;
    for (int t = 0; t < NTRACKS; t++) {
        int good = 0;
        for (unsigned s = 1; s <= 200; s++) good += run(t, s);
        printf("== %-10s %3d/200\n", TRACKS[t].name, good);
        ok += good; total += 200;
    }
    printf("== total %d/%d  (line lost %d times)\n", ok, total, lostCount);
    return ok == total ? 0 : 1;
}
