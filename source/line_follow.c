/* PD line follower for 8 digital sensors.
 *  - Press SW2 to start (LED blinks fast during the start delay), press again to stop.
 *  - Line position: average of active sensors, -3500 (left) .. +3500 (right).
 *  - PID steering: P + I (clamped, reset when the line is lost) + D.
 *  - Finish: all sensors black for LF_FINISH_MS -> stop (LED stays on). SW2 starts again.
 *  - Slows down in curves (LF_CURVE_SLOW, LF_MIN_SPEED).
 *  - Line lost: spin in place toward the side it was last seen until a sensor sees it.
 *    Lost at the edge (|pos| >= LF_CORNER_POS) = 90-degree corner / abrupt curve,
 *    lost near the centre = dead end (the spin turns ~180 degrees). Stop after
 *    LF_LOST_TIMEOUT_MS.
 *  - Ignored sensors (SENSOR_IGNORE_RAW) leave a gap: if the line vanishes right after it was
 *    seen next to the gap, it is assumed to be inside the gap.
 *  - While idle, prints the sensors and the line position (negative = left) when they change,
 *    so the left/right order can be checked before driving.
 */
#include "line_follow.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

typedef enum { ST_IDLE, ST_ARMING, ST_RUN, ST_LOST, ST_DONE } lf_state_t;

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

void LineFollow_Run(void)
{
    lf_state_t st = ST_IDLE;
    uint32_t tLoop = 0, tState = 0, tSeen = 0, tPrint = 0, tLed = 0;
    int32_t err = 0, prevErr = 0, lastSide = 0;
    float integ = 0.0f;
    bool corner = false;
    bool fresh = true;     /* first sample after start or after the line was lost */
    uint32_t tAllBlack = 0;
    bool allBlack = false;
    int16_t l = 0, r = 0;
    int32_t lastPos = 0;
    uint8_t validCount = 0, validMask = Sensors_ValidMask();
    for (uint8_t i = 0; i < 8U; i++) if (validMask & (1U << i)) validCount++;
    int32_t gapCenter = 0, gapReach = 0;
    bool hasGap = gap_info(&gapCenter, &gapReach);
    uint8_t idleLast = 0xA5U;
    uint32_t tIdle = 0;
    (void)idleLast; (void)tIdle; (void)corner;   /* only used with DEBUG_PRINT */

    Motors_Stop();
#if DEBUG_PRINT
    PRINTF("\r\n=== LINE FOLLOW ===\r\nPress SW2 to start / stop.\r\n");
    PRINTF("Sensors used: "); PrintBits(validMask);
    PRINTF("  (gap %s, centre %d)\r\n", hasGap ? "yes" : "no", (int)gapCenter);
    PRINTF("Check: tape under the car's LEFT side must give a NEGATIVE pos.\r\n");
#endif

    while (1) {
        uint32_t now = Millis();
        bool btn = Sw2_WasPressed();

        if (btn) {
            if (st == ST_IDLE || st == ST_DONE) {
                st = ST_ARMING; tState = now;
            } else {
                st = ST_IDLE; Motors_Brake(); DelayMs(200); Motors_Stop();
#if DEBUG_PRINT
                PRINTF("STOP (button)\r\n");
#endif
            }
        }

        /* LED: off idle, fast blink arming, on running, slow blink lost */
        uint32_t ledPeriod = (st == ST_ARMING) ? 80U : (st == ST_LOST) ? 300U : 0U;
        if (ledPeriod) {
            if ((uint32_t)(now - tLed) >= ledPeriod) { tLed = now; LedRed_Toggle(); }
        } else {
            LedRed_Set(st == ST_RUN || st == ST_DONE);
        }

        if (st == ST_ARMING && (uint32_t)(now - tState) >= LF_START_DELAY_MS) {
            st = ST_RUN; tSeen = now; prevErr = 0; integ = 0.0f; lastPos = 0; fresh = true;
            allBlack = false;
#if DEBUG_PRINT
            PRINTF("GO\r\n");
#endif
        }

        if ((uint32_t)(now - tLoop) < LF_LOOP_MS) continue;
        tLoop = now;

        if (st != ST_RUN && st != ST_LOST) {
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

        /* line inside the gap of ignored sensors: it was just next to it */
        bool inGap = false;
        if (n == 0U && hasGap && (uint32_t)(now - tSeen) < LF_LOST_TIMEOUT_MS) {
            int32_t d = lastPos - gapCenter;
            if (d < 0) d = -d;
            if (d <= gapReach) { pos = gapCenter; inGap = true; }
        }

        if (n != validCount) allBlack = false;

        if ((n > 0U && n < validCount) || inGap) {
            /* normal tracking */
            st = ST_RUN;
            if (!inGap) tSeen = now;
            err = pos;
            if (!inGap) lastPos = pos;
            if (err < -500) lastSide = -1; else if (err > 500) lastSide = 1;

            corner = false;
            if (fresh) { prevErr = err; fresh = false; }   /* no D kick on (re)acquire */

            /* integral with anti-windup */
            integ += (float)err * ((float)LF_LOOP_MS / 1000.0f);
            if (integ >  LF_I_LIMIT) integ =  LF_I_LIMIT;
            if (integ < -LF_I_LIMIT) integ = -LF_I_LIMIT;

            float corr = LF_KP * (float)err / 1000.0f
                       + LF_KI * integ / 1000.0f
                       + LF_KD * (float)(err - prevErr) / 1000.0f;
            prevErr = err;

            /* slower in curves */
            int32_t aerr = (err < 0) ? -err : err;
            int32_t base = LF_BASE_SPEED - (LF_CURVE_SLOW * aerr) / 3500;
            if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;

            /* line to the right (err > 0) -> speed up left wheel */
            l = clamp16((int32_t)((float)base + corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            r = clamp16((int32_t)((float)base - corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            Motors_Set(l, r);
        } else if (n == validCount) {
            /* all sensors black: a crossing (short) or the finish rectangle (long) */
            tSeen = now;
            if (!allBlack) { allBlack = true; tAllBlack = now; }
            if ((uint32_t)(now - tAllBlack) >= LF_FINISH_MS) {
                st = ST_DONE; Motors_Brake(); DelayMs(200); Motors_Stop();
#if DEBUG_PRINT
                PRINTF("FINISH\r\n");
#endif
                continue;
            }
            l = r = LF_BASE_SPEED;
            Motors_Set(l, r);
        } else {
            /* line lost */
            st = ST_LOST;
            if ((uint32_t)(now - tSeen) > LF_LOST_TIMEOUT_MS) {
                st = ST_IDLE; Motors_Brake(); DelayMs(200); Motors_Stop();
#if DEBUG_PRINT
                PRINTF("STOP (line lost)\r\n");
#endif
                continue;
            }
            integ = 0.0f;
            fresh = true;
            /* corner if the line left over the edge */
            corner = (lastPos >= LF_CORNER_POS) || (lastPos <= -LF_CORNER_POS);
            /* corner / abrupt curve (lost at the edge) or dead end (lost near the centre):
               spin in place toward the side the line was last seen; a dead end ends up
               turning ~180 degrees back onto the line */
            if (lastSide >= 0) { l = LF_CORNER_SPEED;  r = -LF_CORNER_SPEED; }
            else               { l = -LF_CORNER_SPEED; r = LF_CORNER_SPEED;  }
            Motors_Set(l, r);
        }

#if DEBUG_PRINT
        if ((uint32_t)(now - tPrint) >= LF_TELEMETRY_MS) {
            tPrint = now;
            PRINTF("S="); PrintBits(bits);
            PRINTF(" pos=%5d L=%4d R=%4d %s\r\n", (int)pos, l, r, st == ST_LOST ? (corner ? "CORNER" : "DEADEND") : inGap ? "GAP" : "");
        }
#else
        (void)tPrint;
#endif
    }
}
