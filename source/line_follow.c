/* PID line follower with left-priority junctions, for 8 digital sensors.
 *
 *  - SW2 starts (LED blinks fast during the start delay) and stops.
 *  - Line position: average of active sensors, -3500 (left) .. +3500 (right).
 *    The PID holds the line at LF_TARGET_POS: under the working sensors 4-5, not next to
 *    the ignored sensors 2-3, so a centred (wide) line always gives a clean reading.
 *  - PID steering: P + I (clamped, reset when the line is lost) + D. Slower in curves.
 *  - Junction: a branch covering both sensors 0-1 (left) or 6-7 (right) while the centre still
 *    sees the line and the line was centred just before (not in a sharp curve), or all
 *    sensors black. The car creeps forward LF_INCH_MS so the wheels
 *    are over the junction, remembering which branches it saw, then takes:
 *      LEFT if there was one, else STRAIGHT if the line goes on, else RIGHT, else U-turn.
 *    A 90-degree corner is a junction with one branch. Left/right turns are a smooth arc
 *    (inner wheel stopped) that hands over to the PID as soon as the new line reaches the
 *    2nd sensor on that side. U-turns stop, spin slowly in place with both wheels until the
 *    line is under the middle of the bar, pause, then go on.
 *  - Finish: all sensors black for LF_FINISH_MS (also while creeping) -> stop, LED on.
 *  - Line lost while running: lost at the edge = abrupt curve, spin toward it;
 *    lost near the centre = dead end, U-turn (slow spin, LF_UTURN_DIR, until the line is found).
 *  - Ignored sensors (SENSOR_IGNORE_RAW) leave a gap: if the line vanishes right after it was
 *    seen next to the gap it is assumed to be inside it, but only for LF_GAP_MS.
 *  - While idle (DEBUG_PRINT) the sensors and position are printed when they change.
 */
#include "line_follow.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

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

void LineFollow_Run(void)
{
    lf_state_t st = ST_IDLE;
    uint32_t tLoop = 0, tState = 0, tSeen = 0, tPrint = 0, tLed = 0;
    int32_t err = 0, lastPos = 0;
    int16_t l = 0, r = 0;
    float integ = 0.0f;
    bool fresh = true;              /* first sample after (re)acquiring: no D kick */
    float posAvg = (float)LF_TARGET_POS;  /* smoothed line position (~20 ms), for junction checks */
    int32_t errHist[LF_D_WINDOW];   /* past errors: D over LF_D_WINDOW loops, smoother with digital sensors */
    uint8_t errIdx = 0;
    for (uint8_t i = 0; i < LF_D_WINDOW; i++) errHist[i] = 0;

    uint8_t validMask = Sensors_ValidMask();
    uint8_t validCount = 0;
    for (uint8_t i = 0; i < 8U; i++) if (validMask & (1U << i)) validCount++;
    const uint8_t leftEdge   = (uint8_t)(LEFT_EDGE & validMask);
    const uint8_t rightEdge  = (uint8_t)(RIGHT_EDGE & validMask);
    const uint8_t centerAll  = (uint8_t)(CENTER_ALL & validMask);
    /* a turn ends when the new line reaches the 2nd sensor on the turn side; the PID then
       finishes the turn smoothly. The old line moves to the other side, so it never counts. */
    const uint8_t catchLeft  = (uint8_t)((0x02U & validMask) ? 0x02U : (0x01U & validMask));
    const uint8_t catchRight = (uint8_t)((0x40U & validMask) ? 0x40U : (0x80U & validMask));
    int32_t gapCenter = 0, gapReach = 0;
    bool hasGap = gap_info(&gapCenter, &gapReach);

    /* junction / turn bookkeeping */
    uint8_t juncCount = 0;          /* consecutive samples that look like a junction */
    bool seenLeft = false, seenRight = false;
    bool allBlack = false;
    uint32_t tAllBlack = 0;
    int32_t turnDir = 0;            /* -1 left, +1 right */
    bool turnArc = false;           /* true: arc (inner wheel stopped), false: spin in place */
    uint8_t spinPhase = 0U;         /* spin: 0 stop, 1 spin, 2 settle */
    const char *why = "";

    uint8_t idleLast = 0xA5U;
    uint32_t tIdle = 0;
    (void)idleLast; (void)tIdle; (void)why;   /* only used with DEBUG_PRINT */

    Motors_Stop();
#if DEBUG_PRINT
    PRINTF("\r\n=== LINE FOLLOW (left priority) ===\r\nPress SW2 to start / stop.\r\n");
    PRINTF("Sensors used: "); PrintBits(validMask);
    PRINTF("  (gap %s, centre %d)\r\n", hasGap ? "yes" : "no", (int)gapCenter);
    PRINTF("Check: tape under the car's LEFT side must give a NEGATIVE pos.\r\n");
#endif

    while (1) {
        uint32_t now = Millis();

        if (Sw2_WasPressed()) {
            if (st == ST_IDLE || st == ST_DONE) {
                st = ST_ARMING; tState = now;
            } else {
                st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
                PRINTF("STOP (button)\r\n");
#endif
            }
        }

        /* LED: off idle, fast blink arming, on running/done, slow blink turning */
        uint32_t ledPeriod = (st == ST_ARMING) ? 80U : (st == ST_TURN) ? 300U : 0U;
        if (ledPeriod) {
            if ((uint32_t)(now - tLed) >= ledPeriod) { tLed = now; LedRed_Toggle(); }
        } else {
            LedRed_Set(st == ST_RUN || st == ST_JUNCTION || st == ST_DONE);
        }

        if (st == ST_ARMING && (uint32_t)(now - tState) >= LF_START_DELAY_MS) {
            st = ST_RUN; tSeen = now; integ = 0.0f; lastPos = 0; fresh = true;
            juncCount = 0; allBlack = false; posAvg = (float)LF_TARGET_POS;
#if DEBUG_PRINT
            PRINTF("GO\r\n");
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

        /* finish rectangle: all black long enough, in any moving state */
        if (n == validCount) {
            if (!allBlack) { allBlack = true; tAllBlack = now; }
            if ((uint32_t)(now - tAllBlack) >= LF_FINISH_MS) {
                st = ST_DONE; stop_motors();
#if DEBUG_PRINT
                PRINTF("FINISH\r\n");
#endif
                continue;
            }
        } else {
            allBlack = false;
        }

        if (st == ST_RUN) {
            /* ---- junction detection ---- */
            /* a branch covers BOTH outer sensors on its side; a wide line drifting sideways
               touches only one of them */
            bool jl = (leftEdge  != 0U) && ((bits & leftEdge)  == leftEdge)  && ((bits & centerAll) != 0U);
            bool jr = (rightEdge != 0U) && ((bits & rightEdge) == rightEdge) && ((bits & centerAll) != 0U);
            float offC = posAvg - (float)LF_TARGET_POS;
            if (offC < 0.0f) offC = -offC;
            bool centred = offC <= (float)LF_JUNC_MAX_OFF;
            if (((jl || jr) && centred) || n == validCount) juncCount++; else juncCount = 0;
            if (juncCount >= LF_JUNC_CONFIRM) {
                st = ST_JUNCTION; tState = now;
                seenLeft = false; seenRight = false;
                juncCount = 0;
#if DEBUG_PRINT
                PRINTF("JUNCTION S="); PrintBits(bits); PRINTF("\r\n");
#endif
                /* fall through into ST_JUNCTION below on this sample */
            }
        }

        if (st == ST_JUNCTION) {
            /* creep straight so the wheels end up over the junction, note the branches */
            if (bits & leftEdge)  seenLeft = true;
            if (bits & rightEdge) seenRight = true;
            l = r = LF_INCH_SPEED;
            Motors_Set(l, r);
            if ((uint32_t)(now - tState) >= LF_INCH_MS) {
                bool straight = (bits & centerAll) != 0U;
                if (seenLeft)       { turnDir = -1; turnArc = true;  why = "LEFT"; }
                else if (straight)  { turnDir = 0;                     why = "STRAIGHT"; }
                else if (seenRight) { turnDir = 1;  turnArc = true;  why = "RIGHT"; }
                else                { turnDir = LF_UTURN_DIR; turnArc = false; why = "UTURN"; }
#if DEBUG_PRINT
                PRINTF("  -> %s (L=%d R=%d straight=%d)\r\n", why, seenLeft, seenRight, straight);
#endif
                if (turnDir == 0) {
                    st = ST_RUN; tSeen = now; fresh = true; integ = 0.0f; posAvg = (float)LF_TARGET_POS;
                } else {
                    st = ST_TURN; tState = now; spinPhase = 0U;
                }
            }
            continue;
        }

        if (st == ST_TURN && turnArc) {
            /* junction turn: smooth arc around the inner wheel, handed to the PID as soon as
               the new line reaches the 2nd sensor on the turn side */
            if (turnDir < 0) { l = LF_ARC_INNER; r = LF_ARC_OUTER; }
            else             { l = LF_ARC_OUTER; r = LF_ARC_INNER; }
            Motors_Set(l, r);

            if ((uint32_t)(now - tState) > LF_TURN_TIMEOUT_MS) {
                st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
                PRINTF("STOP (turn found no line)\r\n");
#endif
                continue;
            }
            if ((uint32_t)(now - tState) < LF_TURN_MIN_MS) continue;
            if ((bits & ((turnDir < 0) ? catchLeft : catchRight)) != 0U) {
                st = ST_RUN; tSeen = now; fresh = true; integ = 0.0f; juncCount = 0;
                lastPos = pos; posAvg = (float)pos;
#if DEBUG_PRINT
                PRINTF("  turn done S="); PrintBits(bits); PRINTF("\r\n");
#endif
            }
            continue;
        }

        if (st == ST_TURN) {
            /* U-turn / lost line: slow and stable spin in place.
               phase 0: stop completely (no momentum, so it does not pivot on one wheel)
               phase 1: spin, both wheels opposite, ramping up to LF_SPIN_SPEED,
                        until the line is under the middle of the bar
               phase 2: stand still briefly, then follow the line again */
            uint32_t tp = now - tState;
            if (spinPhase == 0U) {
                if (tp < LF_SPIN_BRAKE_MS) Motors_Brake(); else Motors_Stop();
                l = r = 0;
                if (tp >= LF_SPIN_STOP_MS) { spinPhase = 1U; tState = now; }
                continue;
            }
            if (spinPhase == 1U) {
                int32_t sp = LF_SPIN_SPEED;
                if (tp < LF_SPIN_RAMP_MS)
                    sp = LF_SPIN_SPEED / 2 + (int32_t)((LF_SPIN_SPEED - LF_SPIN_SPEED / 2) * (int32_t)tp / LF_SPIN_RAMP_MS);
                if (turnDir < 0) { l = (int16_t)-sp; r = (int16_t)sp; }
                else             { l = (int16_t)sp;  r = (int16_t)-sp; }
                Motors_Set(l, r);
                if (tp > LF_TURN_TIMEOUT_MS) {
                    st = ST_IDLE; stop_motors();
#if DEBUG_PRINT
                    PRINTF("STOP (spin found no line)\r\n");
#endif
                    continue;
                }
                if (tp >= LF_TURN_MIN_MS && (bits & centerAll) != 0U) {
                    spinPhase = 2U; tState = now;
                    Motors_Brake();
#if DEBUG_PRINT
                    PRINTF("  spin done S="); PrintBits(bits); PRINTF("\r\n");
#endif
                }
                continue;
            }
            /* phase 2: settle */
            if (tp < LF_SPIN_BRAKE_MS) Motors_Brake(); else Motors_Stop();
            l = r = 0;
            if (tp >= LF_SPIN_SETTLE_MS) {
                st = ST_RUN; tSeen = now; fresh = true; integ = 0.0f; juncCount = 0;
                if (n > 0U) { lastPos = pos; posAvg = (float)pos; } else { lastPos = LF_TARGET_POS; posAvg = (float)LF_TARGET_POS; }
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

        if ((n > 0U && n < validCount) || inGap) {
            if (!inGap) { tSeen = now; lastPos = pos; }
            /* smoothed position, only from plain line readings (not junction patterns) */
            {
                bool edgeAndCentre = ((bits & (leftEdge | rightEdge)) != 0U) && ((bits & centerAll) != 0U);
                if (!edgeAndCentre) posAvg += ((float)pos - posAvg) * 0.1f;
            }
            err = pos - LF_TARGET_POS;      /* aim at the working sensor pair, not the gap */
            if (fresh) {
                fresh = false;
                for (uint8_t i = 0; i < LF_D_WINDOW; i++) errHist[i] = err;
            }
            int32_t oldErr = errHist[errIdx];          /* error LF_D_WINDOW loops ago */
            errHist[errIdx] = err;
            errIdx = (uint8_t)((errIdx + 1U) % LF_D_WINDOW);

            integ += (float)err * ((float)LF_LOOP_MS / 1000.0f);
            if (integ >  LF_I_LIMIT) integ =  LF_I_LIMIT;
            if (integ < -LF_I_LIMIT) integ = -LF_I_LIMIT;

            float corr = LF_KP * (float)err / 1000.0f
                       + LF_KI * integ / 1000.0f
                       + LF_KD * (float)(err - oldErr) / (1000.0f * (float)LF_D_WINDOW);

            int32_t aerr = (err < 0) ? -err : err;
            int32_t base = LF_BASE_SPEED - (LF_CURVE_SLOW * aerr) / 3500;
            if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;

            /* line to the right (err > 0) -> speed up left wheel */
            l = clamp16((int32_t)((float)base + corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            r = clamp16((int32_t)((float)base - corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            Motors_Set(l, r);
        } else if (n == validCount) {
            /* all black but not yet a junction/finish: keep going straight */
            l = r = LF_BASE_SPEED;
            Motors_Set(l, r);
        } else {
            /* line lost: at the edge = abrupt curve, spin toward it;
               near the centre = dead end, U-turn to the left */
            integ = 0.0f; fresh = true;
            st = ST_TURN; tState = now; turnArc = false; spinPhase = 0U;
            if (lastPos >= LF_CORNER_POS || lastPos <= -LF_CORNER_POS) {
                turnDir = (lastPos < 0) ? -1 : 1; why = "CURVE";
            } else {
                turnDir = LF_UTURN_DIR; why = "DEADEND";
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
