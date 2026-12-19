/* PD line follower for 8 digital sensors.
 *  - Press SW2 to start (LED blinks fast during the start delay), press again to stop.
 *  - Line position: average of active sensors, -3500 (left) .. +3500 (right).
 *  - Line lost: pivot toward the side it was last seen; stop after LF_LOST_TIMEOUT_MS.
 */
#include "line_follow.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

typedef enum { ST_IDLE, ST_ARMING, ST_RUN, ST_LOST } lf_state_t;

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

void LineFollow_Run(void)
{
    lf_state_t st = ST_IDLE;
    uint32_t tLoop = 0, tState = 0, tSeen = 0, tPrint = 0, tLed = 0;
    int32_t err = 0, prevErr = 0, lastSide = 0;
    int16_t l = 0, r = 0;

    Motors_Stop();
#if DEBUG_PRINT
    PRINTF("\r\n=== LINE FOLLOW ===\r\nPress SW2 to start / stop.\r\n");
#endif

    while (1) {
        uint32_t now = Millis();
        bool btn = Sw2_WasPressed();

        if (btn) {
            if (st == ST_IDLE) {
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
            LedRed_Set(st == ST_RUN);
        }

        if (st == ST_ARMING && (uint32_t)(now - tState) >= LF_START_DELAY_MS) {
            st = ST_RUN; tSeen = now; prevErr = 0;
#if DEBUG_PRINT
            PRINTF("GO\r\n");
#endif
        }

        if ((uint32_t)(now - tLoop) < LF_LOOP_MS) continue;
        tLoop = now;

        if (st != ST_RUN && st != ST_LOST) continue;

        uint8_t bits = Sensors_ReadLine();
        int32_t pos = 0;
        uint8_t n = line_position(bits, &pos);

        if (n > 0U && n < 8U) {
            /* normal tracking */
            st = ST_RUN;
            tSeen = now;
            err = pos;
            if (err < -500) lastSide = -1; else if (err > 500) lastSide = 1;

            float corr = LF_KP * (float)err / 1000.0f
                       + LF_KD * (float)(err - prevErr) / 1000.0f;
            prevErr = err;

            /* line to the right (err > 0) -> speed up left wheel */
            l = clamp16((int32_t)(LF_BASE_SPEED + corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            r = clamp16((int32_t)(LF_BASE_SPEED - corr), -LF_MAX_SPEED, LF_MAX_SPEED);
            Motors_Set(l, r);
        } else if (n == 8U) {
            /* all sensors on: crossing / start-finish marker -> go straight */
            tSeen = now;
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
            if (lastSide >= 0) { l = LF_SEARCH_SPEED;  r = -LF_SEARCH_SPEED; }
            else               { l = -LF_SEARCH_SPEED; r = LF_SEARCH_SPEED;  }
            Motors_Set(l, r);
        }

#if DEBUG_PRINT
        if ((uint32_t)(now - tPrint) >= LF_TELEMETRY_MS) {
            tPrint = now;
            PRINTF("S="); PrintBits(bits);
            PRINTF(" pos=%5d L=%4d R=%4d %s\r\n", (int)pos, l, r, st == ST_LOST ? "LOST" : "");
        }
#else
        (void)tPrint;
#endif
    }
}
