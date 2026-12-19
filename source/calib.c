/* Sensor calibration, black line on white (rewritten).
 *
 * Flow (only SW2 is used):
 *
 *   LIVE  (starts here, always running)
 *     Prints both sensor groups when they change, plus a status line every 2 s:
 *       [S1x ..##.... seen both: 11111111]   <- '1' = this sensor has shown black AND white
 *     '#' = pin reads 1, '.' = pin reads 0 (raw, no settings applied).
 *     Use it to tune RV1 / RV2: slide the line around until every sensor of the bar
 *     shows "seen both" = 1 and nothing flickers while the car is still.
 *     Red LED on = group S1x shows a mix of values.
 *
 *   SW3 -> ADC VIEW (SensorAdc_View): pin voltages as 0..4095, SW3 again to come back.
 *
 *   SW2 -> SWEEP
 *     Put the car on white, slowly slide a black line under the bar from the car's LEFT
 *     to its RIGHT, then press SW2 again.
 *     It works out which group is the bar, whether the line reads 1 or 0, and the sensor
 *     order, then prints the three lines to copy into Config.h. Back to LIVE.
 *
 * Works on raw GPIO, independent of the SENSOR_* settings.
 */
#include "calib.h"
#include "sensor_adc.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

#define LIVE_STATUS_MS   2000U
#define LIVE_MIN_GAP_MS  100U

static void print_group(uint8_t v)
{
    for (uint8_t i = 0; i < 8U; i++) PRINTF("%c", (v & (1U << i)) ? '#' : '.');
}

static void print_bits(uint8_t v)
{
    for (uint8_t i = 0; i < 8U; i++) PRINTF("%c", (v & (1U << i)) ? '1' : '0');
}

static uint8_t popcount8(uint8_t v)
{
    uint8_t n = 0;
    while (v) { n = (uint8_t)(n + (v & 1U)); v >>= 1; }
    return n;
}

static void print_help(void)
{
    PRINTF("\r\n=== SENSOR CALIBRATION (black line on white) ===\r\n");
    PRINTF("Shield must be powered (battery in, S1 ON).\r\n");
    PRINTF("Index 0..7 left to right, '#' = pin 1, '.' = pin 0.\r\n");
    PRINTF("1) Tune RV1/RV2 until every sensor of the bar shows 'seen both' = 1\r\n");
    PRINTF("   and the readings are steady when the car is still.\r\n");
    PRINTF("2) Press SW2, slide a black line LEFT -> RIGHT under the bar, press SW2 again.\r\n");
    PRINTF("SW3 = ADC view of the pins (0..4095), SW3 again to come back.\r\n\r\n");
}

/* ---------- sweep: returns after the second SW2 press ---------- */
static void sweep(void)
{
    uint32_t votes1[2] = { 0, 0 }, votes0[2] = { 0, 0 };
    uint8_t  seen0[2] = { 0, 0 }, seen1[2] = { 0, 0 };
    static uint32_t firstAny[2][8][2];          /* [group][sensor][value]: first ms seen */
    for (int g = 0; g < 2; g++) for (int i = 0; i < 8; i++) { firstAny[g][i][0] = 0; firstAny[g][i][1] = 0; }

    PRINTF("\r\n>> SWEEP: car on white, slide the black line slowly from the car's LEFT\r\n");
    PRINTF("   to its RIGHT under the bar. Press SW2 when done.\r\n");

    uint32_t t0 = Millis(), tl = 0, tLed = 0;
    while (!Sw2_WasPressed()) {
        uint32_t now = Millis();
        if (now == tl) continue;
        tl = now;
        if ((uint32_t)(now - tLed) >= 120U) { tLed = now; LedRed_Toggle(); }

        for (int g = 0; g < 2; g++) {
            uint8_t v = Sensors_ReadRow((uint8_t)g);
            seen0[g] |= (uint8_t)~v;
            seen1[g] |= v;
            uint8_t ones = popcount8(v);
            /* a line covers 1..3 sensors: the minority value is the line */
            if (ones >= 1U && ones <= 3U) votes1[g]++;
            if (ones >= 5U && ones <= 7U) votes0[g]++;
            for (int i = 0; i < 8; i++) {
                int b = (v >> i) & 1;
                if (firstAny[g][i][b] == 0U) firstAny[g][i][b] = now - t0 + 1U;
            }
        }
    }
    LedRed_Set(false);

    /* which group responded more */
    uint8_t resp[2] = { popcount8((uint8_t)(seen0[0] & seen1[0])), popcount8((uint8_t)(seen0[1] & seen1[1])) };
    int g = (resp[1] >= resp[0]) ? 1 : 0;
    uint8_t lineHigh = (votes1[g] >= votes0[g]) ? 1U : 0U;

    /* order in which sensors first showed the line value */
    uint32_t first[8];
    for (int i = 0; i < 8; i++) first[i] = firstAny[g][i][lineHigh];
    int order[8], n = 0;
    bool used[8] = { false };
    for (int k = 0; k < 8; k++) {
        int best = -1;
        for (int i = 0; i < 8; i++)
            if (!used[i] && first[i] && (best < 0 || first[i] < first[best])) best = i;
        if (best < 0) break;
        used[best] = true;
        order[n++] = best;
    }
    int up = 0, down = 0;
    for (int k = 1; k < n; k++) { if (order[k] > order[k - 1]) up++; else down++; }

    PRINTF("\r\n=== RESULT ===\r\n");
    PRINTF("Group S0x: %d/8 sensors saw black and white\r\n", resp[0]);
    PRINTF("Group S1x: %d/8 sensors saw black and white\r\n", resp[1]);
    PRINTF("Bar = group S%dx, line reads %d, order seen (left -> right): ", g, lineHigh);
    for (int k = 0; k < n; k++) PRINTF("%d ", order[k]);
    PRINTF("\r\n");

    bool ok = true;
    if (resp[g] < 8U) {
        ok = false;
        PRINTF("!! Not all 8 sensors changed. Never changed: ");
        uint8_t bad = (uint8_t)~(seen0[g] & seen1[g]);
        for (int i = 0; i < 8; i++) if (bad & (1U << i)) PRINTF("S%d%d ", g, i);
        PRINTF("\r\n   -> retune RV1/RV2 or check those sensors, then sweep again.\r\n");
    }
    if (n == 8 && up != 7 && down != 7) {
        ok = false;
        PRINTF("!! Order is not monotonic: slide slower and straighter, then sweep again.\r\n");
    }
    if (votes1[g] + votes0[g] < 50U) {
        ok = false;
        PRINTF("!! Hardly any samples with a single line under the bar: slide slower.\r\n");
    }

    PRINTF("\r\n--- Config.h %s---\r\n", ok ? "" : "(check the warnings above) ");
    PRINTF("#define SENSOR_ROW            %d\r\n", g);
    PRINTF("#define SENSOR_LINE_IS_HIGH   %d\r\n", lineHigh);
    PRINTF("(order: %s. Set SENSOR_MAP with the SW3 sweep in LINEFOLLOW mode, see README)\r\n",
           (down > up) ? "S<row>7 on the left" : "S<row>0 on the left");
    PRINTF("---------------\r\n");
    PRINTF("Back to LIVE. Press SW2 to sweep again.\r\n\r\n");
}

/* ---------- live view ---------- */
void Calib_Run(void)
{
    Motors_Stop();
    print_help();

    uint8_t seen0[2] = { 0, 0 }, seen1[2] = { 0, 0 };
    uint8_t last[2] = { 0xA5, 0xA5 };
    uint32_t tPrint = 0, tStatus = 0;

    while (1) {
        uint32_t now = Millis();
        uint8_t v[2] = { Sensors_ReadRow(0), Sensors_ReadRow(1) };
        for (int g = 0; g < 2; g++) { seen0[g] |= (uint8_t)~v[g]; seen1[g] |= v[g]; }

        bool changed = (v[0] != last[0]) || (v[1] != last[1]);
        if (changed && (uint32_t)(now - tPrint) >= LIVE_MIN_GAP_MS) {
            tPrint = now;
            last[0] = v[0]; last[1] = v[1];
            PRINTF("  S0x "); print_group(v[0]);
            PRINTF("   S1x "); print_group(v[1]);
            PRINTF("\r\n");
        }
        if ((uint32_t)(now - tStatus) >= LIVE_STATUS_MS) {
            tStatus = now;
            PRINTF("  [S0x "); print_group(v[0]); PRINTF(" seen both: "); print_bits((uint8_t)(seen0[0] & seen1[0]));
            PRINTF("]  [S1x "); print_group(v[1]); PRINTF(" seen both: "); print_bits((uint8_t)(seen0[1] & seen1[1]));
            PRINTF("]\r\n");
        }

        LedRed_Set(v[1] != 0x00U && v[1] != 0xFFU);

        if (Sw3_WasPressed()) {
            SensorAdc_View();
            last[0] = last[1] = 0xA5;
        }

        if (Sw2_WasPressed()) {
            sweep();
            seen0[0] = seen0[1] = seen1[0] = seen1[1] = 0;   /* fresh stats after each sweep */
            last[0] = last[1] = 0xA5;
        }
    }
}
