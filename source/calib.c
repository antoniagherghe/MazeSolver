/* Sensor calibration: black line on white background.
 *
 * Guided steps (press SW2 to go to the next step):
 *   1. All sensors over WHITE        -> white value + noise per sensor
 *   2. All sensors over BLACK        -> black value + noise per sensor
 *   3. Slide the line LEFT -> RIGHT  -> sensor order
 *   4. Report + recommended Config.h lines
 *   5. Live view for turning the threshold pots (RV1/RV2): '#' = line, '.' = white
 *
 * Works on the raw GPIO, so it does not depend on the SENSOR_* settings.
 */
#include "calib.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

#define SAMPLE_MS     1000U
#define NOISY_PCT     5U      /* more than 5 % of samples disagree = noisy */

typedef struct {
    uint16_t ones[2][8];
    uint16_t flips[2][8];
    uint16_t n;
} samp_t;

static void wait_sw2(const char *msg)
{
    PRINTF("\r\n>> %s\r\n   then press SW2\r\n", msg);
    uint32_t t = 0;
    while (!Sw2_WasPressed()) {
        if ((uint32_t)(Millis() - t) >= 150U) { t = Millis(); LedRed_Toggle(); }
    }
    LedRed_Set(true);
    DelayMs(300);   /* let the hand get away from the board */
}

static void sample(samp_t *s, uint32_t ms)
{
    uint8_t last[2] = { Sensors_ReadRow(0), Sensors_ReadRow(1) };
    for (int r = 0; r < 2; r++) for (int i = 0; i < 8; i++) { s->ones[r][i] = 0; s->flips[r][i] = 0; }
    s->n = 0;
    uint32_t t0 = Millis(), tl = 0;
    while ((uint32_t)(Millis() - t0) < ms) {
        if (Millis() == tl) continue;
        tl = Millis();
        for (int r = 0; r < 2; r++) {
            uint8_t v = Sensors_ReadRow((uint8_t)r);
            for (int i = 0; i < 8; i++) {
                if (v & (1U << i)) s->ones[r][i]++;
                if ((v ^ last[r]) & (1U << i)) s->flips[r][i]++;
            }
            last[r] = v;
        }
        s->n++;
    }
}

static uint8_t majority(const samp_t *s, int r, int i) { return (s->ones[r][i] * 2U > s->n) ? 1U : 0U; }
static bool noisy(const samp_t *s, int r, int i)
{
    uint32_t minority = s->ones[r][i] * 2U > s->n ? (uint32_t)(s->n - s->ones[r][i]) : s->ones[r][i];
    return minority * 100U > (uint32_t)s->n * NOISY_PCT;
}

/* Pot tuning view: both rows, raw pin level ('1' = pin high), printed on change + every 2 s */
static void live_view(uint8_t row, uint8_t lineVal)
{
    (void)row; (void)lineVal;
    PRINTF("\r\n=== LIVE VIEW (raw pins, index 0..7, '1' = pin high) ===\r\n");
    PRINTF("Turn RV1 / RV2 slowly and watch which sensors change.\r\n");
    PRINTF("Goal: sensors over white all show one value, sensors over black the other,\r\n");
    PRINTF("with the pot in the MIDDLE of the range where that is true.\r\n\r\n");
    uint8_t l0 = 0xA5, l1 = 0xA5; uint32_t t = 0, beat = 0;
    while (1) {
        uint8_t r0 = Sensors_ReadRow(0), r1 = Sensors_ReadRow(1);
        bool changed = (r0 != l0) || (r1 != l1);
        if ((changed && (uint32_t)(Millis() - t) >= 100U) || (uint32_t)(Millis() - beat) > 2000U) {
            t = beat = Millis();
            l0 = r0; l1 = r1;
            PRINTF("  S0x="); PrintBits(r0);
            PRINTF("   S1x="); PrintBits(r1);
            PRINTF("\r\n");
        }
        LedRed_Set(((r0 | r1) != 0U) && ((r0 & r1) != 0xFFU));   /* LED on = mixed readings */
    }
}

void Calib_Run(void)
{
    static samp_t W, B;
    Motors_Stop();
    PRINTF("\r\n=== SENSOR CALIBRATION (black line on white) ===\r\n");
    PRINTF("Needs the shield powered (battery + S1 ON); on USB alone the sensors may read nothing.\r\n");
    wait_sw2("Step 1/3: put ALL sensors over WHITE (no line), car at normal height");
    sample(&W, SAMPLE_MS);
    wait_sw2("Step 2/3: put ALL sensors over BLACK (wide black tape / black paper)");
    sample(&B, SAMPLE_MS);

    /* which row responds, and polarity */
    int resp[2] = { 0, 0 }, blackHigh[2] = { 0, 0 };
    for (int r = 0; r < 2; r++)
        for (int i = 0; i < 8; i++)
            if (majority(&W, r, i) != majority(&B, r, i)) { resp[r]++; if (majority(&B, r, i)) blackHigh[r]++; }
    int row = (resp[1] >= resp[0]) ? 1 : 0;
    uint8_t lineVal = (blackHigh[row] * 2 >= resp[row] && resp[row] > 0) ? 1U : 0U;

    PRINTF("\r\nPer sensor, row S%dx (W = white value, B = black value):\r\n", row);
    int bad = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t w = majority(&W, row, i), b = majority(&B, row, i);
        const char *st = "OK";
        if (w == b)                                   { st = (w ? "STUCK at 1 (dead / pot too far)" : "STUCK at 0 (dead / pot too far)"); bad++; }
        else if (noisy(&W, row, i) || noisy(&B, row, i)) { st = "NOISY (pot near threshold / height)"; bad++; }
        else if (b != lineVal)                        { st = "INVERTED vs the others (wiring?)"; bad++; }
        PRINTF("  S%d%d  W=%d B=%d  flips W=%3d B=%3d  %s\r\n", row, i, w, b,
               W.flips[row][i], B.flips[row][i], st);
    }
    PRINTF("Row S0x responding sensors: %d/8, row S1x: %d/8\r\n", resp[0], resp[1]);

    if (resp[row] == 0) {
        PRINTF("\r\nNo sensor changed between white and black.\r\n");
        PRINTF("-> Is the shield powered? Sensors at 3-5 mm? Pots RV1/RV2 at an end stop?\r\n");
        live_view((uint8_t)row, 1U);
    }

    /* order: slide the line left -> right */
    PRINTF("\r\n>> Step 3/3: put the car on WHITE, then slowly slide a black line\r\n");
    PRINTF("   under the sensors from the car's LEFT side to its RIGHT side\r\n");
    PRINTF("   (line parallel to the driving direction). Press SW2 when done.\r\n");
    uint32_t first[8] = { 0 };
    uint32_t t0 = Millis();
    while (!Sw2_WasPressed()) {
        uint8_t v = Sensors_ReadRow((uint8_t)row);
        uint8_t line = lineVal ? v : (uint8_t)~v;
        for (int i = 0; i < 8; i++)
            if ((line & (1U << i)) && first[i] == 0U) first[i] = Millis() - t0 + 1U;
    }
    /* rank by first-seen time */
    int order[8], n = 0;
    bool used[8] = { false };
    for (int k = 0; k < 8; k++) {
        int best = -1;
        for (int i = 0; i < 8; i++) if (!used[i] && first[i] && (best < 0 || first[i] < first[best])) best = i;
        if (best < 0) break;
        used[best] = true; order[n++] = best;
    }
    PRINTF("\r\nSensors saw the line in this order (left -> right): ");
    for (int k = 0; k < n; k++) PRINTF("%d ", order[k]);
    PRINTF(" (%d/8 sensors)\r\n", n);
    int up = 0, down = 0;
    for (int k = 1; k < n; k++) { if (order[k] > order[k - 1]) up++; else down++; }
    int reverse = (down > up) ? 1 : 0;
    if (n < 8) PRINTF("!! not all sensors saw the line: check the ones missing above\r\n");
    else if (up != 7 && down != 7) PRINTF("!! order is not monotonic: sensor wiring or slide was uneven, repeat\r\n");

    PRINTF("\r\n=== PUT THIS IN Config.h ===\r\n");
    PRINTF("#define SENSOR_ROW            %d\r\n", row);
    PRINTF("#define SENSOR_LINE_IS_HIGH   %d\r\n", lineVal);
    PRINTF("#define SENSOR_REVERSE_ORDER  %d\r\n", reverse);
    PRINTF("============================\r\n");
    if (bad) PRINTF("%d sensor(s) need attention, use the live view to tune the pots.\r\n", bad);

    live_view((uint8_t)row, lineVal);
}
