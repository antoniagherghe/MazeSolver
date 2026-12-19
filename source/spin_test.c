/* Spin / U-turn test mode (APP_MODE_SPINTEST). Runs on the floor, no debugger needed.
 *
 *   SW2 = run the NEXT test, SW3 = run the SAME test again.
 *   Before each test the red LED blinks the test number, then the test runs for 2 s
 *   (tests 10-11 run until the line is under the middle of the bar, max 4 s).
 *
 *    1  spin RIGHT 30   (left fwd, right back)  both wheels in their "strong" mode
 *    2  spin LEFT  30   (left back, right fwd)  both wheels in their "weak" mode
 *    3  spin RIGHT 45
 *    4  spin LEFT  45
 *    5  left wheel  alone BACKWARD 40   (weak mode)
 *    6  right wheel alone FORWARD  40   (weak mode)
 *    7  left wheel  alone FORWARD  40   (strong mode)
 *    8  right wheel alone BACKWARD 40   (strong mode)
 *    9  spin LEFT 30, weak mode boosted: each wheel at 30 + SPIN_TEST_BOOST
 *   10  U-turn RIGHT on the line at LF_SPIN_SPEED (stops with the line in the middle)
 *   11  U-turn LEFT  on the line at LF_SPIN_SPEED
 *
 * Speeds are the same numbers the line follower uses (Motors_Set, with MOTOR_MIN_DUTY).
 */
#include "spin_test.h"
#include "board_io.h"
#include "Config.h"

#define TEST_COUNT       11U
#define TEST_RUN_MS      2000U
#define UTURN_MAX_MS     4000U
#define UTURN_MIN_MS     300U
#define SPIN_TEST_BOOST  15

static void blink_number(uint8_t n)
{
    LedRed_Set(false);
    DelayMs(400);
    for (uint8_t i = 0; i < n; i++) {
        LedRed_Set(true);  DelayMs(200);
        LedRed_Set(false); DelayMs(250);
    }
    DelayMs(500);
}

static void stop(void)
{
    Motors_Brake(); DelayMs(100); Motors_Stop();
}

static void run_for(int16_t l, int16_t r, uint32_t ms)
{
    LedRed_Set(true);
    Motors_Set(l, r);
    DelayMs(ms);
    stop();
    LedRed_Set(false);
}

/* spin until the line is under the middle of the bar */
static void uturn(int dir)
{
    uint8_t valid = Sensors_ValidMask();
    uint8_t centre = (uint8_t)(0x3CU & valid);
    int16_t sp = LF_SPIN_SPEED;
    uint32_t t0 = Millis();
    LedRed_Set(true);
    Motors_Set((int16_t)(dir < 0 ? -sp : sp), (int16_t)(dir < 0 ? sp : -sp));
    while ((uint32_t)(Millis() - t0) < UTURN_MAX_MS) {
        if ((uint32_t)(Millis() - t0) >= UTURN_MIN_MS && (Sensors_ReadLine() & centre) != 0U) break;
    }
    stop();
    LedRed_Set(false);
}

static void run_test(uint8_t n)
{
    blink_number(n);
    switch (n) {
    case 1:  run_for( 30, -30, TEST_RUN_MS); break;
    case 2:  run_for(-30,  30, TEST_RUN_MS); break;
    case 3:  run_for( 45, -45, TEST_RUN_MS); break;
    case 4:  run_for(-45,  45, TEST_RUN_MS); break;
    case 5:  run_for(-40,   0, TEST_RUN_MS); break;
    case 6:  run_for(  0,  40, TEST_RUN_MS); break;
    case 7:  run_for( 40,   0, TEST_RUN_MS); break;
    case 8:  run_for(  0, -40, TEST_RUN_MS); break;
    case 9:  run_for(-(30 + SPIN_TEST_BOOST), 30 + SPIN_TEST_BOOST, TEST_RUN_MS); break;
    case 10: uturn(1);  break;
    case 11: uturn(-1); break;
    default: break;
    }
}

void SpinTest_Run(void)
{
    uint8_t n = 0;
    Motors_Stop();
    while (1) {
        /* idle: short blink every 2 s so it is clear the test mode is running */
        LedRed_Set((Millis() % 2000U) < 60U);
        if (Sw2_WasPressed()) {
            n = (uint8_t)(n % TEST_COUNT + 1U);
            run_test(n);
        } else if (Sw3_WasPressed() && n != 0U) {
            run_test(n);
        }
    }
}
