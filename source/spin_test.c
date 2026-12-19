/* Spin / U-turn test mode (APP_MODE_SPINTEST). Runs on the floor, no debugger needed.
 *
 *   SW2 = run the NEXT test, SW3 = run the SAME test again.
 *   Before each test the red LED blinks the test number, then the test runs.
 *   All tests use Motors_Set, so MOTOR_MIN_DUTY and MOTOR_WEAK_GAIN apply.
 *
 *   1  drive FORWARD 35 for 2 s, no steering    -> must go straight (wheel balance)
 *   2  drive BACKWARD 35 for 2 s, no steering   -> must go straight
 *   3  spin RIGHT at LF_SPIN_SPEED for 3 s      -> slow, in place
 *   4  spin LEFT  at LF_SPIN_SPEED for 3 s      -> same speed as 3, in place
 *   5  spin RIGHT 30 for 2 s                    -> compare with the first test run
 *   6  spin LEFT  30 for 2 s                    -> must now match 5
 *   7  U-turn RIGHT on the line (stops with the line in the middle, max 6 s)
 *   8  U-turn LEFT  on the line
 */
#include "spin_test.h"
#include "board_io.h"
#include "Config.h"

#define TEST_COUNT       8U
#define UTURN_MAX_MS     6000U
#define UTURN_MIN_MS     400U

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

/* spin from standstill until the line is under the middle of the bar */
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
    case 1: run_for( 35,  35, 2000U); break;
    case 2: run_for(-35, -35, 2000U); break;
    case 3: run_for( LF_SPIN_SPEED, -LF_SPIN_SPEED, 3000U); break;
    case 4: run_for(-LF_SPIN_SPEED,  LF_SPIN_SPEED, 3000U); break;
    case 5: run_for( 30, -30, 2000U); break;
    case 6: run_for(-30,  30, 2000U); break;
    case 7: uturn(1);  break;
    case 8: uturn(-1); break;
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
