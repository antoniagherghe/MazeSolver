/* Hardware test
 *  - Red LED blinks (firmware alive)
 *  - Both sensor rows printed every 200 ms
 *  - Press SW2: motor test sequence (LIFT THE WHEELS FIRST)
 */
#include "hw_test.h"
#include "board_io.h"
#include "Config.h"
#include "fsl_debug_console.h"

static void motor_step(const char *what, int16_t l, int16_t r)
{
    PRINTF("  %-34s L=%4d R=%4d\r\n", what, l, r);
    Motors_Set(l, r);
    DelayMs(HWTEST_STEP_MS);
    Motors_Stop();
    DelayMs(500);
}

static void motor_test(void)
{
    const int16_t s = HWTEST_MOTOR_SPEED;
    PRINTF("\r\n=== MOTOR TEST (wheels in the air!) ===\r\n");
    PRINTF("Watch each step and note what REALLY happens.\r\n");
    PRINTF("No battery? Wheels can't move, but the GREEN LED shows motor 2's\r\n");
    PRINTF("direction pin (P0_27): ON = forward, OFF = backward. With a multimeter,\r\n");
    PRINTF("PWM pins P0_25 / P0_26 average ~%d %% of 3.3 V forward, ~%d %% backward, 0 V stopped.\r\n",
           HWTEST_MOTOR_SPEED, 100 - HWTEST_MOTOR_SPEED);
    LedRed_Set(true);
    DelayMs(1000);
    motor_step("1. LEFT wheel forward",   s,  0);
    motor_step("2. LEFT wheel backward", -s,  0);
    motor_step("3. RIGHT wheel forward",  0,  s);
    motor_step("4. RIGHT wheel backward", 0, -s);
    motor_step("5. BOTH forward",         s,  s);
    motor_step("6. Spin in place (left fwd, right back)", s, -s);
    PRINTF("  7. Brake test: both forward then BRAKE\r\n");
    Motors_Set(s, s);
    DelayMs(HWTEST_STEP_MS);
    Motors_Brake();
    DelayMs(500);
    Motors_Stop();
    LedRed_Set(false);
    PRINTF("=== MOTOR TEST DONE ===\r\n");
    PRINTF("Wrong wheel?      -> change MOTOR_LEFT_CHANNEL in Config.h\r\n");
    PRINTF("Wrong direction?  -> set MOTOR_LEFT/RIGHT_INVERT in Config.h\r\n\r\n");
}

void HwTest_Run(void)
{
    PRINTF("\r\n=== HW TEST ===\r\n");
    PRINTF("Red LED blinks = firmware running.\r\n");
    PRINTF("Sensor bits are printed index 0..7 left to right.\r\n");
    PRINTF("Move black tape / white paper under each sensor (3-5 mm).\r\n");
    PRINTF("Press SW2 to run the motor test.\r\n\r\n");

    Motors_Stop();
    uint32_t tPrint = 0, tLed = 0;
    uint8_t lastR0 = 0xFF, lastR1 = 0xFF;

    while (1) {
        uint32_t now = Millis();

        if ((uint32_t)(now - tLed) >= 250U) {
            tLed = now;
            LedRed_Toggle();
        }

        if ((uint32_t)(now - tPrint) >= 200U) {
            tPrint = now;
            uint8_t r0 = Sensors_ReadRow(0);
            uint8_t r1 = Sensors_ReadRow(1);
            /* print on change, plus a heartbeat every ~2 s */
            static uint8_t beat = 0;
            if (r0 != lastR0 || r1 != lastR1 || ++beat >= 10U) {
                beat = 0;
                PRINTF("S0x=");  PrintBits(r0);
                PRINTF("  S1x="); PrintBits(r1);
                PRINTF("  SW2=%d\r\n", Sw2_IsPressed() ? 1 : 0);
                lastR0 = r0; lastR1 = r1;
            }
        }

        if (Sw2_WasPressed()) {
            motor_test();
        }
    }
}
