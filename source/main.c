#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "hbridge.h"
#include "Config.h"
#include "board_io.h"
#include "hw_test.h"
#include "line_follow.h"
#include "maze_run.h"
#include "calib.h"
#include "spin_test.h"

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    /* Channel 1: PWM CTIMER0 MAT1 (P0_25), DIR P0_24
       Channel 2: PWM CTIMER0 MAT2 (P0_26), DIR P0_27 */
    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);
    HbridgeSpeed(&g_hbridge, 0, 0);   /* peripherals start at 50 % duty: stop now */

    BoardIO_Init();
    DelayMs(100);

#if APP_MODE == APP_MODE_HWTEST
    HwTest_Run();
#elif APP_MODE == APP_MODE_LINEFOLLOW
    LineFollow_Run();
#elif APP_MODE == APP_MODE_MAZE
    MazeRun();
#elif APP_MODE == APP_MODE_CALIB
    Calib_Run();
#elif APP_MODE == APP_MODE_SPINTEST
    SpinTest_Run();
#else
#error "Set APP_MODE in Config.h"
#endif

    while (1) { }
}
