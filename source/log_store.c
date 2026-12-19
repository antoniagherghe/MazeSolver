/* Writes the run log to flash bank 1 with the ROM flash API (drivers/fsl_flash.*).
 * The program runs from bank 0, so this never touches it, and flashing a new program
 * does not erase the log. Interrupts are off during the write (about a second). */
#include "run_log.h"
#include "fsl_flash.h"
#include "fsl_common.h"

static flash_config_t s_flash;

bool LogStore_Save(const uint8_t *data, uint32_t bytes)
{
    if (bytes > LOG_FLASH_SIZE) return false;
    uint32_t primask = DisableGlobalIRQ();
    bool ok = FLASH_Init(&s_flash) == kStatus_Success
           && FLASH_Erase(&s_flash, LOG_FLASH_ADDR, LOG_FLASH_SIZE, kFLASH_ApiEraseKey) == kStatus_Success
           && FLASH_Program(&s_flash, LOG_FLASH_ADDR, (uint8_t *)(uintptr_t)data, bytes) == kStatus_Success;
    EnableGlobalIRQ(primask);
    return ok;
}
