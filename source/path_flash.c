/* Maze path in internal flash, via the ROM flash API (fsl_flash, from the MCXN947 SDK).
 * Uses the second-to-last sector of the 2 MB flash (bank 1, far from the program), so
 * re-flashing the firmware keeps the stored path. Only a finished try 1 is saved, so a
 * failed run never overwrites a good path. */
#include "path.h"
#include "fsl_flash.h"
#include "fsl_device_registers.h"
#include <string.h>

#define PATH_SECTOR_FROM_END  2U
#define PATH_IMAGE_BYTES      2048U     /* multiple of the 128-byte flash page */

static flash_config_t s_flash;
static bool s_init;
static uint32_t s_addr, s_sector;
static uint32_t s_buf[PATH_IMAGE_BYTES / 4U];

typedef char path_size_check[(sizeof(path_rec_t) <= PATH_IMAGE_BYTES) ? 1 : -1];

static bool flash_setup(void)
{
    if (s_init) return true;
    uint32_t base = 0, total = 0;
    memset(&s_flash, 0, sizeof(s_flash));
    if (FLASH_Init(&s_flash) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashBlockBaseAddr, &base) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashSectorSize, &s_sector) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashTotalSize, &total) != kStatus_Success) return false;
    if (s_sector < PATH_IMAGE_BYTES) return false;
    s_addr = base + total - PATH_SECTOR_FROM_END * s_sector;
    s_init = true;
    return true;
}

/* after a write, make sure reads see the new data (as in the SDK romapi example) */
static void flash_caches_clear(void)
{
    if (((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_MBECC_ERR_INST_MASK) == 0U) &&
        ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_MBECC_ERR_DATA_MASK) == 0U)) {
        if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK) == 0U) {
            SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
            SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
        }
        if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK) == 0U) {
            SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
            SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
        }
    }
    if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_FLASH_CACHE_MASK) == 0U) {
        SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_CLR_FLASH_CACHE_MASK;
        SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_CLR_FLASH_CACHE_MASK;
    }
    if ((SYSCON->LPCAC_CTRL & SYSCON_LPCAC_CTRL_DIS_LPCAC_MASK) == 0U) {
        SYSCON->LPCAC_CTRL |= SYSCON_LPCAC_CTRL_CLR_LPCAC_MASK;
        SYSCON->LPCAC_CTRL &= ~SYSCON_LPCAC_CTRL_CLR_LPCAC_MASK;
    }
}

bool Path_Save(const path_rec_t *p)
{
    if (!flash_setup()) return false;
    memset(s_buf, 0xFF, sizeof(s_buf));
    memcpy(s_buf, p, sizeof(*p));

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    status_t st = FLASH_Erase(&s_flash, s_addr, s_sector, kFLASH_ApiEraseKey);
    if (st == kStatus_Success) st = FLASH_Program(&s_flash, s_addr, (uint8_t *)s_buf, PATH_IMAGE_BYTES);
    flash_caches_clear();
    if (primask == 0U) __enable_irq();
    if (st != kStatus_Success) return false;
    return memcmp((const void *)s_addr, s_buf, PATH_IMAGE_BYTES) == 0;
}

bool Path_Load(path_rec_t *p)
{
    if (!flash_setup()) return false;
    /* an erased sector reads as 0xFF; a never-written one may fault on ECC, so check first */
    if (FLASH_VerifyErase(&s_flash, s_addr, PATH_IMAGE_BYTES) == kStatus_Success) return false;
    memcpy(p, (const void *)s_addr, sizeof(*p));
    return Path_IsValid(p);
}
