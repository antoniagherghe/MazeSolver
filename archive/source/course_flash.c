/* Course memory in internal flash, via the ROM flash API (fsl_flash, from the MCXN947 SDK,
 * same use as the SDK's romapi/flashiap example). It uses the second-to-last sector of the
 * 2 MB flash: far from the program (bank 0), so the program can keep running from bank 0
 * while bank 1 is written. Flashing the firmware does not touch that sector.
 * Layout: slot 0 = plan (route for try 2), slots 1..7 = the last 7 raw try-1 recordings,
 * each with a run number (seq); a new one overwrites the oldest. Read it over USB with
 * tools/course_read.py. */
#include "course.h"
#include "fsl_flash.h"
#include "fsl_device_registers.h"
#include <string.h>

#define CRS_SECTOR_FROM_END   2U
#define CRS_SLOT_BYTES        1024U      /* one record, multiple of the 128-byte flash page */
#define CRS_SLOTS             8U         /* 8 KB sector: plan + 7 recordings */
#define CRS_IMAGE_BYTES       (CRS_SLOTS * CRS_SLOT_BYTES)

static flash_config_t s_flash;
static bool s_init;
static uint32_t s_addr, s_sector;
static uint32_t s_buf[CRS_IMAGE_BYTES / 4U];

typedef char crs_size_check[(sizeof(crs_plan_t) <= CRS_SLOT_BYTES) ? 1 : -1];

static bool flash_setup(void)
{
    if (s_init) return true;
    uint32_t base = 0, total = 0;
    memset(&s_flash, 0, sizeof(s_flash));
    if (FLASH_Init(&s_flash) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashBlockBaseAddr, &base) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashSectorSize, &s_sector) != kStatus_Success) return false;
    if (FLASH_GetProperty(&s_flash, kFLASH_PropertyPflashTotalSize, &total) != kStatus_Success) return false;
    if (s_sector < CRS_IMAGE_BYTES) return false;      /* the layout needs one 8 KB sector */
    s_addr = base + total - CRS_SECTOR_FROM_END * s_sector;
    s_init = true;
    return true;
}

/* after a write, make sure reads see the new data (as in the SDK example) */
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

static bool load_slot(uint32_t addr, crs_plan_t *p)
{
    /* an erased area reads as 0xFF; a never-written one may fault on ECC, so check first */
    if (FLASH_VerifyErase(&s_flash, addr, CRS_SLOT_BYTES) == kStatus_Success) return false;
    memcpy(p, (const void *)addr, sizeof(*p));
    return Course_IsValid(p);
}

static crs_plan_t s_tmp;

/* newest recording: its slot (1..7, 0 = none) and run number */
static uint32_t newest_raw(uint16_t *seq)
{
    uint32_t best = 0U;
    *seq = 0U;
    for (uint32_t k = 1U; k < CRS_SLOTS; k++) {
        if (!load_slot(s_addr + k * CRS_SLOT_BYTES, &s_tmp)) continue;
        if (best == 0U || (int16_t)(s_tmp.seq - *seq) > 0) { best = k; *seq = s_tmp.seq; }
    }
    return best;
}

bool Course_Save(const crs_plan_t *raw, const crs_plan_t *plan)
{
    if (!flash_setup()) return false;
    /* start from what is stored (empty slots stay erased), then put the new records in */
    memset(s_buf, 0xFF, sizeof(s_buf));
    for (uint32_t k = 0U; k < CRS_SLOTS; k++) {
        uint32_t a = s_addr + k * CRS_SLOT_BYTES;
        if (load_slot(a, &s_tmp)) memcpy((uint8_t *)s_buf + k * CRS_SLOT_BYTES, &s_tmp, sizeof(s_tmp));
    }
    if (raw) {
        uint16_t seq = 0U;
        uint32_t k = newest_raw(&seq);
        k = (k == 0U) ? 1U : (k % (CRS_SLOTS - 1U)) + 1U;          /* next slot in the ring */
        crs_plan_t *dst = (crs_plan_t *)((uint8_t *)s_buf + k * CRS_SLOT_BYTES);
        memset(dst, 0xFF, CRS_SLOT_BYTES);
        memcpy(dst, raw, sizeof(*raw));
        dst->seq = (uint16_t)(seq + 1U);
        Course_Seal(dst);
    }
    if (plan) memcpy((uint8_t *)s_buf, plan, sizeof(*plan));

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    status_t st = FLASH_Erase(&s_flash, s_addr, s_sector, kFLASH_ApiEraseKey);
    if (st == kStatus_Success) st = FLASH_Program(&s_flash, s_addr, (uint8_t *)s_buf, CRS_IMAGE_BYTES);
    flash_caches_clear();
    if (primask == 0U) __enable_irq();
    if (st != kStatus_Success) return false;

    return memcmp((const void *)s_addr, s_buf, CRS_IMAGE_BYTES) == 0;
}

void Course_Load(crs_plan_t *raw, bool *rawOk, crs_plan_t *plan, bool *planOk)
{
    *rawOk = false; *planOk = false;
    if (!flash_setup()) return;
    *planOk = load_slot(s_addr, plan);
    uint16_t seq = 0U;
    uint32_t k = newest_raw(&seq);
    if (k != 0U) *rawOk = load_slot(s_addr + k * CRS_SLOT_BYTES, raw);
}
