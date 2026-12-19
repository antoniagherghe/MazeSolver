/* Raw ADC view of the line sensor pins (register-level LPADC, no SDK driver needed).
 *
 * The 16 sensor pins are LM339 comparator outputs. The analog IR voltage itself
 * does not reach the MCU, so these readings show the comparator output level
 * (near 0 or near 4095). To see the real sensor voltage use a multimeter on the
 * LM339 inputs (see README / context.md).
 */
#include "sensor_adc.h"
#include "board_io.h"
#include "pin_mux.h"
#include "fsl_device_registers.h"
#include "fsl_clock.h"
#include "fsl_reset.h"
#include "fsl_debug_console.h"

#define SIDE_A 0U
#define SIDE_B 1U

typedef struct {
    ADC_Type *adc;      /* NULL = no ADC channel on this pin */
    uint8_t   ch;
    uint8_t   side;
    PORT_Type *port;
    uint8_t   pin;
} adc_pin_t;

#define NOADC(name) { NULL, 0U, 0U, BOARD_INITPINS_##name##_PORT, BOARD_INITPINS_##name##_PIN }
#define ADCP(name, a, c, s) { a, c, s, BOARD_INITPINS_##name##_PORT, BOARD_INITPINS_##name##_PIN }

static const adc_pin_t s_pins[2][8] = {
    {   /* S00..S07 */
        ADCP(S00, ADC0, 23U, SIDE_B),   /* P0_31 ADC0_B23 */
        ADCP(S01, ADC0, 18U, SIDE_A),   /* P1_2  ADC0_A18 */
        NOADC(S02),                      /* P2_7  no ADC   */
        ADCP(S03, ADC0, 22U, SIDE_B),   /* P0_30 ADC0_B22 */
        ADCP(S04, ADC1, 23U, SIDE_A),   /* P1_23 ADC1_A23 */
        ADCP(S05, ADC0, 21U, SIDE_B),   /* P0_29 ADC0_B21 */
        ADCP(S06, ADC0, 4U,  SIDE_A),   /* P4_2  ADC0_A4  */
        ADCP(S07, ADC0, 4U,  SIDE_B),   /* P4_3  ADC0_B4  */
    },
    {   /* S10..S17 */
        NOADC(S10),                      /* P3_21 */
        NOADC(S11),                      /* P3_19 */
        NOADC(S12),                      /* P3_17 */
        NOADC(S13),                      /* P3_18 */
        ADCP(S14, ADC1, 21U, SIDE_A),   /* P1_21 ADC1_A21 */
        NOADC(S15),                      /* P3_20 */
        ADCP(S16, ADC0, 5U,  SIDE_B),   /* P4_13 ADC0_B5  */
        NOADC(S17),                      /* P3_16 */
    },
};

static bool s_init;
static bool s_calOk[2];

/* Offset calibration (as LPADC_DoOffsetCalibration in the SDK). Returns false on timeout. */
static bool adc_calibrate(ADC_Type *adc)
{
    uint32_t t0 = Millis();
    adc->CTRL |= ADC_CTRL_CALOFS_MASK;
    while ((adc->STAT & ADC_STAT_CAL_RDY_MASK) == 0U) {
        if ((uint32_t)(Millis() - t0) > 100U) return false;
    }
    return true;
}

static void adc_setup(ADC_Type *adc)
{
    adc->CTRL = ADC_CTRL_RST_MASK;                         /* reset all registers */
    adc->CTRL = 0U;
    adc->CTRL = ADC_CTRL_RSTFIFO0_MASK | ADC_CTRL_RSTFIFO1_MASK;
    adc->CTRL = 0U;
    adc->CFG  = ADC_CFG_PUDLY(0x80U)     /* power-up delay */
              | ADC_CFG_REFSEL(2U)       /* option 3 = VDDA (3.3 V) */
              | ADC_CFG_PWRSEL(0U)
              | ADC_CFG_PWREN(1U);       /* keep analog powered */
    adc->PAUSE    = 0U;
    adc->FCTRL[0] = 0U;
    adc->TCTRL[0] = ADC_TCTRL_TCMD(1U);  /* software trigger 0 -> CMD1 */
    adc->CTRL = ADC_CTRL_ADCEN_MASK;
}

void SensorAdc_Init(void)
{
    if (s_init) return;
    /* Turn on VREF (SPC active config bit 0), as NXP's FRDM-MCXN947 ADC examples do.
       Without it the ADC returns a constant mid-scale value. */
    SPC0->ACTIVE_CFG1 |= 0x1U;
    CLOCK_SetClkDiv(kCLOCK_DivAdc0Clk, 2U);        /* FRO_HF 48 MHz / 2 */
    CLOCK_AttachClk(kFRO_HF_to_ADC0);
    CLOCK_EnableClock(kCLOCK_Adc0);
    RESET_ReleasePeripheralReset(kADC0_RST_SHIFT_RSTn);

    CLOCK_SetClkDiv(kCLOCK_DivAdc1Clk, 2U);
    CLOCK_AttachClk(kFRO_HF_to_ADC1);
    CLOCK_EnableClock(kCLOCK_Adc1);
    RESET_ReleasePeripheralReset(kADC1_RST_SHIFT_RSTn);

    adc_setup(ADC0);
    adc_setup(ADC1);
    s_calOk[0] = adc_calibrate(ADC0);
    s_calOk[1] = adc_calibrate(ADC1);
    s_init = true;
}

bool SensorAdc_HasChannel(uint8_t row, uint8_t idx)
{
    return (row < 2U) && (idx < 8U) && (s_pins[row][idx].adc != NULL);
}

void SensorAdc_SetAnalog(bool analog)
{
    for (uint8_t r = 0; r < 2U; r++) {
        for (uint8_t i = 0; i < 8U; i++) {
            const adc_pin_t *p = &s_pins[r][i];
            if (p->adc == NULL) continue;
            if (analog) p->port->PCR[p->pin] &= ~PORT_PCR_IBE_MASK;
            else        p->port->PCR[p->pin] |=  PORT_PCR_IBE_MASK;
        }
    }
}

uint16_t SensorAdc_Read(uint8_t row, uint8_t idx)
{
    if (!SensorAdc_HasChannel(row, idx)) return SENSOR_ADC_NONE;
    if (!s_init) SensorAdc_Init();
    const adc_pin_t *p = &s_pins[row][idx];
    ADC_Type *adc = p->adc;

    adc->CMD[0].CMDL = ADC_CMDL_ADCH(p->ch) | ADC_CMDL_CTYPE(p->side) | ADC_CMDL_MODE(0U); /* 12-bit */
    adc->CMD[0].CMDH = ADC_CMDH_STS(3U) | ADC_CMDH_AVGS(2U);                               /* 4x average */
    adc->SWTRIG = ADC_SWTRIG_SWT0_MASK;

    uint32_t r;
    uint32_t t0 = Millis();
    do {
        r = adc->RESFIFO[0];
    } while (((r & ADC_RESFIFO_VALID_MASK) == 0U) && ((uint32_t)(Millis() - t0) < 5U));
    if ((r & ADC_RESFIFO_VALID_MASK) == 0U) return SENSOR_ADC_NONE;
    return (uint16_t)((r & ADC_RESFIFO_D_MASK) >> 3U);   /* 12-bit result sits in D[14:3] */
}

/* ---------- live view ---------- */
#define VIEW_PRINT_MS  300U

static void print_row(uint8_t row, uint8_t digital, const uint16_t *v)
{
    PRINTF("  S%dx", row);
    for (uint8_t i = 0; i < 8U; i++) {
        if (v[i] == SENSOR_ADC_NONE) PRINTF("    d%d", (digital >> i) & 1U);
        else                         PRINTF("  %4u", v[i]);
    }
    PRINTF("\r\n");
}

void SensorAdc_View(void)
{
    SensorAdc_Init();
    PRINTF("\r\n=== ADC VIEW (0..4095 = 0..3.3 V) ===\r\n");
    PRINTF("These pins are the LM339 OUTPUTS: expect ~0 or ~4095, not a smooth sensor voltage.\r\n");
    PRINTF("'dN' = pin without ADC, digital level N. SW2 = print min/max and reset, SW3 = back.\r\n");
    PRINTF("ADC0 calibration %s, ADC1 calibration %s, SPC ACTIVE_CFG1=0x%x\r\n",
           s_calOk[0] ? "OK" : "TIMEOUT", s_calOk[1] ? "OK" : "TIMEOUT", (unsigned)SPC0->ACTIVE_CFG1);
    PRINTF("       idx0  idx1  idx2  idx3  idx4  idx5  idx6  idx7\r\n");

    /* digital levels of the non-ADC pins must be read before the ADC pins lose their input buffer */
    uint16_t mn[2][8], mx[2][8];
    for (int r = 0; r < 2; r++) for (int i = 0; i < 8; i++) { mn[r][i] = 0xFFFFU; mx[r][i] = 0U; }

    SensorAdc_SetAnalog(true);
    uint32_t tPrint = 0;
    while (1) {
        uint16_t v[2][8];
        uint8_t  d[2] = { Sensors_ReadRow(0), Sensors_ReadRow(1) };
        for (uint8_t r = 0; r < 2U; r++) {
            for (uint8_t i = 0; i < 8U; i++) {
                v[r][i] = SensorAdc_Read(r, i);
                if (v[r][i] != SENSOR_ADC_NONE) {
                    if (v[r][i] < mn[r][i]) mn[r][i] = v[r][i];
                    if (v[r][i] > mx[r][i]) mx[r][i] = v[r][i];
                }
            }
        }

        uint32_t now = Millis();
        if ((uint32_t)(now - tPrint) >= VIEW_PRINT_MS) {
            tPrint = now;
            print_row(0, d[0], v[0]);
            print_row(1, d[1], v[1]);
            PRINTF("\r\n");
        }

        if (Sw2_WasPressed()) {
            PRINTF("--- min / max since last reset ---\r\n");
            for (uint8_t r = 0; r < 2U; r++) {
                PRINTF("  S%dx", r);
                for (uint8_t i = 0; i < 8U; i++) {
                    if (mx[r][i] == 0U && mn[r][i] == 0xFFFFU) PRINTF("        -");
                    else PRINTF("  %4u-%-4u", mn[r][i], mx[r][i]);
                }
                PRINTF("\r\n");
            }
            PRINTF("----------------------------------\r\n");
            for (int r = 0; r < 2; r++) for (int i = 0; i < 8; i++) { mn[r][i] = 0xFFFFU; mx[r][i] = 0U; }
        }
        if (Sw3_WasPressed()) break;
    }
    SensorAdc_SetAnalog(false);
    PRINTF("=== back to digital live view ===\r\n\r\n");
}
