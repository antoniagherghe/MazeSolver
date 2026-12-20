#include "board_io.h"
#include "Config.h"
#include "hbridge.h"
#include "pin_mux.h"
#include "board.h"
#include "fsl_gpio.h"
#include "fsl_clock.h"
#include "fsl_debug_console.h"

/* ---------- time ---------- */
static volatile uint32_t s_ms;

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t Millis(void)
{
    return s_ms;
}

void DelayMs(uint32_t ms)
{
    uint32_t start = s_ms;
    while ((uint32_t)(s_ms - start) < ms) {
        __NOP();
    }
}

/* ---------- red LED P0_10 (active low), SW2 P0_23 (active low) ----------
   Green LED (P0_27) is used as motor 2 direction, blue LED (P1_2) is sensor S01,
   so only the red LED is free. */
#define LED_RED_GPIO  BOARD_LED_RED_GPIO
#define LED_RED_PIN   BOARD_LED_RED_GPIO_PIN
#define SW2_GPIO      BOARD_SW2_GPIO
#define SW2_PIN       BOARD_SW2_GPIO_PIN
#define SW3_GPIO      BOARD_SW3_GPIO
#define SW3_PIN       BOARD_SW3_GPIO_PIN

void BoardIO_Init(void)
{
    CLOCK_EnableClock(kCLOCK_Port0);
    CLOCK_EnableClock(kCLOCK_Gpio0);

    /* P0_10 as GPIO output */
    PORT0->PCR[LED_RED_PIN] = PORT_PCR_MUX(0);
    gpio_pin_config_t out = { kGPIO_DigitalOutput, 1U };   /* 1 = LED off */
    GPIO_PinInit(LED_RED_GPIO, LED_RED_PIN, &out);

    /* P0_23 as GPIO input, input buffer + pull-up */
    PORT0->PCR[SW2_PIN] = PORT_PCR_MUX(0) | PORT_PCR_IBE(1) | PORT_PCR_PE(1) | PORT_PCR_PS(1);
    gpio_pin_config_t in = { kGPIO_DigitalInput, 0U };
    GPIO_PinInit(SW2_GPIO, SW2_PIN, &in);

    /* P0_6 (SW3, also the ISP button: only read it after boot) */
    PORT0->PCR[SW3_PIN] = PORT_PCR_MUX(0) | PORT_PCR_IBE(1) | PORT_PCR_PE(1) | PORT_PCR_PS(1);
    GPIO_PinInit(SW3_GPIO, SW3_PIN, &in);

    SysTick_Config(SystemCoreClock / 1000U);
}

void LedRed_Set(bool on)   { GPIO_PinWrite(LED_RED_GPIO, LED_RED_PIN, on ? 0U : 1U); }
void LedRed_Toggle(void)   { GPIO_PortToggle(LED_RED_GPIO, 1UL << LED_RED_PIN); }

bool Sw2_IsPressed(void)   { return GPIO_PinRead(SW2_GPIO, SW2_PIN) == 0U; }

bool Sw3_IsPressed(void)   { return GPIO_PinRead(SW3_GPIO, SW3_PIN) == 0U; }

typedef struct { bool last; uint32_t t; } btn_t;
static bool edge(btn_t *b, bool now)
{
    if (now != b->last && (uint32_t)(Millis() - b->t) > 30U) {
        b->t = Millis();
        b->last = now;
        return now;   /* event on press, not release */
    }
    return false;
}
bool Sw2_WasPressed(void) { static btn_t b; return edge(&b, Sw2_IsPressed()); }
bool Sw3_WasPressed(void) { static btn_t b; return edge(&b, Sw3_IsPressed()); }

/* ---------- sensors ---------- */
#define RD(name) GPIO_PinRead(BOARD_INITPINS_##name##_GPIO, BOARD_INITPINS_##name##_GPIO_PIN)

uint8_t Sensors_ReadRow(uint8_t row)
{
    uint8_t v = 0;
    if (row == 0U) {
        v |= (uint8_t)(RD(S00) << 0); v |= (uint8_t)(RD(S01) << 1);
        v |= (uint8_t)(RD(S02) << 2); v |= (uint8_t)(RD(S03) << 3);
        v |= (uint8_t)(RD(S04) << 4); v |= (uint8_t)(RD(S05) << 5);
        v |= (uint8_t)(RD(S06) << 6); v |= (uint8_t)(RD(S07) << 7);
    } else {
        v |= (uint8_t)(RD(S10) << 0); v |= (uint8_t)(RD(S11) << 1);
        v |= (uint8_t)(RD(S12) << 2); v |= (uint8_t)(RD(S13) << 3);
        v |= (uint8_t)(RD(S14) << 4); v |= (uint8_t)(RD(S15) << 5);
        v |= (uint8_t)(RD(S16) << 6); v |= (uint8_t)(RD(S17) << 7);
    }
    return v;
}

static uint8_t reverse8(uint8_t b)
{
    b = (uint8_t)((b & 0xF0U) >> 4 | (b & 0x0FU) << 4);
    b = (uint8_t)((b & 0xCCU) >> 2 | (b & 0x33U) << 2);
    b = (uint8_t)((b & 0xAAU) >> 1 | (b & 0x55U) << 1);
    return b;
}

uint8_t Sensors_ReadLine(void)
{
    uint8_t v = Sensors_ReadRow(SENSOR_ROW);
#if !SENSOR_LINE_IS_HIGH
    v = (uint8_t)~v;
#endif
    v &= (uint8_t)~(SENSOR_IGNORE_RAW);
#if SENSOR_REVERSE_ORDER
    v = reverse8(v);
#else
    (void)reverse8;
#endif
    return v;
}

uint8_t Sensors_ValidMask(void)
{
    uint8_t m = (uint8_t)~(SENSOR_IGNORE_RAW);
#if SENSOR_REVERSE_ORDER
    m = reverse8(m);
#endif
    return m;
}

void PrintBits(uint8_t v)
{
    for (uint8_t i = 0; i < 8U; i++) {
        PRINTF("%c", (v & (1U << i)) ? '1' : '0');
    }
}

/* ---------- motors ---------- */
static int16_t min_duty(int16_t v)
{
    if (v == 0) return 0;
    int32_t a = (v < 0) ? -(int32_t)v : v;
    if (a > 100) a = 100;
    a = MOTOR_MIN_DUTY + (a * (100 - MOTOR_MIN_DUTY)) / 100;
    return (int16_t)((v < 0) ? -a : a);
}

/* The driver uses one DIR pin and one PWM pin per motor. With DIR = 0 (positive channel
   value) the motor freewheels between PWM pulses (fast decay) and gives clearly less
   force than with DIR = 1 (slow decay, braked between pulses). Boost the weak direction
   so both directions of both wheels match. */
static int16_t weak_boost(int16_t ch)
{
    if (ch <= 0) return ch;
    int32_t v = (int32_t)((float)ch * MOTOR_WEAK_GAIN + 0.5f);
    if (v > 100) v = 100;
    return (int16_t)v;
}

/* A wheel starting from standstill gets MOTOR_KICK_DUTY (not scaled) for MOTOR_KICK_MS:
   the scaled-down duty alone does not beat static friction. */
static bool s_still[2] = { true, true };
static uint32_t s_kickUntil[2];

static int16_t start_kick(int w, int16_t duty)
{
    uint32_t now = Millis();
    if (duty == 0) { s_still[w] = true; return 0; }
    if (s_still[w]) { s_still[w] = false; s_kickUntil[w] = now + MOTOR_KICK_MS; }
    if ((int32_t)(now - s_kickUntil[w]) < 0) {
        int16_t a = (duty < 0) ? (int16_t)-duty : duty;
        if (a < MOTOR_KICK_DUTY) return (int16_t)((duty < 0) ? -MOTOR_KICK_DUTY : MOTOR_KICK_DUTY);
    }
    return duty;
}

void Motors_Set(int16_t left, int16_t right)
{
    left  = min_duty(left);
    right = min_duty(right);
#if MOTOR_LEFT_INVERT
    left = (int16_t)-left;
#endif
#if MOTOR_RIGHT_INVERT
    right = (int16_t)-right;
#endif
    left  = weak_boost(left);
    right = weak_boost(right);
    /* battery: a full pack drives every duty faster, so scale them all */
    left  = (int16_t)((float)left * MOTOR_DUTY_SCALE);
    right = (int16_t)((float)right * MOTOR_DUTY_SCALE);
    left  = start_kick(0, left);
    right = start_kick(1, right);
#if MOTOR_LEFT_CHANNEL == 1
    HbridgeSpeed(&g_hbridge, left, right);
#else
    HbridgeSpeed(&g_hbridge, right, left);
#endif
}

void Motors_Stop(void)  { HbridgeSpeed(&g_hbridge, 0, 0); s_still[0] = s_still[1] = true; }
void Motors_Brake(void) { HbridgeBrake(&g_hbridge); s_still[0] = s_still[1] = true; }
