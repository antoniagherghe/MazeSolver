#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void     BoardIO_Init(void);            /* SysTick, red LED, SW2 */
uint32_t Millis(void);
void     DelayMs(uint32_t ms);

uint8_t  Sensors_ReadRow(uint8_t row);  /* raw GPIO bits, bit i = S(row)i */
uint8_t  Sensors_ValidMask(void);       /* line-order bits of the sensors used (SENSOR_MAP) */
uint8_t  Sensors_ReadRaw(void);         /* row SENSOR_ROW, 1 = line, bit i = pin S<row>i */
uint8_t  Sensors_ReadLine(void);        /* configured row, bit i = sensor i sees line,
                                           bit 0 = left-most */

void     LedRed_Set(bool on);
void     LedRed_Toggle(void);

bool     Sw2_IsPressed(void);           /* raw level */
bool     Sw2_WasPressed(void);          /* debounced press event */
bool     Sw3_IsPressed(void);
bool     Sw3_WasPressed(void);

void     Motors_Set(int16_t left, int16_t right);   /* -100..100 % */
void     Motors_Stop(void);                         /* coast */
void     Motors_Brake(void);

void     PrintBits(uint8_t v);          /* prints bit0..bit7 left to right */

#ifdef __cplusplus
}
#endif

#endif
