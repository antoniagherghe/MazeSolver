#include <stdint.h>
#include <stdbool.h>
uint32_t Millis(void); void DelayMs(uint32_t);
uint8_t Sensors_ReadLine(void); uint8_t Sensors_ValidMask(void);
void LedRed_Set(bool); void LedRed_Toggle(void); bool Sw2_WasPressed(void); bool Sw3_WasPressed(void);
bool Sw3_IsPressed(void);
void Motors_Set(int16_t,int16_t); void Motors_Stop(void); void Motors_Brake(void); void PrintBits(uint8_t);
