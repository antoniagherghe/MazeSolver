#ifndef SENSOR_ADC_H
#define SENSOR_ADC_H

#include <stdint.h>
#include <stdbool.h>

#define SENSOR_ADC_NONE  0xFFFFU   /* this sensor pin has no ADC channel */

/* Reads the sensor pins with the 12-bit ADC (0..4095 = 0..3.3 V, VDDA reference).
   Only 10 of the 16 pins have an ADC channel: S00 S01 S03 S04 S05 S06 S07 S14 S16.
   NOTE: the pins carry the LM339 comparator OUTPUT, not the IR sensor voltage,
   so expect values near 0 or near 4095. */
void     SensorAdc_Init(void);
bool     SensorAdc_HasChannel(uint8_t row, uint8_t idx);
uint16_t SensorAdc_Read(uint8_t row, uint8_t idx);   /* SENSOR_ADC_NONE if no channel */

/* Switches the ADC pins to analog (input buffer off) or back to digital. */
void     SensorAdc_SetAnalog(bool analog);

/* Live ADC view for the calibration mode. Returns when SW3 is pressed. */
void     SensorAdc_View(void);

#endif
