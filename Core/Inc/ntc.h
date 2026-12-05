#ifndef NTC_H
#define NTC_H

#include <stdint.h>

/* NTC thermistor voltage divider and Beta model constants */
/* Circuit: 3V -> 10k fixed resistor -> PA1 (ADC1_IN1) -> 10k NTC -> GND */
#define NTC_ADC_SAMPLES     16U
#define NTC_ADC_MAX         4095.0f
#define NTC_R_FIXED_OHM     10000.0f
#define NTC_R0_OHM          10000.0f
#define NTC_T0_K            298.15f     /* 25.0 degC in Kelvin */
#define NTC_BETA            3950.0f

/* Read 16-sample averaged raw 12-bit ADC value from ADC1 */
uint16_t ntc_read_raw_avg(void);

/* Read NTC surface temperature in degrees Celsius */
float ntc_read_celsius(void);

#endif /* NTC_H */
