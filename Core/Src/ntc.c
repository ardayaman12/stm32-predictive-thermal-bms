#include "ntc.h"
#include "main.h"
#include <math.h>

extern ADC_HandleTypeDef hadc1;

uint16_t ntc_read_raw_avg(void)
{
    uint32_t sum = 0U;
    uint32_t valid = 0U;

    for (uint32_t i = 0U; i < NTC_ADC_SAMPLES; i++)
    {
        if (HAL_ADC_Start(&hadc1) == HAL_OK)
        {
            if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK)
            {
                sum += HAL_ADC_GetValue(&hadc1);
                valid++;
            }
            (void)HAL_ADC_Stop(&hadc1);
        }
    }

    if (valid == 0U)
    {
        return 4095U; /* Indicate open-circuit / ADC read failure */
    }

    return (uint16_t)((sum + (valid / 2U)) / valid);
}

float ntc_read_celsius(void)
{
    uint16_t raw = ntc_read_raw_avg();
    float adc = (float)raw;

    /* Guard against shorted or disconnected NTC sensor */
    if (adc <= 5.0f)
    {
        return 150.0f; /* Short to GND -> high temperature fault */
    }
    if (adc >= (NTC_ADC_MAX - 5.0f))
    {
        return -99.0f; /* Open circuit -> sensor disconnect fault */
    }

    /* Ratiometric divider: V_adc / V_dd = R_ntc / (R_fixed + R_ntc) */
    float r_ntc = NTC_R_FIXED_OHM * adc / (NTC_ADC_MAX - adc);
    float inv_t = (1.0f / NTC_T0_K) + (logf(r_ntc / NTC_R0_OHM) / NTC_BETA);
    float temp_c = (1.0f / inv_t) - 273.15f;

    return temp_c;
}
