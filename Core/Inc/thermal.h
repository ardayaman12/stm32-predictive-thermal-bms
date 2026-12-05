#ifndef THERMAL_H
#define THERMAL_H

#include <stdint.h>

/* Two-node thermal observer state */
typedef struct
{
    float tc;    /* Estimated core temperature (degC) */
    float ts;    /* Estimated surface temperature (degC) */
    float tamb;  /* Ambient reference temperature (degC) */
} therm_t;

/* Initialize thermal state at initial and ambient temperatures */
void therm_init(therm_t *s, float t_init_c, float tamb_c);

/* Execute one 10 Hz Euler Luenberger observer step */
void therm_observer_step(therm_t *s, float power_w, float ts_meas_c);

/* Compute predictive State-of-Power (SoP) max safe current (A) via bisection.
 * If sop_us_out is non-NULL, stores execution time in microseconds via DWT->CYCCNT. */
float therm_sop_current(const therm_t *s, uint32_t *sop_us_out);

#endif /* THERMAL_H */
