#ifndef APP_H
#define APP_H

#include <stdint.h>

/* Operating modes */
#define MODE_CAL            0
#define MODE_HARD           1
#define MODE_SOFT           2

/* Select active run mode before building (default: MODE_CAL) */
#ifndef RUN_MODE
#define RUN_MODE            MODE_SOFT
#endif

/* Control and test sequence parameters */
#define DEMAND_PERMILLE     1000U   /* Target PWM demand in permille (0..1000) */
#define HARD_HYST_C         2.0f    /* Hard mode surface hysteresis band (degC) */
#define T_ABORT_C           85.0f   /* Emergency thermal cutoff threshold (degC) */
#define CAL_TS_STOP_C       65.0f   /* Max surface temperature during calibration heat (degC) */
#define CAL_HEAT_S          420U    /* Calibration heating phase duration (s) */
#define CAL_TOTAL_S         1200U   /* Calibration total duration (s) */
#define RUN_TOTAL_S         840U    /* Hard/Soft test run total duration (s) */
#define TAMB_MANUAL_C       0.0f    /* >0 overrides measured startup ambient temp (degC) */
#define PREHEAT_C           0.0f    /* >0 enables preheat to target Ts before run (degC) */
#define USE_INA219          0       /* 1 to enable optional I2C1 INA219 current sensor */

/* Timing and safety thresholds */
#define APP_LOOP_PERIOD_MS  100U    /* 10 Hz control and logging period */
#define LINK_TIMEOUT_MS     500U    /* VCU USART3 timeout fail-safe threshold (ms) */
#define NEAR_LIMIT_MARGIN_C 2.0f    /* Red LED warning margin below TC_LIMIT_C (degC) */

/* Telemetry flag bitmask */
#define FLAG_DERATE         0x01U   /* Bit 0: Soft derating or Hard cutoff active */
#define FLAG_NEAR_LIMIT     0x02U   /* Bit 1: Tc_hat within 2 degC of TC_LIMIT_C */
#define FLAG_LINK_LOST      0x04U   /* Bit 2: USART3 link timeout (>500 ms), PWM=0 */
#define FLAG_FAULT          0x08U   /* Bit 3: Thermal abort or NTC sensor fault */

/* Application entry hooks called from main.c */
void app_init(void);
void app_loop(void);

#endif /* APP_H */
