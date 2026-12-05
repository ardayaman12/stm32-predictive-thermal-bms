#include "app.h"
#include "main.h"
#include "model_params.h"
#include "ntc.h"
#include "thermal.h"
#include "bms_link.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

extern TIM_HandleTypeDef  htim4;
extern UART_HandleTypeDef huart2;

#if USE_INA219
extern I2C_HandleTypeDef  hi2c1;
#define INA219_ADDR_7BIT    0x40U
#define INA219_REG_SHUNT    0x01U
#define INA219_SHUNT_OHM    0.1f
#endif

typedef enum
{
    ST_IDLE = 0,
    ST_PREHEAT,
    ST_RUN,
    ST_DONE,
    ST_FAULT
} app_state_t;

static app_state_t s_state          = ST_IDLE;
static therm_t     s_therm;
static float       s_ts_f           = 25.0f;
static uint32_t    s_last_loop_tick = 0U;
static uint32_t    s_run_step       = 0U;
static uint32_t    s_idle_ticks     = 0U;
static uint16_t    s_prev_duty      = 0U;
static uint8_t     s_btn_prev       = 0U;
#if (RUN_MODE == MODE_HARD)
static uint8_t     s_hard_cutoff    = 0U;
#endif
#if (RUN_MODE == MODE_CAL)
static uint8_t     s_cal_heat_done  = 0U;
#endif

/* Enable Cortex-M4 DWT cycle counter for microsecond timing */
static void dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* Blocking transmit of ASCII text over USART2 (PC CSV/status log) */
static void uart2_write_str(const char *str)
{
    size_t len = strlen(str);
    if (len > 0U)
    {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)str, (uint16_t)len, 50U);
    }
}

/* Format float without %f (safe for newlib-nano without float printf) */
static void fmt_fixed(char *buf, size_t buf_sz, float val, uint8_t decimals)
{
    if (isnan(val) || isinf(val))
    {
        (void)snprintf(buf, buf_sz, "0.00");
        return;
    }

    int32_t scale = 100;
    if (decimals == 1U)
    {
        scale = 10;
    }
    else if (decimals == 4U)
    {
        scale = 10000;
    }

    /* Clamp to avoid int32 overflow during scaling */
    float max_abs = (decimals == 4U) ? 200000.0f : 20000000.0f;
    if (val > max_abs)
    {
        val = max_abs;
    }
    else if (val < -max_abs)
    {
        val = -max_abs;
    }

    float scaled_f = val * (float)scale;
    int32_t scaled = (scaled_f >= 0.0f) ? (int32_t)(scaled_f + 0.5f)
                                        : (int32_t)(scaled_f - 0.5f);

    const char *sign = "";
    uint32_t abs_val;
    if (scaled < 0)
    {
        sign = "-";
        abs_val = (uint32_t)(-(int64_t)scaled);
    }
    else
    {
        abs_val = (uint32_t)scaled;
    }

    uint32_t whole = abs_val / (uint32_t)scale;
    uint32_t frac  = abs_val % (uint32_t)scale;

    if (decimals == 1U)
    {
        (void)snprintf(buf, buf_sz, "%s%lu.%01lu",
                       sign, (unsigned long)whole, (unsigned long)frac);
    }
    else if (decimals == 4U)
    {
        (void)snprintf(buf, buf_sz, "%s%lu.%04lu",
                       sign, (unsigned long)whole, (unsigned long)frac);
    }
    else
    {
        (void)snprintf(buf, buf_sz, "%s%lu.%02lu",
                       sign, (unsigned long)whole, (unsigned long)frac);
    }
}

/* Apply PWM duty cycle (0..1000) to TIM4_CH1 (PD12 -> IRLZ44N Gate) */
static void pwm_set_duty(uint16_t duty_permille)
{
    if (duty_permille > 1000U)
    {
        duty_permille = 1000U;
    }
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint32_t)duty_permille);
}

/* Update diagnostic LEDs: PD13 (orange: derating), PD14 (red: near limit/fault) */
static void leds_update(uint8_t flags, app_state_t st)
{
    if (st == ST_FAULT)
    {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
        return;
    }

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13,
                      ((flags & FLAG_DERATE) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14,
                      ((flags & FLAG_NEAR_LIMIT) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Read load current: INA219 when enabled, otherwise PWM-equivalent average current */
static float read_load_current(uint16_t duty_permille)
{
#if USE_INA219
    uint8_t raw[2] = {0U, 0U};
    if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(INA219_ADDR_7BIT << 1),
                         INA219_REG_SHUNT, I2C_MEMADD_SIZE_8BIT,
                         raw, 2U, 10U) == HAL_OK)
    {
        int16_t shunt_lsb = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
        float v_shunt = (float)shunt_lsb * 10e-6f;
        float i_a = v_shunt / INA219_SHUNT_OHM;
        return (i_a > 0.0f) ? i_a : 0.0f;
    }
#endif
    return ((float)duty_permille * 0.001f) * I_MAX;
}

static const char *mode_name(void)
{
#if (RUN_MODE == MODE_CAL)
    return "CAL";
#elif (RUN_MODE == MODE_HARD)
    return "HARD";
#elif (RUN_MODE == MODE_SOFT)
    return "SOFT";
#else
    return "UNKNOWN";
#endif
}

static void print_banner(void)
{
    char v_s[16], r_s[16], lim_s[16], ts_s[16], pmax_s[16];
    char line[160];

    fmt_fixed(v_s,    sizeof(v_s),    V_SUPPLY,   2U);
    fmt_fixed(r_s,    sizeof(r_s),    R_LOAD,     2U);
    fmt_fixed(lim_s,  sizeof(lim_s),  TC_LIMIT_C, 1U);
    fmt_fixed(ts_s,   sizeof(ts_s),   s_ts_f,     2U);
    fmt_fixed(pmax_s, sizeof(pmax_s), P_MAX_W,    2U);

    uart2_write_str("\r\n# === Thermal Predictive BMS HIL ===\r\n");
    (void)snprintf(line, sizeof(line),
                   "# MODE=%s V=%sV R=%sOhm Pmax=%sW Tc_lim=%sC Ts0=%sC\r\n",
                   mode_name(), v_s, r_s, pmax_s, lim_s, ts_s);
    uart2_write_str(line);
    uart2_write_str("# Press USER button (PA0) to start test.\r\n");
}

static void print_csv_header(void)
{
    uart2_write_str("t_s,duty,Ts,Tc_hat,Ts_hat,I_sop,I_meas,sop_us,link_us,flag\r\n");
}

static void print_csv_row(float t_s, uint16_t duty, float ts, float tc_hat,
                          float ts_hat, float i_sop, float i_meas,
                          uint32_t sop_us, uint32_t link_us, uint8_t flag)
{
    char s_t[16], s_ts[16], s_tc[16], s_tsh[16], s_isop[16], s_imeas[16];
    char line[160];

    fmt_fixed(s_t,     sizeof(s_t),     t_s,    1U);
    fmt_fixed(s_ts,    sizeof(s_ts),    ts,     2U);
    fmt_fixed(s_tc,    sizeof(s_tc),    tc_hat, 2U);
    fmt_fixed(s_tsh,   sizeof(s_tsh),   ts_hat, 2U);
    fmt_fixed(s_isop,  sizeof(s_isop),  i_sop,  4U);
    fmt_fixed(s_imeas, sizeof(s_imeas), i_meas, 4U);

    (void)snprintf(line, sizeof(line),
                   "%s,%u,%s,%s,%s,%s,%s,%lu,%lu,%u\r\n",
                   s_t,
                   (unsigned int)duty,
                   s_ts,
                   s_tc,
                   s_tsh,
                   s_isop,
                   s_imeas,
                   (unsigned long)sop_us,
                   (unsigned long)link_us,
                   (unsigned int)flag);
    uart2_write_str(line);
}

static void enter_fault(const char *reason)
{
    pwm_set_duty(0U);
    s_prev_duty = 0U;
    s_state = ST_FAULT;
    leds_update(FLAG_FAULT, ST_FAULT);

    char ts_s[16];
    char line[128];
    fmt_fixed(ts_s, sizeof(ts_s), s_ts_f, 2U);
    (void)snprintf(line, sizeof(line),
                   "# FAULT: %s (Ts=%sC). PWM locked to 0. Reset MCU to clear.\r\n",
                   reason, ts_s);
    uart2_write_str(line);
}

static void start_test_sequence(void)
{
    float tamb = (TAMB_MANUAL_C > 0.0f) ? TAMB_MANUAL_C : s_ts_f;
    therm_init(&s_therm, s_ts_f, tamb);

    s_run_step      = 0U;
    s_prev_duty     = 0U;
#if (RUN_MODE == MODE_HARD)
    s_hard_cutoff   = 0U;
#endif
#if (RUN_MODE == MODE_CAL)
    s_cal_heat_done = 0U;
#endif
    bms_link_reset_rx();

    char tamb_s[16];
    char line[96];
    fmt_fixed(tamb_s, sizeof(tamb_s), tamb, 2U);
    (void)snprintf(line, sizeof(line), "# START: MODE=%s Tamb=%sC\r\n",
                   mode_name(), tamb_s);
    uart2_write_str(line);

#if (RUN_MODE != MODE_CAL)
    if ((PREHEAT_C > 0.0f) && (s_ts_f < PREHEAT_C))
    {
        char pre_s[16];
        fmt_fixed(pre_s, sizeof(pre_s), PREHEAT_C, 1U);
        (void)snprintf(line, sizeof(line), "# PREHEAT: Heating to Ts=%sC...\r\n", pre_s);
        uart2_write_str(line);
        s_state = ST_PREHEAT;
        pwm_set_duty((uint16_t)DEMAND_PERMILLE);
        s_prev_duty = (uint16_t)DEMAND_PERMILLE;
        return;
    }
#endif

    s_state = ST_RUN;
    print_csv_header();
}

void app_init(void)
{
    dwt_enable();

    /* Ensure MOSFET gate PWM starts at 0% */
    pwm_set_duty(0U);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

    /* Clear indicator LEDs */
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

    /* Initialize USART3 BMS->VCU receiver */
    bms_link_init();

    /* Take initial surface temperature reading */
    s_ts_f = ntc_read_celsius();
    float tamb = (TAMB_MANUAL_C > 0.0f) ? TAMB_MANUAL_C : s_ts_f;
    therm_init(&s_therm, s_ts_f, tamb);

    s_btn_prev       = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;
    s_last_loop_tick = HAL_GetTick();
    s_state          = ST_IDLE;

    print_banner();
}

void app_loop(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - s_last_loop_tick) < APP_LOOP_PERIOD_MS)
    {
        return;
    }

    /* Advance fixed 100 ms schedule without drift */
    s_last_loop_tick += APP_LOOP_PERIOD_MS;
    if ((now - s_last_loop_tick) > 500U)
    {
        s_last_loop_tick = now;
    }

    /* Keep USART3 RX alive if jumper cable was reconnected */
    bms_link_check_rx();

    /* Sample NTC and apply first-order IIR smoothing */
    float ts_raw = ntc_read_celsius();
    if ((ts_raw < -20.0f) || (ts_raw > 140.0f))
    {
        if (s_state != ST_FAULT)
        {
            enter_fault("NTC open/short fault");
        }
        return;
    }
    s_ts_f = 0.8f * s_ts_f + 0.2f * ts_raw;

    /* Global over-temperature protection in all states */
    if ((s_ts_f >= T_ABORT_C) || (ts_raw >= T_ABORT_C))
    {
        if (s_state != ST_FAULT)
        {
            enter_fault("Over-temperature abort");
        }
        return;
    }

    /* Button rising-edge detection on PA0 (blue USER button) */
    uint8_t btn_now = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t btn_edge = (btn_now != 0U) && (s_btn_prev == 0U);
    s_btn_prev = btn_now;

    switch (s_state)
    {
        case ST_IDLE:
        case ST_DONE:
            pwm_set_duty(0U);
            s_prev_duty = 0U;
            leds_update(0U, s_state);

            if (btn_edge)
            {
                start_test_sequence();
            }
            else
            {
                s_idle_ticks++;
                if ((s_idle_ticks % 50U) == 0U)
                {
                    char ts_s[16];
                    char line[80];
                    fmt_fixed(ts_s, sizeof(ts_s), s_ts_f, 2U);
                    (void)snprintf(line, sizeof(line),
                                   "# %s: Ts=%sC (waiting for PA0 button)\r\n",
                                   (s_state == ST_IDLE) ? "IDLE" : "DONE", ts_s);
                    uart2_write_str(line);
                }
            }
            break;

        case ST_PREHEAT:
        {
            if (btn_edge)
            {
                pwm_set_duty(0U);
                s_prev_duty = 0U;
                s_state = ST_DONE;
                uart2_write_str("# STOPPED during preheat.\r\n");
                break;
            }

            /* Keep observer tracking during preheat so Tc_hat starts warm */
            float p_prev = ((float)s_prev_duty * 0.001f) * P_MAX_W;
            therm_observer_step(&s_therm, p_prev, s_ts_f);

            if (s_ts_f >= PREHEAT_C)
            {
                uart2_write_str("# PREHEAT complete. Starting run.\r\n");
                s_run_step = 0U;
                s_state = ST_RUN;
                print_csv_header();
                break;
            }

            pwm_set_duty((uint16_t)DEMAND_PERMILLE);
            s_prev_duty = (uint16_t)DEMAND_PERMILLE;
            leds_update(0U, ST_PREHEAT);

            s_idle_ticks++;
            if ((s_idle_ticks % 20U) == 0U)
            {
                char ts_s[16], tc_s[16];
                char line[96];
                fmt_fixed(ts_s, sizeof(ts_s), s_ts_f, 2U);
                fmt_fixed(tc_s, sizeof(tc_s), s_therm.tc, 2U);
                (void)snprintf(line, sizeof(line),
                               "# PREHEAT: Ts=%sC Tc_hat=%sC\r\n", ts_s, tc_s);
                uart2_write_str(line);
            }
            break;
        }

        case ST_RUN:
        {
            if (btn_edge)
            {
                pwm_set_duty(0U);
                s_prev_duty = 0U;
                leds_update(0U, ST_DONE);
                s_state = ST_DONE;
                uart2_write_str("# STOPPED by user button.\r\n");
                break;
            }

            float t_s = (float)s_run_step * OBS_DT;

            /* 1. Update Luenberger observer with power applied over previous 100 ms */
            float p_prev = ((float)s_prev_duty * 0.001f) * P_MAX_W;
            therm_observer_step(&s_therm, p_prev, s_ts_f);

            uint16_t new_duty = 0U;
            float    i_sop    = I_MAX;
            uint32_t sop_us   = 0U;
            uint32_t link_us  = 0U;
            uint8_t  flag     = 0U;

#if (RUN_MODE == MODE_CAL)
            if (s_run_step >= (CAL_TOTAL_S * 10U))
            {
                pwm_set_duty(0U);
                s_prev_duty = 0U;
                leds_update(0U, ST_DONE);
                s_state = ST_DONE;
                uart2_write_str("# DONE: Calibration complete.\r\n");
                break;
            }

            if ((s_run_step < (CAL_HEAT_S * 10U)) && (s_cal_heat_done == 0U))
            {
                if (s_ts_f >= CAL_TS_STOP_C)
                {
                    s_cal_heat_done = 1U;
                    new_duty = 0U;
                    uart2_write_str("# CAL: Reached CAL_TS_STOP_C, entering cool phase.\r\n");
                }
                else
                {
                    new_duty = (uint16_t)DEMAND_PERMILLE;
                }
            }
            else
            {
                new_duty = 0U;
            }

#elif (RUN_MODE == MODE_HARD)
            if (s_run_step >= (RUN_TOTAL_S * 10U))
            {
                pwm_set_duty(0U);
                s_prev_duty = 0U;
                leds_update(0U, ST_DONE);
                s_state = ST_DONE;
                uart2_write_str("# DONE: Hard mode test complete.\r\n");
                break;
            }

            /* Conventional surface threshold + hysteresis cutoff */
            if ((s_hard_cutoff == 0U) && (s_ts_f >= TC_LIMIT_C))
            {
                s_hard_cutoff = 1U;
            }
            else if ((s_hard_cutoff != 0U) && (s_ts_f <= (TC_LIMIT_C - HARD_HYST_C)))
            {
                s_hard_cutoff = 0U;
            }

            if (s_hard_cutoff != 0U)
            {
                new_duty = 0U;
                flag |= FLAG_DERATE;
            }
            else
            {
                new_duty = (uint16_t)DEMAND_PERMILLE;
            }

            if (s_therm.tc >= (TC_LIMIT_C - NEAR_LIMIT_MARGIN_C))
            {
                flag |= FLAG_NEAR_LIMIT;
            }

#elif (RUN_MODE == MODE_SOFT)
            if (s_run_step >= (RUN_TOTAL_S * 10U))
            {
                pwm_set_duty(0U);
                s_prev_duty = 0U;
                leds_update(0U, ST_DONE);
                s_state = ST_DONE;
                uart2_write_str("# DONE: Soft mode test complete.\r\n");
                break;
            }

            /* BMS node: compute predictive bisection SoP and transmit over USART3 */
            i_sop = therm_sop_current(&s_therm, &sop_us);

            uint8_t tx_flags = 0U;
            if (i_sop < (I_MAX * 0.995f))
            {
                tx_flags |= FLAG_DERATE;
            }
            if (s_therm.tc >= (TC_LIMIT_C - NEAR_LIMIT_MARGIN_C))
            {
                tx_flags |= FLAG_NEAR_LIMIT;
            }

            bms_link_send(i_sop, s_therm.tc, tx_flags);

            /* VCU node: check 500 ms link timeout and apply squared-current PWM rule */
            uint32_t rx_now = HAL_GetTick();
            uint8_t  rx_ok  = g_rx_valid;
            uint32_t rx_age = rx_now - g_last_rx_tick;

            if ((rx_ok == 0U) || (rx_age > LINK_TIMEOUT_MS))
            {
                /* Safe mode: USART3 cable disconnected or timed out */
                new_duty = 0U;
                link_us  = 0U;
                flag    |= FLAG_LINK_LOST;
            }
            else
            {
                float r = g_i_sop_rx / I_MAX;
                if (r > 1.0f)
                {
                    r = 1.0f;
                }
                else if (r < 0.0f)
                {
                    r = 0.0f;
                }

                uint16_t sop_duty = (uint16_t)(r * r * 1000.0f + 0.5f);
                new_duty = (sop_duty < (uint16_t)DEMAND_PERMILLE)
                         ? sop_duty
                         : (uint16_t)DEMAND_PERMILLE;
                link_us = g_link_lat_us;

                if (new_duty < (uint16_t)DEMAND_PERMILLE)
                {
                    flag |= FLAG_DERATE;
                }
                if (g_tc_rx >= (TC_LIMIT_C - NEAR_LIMIT_MARGIN_C))
                {
                    flag |= FLAG_NEAR_LIMIT;
                }
            }
#endif

            /* Apply PWM output and update LEDs */
            pwm_set_duty(new_duty);
            leds_update(flag, ST_RUN);

            /* Measure/compute current and emit CSV row over USART2 */
            float i_meas = read_load_current(new_duty);
            print_csv_row(t_s, new_duty, s_ts_f, s_therm.tc, s_therm.ts,
                          i_sop, i_meas, sop_us, link_us, flag);

            s_prev_duty = new_duty;
            s_run_step++;
            break;
        }

        case ST_FAULT:
        default:
            pwm_set_duty(0U);
            s_prev_duty = 0U;
            leds_update(FLAG_FAULT, ST_FAULT);
            break;
    }
}
