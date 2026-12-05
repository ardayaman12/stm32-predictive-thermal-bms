#include "thermal.h"
#include "model_params.h"
#include "main.h"

static uint8_t therm_sim_safe(const therm_t *s, float current_a)
{
    const float inv_cc  = 1.0f / CC;
    const float inv_cs  = 1.0f / CS;
    const float inv_rcs = 1.0f / RCS;
    const float inv_rsa = 1.0f / RSA;

    float tc = s->tc;
    float ts = s->ts;
    const float tamb = s->tamb;
    const float p = current_a * current_a * R_IC;

    if (tc > TC_LIMIT_C)
    {
        return 0U;
    }

    for (int k = 0; k < SOP_STEPS; k++)
    {
        float q_cs = (tc - ts) * inv_rcs;
        float q_sa = (ts - tamb) * inv_rsa;
        float dtc  = (p - q_cs) * inv_cc;
        float dts  = (q_cs - q_sa) * inv_cs;

        tc += SOP_DT * dtc;
        ts += SOP_DT * dts;

        if (tc > TC_LIMIT_C)
        {
            return 0U;
        }
    }

    return 1U;
}

void therm_init(therm_t *s, float t_init_c, float tamb_c)
{
    if (s == NULL)
    {
        return;
    }
    s->tc   = t_init_c;
    s->ts   = t_init_c;
    s->tamb = tamb_c;
}

void therm_observer_step(therm_t *s, float power_w, float ts_meas_c)
{
    if (s == NULL)
    {
        return;
    }

    float q_cs = (s->tc - s->ts) / RCS;
    float q_sa = (s->ts - s->tamb) / RSA;
    float dtc  = (power_w - q_cs) / CC;
    float dts  = (q_cs - q_sa) / CS;
    float e    = ts_meas_c - s->ts;

    s->tc += OBS_DT * dtc + OBS_L1 * e;
    s->ts += OBS_DT * dts + OBS_L2 * e;
}

float therm_sop_current(const therm_t *s, uint32_t *sop_us_out)
{
    uint32_t cyc_start = DWT->CYCCNT;
    float result = 0.0f;

    if (s != NULL)
    {
        if (therm_sim_safe(s, I_MAX) != 0U)
        {
            result = I_MAX;
        }
        else if (therm_sim_safe(s, 0.0f) == 0U)
        {
            result = 0.0f;
        }
        else
        {
            float lo = 0.0f;
            float hi = I_MAX;

            for (int iter = 0; iter < SOP_ITER; iter++)
            {
                float mid = 0.5f * (lo + hi);
                if (therm_sim_safe(s, mid) != 0U)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            result = lo;
        }
    }

    if (sop_us_out != NULL)
    {
        uint32_t cyc_elapsed = DWT->CYCCNT - cyc_start;
        uint32_t mhz = SystemCoreClock / 1000000U;
        if (mhz == 0U)
        {
            mhz = 168U;
        }
        *sop_us_out = cyc_elapsed / mhz;
    }

    return result;
}
