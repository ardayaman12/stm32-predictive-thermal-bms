#include "bms_link.h"
#include "main.h"

extern UART_HandleTypeDef huart3;

/* Public volatile VCU receiver state */
volatile float    g_i_sop_rx     = 0.0f;
volatile float    g_tc_rx        = 0.0f;
volatile uint8_t  g_flags_rx     = 0U;
volatile uint8_t  g_counter_rx   = 0U;
volatile uint32_t g_last_rx_tick = 0U;
volatile uint32_t g_link_lat_us  = 0U;
volatile uint8_t  g_rx_valid     = 0U;
volatile uint32_t g_rx_pkt_count = 0U;
volatile uint32_t g_rx_err_count = 0U;

/* Private TX/RX state */
typedef enum
{
    RX_WAIT_SYNC0 = 0,
    RX_WAIT_SYNC1,
    RX_PAYLOAD,
    RX_CHECKSUM
} rx_state_t;

static volatile uint32_t s_tx_start_cyc = 0U;
static uint8_t           s_tx_counter   = 0U;

static uint8_t           s_rx_byte      = 0U;
static rx_state_t        s_rx_state     = RX_WAIT_SYNC0;
static uint8_t           s_rx_payload[BMS_LINK_PAYLOAD_LEN];
static uint8_t           s_rx_idx       = 0U;
static uint8_t           s_rx_xor       = 0U;

static void bms_link_arm_rx(void)
{
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1U);
}

void bms_link_init(void)
{
    g_i_sop_rx     = 0.0f;
    g_tc_rx        = 0.0f;
    g_flags_rx     = 0U;
    g_counter_rx   = 0U;
    g_last_rx_tick = 0U;
    g_link_lat_us  = 0U;
    g_rx_valid     = 0U;
    g_rx_pkt_count = 0U;
    g_rx_err_count = 0U;

    s_tx_counter   = 0U;
    s_rx_state     = RX_WAIT_SYNC0;
    s_rx_idx       = 0U;
    s_rx_xor       = 0U;

    __HAL_UART_CLEAR_OREFLAG(&huart3);
    bms_link_arm_rx();
}

void bms_link_reset_rx(void)
{
    __disable_irq();
    g_rx_valid     = 0U;
    g_last_rx_tick = 0U;
    g_link_lat_us  = 0U;
    s_rx_state     = RX_WAIT_SYNC0;
    s_rx_idx       = 0U;
    s_rx_xor       = 0U;
    __enable_irq();

    bms_link_check_rx();
}

void bms_link_check_rx(void)
{
    if (huart3.RxState == HAL_UART_STATE_READY)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart3);
        s_rx_state = RX_WAIT_SYNC0;
        s_rx_idx   = 0U;
        s_rx_xor   = 0U;
        bms_link_arm_rx();
    }
}

void bms_link_send(float i_sop_a, float tc_c, uint8_t flags)
{
    uint8_t frame[BMS_LINK_FRAME_LEN];

    /* Encode I_SoP in mA (uint16 LE) */
    float ma_f = i_sop_a * 1000.0f;
    if (ma_f < 0.0f)
    {
        ma_f = 0.0f;
    }
    if (ma_f > 65535.0f)
    {
        ma_f = 65535.0f;
    }
    uint16_t i_sop_ma = (uint16_t)(ma_f + 0.5f);

    /* Encode Tc in 0.01 degC (int16 LE) */
    float tc100_f = tc_c * 100.0f;
    if (tc100_f < -32768.0f)
    {
        tc100_f = -32768.0f;
    }
    if (tc100_f > 32767.0f)
    {
        tc100_f = 32767.0f;
    }
    int16_t tc_c100 = (tc100_f >= 0.0f) ? (int16_t)(tc100_f + 0.5f)
                                        : (int16_t)(tc100_f - 0.5f);

    frame[0] = BMS_LINK_SYNC0;
    frame[1] = BMS_LINK_SYNC1;
    frame[2] = (uint8_t)(i_sop_ma & 0xFFU);
    frame[3] = (uint8_t)((i_sop_ma >> 8) & 0xFFU);
    frame[4] = (uint8_t)((uint16_t)tc_c100 & 0xFFU);
    frame[5] = (uint8_t)(((uint16_t)tc_c100 >> 8) & 0xFFU);
    frame[6] = flags;
    frame[7] = s_tx_counter++;
    frame[8] = 0x00U;
    frame[9] = 0x00U;

    uint8_t xsum = 0U;
    for (uint32_t i = 2U; i < 10U; i++)
    {
        xsum ^= frame[i];
    }
    frame[10] = xsum;

    /* Make sure RX IT is still armed before sending */
    bms_link_check_rx();

    uint32_t prev_rx_cnt = g_rx_pkt_count;

    /* Timestamp start of frame transmission using DWT cycle counter */
    s_tx_start_cyc = DWT->CYCCNT;

    /* Direct register TX to avoid HAL_UART lock collision with RX IT */
    for (uint32_t i = 0U; i < BMS_LINK_FRAME_LEN; i++)
    {
        uint32_t guard = 200000U;
        while (((huart3.Instance->SR & USART_SR_TXE) == 0U) && (guard > 0U))
        {
            guard--;
        }
        huart3.Instance->DR = frame[i];
    }

    /* Wait for final stop bit */
    uint32_t tc_guard = 200000U;
    while (((huart3.Instance->SR & USART_SR_TC) == 0U) && (tc_guard > 0U))
    {
        tc_guard--;
    }

    /* Allow up to ~200 us for RXNE ISR to decode the final byte */
    uint32_t rx_wait_start = DWT->CYCCNT;
    uint32_t rx_wait_limit = (SystemCoreClock / 1000000U) * 200U;
    if (rx_wait_limit == 0U)
    {
        rx_wait_limit = 33600U;
    }
    while ((g_rx_pkt_count == prev_rx_cnt) &&
           ((DWT->CYCCNT - rx_wait_start) < rx_wait_limit))
    {
        /* Spin briefly until RX ISR updates VCU state or 200 us elapses */
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    uint8_t b = s_rx_byte;

    switch (s_rx_state)
    {
        case RX_WAIT_SYNC0:
            if (b == BMS_LINK_SYNC0)
            {
                s_rx_state = RX_WAIT_SYNC1;
            }
            break;

        case RX_WAIT_SYNC1:
            if (b == BMS_LINK_SYNC1)
            {
                s_rx_idx   = 0U;
                s_rx_xor   = 0U;
                s_rx_state = RX_PAYLOAD;
            }
            else if (b == BMS_LINK_SYNC0)
            {
                s_rx_state = RX_WAIT_SYNC1;
            }
            else
            {
                s_rx_state = RX_WAIT_SYNC0;
            }
            break;

        case RX_PAYLOAD:
            s_rx_payload[s_rx_idx++] = b;
            s_rx_xor ^= b;
            if (s_rx_idx >= BMS_LINK_PAYLOAD_LEN)
            {
                s_rx_state = RX_CHECKSUM;
            }
            break;

        case RX_CHECKSUM:
            if (b == s_rx_xor)
            {
                uint32_t cyc_elapsed = DWT->CYCCNT - s_tx_start_cyc;
                uint32_t mhz = SystemCoreClock / 1000000U;
                if (mhz == 0U)
                {
                    mhz = 168U;
                }

                uint16_t i_sop_ma = (uint16_t)s_rx_payload[0]
                                  | (uint16_t)((uint16_t)s_rx_payload[1] << 8);
                int16_t tc_c100   = (int16_t)((uint16_t)s_rx_payload[2]
                                  | (uint16_t)((uint16_t)s_rx_payload[3] << 8));

                g_link_lat_us  = cyc_elapsed / mhz;
                g_i_sop_rx     = (float)i_sop_ma * 0.001f;
                g_tc_rx        = (float)tc_c100 * 0.01f;
                g_flags_rx     = s_rx_payload[4];
                g_counter_rx   = s_rx_payload[5];
                g_last_rx_tick = HAL_GetTick();
                g_rx_valid     = 1U;
                g_rx_pkt_count++;

                /* Toggle blue LED (PD15) on every valid received frame */
                HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_15);
            }
            else
            {
                g_rx_err_count++;
            }
            s_rx_state = RX_WAIT_SYNC0;
            break;

        default:
            s_rx_state = RX_WAIT_SYNC0;
            break;
    }

    bms_link_arm_rx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    /* Clear ORE/FE/NE/PE flags and re-arm RX IT after wire disconnect/noise */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    s_rx_state = RX_WAIT_SYNC0;
    s_rx_idx   = 0U;
    s_rx_xor   = 0U;
    g_rx_err_count++;

    bms_link_arm_rx();
}
