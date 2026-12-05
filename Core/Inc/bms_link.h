#ifndef BMS_LINK_H
#define BMS_LINK_H

#include <stdint.h>

/* BMS -> VCU 11-byte frame protocol constants */
#define BMS_LINK_SYNC0          0xAAU
#define BMS_LINK_SYNC1          0x55U
#define BMS_LINK_PAYLOAD_LEN    8U
#define BMS_LINK_FRAME_LEN      11U

/* Latest decoded VCU-side state (updated in USART3 RX ISR) */
extern volatile float    g_i_sop_rx;
extern volatile float    g_tc_rx;
extern volatile uint8_t  g_flags_rx;
extern volatile uint8_t  g_counter_rx;
extern volatile uint32_t g_last_rx_tick;
extern volatile uint32_t g_link_lat_us;
extern volatile uint8_t  g_rx_valid;
extern volatile uint32_t g_rx_pkt_count;
extern volatile uint32_t g_rx_err_count;

/* Initialize USART3 interrupt-based receiver and state machine */
void bms_link_init(void);

/* Reset VCU reception validity flag (e.g. when starting a new test run) */
void bms_link_reset_rx(void);

/* Ensure USART3 RX IT is active (recovery helper after wire reconnect) */
void bms_link_check_rx(void);

/* Transmit 11-byte BMS SoP frame directly via USART3 registers (no HAL TX lock) */
void bms_link_send(float i_sop_a, float tc_c, uint8_t flags);

#endif /* BMS_LINK_H */
