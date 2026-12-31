#ifndef __CAN_BSP_H__
#define __CAN_BSP_H__
#include "main.h"
#include "fdcan.h"

/* CAN异常计数与实时Bus-Off标志(可在Keil Watch查看) */
extern volatile uint32_t g_can1_busoff_cnt;
extern volatile uint32_t g_can2_busoff_cnt;
extern volatile uint8_t  g_can1_busoff_active;
extern volatile uint8_t  g_can2_busoff_active;
extern volatile uint32_t g_can1_tx_err_cnt;
extern volatile uint32_t g_can2_tx_err_cnt;

void can_bsp_init(void);
void can_filter_init(void);
void can_bsp_check_busoff(void);
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *data, uint32_t len);
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint32_t *rx_id, uint8_t *buf);
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);
void dm_motor_rx_callback(void);

#endif /* __CAN_BSP_H_ */


