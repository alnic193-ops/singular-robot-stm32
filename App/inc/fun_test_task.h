#ifndef __FUN_TEST_TASK_H__
#define __FUN_TEST_TASK_H__

#include "cmsis_os.h"
#include <stdint.h>

/* 通信状态与收发计数(可在Keil Watch查看) */
extern volatile uint8_t  g_comm_timeout;
extern volatile uint32_t g_comm_rx_overflow_cnt;
extern volatile uint32_t g_comm_bad_float_cnt;
extern volatile uint32_t g_comm_tx_cnt;
extern volatile uint32_t g_comm_tx_busy_cnt;
extern volatile uint32_t g_comm_tx_motion_cnt;
extern volatile uint8_t  g_last_reset_iwdg;
extern uint8_t           g_comm_tx_last_frame[50];
extern uint8_t           g_comm_tx_last_motion[58];

/* 硬件独立看门狗喂狗接口(IWDG1 ~1000ms超时, Keil调试自动冻结) */
void System_IWDG_Feed(void);

/* USB CDC接收中断入队接口(无锁单生产者单消费者环形缓冲) */
void Comm_RxPushFromISR(const uint8_t *buf, uint32_t len);

/* 协议解析(在FunTest任务上下文调用) */
void Chassis_Parse_Buffer(uint8_t* buf, uint32_t len);

#endif

