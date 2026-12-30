#include "fun_test_task.h"
#include "arm_task.h"
#include "chassis_task.h"
#include "usart.h"
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include <string.h>
#include <math.h>

#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/* === USB 串口无锁环形缓冲区 (ISR写入, FunTest任务消费) === */
#define COMM_RX_RING_SIZE   512U
#define COMM_RX_RING_MASK   (COMM_RX_RING_SIZE - 1U)
#define COMM_TIMEOUT_MS     500U

static uint8_t           comm_rx_ring[COMM_RX_RING_SIZE];
static volatile uint16_t comm_rx_head = 0U;
static volatile uint16_t comm_rx_tail = 0U;

volatile uint8_t  g_comm_timeout         = 0U;
volatile uint32_t g_comm_rx_overflow_cnt = 0U;
volatile uint32_t g_comm_bad_float_cnt   = 0U;

static uint8_t  comm_has_received = 0U;
static uint32_t comm_last_rx_tick = 0U;

#define U1_RX_LEN   5
#define U5_RX_LEN   5
#define U7_RX_LEN   5
#define U10_RX_LEN  5

uint8_t u1Rx[U1_RX_LEN];
uint8_t u1RxFlag = 0;

uint8_t u5Rx[U5_RX_LEN];
uint8_t u5RxFlag = 0;

uint8_t u7Rx[U7_RX_LEN];
uint8_t u7RxFlag = 0;

uint8_t u10Rx[U10_RX_LEN];
uint8_t u10RxFlag = 0;


void Comm_RxPushFromISR(const uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0U) return;

    uint16_t head = comm_rx_head;
    uint16_t tail = comm_rx_tail;

    for (uint32_t i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((head + 1U) & COMM_RX_RING_MASK);
        if (next == tail)
        {
            g_comm_rx_overflow_cnt++;
            break;
        }
        comm_rx_ring[head] = buf[i];
        head = next;
    }
    __DMB();
    comm_rx_head = head;
}

static void Comm_ProcessRxRing(void)
{
    uint8_t  tmp[64];
    uint16_t tail = comm_rx_tail;
    uint16_t head = comm_rx_head;
    __DMB();

    while (tail != head)
    {
        uint32_t n = 0U;
        while (tail != head && n < sizeof(tmp))
        {
            tmp[n++] = comm_rx_ring[tail];
            tail = (uint16_t)((tail + 1U) & COMM_RX_RING_MASK);
        }
        __DMB();
        comm_rx_tail = tail;
        Chassis_Parse_Buffer(tmp, n);

        head = comm_rx_head;
        __DMB();
    }
}

static void Comm_CheckTimeout(void)
{
    if (!comm_has_received) return;

    uint8_t usb_disconnected = (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ? 1U : 0U;
    uint8_t rx_timed_out     = ((uint32_t)(HAL_GetTick() - comm_last_rx_tick) > COMM_TIMEOUT_MS) ? 1U : 0U;

    if (usb_disconnected || rx_timed_out)
    {
        g_comm_timeout = 1U;

        /* 通信断开/超时: 底盘与水泵安全停机(机械臂保持当前位姿, 避免断使能后重力下坠) */
        g_cmd_vx = 0.0;
        g_cmd_vy = 0.0;
        g_cmd_wz = 0.0;
        g_chassis_enable = 0U;

        g_pump_speed  = 0.0f;
        g_pump_enable = 0U;
    }
}

/**
 * @brief  串口协议解析(上位机 → STM32)
 *
 * 协议格式: 0xFF 0xEE [FuncCode] [Payload N字节] 0xFF
 *   FuncCode=0x01: N=1,  底盘使能
 *   FuncCode=0x02: N=25, 底盘速度(3个double + 1B填充)
 *   FuncCode=0x03: N=1,  Arm使能
 *   FuncCode=0x04: N=1,  Pump使能
 *   FuncCode=0x05: N=16, Arm角度(4个float: yaw/roll/yaw_v/roll_v)
 *   FuncCode=0x06: N=4,  Pump速度(1个float)
 */
void Chassis_Parse_Buffer(uint8_t* buf, uint32_t len)
{
    static int state = 0;
    static uint8_t func_code = 0;
    static uint8_t raw_payload[32];
    static int data_len = 0;
    static int data_cnt = 0;

    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t byte = buf[i];

        switch (state)
        {
            case 0: // 帧头1: 0xFF
                if (byte == 0xFF) state = 1;
                break;

            case 1: // 帧头2: 0xEE
                if (byte == 0xEE) state = 2;
                else if (byte == 0xFF) state = 1; // 连续0xFF保持等待0xEE, 防止吞帧头
                else state = 0;
                break;

            case 2: // 功能码
                func_code = byte;
                data_cnt = 0;

                if (func_code == 0x01)      { data_len = 1;  state = 3; }
                else if (func_code == 0x02) { data_len = 25; state = 3; }
                else if (func_code == 0x03) { data_len = 1;  state = 3; }
                else if (func_code == 0x04) { data_len = 1;  state = 3; }
                else if (func_code == 0x05) { data_len = 16; state = 3; }
                else if (func_code == 0x06) { data_len = 4;  state = 3; }
                else if (byte == 0xFF)      { state = 1; }
                else                        { state = 0; }
                break;

            case 3: // 收集Payload
                if (data_cnt < 32) raw_payload[data_cnt++] = byte;
                if (data_cnt >= data_len) state = 4;
                break;

            case 4: // 帧尾: 0xFF
                if (byte == 0xFF)
                {
                    uint8_t valid_frame = 0U;

                    switch (func_code)
                    {
                        case 0x01: // 底盘使能
                            g_chassis_enable = raw_payload[0] ? 1U : 0U;
                            valid_frame = 1U;
                            break;
                        case 0x02: // 底盘速度
                        {
                            double vx, vy, wz;
                            memcpy(&vx, &raw_payload[0],  8);
                            memcpy(&vy, &raw_payload[8],  8);
                            memcpy(&wz, &raw_payload[16], 8);
                            if (isfinite(vx) && isfinite(vy) && isfinite(wz))
                            {
                                g_cmd_vx = vx;
                                g_cmd_vy = vy;
                                g_cmd_wz = wz;
                                g_speed_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        case 0x03: // Arm使能
                            g_arm_enable = raw_payload[0] ? 1U : 0U;
                            valid_frame = 1U;
                            break;
                        case 0x04: // Pump使能
                            g_pump_enable = raw_payload[0] ? 1U : 0U;
                            valid_frame = 1U;
                            break;
                        case 0x05: // Arm角度
                        {
                            float yaw, roll, yaw_v, roll_v;
                            memcpy(&yaw,    &raw_payload[0],  4);
                            memcpy(&roll,   &raw_payload[4],  4);
                            memcpy(&yaw_v,  &raw_payload[8],  4);
                            memcpy(&roll_v, &raw_payload[12], 4);
                            if (isfinite(yaw) && isfinite(roll) && isfinite(yaw_v) && isfinite(roll_v))
                            {
                                g_arm_yaw    = yaw;
                                g_arm_roll   = roll;
                                g_arm_yaw_v  = yaw_v;
                                g_arm_roll_v = roll_v;
                                g_arm_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        case 0x06: // Pump速度
                        {
                            float pump_spd;
                            memcpy(&pump_spd, &raw_payload[0], 4);
                            if (isfinite(pump_spd))
                            {
                                g_pump_speed = pump_spd;
                                g_pump_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        default:
                            break;
                    }

                    if (valid_frame)
                    {
                        comm_has_received = 1U;
                        comm_last_rx_tick = HAL_GetTick();
                        g_comm_timeout = 0U;
                    }
                }
                data_cnt = 0;
                state = 0;
                break;

            default:
                state = 0;
                break;
        }
    }
}


/* USER CODE BEGIN Header_FunTest_Entry */
/**
* @brief Function implementing the FunTest thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FunTest_Entry */
void FunTest_Entry(void const * argument)
{
    /* USER CODE BEGIN FunTest_Entry */
    can_bsp_init();

    /* XLC伺服驱动器上电初始化需1~3s, 等待其就绪后再进行SDO配置 */
    osDelay(2000);

    Chassis_Init();
    Pump_Init();
    Arm_Init();

    for(;;)
    {
        Comm_ProcessRxRing();
        Comm_CheckTimeout();

        Chassis_Control();
        Pump_Control();
        Arm_Control();

        osDelay(2);  
    }
    /* USER CODE END FunTest_Entry */
}




void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        if (memcmp(u1Rx, "test\n", U1_RX_LEN) == 0) u1RxFlag = 1;
        HAL_UART_Receive_IT(&huart1, u1Rx, U1_RX_LEN);
    }
    else if (huart == &huart7)
    {
        if (memcmp(u7Rx, "test\n", U7_RX_LEN) == 0) u7RxFlag = 1;
        HAL_UART_Receive_IT(&huart7, u7Rx, U7_RX_LEN);
    }
    else if (huart == &huart10)
    {
        if (memcmp(u10Rx, "test\n", U10_RX_LEN) == 0) u10RxFlag = 1;
        HAL_UART_Receive_IT(&huart10, u10Rx, U10_RX_LEN);
    }
}
