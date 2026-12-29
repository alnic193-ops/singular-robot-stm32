#include "fun_test_task.h"
#include "arm_task.h"
#include "chassis_task.h"
#include "usart.h"
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include <string.h>

#include "usbd_cdc_if.h"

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
                else                        { state = 0; }
                break;

            case 3: // 收集Payload
                if (data_cnt < 32) raw_payload[data_cnt++] = byte;
                if (data_cnt >= data_len) state = 4;
                break;

            case 4: // 帧尾: 0xFF
                if (byte == 0xFF)
                {
                    switch (func_code)
                    {
                        case 0x01: // 底盘使能
                            g_chassis_enable = raw_payload[0];
                            break;
                        case 0x02: // 底盘速度
                            memcpy(&g_cmd_vx, &raw_payload[0],  8);
                            memcpy(&g_cmd_vy, &raw_payload[8],  8);
                            memcpy(&g_cmd_wz, &raw_payload[16], 8);
                            g_speed_updated = 1;
                            break;
                        case 0x03: // Arm使能
                            g_arm_enable = raw_payload[0];
                            break;
                        case 0x04: // Pump使能
                            g_pump_enable = raw_payload[0];
                            break;
                        case 0x05: // Arm角度
                            memcpy(&g_arm_yaw,    &raw_payload[0],  4);
                            memcpy(&g_arm_roll,   &raw_payload[4],  4);
                            memcpy(&g_arm_yaw_v,  &raw_payload[8],  4);
                            memcpy(&g_arm_roll_v, &raw_payload[12], 4);
                            g_arm_updated = 1;
                            break;
                        case 0x06: // Pump速度
                            memcpy(&g_pump_speed, &raw_payload[0], 4);
                            g_pump_updated = 1;
                            break;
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
