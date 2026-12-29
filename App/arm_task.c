#include "arm_task.h"
#include "fdcan.h"
#include "can_bsp.h"
#include "dm_motor.h"
#include <math.h>

/* === 全局变量 === */
uint8_t g_arm_enable = 0;
float   g_arm_yaw    = 0.0f;
float   g_arm_roll   = 0.0f;
float   g_arm_yaw_v  = 0.0f;
float   g_arm_roll_v = 0.0f;
uint8_t g_arm_updated = 0;

/* 零位标定标志: Watch窗口写1触发, 自动清零 */
uint8_t g_arm_set_zero = 0;
uint8_t g_arm_save_zero = 0;

/* DM电机实例 */
static DM_Motor_t dm_pitch;
static DM_Motor_t dm_roll;

/* 使能边沿检测 */
static uint8_t arm_was_enabled = 0;


/* FDCAN2发送(DM电机专用) */
static void DM_CAN_Transmit(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{
    fdcanx_send_data(&hfdcan2, cob_id, (uint8_t *)data, dlc);
}


void Arm_Init(void)
{
    DM_Motor_Init(&dm_pitch, 1, DM_CAN_Transmit);
    DM_Motor_Init(&dm_roll,  2, DM_CAN_Transmit);
}


void Arm_Control(void)
{
    if (g_arm_enable)
    {
        /* 上升沿: 使能 */
        if (!arm_was_enabled)
        {
            DM_Motor_Enable(&dm_pitch);
            DM_Motor_Enable(&dm_roll);
        }

        /* 零位标定: Watch窗口写1触发 */
        if (g_arm_set_zero)
        {
            DM_Motor_SetZero(&dm_pitch);
            DM_Motor_SetZero(&dm_roll);
            g_arm_set_zero = 0;
        }
        if (g_arm_save_zero)
        {
            DM_Motor_SaveZero(&dm_pitch);
            DM_Motor_SaveZero(&dm_roll);
            g_arm_save_zero = 0;
        }

        /* 限位 */
        float yaw  = g_arm_yaw;
        float roll = g_arm_roll;
        if (yaw  > ARM_YAW_MAX)  yaw  = ARM_YAW_MAX;
        if (yaw  < ARM_YAW_MIN)  yaw  = ARM_YAW_MIN;
        if (roll > ARM_ROLL_MAX) roll = ARM_ROLL_MAX;
        if (roll < ARM_ROLL_MIN) roll = ARM_ROLL_MIN;

        /* 位置速度控制: 位置-上位机下发度→弧度; 速度-上位机已发rad/s */
        DM_Motor_SendPosSpeed(&dm_pitch,
                              yaw  * ARM_DEG2RAD,
                              g_arm_yaw_v);

        DM_Motor_SendPosSpeed(&dm_roll,
                              roll  * ARM_DEG2RAD,
                              g_arm_roll_v);
    }
    else
    {
        /* 下降沿: 失能 */
        if (arm_was_enabled)
        {
            DM_Motor_Disable(&dm_pitch);
            DM_Motor_Disable(&dm_roll);
        }
    }
    arm_was_enabled = g_arm_enable;
}


/* DM电机CAN接收回调(覆盖 can_bsp.c 中的weak定义) */
void dm_motor_rx_callback(void)
{
    uint32_t rx_id = 0;
    uint8_t buf[8];
    uint8_t len = fdcanx_receive(&hfdcan2, &rx_id, buf);
    if (len == 0) return;

    DM_Motor_ParseFeedback(&dm_pitch, rx_id, buf);
    DM_Motor_ParseFeedback(&dm_roll,  rx_id, buf);
}
