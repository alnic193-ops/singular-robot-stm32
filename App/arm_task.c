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

/* 维护触发标志: Watch窗口写1触发, 自动清零(设零与存Flash建议在失能状态下触发) */
uint8_t g_arm_set_zero  = 0;
uint8_t g_arm_save_zero = 0;
uint8_t g_arm_clear_err = 0;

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
    /* 维护命令独立于使能状态: 手册要求设零与存Flash在失能状态下执行 */
    if (g_arm_clear_err)
    {
        DM_Motor_ClearError(&dm_pitch);
        DM_Motor_ClearError(&dm_roll);
        g_arm_clear_err = 0U;
    }
    if (g_arm_set_zero)
    {
        DM_Motor_SetZero(&dm_pitch);
        DM_Motor_SetZero(&dm_roll);
        g_arm_set_zero = 0U;
    }
    if (g_arm_save_zero)
    {
        DM_Motor_SaveZero(&dm_pitch);
        DM_Motor_SaveZero(&dm_roll);
        g_arm_save_zero = 0U;
    }

    if (g_arm_enable)
    {
        /* 上升沿: 使能, 若无新目标则同步当前反馈角防止上电/再使能猛甩 */
        if (!arm_was_enabled)
        {
            if (!g_arm_updated)
            {
                if (dm_pitch.feedback_valid)
                {
                    g_arm_yaw = dm_pitch.feedback_pos * ARM_RAD2DEG;
                }
                if (dm_roll.feedback_valid)
                {
                    g_arm_roll = dm_roll.feedback_pos * ARM_RAD2DEG;
                }
                g_arm_yaw_v  = 0.0f;
                g_arm_roll_v = 0.0f;
            }
            DM_Motor_Enable(&dm_pitch);
            DM_Motor_Enable(&dm_roll);
        }

        /* 若尚无新目标且速度为0: 持续对齐实际反馈角原地保持, 未收到首帧反馈前暂不下发0度目标 */
        if (!g_arm_updated && fabsf(g_arm_yaw_v) == 0.0f && fabsf(g_arm_roll_v) == 0.0f)
        {
            if (dm_pitch.feedback_valid)
            {
                g_arm_yaw = dm_pitch.feedback_pos * ARM_RAD2DEG;
            }
            if (dm_roll.feedback_valid)
            {
                g_arm_roll = dm_roll.feedback_pos * ARM_RAD2DEG;
            }
            if (!dm_pitch.feedback_valid && !dm_roll.feedback_valid)
            {
                arm_was_enabled = g_arm_enable;
                return;
            }
        }

        /* 防 NaN/Inf 穿透限位, 且对速度取绝对值(达妙位置速度模式要求 v_des >= 0) */
        float yaw    = g_arm_yaw;
        float roll   = g_arm_roll;
        float yaw_v  = g_arm_yaw_v;
        float roll_v = g_arm_roll_v;

        if (isfinite(yaw) && isfinite(roll) && isfinite(yaw_v) && isfinite(roll_v))
        {
            if (yaw  > ARM_YAW_MAX)  yaw  = ARM_YAW_MAX;
            if (yaw  < ARM_YAW_MIN)  yaw  = ARM_YAW_MIN;
            if (roll > ARM_ROLL_MAX) roll = ARM_ROLL_MAX;
            if (roll < ARM_ROLL_MIN) roll = ARM_ROLL_MIN;

            yaw_v  = fabsf(yaw_v);
            roll_v = fabsf(roll_v);

            /* 位置速度控制: 位置-度→弧度; 速度-绝对值 rad/s */
            if (g_arm_updated || yaw_v > 0.0f || dm_pitch.feedback_valid)
            {
                DM_Motor_SendPosSpeed(&dm_pitch,
                                      yaw  * ARM_DEG2RAD,
                                      yaw_v);
            }
            if (g_arm_updated || roll_v > 0.0f || dm_roll.feedback_valid)
            {
                DM_Motor_SendPosSpeed(&dm_roll,
                                      roll * ARM_DEG2RAD,
                                      roll_v);
            }
        }
    }
    else
    {
        /* 下降沿: 失能并清除旧目标标志 */
        if (arm_was_enabled)
        {
            DM_Motor_Disable(&dm_pitch);
            DM_Motor_Disable(&dm_roll);
            g_arm_updated = 0U;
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
